#!/usr/bin/env python3
"""TrackMate Chess Drive-to-Reposition State Machine (pure Python + mockable hooks).

Coordinates multi-leg chess moves (quiet, capture/en-passant, castling, promotion)
with Safety Veto v2.3 interlocks:
  - Empty reposition uses MODE_DRIVE (requires STOWED=1 + gripper_empty=true).
  - Carrying reposition uses MODE_DRIVE + carry_mode=true (requires carry_ready=true,
    gripper_empty=false, drop_detected=false; never requires STOWED while holding a piece).
  - Every drive command is clamped through the Pi 5 /cmd_vel arbiter.
  - Aurora eye-in-hand board relocalization runs before every PICK_PIECE and PLACE_PIECE.
  - Mid-carry drop_detected immediately zeroes /cmd_vel, holds the arm (HOLD=2), and alerts.
  - Lease loss / ESTOP mid-carry transitions to ABORT_HOLD (HOLD=2 unless torque-off fault/override).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from trackmate_safety.safety_core import (
    DEFAULT_CARRY_TARGETS,
    MODE_DRIVE,
    MODE_ESTOP,
    MODE_IDLE,
    MODE_MANIPULATE,
    STATE_HOLD,
    STATE_STOWED,
    STATE_TORQUE_OFF,
    STATE_UNKNOWN,
    SafetySupervisorCore,
)

from trackmate_arm_mock.chess_reach_checker import (
    ArmGeometryConfig,
    ChessBoardConfig,
    ChessSlotsConfig,
    STATUS_REACHABLE,
    check_point_reach,
    load_chess_slots,
    slot_world_xyz,
)
from trackmate_arm_mock.gated_arm_core import GatedArmExecutorCore, TrajectoryPoint


class FsmState:
    IDLE = 'IDLE'
    PLAN_NEXT_LEG = 'PLAN_NEXT_LEG'
    STOW_FOR_EMPTY_DRIVE = 'STOW_FOR_EMPTY_DRIVE'
    REPOSITION_TO_PICK = 'REPOSITION_TO_PICK'
    SETTLE_FOR_PICK = 'SETTLE_FOR_PICK'
    RELOCALIZE_BOARD = 'RELOCALIZE_BOARD'
    PICK_PIECE = 'PICK_PIECE'
    TUCK_FOR_CARRY = 'TUCK_FOR_CARRY'
    REPOSITION_CARRYING = 'REPOSITION_CARRYING'
    SETTLE_FOR_PLACE = 'SETTLE_FOR_PLACE'
    PLACE_PIECE = 'PLACE_PIECE'
    RETURN_STOW_IDLE = 'RETURN_STOW_IDLE'
    ABORT_HOLD = 'ABORT_HOLD'
    ABORT_DROPPED_PIECE = 'ABORT_DROPPED_PIECE'


TERMINAL_STATES = frozenset({
    FsmState.IDLE,
    FsmState.ABORT_HOLD,
    FsmState.ABORT_DROPPED_PIECE,
})


@dataclass(frozen=True)
class ChessMoveSpec:
    src: str
    dst: str
    capture: bool = False
    captured_sq: Optional[str] = None
    graveyard_slot: str = 'g0'
    castle_rook_src: Optional[str] = None
    castle_rook_dst: Optional[str] = None
    promotion_piece: Optional[str] = None
    pawn_graveyard_slot: Optional[str] = None


@dataclass(frozen=True)
class MoveLeg:
    src_slot: str
    dst_slot: str
    kind: str


@dataclass(frozen=True)
class BoardRelocalizeResult:
    ok: bool
    confidence: float
    offset_xyz_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    reason: str = ''


def _next_graveyard_slot(slot_name: str) -> str:
    if slot_name.startswith('g') and slot_name[1:].isdigit():
        idx = int(slot_name[1:])
        return f'g{min(15, idx + 1)}'
    return slot_name


def decompose_chess_move(spec: ChessMoveSpec) -> list[MoveLeg]:
    """Convert a chess move into atomic (src_slot, dst_slot) pick-and-place legs."""
    legs: list[MoveLeg] = []
    if spec.capture:
        cap_sq = (spec.captured_sq or spec.dst).strip().lower()
        legs.append(MoveLeg(cap_sq, f'graveyard:{spec.graveyard_slot}', 'capture_remove'))

    if spec.promotion_piece:
        piece = spec.promotion_piece.strip().upper()
        if piece not in ('Q', 'R', 'B', 'N'):
            raise ValueError(f'Invalid promotion piece: {spec.promotion_piece}')
        pawn_slot = spec.pawn_graveyard_slot
        if pawn_slot is None:
            pawn_slot = _next_graveyard_slot(spec.graveyard_slot) if spec.capture else spec.graveyard_slot
        legs.append(MoveLeg(spec.src.strip().lower(), f'graveyard:{pawn_slot}', 'promotion_remove_pawn'))
        legs.append(MoveLeg(f'promo:{piece}', spec.dst.strip().lower(), 'promotion_place'))
    else:
        legs.append(MoveLeg(spec.src.strip().lower(), spec.dst.strip().lower(), 'quiet'))
        if spec.castle_rook_src and spec.castle_rook_dst:
            legs.append(MoveLeg(spec.castle_rook_src.strip().lower(), spec.castle_rook_dst.strip().lower(), 'castle_rook'))

    return legs


@dataclass
class FsmRunSummary:
    final_state: str
    completed_legs: list[MoveLeg] = field(default_factory=list)
    history: list[str] = field(default_factory=list)
    abort_reason: str = ''
    last_cmd_vel: tuple[float, float] = (0.0, 0.0)


def _default_relocalize(_phase: str, _slot_id: str) -> BoardRelocalizeResult:
    return BoardRelocalizeResult(ok=True, confidence=0.98, offset_xyz_m=(0.0, 0.0, 0.0), reason='ok')


class ChessRepositionFSM:
    """Deterministic FSM orchestrating arm stow/carry interlocks and base repositioning."""

    def __init__(
        self,
        *,
        supervisor: SafetySupervisorCore,
        arm: GatedArmExecutorCore,
        board: ChessBoardConfig = ChessBoardConfig(),
        arm_geom: ArmGeometryConfig = ArmGeometryConfig(),
        slots: Optional[ChessSlotsConfig] = None,
        relocalize_cb: Optional[Callable[[str, str], BoardRelocalizeResult]] = None,
        alert_cb: Optional[Callable[[str, dict[str, Any]], None]] = None,
        min_relocalize_confidence: float = 0.85,
        max_retries: int = 1,
        settle_sec: float = 0.55,
        carry_joint_targets: tuple[float, ...] = DEFAULT_CARRY_TARGETS,
        empty_drive_req_vel: tuple[float, float] = (0.20, 0.40),
        carry_drive_req_vel: tuple[float, float] = (0.40, 1.00),
        mono_clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.supervisor = supervisor
        self.arm = arm
        self.board = board
        self.arm_geom = arm_geom
        self.slots = slots if slots is not None else load_chess_slots()
        self.relocalize_cb = relocalize_cb or _default_relocalize
        self.alert_cb = alert_cb
        self.min_relocalize_confidence = float(min_relocalize_confidence)
        self.max_retries = int(max_retries)
        self.settle_sec = float(settle_sec)
        self.carry_joint_targets = tuple(float(x) for x in carry_joint_targets)
        self.empty_drive_req_vel = (float(empty_drive_req_vel[0]), float(empty_drive_req_vel[1]))
        self.carry_drive_req_vel = (float(carry_drive_req_vel[0]), float(carry_drive_req_vel[1]))
        self._mono = mono_clock

        self.state: str = FsmState.IDLE
        self.history: list[str] = [FsmState.IDLE]
        self.pending_legs: list[MoveLeg] = []
        self.completed_legs: list[MoveLeg] = []
        self.current_leg: Optional[MoveLeg] = None
        self.relocalize_phase: str = 'pick'  # 'pick' or 'place'
        self.relocalize_calls: list[tuple[str, str]] = []
        self.cmd_vel_log: list[tuple[str, float, float]] = []
        self.last_cmd_vel: tuple[float, float] = (0.0, 0.0)
        self.abort_reason: str = ''
        self.last_arm_state: int = STATE_STOWED
        self._retries_used: int = 0
        self._pending_reposition_dx_dy: tuple[float, float] = (0.0, 0.0)
        self._auto_sync_lease: bool = True

    def _set_state(self, new_state: str) -> None:
        self.state = new_state
        self.history.append(new_state)

    def _emit_cmd_vel(self, req_linear: float, req_angular: float) -> tuple[float, float]:
        lin, ang = self.supervisor.clamp_cmd_vel(req_linear, req_angular)
        self.last_cmd_vel = (lin, ang)
        self.cmd_vel_log.append((self.state, lin, ang))
        self.supervisor.update_velocity(lin, ang, now_mono=self._mono())
        return (lin, ang)

    def _sync_bus(self, now: float, *, send_lease: bool = True) -> dict[str, Any]:
        if send_lease and self._auto_sync_lease:
            lease = self.supervisor.build_lease(now_mono=now)
            self.arm.on_lease(
                boot_id=lease['boot_id'],
                seq=lease['seq'],
                mono_ns=lease['mono_ns'],
                mode=lease['mode'],
                arm_permitted=lease['arm_permitted'],
                estop_active=lease['estop_active'],
                estop_torque_off=lease['estop_torque_off'],
                lease_ttl_ms=lease['lease_ttl_ms'],
                carry_mode=lease['carry_mode'],
                now_mono=now,
            )
        snap = self.arm.step(now_mono=now)
        self.last_arm_state = int(snap['arm_state'])
        self.supervisor.update_arm_status(
            arm_state=int(snap['arm_state']),
            gripper_empty=bool(snap['gripper_empty']),
            joint_positions=snap['joint_positions'],
            fault_code=int(snap['fault_code']),
            fault_reason=str(snap['fault_reason']),
            carry_ready=bool(snap.get('carry_ready', False)),
            drop_detected=bool(snap.get('drop_detected', False)),
            now_mono=now,
        )
        return snap

    def _abort_hold(self, reason: str, now: float) -> None:
        self.abort_reason = reason
        self._emit_cmd_vel(0.0, 0.0)
        if self.arm.arm_state not in (STATE_STOWED, STATE_TORQUE_OFF):
            self.arm.arm_state = STATE_HOLD
        self.last_arm_state = int(self.arm.arm_state)
        if self.supervisor.mode != MODE_ESTOP:
            self.supervisor.handle_ros_request_mode(MODE_IDLE, now_mono=now)
        self._set_state(FsmState.ABORT_HOLD)

    def _abort_dropped(self, reason: str, now: float) -> None:
        self.abort_reason = reason
        self.supervisor.arm_drop_detected = True
        self._emit_cmd_vel(0.0, 0.0)
        self.arm.set_drop_detected(True)
        self.last_arm_state = int(self.arm.arm_state)
        self.supervisor.update_arm_status(
            arm_state=int(self.arm.arm_state),
            gripper_empty=bool(self.arm.gripper_empty),
            joint_positions=self.arm.joint_positions,
            fault_code=int(self.arm.fault_code),
            fault_reason=str(self.arm.fault_reason),
            carry_ready=False,
            drop_detected=True,
            now_mono=now,
        )
        if self.alert_cb is not None:
            self.alert_cb('dropped_piece', {
                'leg': self.current_leg,
                'reason': reason,
                'arm_state': self.last_arm_state,
            })
        self._set_state(FsmState.ABORT_DROPPED_PIECE)

    def _apply_base_shift(self, dx: float, dy: float) -> None:
        bx, by = self.board.base_offset_xy_m
        self.board = ChessBoardConfig(
            board_size_m=self.board.board_size_m,
            board_height_z_m=self.board.board_height_z_m,
            base_offset_xy_m=(round(bx - dx, 4), round(by - dy, 4)),
            approach_pitch_rad=self.board.approach_pitch_rad,
            pitch_tol_rad=self.board.pitch_tol_rad,
            piece_grasp_z_offset_m=self.board.piece_grasp_z_offset_m,
        )

    def _check_slot(self, slot_id: str):
        xyz = slot_world_xyz(slot_id, self.board, self.slots)
        return check_point_reach(slot_id, xyz, self.board, self.arm_geom)

    def start_move(self, spec: ChessMoveSpec) -> list[MoveLeg]:
        legs = decompose_chess_move(spec)
        self.pending_legs = list(legs)
        self.completed_legs = []
        self.current_leg = None
        self.abort_reason = ''
        self._retries_used = 0
        self._auto_sync_lease = True
        self._set_state(FsmState.PLAN_NEXT_LEG)
        return legs

    def _check_common_faults(self, snap: dict[str, Any], now: float) -> bool:
        if self.supervisor.mode == MODE_ESTOP:
            self._abort_hold('ESTOP engaged', now)
            return True
        if self.arm.last_valid_lease_mono is not None:
            age_ms = (now - self.arm.last_valid_lease_mono) * 1000.0
            if age_ms > self.arm.lease_ttl_ms:
                self._abort_hold(f'Safety lease timeout ({age_ms:.0f} ms)', now)
                return True
        if int(snap['arm_state']) == STATE_UNKNOWN:
            self._abort_hold('Arm telemetry UNKNOWN', now)
            return True
        return False

    def step(self, *, advance_sec: float = 0.0, sync_lease: bool = True) -> str:
        """Advance the FSM by one deterministic step."""
        if self.state in (FsmState.ABORT_HOLD, FsmState.ABORT_DROPPED_PIECE):
            return self.state

        if advance_sec > 0.0 and hasattr(self._mono, 'advance'):
            self._mono.advance(advance_sec)  # type: ignore[attr-defined]
        now = self._mono()
        snap = self._sync_bus(now, send_lease=sync_lease)

        if self.state == FsmState.IDLE:
            return self.state

        # Drop detection preempts everything while carrying or tucked
        if bool(snap.get('drop_detected', False)) and not bool(snap['gripper_empty']):
            self._abort_dropped('drop_detected asserted by gripper sensor', now)
            return self.state

        # Check ESTOP / lease expiry / unknown arm state
        if self._check_common_faults(snap, now):
            return self.state

        if self.state == FsmState.PLAN_NEXT_LEG:
            if not self.pending_legs:
                self._set_state(FsmState.RETURN_STOW_IDLE)
                return self.state
            self.current_leg = self.pending_legs.pop(0)
            self._retries_used = 0
            src_reach = self._check_slot(self.current_leg.src_slot)
            if src_reach.status == STATUS_REACHABLE:
                self._pending_reposition_dx_dy = (0.0, 0.0)
                self._set_state(FsmState.SETTLE_FOR_PICK)
            else:
                self._pending_reposition_dx_dy = src_reach.reposition_dx_dy_m or (0.0, 0.0)
                self._set_state(FsmState.STOW_FOR_EMPTY_DRIVE)
            return self.state

        if self.state == FsmState.STOW_FOR_EMPTY_DRIVE:
            if not snap['gripper_empty']:
                self._abort_hold('Cannot STOW_FOR_EMPTY_DRIVE while gripper holds a piece', now)
                return self.state
            if int(snap['arm_state']) != STATE_STOWED:
                dec = self.supervisor.handle_ros_request_mode(MODE_MANIPULATE, now_mono=now)
                if not dec.accepted:
                    self._abort_hold(f'MANIPULATE denied for stow: {dec.reason}', now)
                    return self.state
                self._sync_bus(now, send_lease=True)
                t_dec = self.arm.submit_trajectory(
                    [TrajectoryPoint(self.arm.stow_joint_targets, 0.0)],
                    now_mono=now,
                )
                if not t_dec.accepted:
                    self._abort_hold(f'Stow trajectory rejected: {t_dec.reason}', now)
                    return self.state
                snap = self._sync_bus(now, send_lease=True)
            dec = self.supervisor.handle_ros_request_mode(MODE_DRIVE, now_mono=now)
            if not dec.accepted:
                self._abort_hold(f'Empty DRIVE denied: {dec.reason}', now)
                return self.state
            self._set_state(FsmState.REPOSITION_TO_PICK)
            return self.state

        if self.state == FsmState.REPOSITION_TO_PICK:
            dx, dy = self._pending_reposition_dx_dy
            self._emit_cmd_vel(
                math.copysign(self.empty_drive_req_vel[0], dx) if abs(dx) > 1e-4 else 0.0,
                math.copysign(self.empty_drive_req_vel[1], dy) if abs(dy) > 1e-4 else 0.0,
            )
            self._apply_base_shift(dx, dy)
            self._emit_cmd_vel(0.0, 0.0)
            self._pending_reposition_dx_dy = (0.0, 0.0)
            self._set_state(FsmState.SETTLE_FOR_PICK)
            return self.state

        if self.state == FsmState.SETTLE_FOR_PICK:
            self._emit_cmd_vel(0.0, 0.0)
            if hasattr(self._mono, 'advance'):
                self._mono.advance(self.settle_sec)  # type: ignore[attr-defined]
            now = self._mono()
            self._sync_bus(now, send_lease=sync_lease)
            dec = self.supervisor.handle_ros_request_mode(MODE_MANIPULATE, now_mono=now)
            if not dec.accepted:
                self._abort_hold(f'MANIPULATE denied before pick: {dec.reason}', now)
                return self.state
            self.relocalize_phase = 'pick'
            self._set_state(FsmState.RELOCALIZE_BOARD)
            return self.state

        if self.state == FsmState.RELOCALIZE_BOARD:
            assert self.current_leg is not None
            slot_id = self.current_leg.src_slot if self.relocalize_phase == 'pick' else self.current_leg.dst_slot
            self.relocalize_calls.append((self.relocalize_phase, slot_id))
            res = self.relocalize_cb(self.relocalize_phase, slot_id)
            if (not res.ok) or (res.confidence < self.min_relocalize_confidence):
                if self._retries_used < self.max_retries:
                    self._retries_used += 1
                    return self.state
                self._abort_hold(
                    f'Board relocalization failed at {self.relocalize_phase}:{slot_id} '
                    f'(conf={res.confidence:.2f}, reason={res.reason})',
                    now,
                )
                return self.state
            self._retries_used = 0
            if self.relocalize_phase == 'pick':
                self._set_state(FsmState.PICK_PIECE)
            else:
                self._set_state(FsmState.PLACE_PIECE)
            return self.state

        if self.state == FsmState.PICK_PIECE:
            assert self.current_leg is not None
            src_reach = self._check_slot(self.current_leg.src_slot)
            if src_reach.status != STATUS_REACHABLE or src_reach.joint_angles_rad is None:
                self._abort_hold(f'PICK target {self.current_leg.src_slot} unreachable: {src_reach.reason}', now)
                return self.state
            q1, q2, q3, q4 = src_reach.joint_angles_rad
            pick_pose = (q1, q2, q3, q4, 0.0, 0.0)
            t_dec = self.arm.submit_trajectory([TrajectoryPoint(pick_pose, 0.0)], now_mono=now)
            if not t_dec.accepted:
                self._abort_hold(f'PICK trajectory rejected: {t_dec.reason}', now)
                return self.state
            self.arm.set_gripper_empty(False)
            self._sync_bus(now, send_lease=sync_lease)

            dst_reach = self._check_slot(self.current_leg.dst_slot)
            if dst_reach.status == STATUS_REACHABLE:
                self._pending_reposition_dx_dy = (0.0, 0.0)
                self.relocalize_phase = 'place'
                self._set_state(FsmState.RELOCALIZE_BOARD)
            else:
                self._pending_reposition_dx_dy = dst_reach.reposition_dx_dy_m or (0.0, 0.0)
                self._set_state(FsmState.TUCK_FOR_CARRY)
            return self.state

        if self.state == FsmState.TUCK_FOR_CARRY:
            if self.arm.gripper_empty:
                self._abort_hold('TUCK_FOR_CARRY requires held piece (gripper_empty=false)', now)
                return self.state
            t_dec = self.arm.submit_trajectory([TrajectoryPoint(self.carry_joint_targets, 0.0)], now_mono=now)
            if not t_dec.accepted:
                self._abort_hold(f'Carry tuck trajectory rejected: {t_dec.reason}', now)
                return self.state
            snap = self._sync_bus(now, send_lease=sync_lease)
            if not snap.get('carry_ready', False):
                self._abort_hold('Arm did not achieve carry_ready=true after tuck', now)
                return self.state
            dec = self.supervisor.request_carry_drive(now_mono=now)
            if not dec.accepted:
                self._abort_hold(f'CARRY_DRIVE denied: {dec.reason}', now)
                return self.state
            self._sync_bus(now, send_lease=sync_lease)
            self._set_state(FsmState.REPOSITION_CARRYING)
            return self.state

        if self.state == FsmState.REPOSITION_CARRYING:
            if self.arm.drop_detected:
                self._abort_dropped('drop_detected mid-carry', now)
                return self.state
            dx, dy = self._pending_reposition_dx_dy
            self._emit_cmd_vel(
                math.copysign(self.carry_drive_req_vel[0], dx) if abs(dx) > 1e-4 else 0.0,
                math.copysign(self.carry_drive_req_vel[1], dy) if abs(dy) > 1e-4 else 0.0,
            )
            self._apply_base_shift(dx, dy)
            self._emit_cmd_vel(0.0, 0.0)
            self._pending_reposition_dx_dy = (0.0, 0.0)
            self._set_state(FsmState.SETTLE_FOR_PLACE)
            return self.state

        if self.state == FsmState.SETTLE_FOR_PLACE:
            self._emit_cmd_vel(0.0, 0.0)
            if hasattr(self._mono, 'advance'):
                self._mono.advance(self.settle_sec)  # type: ignore[attr-defined]
            now = self._mono()
            self._sync_bus(now, send_lease=sync_lease)
            dec = self.supervisor.handle_ros_request_mode(MODE_MANIPULATE, now_mono=now)
            if not dec.accepted:
                self._abort_hold(f'MANIPULATE denied before place: {dec.reason}', now)
                return self.state
            self.relocalize_phase = 'place'
            self._set_state(FsmState.RELOCALIZE_BOARD)
            return self.state

        if self.state == FsmState.PLACE_PIECE:
            assert self.current_leg is not None
            dst_reach = self._check_slot(self.current_leg.dst_slot)
            if dst_reach.status != STATUS_REACHABLE or dst_reach.joint_angles_rad is None:
                self._abort_hold(f'PLACE target {self.current_leg.dst_slot} unreachable: {dst_reach.reason}', now)
                return self.state
            q1, q2, q3, q4 = dst_reach.joint_angles_rad
            place_pose = (q1, q2, q3, q4, 0.0, 0.0)
            t_dec = self.arm.submit_trajectory([TrajectoryPoint(place_pose, 0.0)], now_mono=now)
            if not t_dec.accepted:
                self._abort_hold(f'PLACE trajectory rejected: {t_dec.reason}', now)
                return self.state
            self.arm.set_gripper_empty(True)
            snap = self._sync_bus(now, send_lease=sync_lease)
            if not snap['gripper_empty']:
                self._abort_hold('gripper_empty remained false after release', now)
                return self.state
            self.completed_legs.append(self.current_leg)
            self.current_leg = None
            self._set_state(FsmState.PLAN_NEXT_LEG)
            return self.state

        if self.state == FsmState.RETURN_STOW_IDLE:
            if not self.arm.gripper_empty:
                self._abort_hold('Cannot stow at end of move while gripper is not empty', now)
                return self.state
            dec = self.supervisor.handle_ros_request_mode(MODE_MANIPULATE, now_mono=now)
            if not dec.accepted:
                self._abort_hold(f'MANIPULATE denied for final stow: {dec.reason}', now)
                return self.state
            self._sync_bus(now, send_lease=True)
            self.arm.submit_trajectory([TrajectoryPoint(self.arm.stow_joint_targets, 0.0)], now_mono=now)
            self._sync_bus(now, send_lease=True)
            self.supervisor.handle_ros_request_mode(MODE_IDLE, now_mono=now)
            self._sync_bus(now, send_lease=True)
            self._set_state(FsmState.IDLE)
            return self.state

        return self.state

    def run_move(self, spec: ChessMoveSpec, *, max_steps: int = 100) -> FsmRunSummary:
        self.start_move(spec)
        for _ in range(max_steps):
            self.step()
            if self.state in TERMINAL_STATES:
                break
        return FsmRunSummary(
            final_state=self.state,
            completed_legs=list(self.completed_legs),
            history=list(self.history),
            abort_reason=self.abort_reason,
            last_cmd_vel=self.last_cmd_vel,
        )


def main() -> int:
    print('ChessRepositionFSM module loaded OK (pure-Python core; run pytest for full verification).')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
