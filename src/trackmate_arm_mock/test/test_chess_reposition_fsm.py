"""Unit tests for TrackMate Chess Drive-to-Reposition FSM and carry-pose interlocks."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest

_WS_SRC = Path(__file__).resolve().parents[2]
for _pkg in ('trackmate_safety', 'trackmate_arm_mock'):
    _p = str(_WS_SRC / _pkg)
    if _p not in sys.path:
        sys.path.insert(0, _p)

from trackmate_safety.safety_core import (  # noqa: E402
    CARRY_MAX_ANGULAR_RPS,
    CARRY_MAX_LINEAR_MPS,
    DEFAULT_CARRY_TARGETS,
    MODE_DRIVE,
    MODE_ESTOP,
    MODE_IDLE,
    STATE_HOLD,
    STATE_STOWED,
    STATE_TORQUE_OFF,
    SafetySupervisorCore,
    arbitrate_cmd_vel,
)
from trackmate_arm_mock.chess_reach_checker import (  # noqa: E402
    ChessBoardConfig,
    STATUS_REACHABLE,
    check_point_reach,
    load_chess_slots,
    slot_world_xyz,
)
from trackmate_arm_mock.chess_reposition_fsm import (  # noqa: E402
    BoardRelocalizeResult,
    ChessMoveSpec,
    ChessRepositionFSM,
    FsmState,
    decompose_chess_move,
)
from trackmate_arm_mock.gated_arm_core import GatedArmExecutorCore  # noqa: E402


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self._t = float(start)

    def __call__(self) -> float:
        return self._t

    def advance(self, dt: float) -> float:
        self._t += float(dt)
        return self._t


def _make_stack(tmp_path: Path, board: ChessBoardConfig | None = None, **fsm_kwargs):
    clk = FakeClock(100.0)
    sup = SafetySupervisorCore(
        audit_log_path=str(tmp_path / 'audit.jsonl'),
        mono_clock=clk,
    )
    sup.update_battery(battery_mv=7800, charging=False)
    arm = GatedArmExecutorCore(mono_clock=clk)
    cfg = board or ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.22, base_offset_xy_m=(0.30, 0.0))
    fsm = ChessRepositionFSM(
        supervisor=sup,
        arm=arm,
        board=cfg,
        mono_clock=clk,
        **fsm_kwargs,
    )
    return clk, sup, arm, fsm


def test_quiet_move_in_reach_skips_reposition_and_relocalizes_twice(tmp_path: Path) -> None:
    # Choose two squares comfortably reachable without driving (d1 -> d2 at offset x=0.30)
    board = ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.22, base_offset_xy_m=(0.30, 0.0))
    assert check_point_reach('d1', slot_world_xyz('d1', board), board).status == STATUS_REACHABLE
    assert check_point_reach('d2', slot_world_xyz('d2', board), board).status == STATUS_REACHABLE

    _clk, sup, arm, fsm = _make_stack(tmp_path, board=board)
    summary = fsm.run_move(ChessMoveSpec(src='d1', dst='d2'))

    assert summary.final_state == FsmState.IDLE
    assert len(summary.completed_legs) == 1
    assert summary.completed_legs[0].src_slot == 'd1'
    assert summary.completed_legs[0].dst_slot == 'd2'
    assert FsmState.REPOSITION_TO_PICK not in summary.history
    assert FsmState.REPOSITION_CARRYING not in summary.history
    assert fsm.relocalize_calls == [('pick', 'd1'), ('place', 'd2')]
    assert arm.arm_state == STATE_STOWED
    assert arm.gripper_empty is True
    assert sup.mode == MODE_IDLE


def test_capture_move_uses_graveyard_first_and_carry_reposition(tmp_path: Path) -> None:
    # Offset board slightly so d2 is reachable, graveyard:g0 is out of reach
    board = ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.22, base_offset_xy_m=(0.30, 0.0))
    slots = load_chess_slots()
    assert len(slots.graveyard_slots) == 16
    assert check_point_reach('d2', slot_world_xyz('d2', board, slots), board).status == STATUS_REACHABLE
    # Force far graveyard slot (g15 is far left + far rank) out of reach
    assert check_point_reach('graveyard:g15', slot_world_xyz('graveyard:g15', board, slots), board).status != STATUS_REACHABLE

    _clk, _sup, arm, fsm = _make_stack(tmp_path, board=board, slots=slots)
    legs = decompose_chess_move(ChessMoveSpec(src='d2', dst='d4', capture=True, graveyard_slot='g15'))
    assert [leg.kind for leg in legs] == ['capture_remove', 'quiet']
    assert legs[0].dst_slot == 'graveyard:g15'

    summary = fsm.run_move(ChessMoveSpec(src='d2', dst='d4', capture=True, graveyard_slot='g15'))
    assert summary.final_state == FsmState.IDLE
    assert [leg.kind for leg in summary.completed_legs] == ['capture_remove', 'quiet']
    assert FsmState.TUCK_FOR_CARRY in summary.history
    assert FsmState.REPOSITION_CARRYING in summary.history
    pick_idx = summary.history.index(FsmState.PICK_PIECE)
    carry_idx = summary.history.index(FsmState.REPOSITION_CARRYING)
    assert FsmState.STOW_FOR_EMPTY_DRIVE not in summary.history[pick_idx:carry_idx]
    # Verify carry drive commands were clamped by Pi 5 arbiter
    carry_cmds = [(lx, az) for st, lx, az in fsm.cmd_vel_log if st == FsmState.REPOSITION_CARRYING and (lx != 0.0 or az != 0.0)]
    assert carry_cmds, 'expected at least one non-zero carry drive command'
    for lx, az in carry_cmds:
        assert abs(lx) <= CARRY_MAX_LINEAR_MPS + 1e-9
        assert abs(az) <= CARRY_MAX_ANGULAR_RPS + 1e-9
    assert arm.arm_state == STATE_STOWED
    assert arm.gripper_empty is True


def test_promotion_and_castling_decomposition_and_execution(tmp_path: Path) -> None:
    # Decomposition checks
    castle_legs = decompose_chess_move(
        ChessMoveSpec(src='e1', dst='g1', castle_rook_src='h1', castle_rook_dst='f1')
    )
    assert [(l.src_slot, l.dst_slot, l.kind) for l in castle_legs] == [
        ('e1', 'g1', 'quiet'),
        ('h1', 'f1', 'castle_rook'),
    ]

    promo_cap = decompose_chess_move(
        ChessMoveSpec(src='e7', dst='d8', capture=True, graveyard_slot='g2', promotion_piece='Q')
    )
    assert [(l.src_slot, l.dst_slot, l.kind) for l in promo_cap] == [
        ('d8', 'graveyard:g2', 'capture_remove'),
        ('e7', 'graveyard:g3', 'promotion_remove_pawn'),
        ('promo:Q', 'd8', 'promotion_place'),
    ]

    # Full execution of quiet promotion pulling from promotion_spare_bank
    board = ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.22, base_offset_xy_m=(0.30, 0.0))
    _clk, _sup, arm, fsm = _make_stack(tmp_path, board=board)
    summary = fsm.run_move(ChessMoveSpec(src='e7', dst='e8', graveyard_slot='g4', promotion_piece='Q'))
    assert summary.final_state == FsmState.IDLE
    assert [l.kind for l in summary.completed_legs] == ['promotion_remove_pawn', 'promotion_place']
    assert summary.completed_legs[1].src_slot == 'promo:Q'
    assert arm.arm_state == STATE_STOWED


def test_pi5_cmd_vel_arbiter_clamps_carry_mode_and_zeroes_on_drop(tmp_path: Path) -> None:
    # Direct pure-function checks
    assert arbitrate_cmd_vel(MODE_DRIVE, True, False, 0.4, 1.0) == (
        pytest.approx(CARRY_MAX_LINEAR_MPS),
        pytest.approx(CARRY_MAX_ANGULAR_RPS),
    )
    assert arbitrate_cmd_vel(MODE_DRIVE, True, False, -0.4, -1.0) == (
        pytest.approx(-CARRY_MAX_LINEAR_MPS),
        pytest.approx(-CARRY_MAX_ANGULAR_RPS),
    )
    assert arbitrate_cmd_vel(MODE_DRIVE, True, True, 0.4, 1.0) == (0.0, 0.0)
    assert arbitrate_cmd_vel(MODE_IDLE, True, False, 0.4, 1.0) == (0.0, 0.0)
    assert arbitrate_cmd_vel(MODE_DRIVE, True, False, math.nan, 0.5) == (0.0, 0.0)

    # Supervisor-level check
    _clk, sup, _arm, _fsm = _make_stack(tmp_path)
    sup.update_arm_status(
        arm_state=STATE_HOLD,
        gripper_empty=False,
        joint_positions=DEFAULT_CARRY_TARGETS,
        carry_ready=True,
        drop_detected=False,
    )
    dec = sup.request_carry_drive()
    assert dec.accepted is True
    assert sup.build_lease()['carry_mode'] is True
    assert sup.clamp_cmd_vel(0.4, 1.0) == (pytest.approx(0.08), pytest.approx(0.25))


def test_drop_detected_mid_carry_aborts_zeroes_cmd_vel_and_holds_arm(tmp_path: Path) -> None:
    alerts: list[tuple[str, dict]] = []
    board = ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.22, base_offset_xy_m=(0.30, 0.0))
    _clk, sup, arm, fsm = _make_stack(
        tmp_path,
        board=board,
        alert_cb=lambda kind, info: alerts.append((kind, info)),
    )

    fsm.start_move(ChessMoveSpec(src='d2', dst='d4', capture=True, graveyard_slot='g15'))
    for _ in range(40):
        st = fsm.step()
        if st == FsmState.REPOSITION_CARRYING:
            break
    assert fsm.state == FsmState.REPOSITION_CARRYING
    assert sup.carry_mode is True

    # Simulate piece slip detected by gripper sensor mid-carry
    arm.set_drop_detected(True)
    final = fsm.step()
    assert final == FsmState.ABORT_DROPPED_PIECE
    assert fsm.last_cmd_vel == (0.0, 0.0)
    assert sup.clamp_cmd_vel(0.3, 0.5) == (0.0, 0.0)
    assert sup.carry_mode is False
    assert arm.arm_state == STATE_HOLD
    assert arm.arm_state != STATE_TORQUE_OFF
    assert alerts and alerts[0][0] == 'dropped_piece'


def test_lease_loss_and_estop_mid_carry_abort_to_hold_not_torque_off(tmp_path: Path) -> None:
    # 1) Lease loss mid-carry
    board = ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.22, base_offset_xy_m=(0.30, 0.0))
    clk, sup, arm, fsm = _make_stack(tmp_path, board=board)
    fsm.start_move(ChessMoveSpec(src='d2', dst='d4', capture=True, graveyard_slot='g15'))
    for _ in range(40):
        if fsm.step() == FsmState.REPOSITION_CARRYING:
            break
    assert fsm.state == FsmState.REPOSITION_CARRYING

    clk.advance(0.45)  # > 300 ms lease TTL without sending a lease
    assert fsm.step(sync_lease=False) == FsmState.ABORT_HOLD
    assert fsm.last_cmd_vel == (0.0, 0.0)
    assert arm.arm_state == STATE_HOLD
    assert arm.arm_state != STATE_TORQUE_OFF

    # 2) ESTOP mid-carry (default HOLD, not TORQUE_OFF)
    clk2, sup2, arm2, fsm2 = _make_stack(tmp_path / 'estop', board=board)
    fsm2.start_move(ChessMoveSpec(src='d2', dst='d4', capture=True, graveyard_slot='g15'))
    for _ in range(40):
        if fsm2.step() == FsmState.REPOSITION_CARRYING:
            break
    assert fsm2.state == FsmState.REPOSITION_CARRYING
    dec = sup2.handle_ros_request_mode(MODE_ESTOP, now_mono=clk2())
    assert dec.accepted is True
    assert fsm2.step() == FsmState.ABORT_HOLD
    assert fsm2.last_cmd_vel == (0.0, 0.0)
    assert arm2.arm_state == STATE_HOLD
    assert arm2.arm_state != STATE_TORQUE_OFF


def test_failed_relocalize_blocks_pick_and_place(tmp_path: Path) -> None:
    board = ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.22, base_offset_xy_m=(0.30, 0.0))

    # Fail before PICK_PIECE
    _clk, _sup, arm, fsm = _make_stack(
        tmp_path / 'pick_fail',
        board=board,
        max_retries=1,
        relocalize_cb=lambda phase, _slot: BoardRelocalizeResult(False, 0.30, reason='no_board_corners'),
    )
    summary = fsm.run_move(ChessMoveSpec(src='d1', dst='d2'))
    assert summary.final_state == FsmState.ABORT_HOLD
    assert FsmState.PICK_PIECE not in summary.history
    assert arm.gripper_empty is True

    # Succeed on pick, fail on place
    _clk2, _sup2, arm2, fsm2 = _make_stack(
        tmp_path / 'place_fail',
        board=board,
        max_retries=0,
        relocalize_cb=lambda phase, _slot: (
            BoardRelocalizeResult(True, 0.96) if phase == 'pick' else BoardRelocalizeResult(False, 0.40, reason='blur')
        ),
    )
    summary2 = fsm2.run_move(ChessMoveSpec(src='d1', dst='d2'))
    assert summary2.final_state == FsmState.ABORT_HOLD
    assert FsmState.PICK_PIECE in summary2.history
    assert FsmState.PLACE_PIECE not in summary2.history
    assert arm2.gripper_empty is False
    assert arm2.arm_state == STATE_HOLD
