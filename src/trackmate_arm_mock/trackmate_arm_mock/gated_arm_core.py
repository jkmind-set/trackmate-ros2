"""Pure-Python core for TrackMate safety-lease-gated mock arm trajectory executor.

Reuses the exact Safety Veto v2.3 enum values from `trackmate_safety.safety_core`:
  MODE_IDLE=0, MODE_DRIVE=1, MODE_MANIPULATE=2, MODE_ESTOP=3
  STATE_UNKNOWN=0, STATE_STOWED=1, STATE_HOLD=2, STATE_MOVING=3, STATE_TORQUE_OFF=4, STATE_FAULT=5
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional, Sequence

from trackmate_safety.safety_core import (
    DEFAULT_CARRY_TARGETS,
    DEFAULT_CARRY_TOL_RAD,
    DEFAULT_LEASE_TTL_MS,
    DEFAULT_STOW_TARGETS,
    DEFAULT_STOW_TOL_RAD,
    FAULT_NONE,
    MODE_DRIVE,
    MODE_ESTOP,
    MODE_IDLE,
    MODE_MANIPULATE,
    MODE_NAMES,
    SEVERE_TORQUE_OFF_FAULTS,
    STATE_FAULT,
    STATE_HOLD,
    STATE_MOVING,
    STATE_NAMES,
    STATE_STOWED,
    STATE_TORQUE_OFF,
    STATE_UNKNOWN,
)

__all__ = [
    'MODE_IDLE',
    'MODE_DRIVE',
    'MODE_MANIPULATE',
    'MODE_ESTOP',
    'STATE_UNKNOWN',
    'STATE_STOWED',
    'STATE_HOLD',
    'STATE_MOVING',
    'STATE_TORQUE_OFF',
    'STATE_FAULT',
    'TrajectoryPoint',
    'TrajectoryGoalDecision',
    'GatedArmExecutorCore',
]


@dataclass(frozen=True)
class TrajectoryPoint:
    positions: tuple[float, ...]
    time_from_start_sec: float


@dataclass(frozen=True)
class TrajectoryGoalDecision:
    accepted: bool
    reason: str
    arm_state: int


class GatedArmExecutorCore:
    """Thread-safe lease-gated 6-DOF trajectory executor using local CLOCK_MONOTONIC."""

    def __init__(
        self,
        *,
        stow_joint_tol_rad: float = DEFAULT_STOW_TOL_RAD,
        stow_joint_targets: Sequence[float] = DEFAULT_STOW_TARGETS,
        carry_joint_tol_rad: float = DEFAULT_CARRY_TOL_RAD,
        carry_joint_targets: Sequence[float] = DEFAULT_CARRY_TARGETS,
        lease_ttl_ms: int = DEFAULT_LEASE_TTL_MS,
        mono_clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._lock = threading.RLock()
        self._mono = mono_clock
        self.stow_joint_tol_rad = float(stow_joint_tol_rad)
        self.stow_joint_targets = tuple(float(x) for x in stow_joint_targets)
        self.carry_joint_tol_rad = float(carry_joint_tol_rad)
        self.carry_joint_targets = tuple(float(x) for x in carry_joint_targets)
        self.lease_ttl_ms = int(lease_ttl_ms)

        # Latest valid lease metadata
        self.active_boot_id: str = ''
        self.last_seq: int = 0
        self.last_valid_lease_mono: Optional[float] = None
        self.lease_mode: int = MODE_IDLE
        self.carry_mode: bool = False
        self.arm_permitted: bool = False
        self.estop_active: bool = False
        self.estop_torque_off: bool = False

        # Arm physical state
        self.joint_positions: list[float] = list(self.stow_joint_targets)
        self.gripper_empty: bool = True
        self.drop_detected: bool = False
        self.arm_state: int = STATE_STOWED
        self.estop_latched: bool = False
        self.fault_code: int = FAULT_NONE
        self.fault_reason: str = ''
        self.status_seq: int = 0

        # Active trajectory state
        self._traj_points: list[TrajectoryPoint] = []
        self._traj_start_mono: float = 0.0
        self._traj_start_positions: list[float] = []
        self.last_cancel_reason: str = ''

    def _is_stowed_locked(self) -> bool:
        if not self.gripper_empty or len(self.joint_positions) != 6:
            return False
        return all(
            math.isfinite(p) and abs(p - t) <= self.stow_joint_tol_rad
            for p, t in zip(self.joint_positions, self.stow_joint_targets)
        )

    def _is_carry_ready_locked(self) -> bool:
        if self.gripper_empty or self.drop_detected or len(self.joint_positions) != 6:
            return False
        if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
            return False
        return all(
            math.isfinite(p) and abs(p - t) <= self.carry_joint_tol_rad
            for p, t in zip(self.joint_positions, self.carry_joint_targets)
        )

    def _cancel_active_locked(self, target_state: int, reason: str) -> None:
        if self._traj_points:
            self._traj_points = []
            self.last_cancel_reason = reason
        if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
            self.arm_state = STATE_TORQUE_OFF
        else:
            self.arm_state = target_state

    def on_lease(
        self,
        *,
        boot_id: str,
        seq: int,
        mono_ns: int = 0,  # ignored intentionally; local CLOCK_MONOTONIC only
        mode: int,
        arm_permitted: bool,
        estop_active: bool,
        estop_torque_off: bool,
        lease_ttl_ms: Optional[int] = None,
        carry_mode: bool = False,
        now_mono: Optional[float] = None,
    ) -> tuple[bool, str]:
        del mono_ns
        now = self._mono() if now_mono is None else float(now_mono)
        bid = str(boot_id or '').strip()
        s = int(seq)

        with self._lock:
            if not bid or s < 1:
                return False, 'invalid_lease_id_or_seq'

            if bid != self.active_boot_id:
                self.active_boot_id = bid
                self.last_seq = s
            else:
                if s <= self.last_seq:
                    return False, f'replay_rejected: seq={s} <= last_seq={self.last_seq}'
                self.last_seq = s

            self.last_valid_lease_mono = now
            self.lease_mode = int(mode)
            self.carry_mode = bool(carry_mode)
            self.arm_permitted = bool(arm_permitted)
            self.estop_active = bool(estop_active)
            self.estop_torque_off = bool(estop_torque_off)
            if lease_ttl_ms is not None and int(lease_ttl_ms) > 0:
                self.lease_ttl_ms = int(lease_ttl_ms)

            if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self._cancel_active_locked(STATE_TORQUE_OFF, 'severe_fault')
                return True, 'fault_torque_off_latched'

            if self.estop_active or self.lease_mode == MODE_ESTOP:
                self.estop_latched = True
                target = STATE_TORQUE_OFF if self.estop_torque_off else STATE_HOLD
                reason = 'estop_torque_off' if self.estop_torque_off else 'estop_hold'
                self._cancel_active_locked(target, reason)
                return True, reason

            self.estop_latched = False
            if self.lease_mode != MODE_MANIPULATE or not self.arm_permitted:
                if self._traj_points or self.arm_state == STATE_MOVING:
                    fallback = STATE_STOWED if self._is_stowed_locked() else STATE_HOLD
                    self._cancel_active_locked(fallback, f'mode_{MODE_NAMES.get(self.lease_mode, self.lease_mode)}_revoked')
            return True, 'ok'

    def _lease_valid_for_motion_locked(self, now: float) -> tuple[bool, str]:
        if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
            return False, f'severe fault latched ({self.fault_code})'
        if self.last_valid_lease_mono is None:
            return False, 'no valid safety lease received'
        age_ms = (now - self.last_valid_lease_mono) * 1000.0
        if age_ms > self.lease_ttl_ms:
            return False, f'safety lease expired ({age_ms:.1f} ms > {self.lease_ttl_ms} ms)'
        if self.estop_active or self.lease_mode == MODE_ESTOP:
            return False, 'ESTOP active'
        if self.lease_mode != MODE_MANIPULATE or not self.arm_permitted:
            return False, f'arm motion denied in mode {MODE_NAMES.get(self.lease_mode, self.lease_mode)}'
        return True, 'ok'

    def is_lease_valid_for_motion(self, now_mono: Optional[float] = None) -> tuple[bool, str]:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            return self._lease_valid_for_motion_locked(now)

    def submit_trajectory(
        self,
        points: Sequence[TrajectoryPoint],
        *,
        now_mono: Optional[float] = None,
    ) -> TrajectoryGoalDecision:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            ok, reason = self._lease_valid_for_motion_locked(now)
            if not ok:
                return TrajectoryGoalDecision(accepted=False, reason=reason, arm_state=self.arm_state)
            if not points:
                return TrajectoryGoalDecision(accepted=False, reason='empty trajectory', arm_state=self.arm_state)
            cleaned: list[TrajectoryPoint] = []
            prev_t = -1.0
            for pt in points:
                if len(pt.positions) != 6 or not all(math.isfinite(x) for x in pt.positions):
                    return TrajectoryGoalDecision(
                        accepted=False,
                        reason='each trajectory point must have 6 finite joint values',
                        arm_state=self.arm_state,
                    )
                t = float(pt.time_from_start_sec)
                if t < 0.0 or t < prev_t:
                    return TrajectoryGoalDecision(
                        accepted=False,
                        reason='trajectory timestamps must be non-negative and monotonic',
                        arm_state=self.arm_state,
                    )
                cleaned.append(TrajectoryPoint(tuple(float(x) for x in pt.positions), t))
                prev_t = t

            self._traj_points = cleaned
            self._traj_start_mono = now
            self._traj_start_positions = list(self.joint_positions)
            self.last_cancel_reason = ''
            self.arm_state = STATE_MOVING
            return TrajectoryGoalDecision(accepted=True, reason='trajectory_accepted', arm_state=STATE_MOVING)

    def step(self, now_mono: Optional[float] = None) -> dict[str, Any]:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self._cancel_active_locked(STATE_TORQUE_OFF, 'severe_fault')
            elif self.last_valid_lease_mono is not None:
                age_ms = (now - self.last_valid_lease_mono) * 1000.0
                if age_ms > self.lease_ttl_ms:
                    if self._traj_points or self.arm_state == STATE_MOVING:
                        self._cancel_active_locked(STATE_HOLD, f'lease_timeout_{age_ms:.0f}ms')
                    elif self.arm_state not in (STATE_STOWED, STATE_TORQUE_OFF):
                        self.arm_state = STATE_HOLD

            if self._traj_points:
                elapsed = max(0.0, now - self._traj_start_mono)
                final_pt = self._traj_points[-1]
                if elapsed >= final_pt.time_from_start_sec:
                    self.joint_positions = list(final_pt.positions)
                    self._traj_points = []
                    self.arm_state = STATE_STOWED if self._is_stowed_locked() else STATE_HOLD
                else:
                    # Linear segment interpolation
                    p0_pos = self._traj_start_positions
                    p0_t = 0.0
                    for pt in self._traj_points:
                        if elapsed <= pt.time_from_start_sec:
                            dt = pt.time_from_start_sec - p0_t
                            alpha = (elapsed - p0_t) / dt if dt > 1e-6 else 1.0
                            self.joint_positions = [
                                a + alpha * (b - a)
                                for a, b in zip(p0_pos, pt.positions)
                            ]
                            break
                        p0_pos = list(pt.positions)
                        p0_t = pt.time_from_start_sec
                    self.arm_state = STATE_MOVING

            self.status_seq += 1
            return {
                'seq': self.status_seq,
                'mono_ns': int(now * 1e9),
                'arm_state': self.arm_state,
                'arm_state_name': STATE_NAMES.get(self.arm_state, str(self.arm_state)),
                'gripper_empty': self.gripper_empty,
                'estop_latched': self.estop_latched,
                'joint_positions': list(self.joint_positions),
                'fault_code': self.fault_code,
                'fault_reason': self.fault_reason,
                'carry_ready': self._is_carry_ready_locked(),
                'drop_detected': self.drop_detected,
                'active_trajectory': bool(self._traj_points),
                'last_cancel_reason': self.last_cancel_reason,
            }

    def inject_fault(self, fault_code: int, fault_reason: str = '') -> None:
        with self._lock:
            self.fault_code = int(fault_code)
            self.fault_reason = str(fault_reason or '')
            if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self._cancel_active_locked(STATE_TORQUE_OFF, f'fault_{self.fault_code}')
            elif self.fault_code != FAULT_NONE:
                self._cancel_active_locked(STATE_FAULT, f'fault_{self.fault_code}')

    def set_gripper_empty(self, empty: bool) -> None:
        with self._lock:
            self.gripper_empty = bool(empty)
            if self.gripper_empty:
                self.drop_detected = False
            if not self._traj_points and self.arm_state in (STATE_STOWED, STATE_HOLD):
                self.arm_state = STATE_STOWED if self._is_stowed_locked() else STATE_HOLD

    def set_drop_detected(self, detected: bool) -> None:
        with self._lock:
            self.drop_detected = bool(detected)
            if self.drop_detected:
                self._cancel_active_locked(STATE_HOLD, 'drop_detected')
