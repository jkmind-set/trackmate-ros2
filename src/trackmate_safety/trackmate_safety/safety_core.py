"""Pure-Python core for TrackMate Safety Veto & Arm Interlock v2.3.

Zero ROS imports so all interlock rules, anti-replay, NTP-jump immunity,
Unix domain socket auth boundary, stale-socket recovery, and audit persistence
can be unit-tested cleanly in CI without ROS 2 or robot hardware.
"""

from __future__ import annotations

import errno
import json
import logging
import math
import os
import socket
import threading
import time
import uuid
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Callable, Optional, Sequence

# Mutually exclusive modes (match trackmate_safety_msgs/msg/SafetyLease.msg)
MODE_IDLE = 0
MODE_DRIVE = 1
MODE_MANIPULATE = 2
MODE_ESTOP = 3

MODE_NAMES: dict[int, str] = {
    MODE_IDLE: 'IDLE',
    MODE_DRIVE: 'DRIVE',
    MODE_MANIPULATE: 'MANIPULATE',
    MODE_ESTOP: 'ESTOP',
}

# Arm states (match trackmate_safety_msgs/msg/ArmStatus.msg)
STATE_UNKNOWN = 0
STATE_STOWED = 1
STATE_HOLD = 2
STATE_MOVING = 3
STATE_TORQUE_OFF = 4
STATE_FAULT = 5

STATE_NAMES: dict[int, str] = {
    STATE_UNKNOWN: 'UNKNOWN',
    STATE_STOWED: 'STOWED',
    STATE_HOLD: 'HOLD',
    STATE_MOVING: 'MOVING',
    STATE_TORQUE_OFF: 'TORQUE_OFF',
    STATE_FAULT: 'FAULT',
}

# Fault codes (match trackmate_safety_msgs/msg/ArmStatus.msg)
FAULT_NONE = 0
FAULT_OVER_CURRENT = 1
FAULT_THERMAL = 2
FAULT_GRIPPER_OVERLOAD = 3
FAULT_COMM_TIMEOUT = 4

SEVERE_TORQUE_OFF_FAULTS = frozenset({
    FAULT_OVER_CURRENT,
    FAULT_THERMAL,
    FAULT_GRIPPER_OVERLOAD,
})

# Authenticated master overrides (ONLY allowed via Bearer-auth HTTP -> Unix socket / in-process)
OVERRIDE_DRIVE_WITH_UNKNOWN_ARM = 'drive_with_unknown_arm'
OVERRIDE_ESTOP_TORQUE_OFF = 'estop_torque_off'
OVERRIDE_BENCH_ARM_ON_CHARGER = 'bench_arm_on_charger'

ALLOWED_OVERRIDES = frozenset({
    OVERRIDE_DRIVE_WITH_UNKNOWN_ARM,
    OVERRIDE_ESTOP_TORQUE_OFF,
    OVERRIDE_BENCH_ARM_ON_CHARGER,
})

# Defaults
DEFAULT_STATE_DIR = '/home/ubuntu/.trackmate_state'
DEFAULT_OVERRIDE_SOCK = '/home/ubuntu/.trackmate_state/safety_override.sock'
DEFAULT_AUDIT_LOG = '/home/ubuntu/.trackmate_state/safety_audit.jsonl'
DEFAULT_LEASE_TTL_MS = 300
DEFAULT_ARM_TIMEOUT_MS = 500
DEFAULT_VEL_SETTLE_MS = 500
DEFAULT_STOW_TOL_RAD = 0.08
DEFAULT_STOW_TARGETS: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
# TODO/APPROX: tune tucked carry pose & tolerances after DOFBOT SE arrival
DEFAULT_CARRY_TOL_RAD = 0.08
DEFAULT_CARRY_TARGETS: tuple[float, ...] = (0.0, 0.25, -0.50, -0.25, 0.0, 0.0)
CARRY_MAX_LINEAR_MPS = 0.08
CARRY_MAX_ANGULAR_RPS = 0.25
DEFAULT_FLOAT_RAIL_MV = 8200
VELOCITY_ZERO_DEADBAND = 1e-3


def arbitrate_cmd_vel(
    mode: int,
    carry_mode: bool,
    drop_detected: bool,
    linear_x: float,
    angular_z: float,
    *,
    carry_max_linear: float = CARRY_MAX_LINEAR_MPS,
    carry_max_angular: float = CARRY_MAX_ANGULAR_RPS,
) -> tuple[float, float]:
    """Pi 5 /cmd_vel arbiter: enforce carry-mode speed cap and hard zero on drop/non-DRIVE."""
    lx = float(linear_x)
    az = float(angular_z)
    if not math.isfinite(lx) or not math.isfinite(az):
        return (0.0, 0.0)
    if int(mode) != MODE_DRIVE or bool(drop_detected):
        return (0.0, 0.0)
    if bool(carry_mode):
        max_lin = abs(float(carry_max_linear))
        max_ang = abs(float(carry_max_angular))
        lx = max(-max_lin, min(max_lin, lx))
        az = max(-max_ang, min(max_ang, az))
    return (lx, az)

_NON_PERSISTENT_FSTYPES = frozenset({'overlay', 'overlayfs', 'tmpfs', 'ramfs'})


@dataclass(frozen=True)
class PersistenceCheckResult:
    ok: bool
    exists: bool
    writable: bool
    persistent: bool
    fstype: str
    mountpoint: str
    warning: str = ''


def check_state_dir_persistence(
    path: str,
    *,
    proc_mounts_path: str = '/proc/mounts',
) -> PersistenceCheckResult:
    """Check whether `path`'s directory exists, is writable by current UID, and sits on a persistent mount."""
    target = os.path.abspath(path or DEFAULT_STATE_DIR)
    # If caller passed a file path (like *.jsonl or *.sock), inspect its parent directory.
    dir_path = target if os.path.isdir(target) else os.path.dirname(target)
    if not dir_path:
        dir_path = '/'

    exists = os.path.isdir(dir_path)
    writable = exists and os.access(dir_path, os.W_OK | os.X_OK)

    best_mp = '/'
    best_fs = 'unknown'
    try:
        with open(proc_mounts_path, 'r', encoding='utf-8') as f:
            for line in f:
                parts = line.split()
                if len(parts) < 3:
                    continue
                mp, fstype = parts[1], parts[2].lower()
                if dir_path == mp or (mp == '/' and best_mp == '/') or dir_path.startswith(mp.rstrip('/') + '/'):
                    if len(mp) >= len(best_mp):
                        best_mp = mp
                        best_fs = fstype
    except OSError:
        best_fs = 'unknown'

    persistent = best_fs not in _NON_PERSISTENT_FSTYPES
    warnings: list[str] = []
    if not exists:
        warnings.append(f'state dir missing: {dir_path}')
    elif not writable:
        warnings.append(f'state dir not writable by uid={os.geteuid()}: {dir_path}')
    if not persistent:
        warnings.append(
            f'state dir {dir_path} is on non-persistent filesystem {best_fs} (mount={best_mp}); '
            'bind-mount from Pi 5 host recommended'
        )

    ok = exists and writable and persistent
    return PersistenceCheckResult(
        ok=ok,
        exists=exists,
        writable=writable,
        persistent=persistent,
        fstype=best_fs,
        mountpoint=best_mp,
        warning='; '.join(warnings),
    )


class AuditLogger:
    """Append-only single-line JSONL safety audit logger."""

    def __init__(self, audit_log_path: str = DEFAULT_AUDIT_LOG) -> None:
        self.audit_log_path = audit_log_path
        self._lock = threading.Lock()
        self._ensure_parent_dir()

    def _ensure_parent_dir(self) -> None:
        parent = os.path.dirname(os.path.abspath(self.audit_log_path))
        if not parent:
            return
        try:
            os.makedirs(parent, mode=0o700, exist_ok=True)
        except OSError:
            pass

    def append(self, record: dict[str, Any]) -> bool:
        entry = dict(record)
        entry.setdefault('ts_utc', datetime.now(timezone.utc).isoformat())
        line = json.dumps(entry, separators=(',', ':'), sort_keys=True) + '\n'
        with self._lock:
            try:
                self._ensure_parent_dir()
                with open(self.audit_log_path, 'a', encoding='utf-8') as f:
                    f.write(line)
                    f.flush()
                    os.fsync(f.fileno())
                return True
            except OSError:
                return False


@dataclass(frozen=True)
class ModeDecision:
    accepted: bool
    active_mode: int
    reason: str
    estop_torque_off: bool = False
    status_code: int = 200

    def to_dict(self) -> dict[str, Any]:
        return {
            'accepted': self.accepted,
            'active_mode': int(self.active_mode),
            'active_mode_name': MODE_NAMES.get(self.active_mode, str(self.active_mode)),
            'reason': self.reason,
            'estop_torque_off': bool(self.estop_torque_off),
        }


class SafetySupervisorCore:
    """Thread-safe Pi 5 Safety Veto & Arm Interlock state machine (v2.3)."""

    def __init__(
        self,
        *,
        audit_log_path: str = DEFAULT_AUDIT_LOG,
        stow_joint_tol_rad: float = DEFAULT_STOW_TOL_RAD,
        stow_joint_targets: Sequence[float] = DEFAULT_STOW_TARGETS,
        carry_joint_tol_rad: float = DEFAULT_CARRY_TOL_RAD,
        carry_joint_targets: Sequence[float] = DEFAULT_CARRY_TARGETS,
        carry_max_linear_mps: float = CARRY_MAX_LINEAR_MPS,
        carry_max_angular_rps: float = CARRY_MAX_ANGULAR_RPS,
        lease_ttl_ms: int = DEFAULT_LEASE_TTL_MS,
        arm_timeout_ms: int = DEFAULT_ARM_TIMEOUT_MS,
        vel_settle_ms: int = DEFAULT_VEL_SETTLE_MS,
        float_rail_mv: int = DEFAULT_FLOAT_RAIL_MV,
        mono_clock: Callable[[], float] = time.monotonic,
        boot_id: Optional[str] = None,
    ) -> None:
        self._lock = threading.RLock()
        self._mono = mono_clock
        self.boot_id = boot_id or str(uuid.uuid4())
        self.seq = 0
        self.stow_joint_tol_rad = float(stow_joint_tol_rad)
        self.stow_joint_targets = tuple(float(x) for x in stow_joint_targets)
        self.carry_joint_tol_rad = float(carry_joint_tol_rad)
        self.carry_joint_targets = tuple(float(x) for x in carry_joint_targets)
        self.carry_max_linear_mps = float(carry_max_linear_mps)
        self.carry_max_angular_rps = float(carry_max_angular_rps)
        self.lease_ttl_ms = int(lease_ttl_ms)
        self.arm_timeout_ms = int(arm_timeout_ms)
        self.vel_settle_ms = int(vel_settle_ms)
        self.float_rail_mv = int(float_rail_mv)
        self.audit = AuditLogger(audit_log_path)

        # Mode state (safe default: IDLE)
        self.mode: int = MODE_IDLE
        self.carry_mode: bool = False
        self.estop_torque_off: bool = False

        # Arm telemetry state
        self.arm_state: int = STATE_UNKNOWN
        self.last_known_arm_state: int = STATE_UNKNOWN
        self.arm_gripper_empty: bool = False
        self.arm_carry_ready: bool = False
        self.arm_drop_detected: bool = False
        self.arm_joints: tuple[float, ...] = ()
        self.arm_fault_code: int = FAULT_NONE
        self.arm_fault_reason: str = ''
        self.last_arm_rx_mono: Optional[float] = None

        # Chassis velocity settle state (must see zero for >= vel_settle_ms before MANIPULATE)
        self.last_nonzero_vel_mono: Optional[float] = self._mono()
        self.linear_x: float = 0.0
        self.angular_z: float = 0.0

        # Battery / charging state (fail-closed compatible with 8200 mV float rail)
        self.battery_mv: Optional[int] = None
        self.charging: bool = False
        self.unplug_override_active: bool = False

    # ---------- Telemetry updates ----------

    def update_arm_status(
        self,
        *,
        arm_state: int,
        gripper_empty: bool,
        joint_positions: Sequence[float],
        fault_code: int = FAULT_NONE,
        fault_reason: str = '',
        carry_ready: bool = False,
        drop_detected: bool = False,
        now_mono: Optional[float] = None,
    ) -> None:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            self.arm_state = int(arm_state)
            if self.arm_state != STATE_UNKNOWN:
                self.last_known_arm_state = self.arm_state
            self.arm_gripper_empty = bool(gripper_empty)
            self.arm_carry_ready = bool(carry_ready)
            self.arm_drop_detected = bool(drop_detected)
            self.arm_joints = tuple(float(j) for j in joint_positions)
            self.arm_fault_code = int(fault_code)
            self.arm_fault_reason = str(fault_reason or '')
            self.last_arm_rx_mono = now

            if self.arm_fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self.mode = MODE_ESTOP
                self.carry_mode = False
                self.estop_torque_off = True
                self._audit_locked(
                    event='auto_estop_fault',
                    source='arm_status',
                    requested_mode=MODE_ESTOP,
                    accepted=True,
                    override_type='',
                    override_reason='',
                    reason=f'Severe arm fault {self.arm_fault_code}: {self.arm_fault_reason}',
                    now=now,
                )
            elif self.carry_mode and self.arm_drop_detected:
                self.mode = MODE_IDLE
                self.carry_mode = False
                self.linear_x = 0.0
                self.angular_z = 0.0
                self._audit_locked(
                    event='carry_drop_abort',
                    source='arm_status',
                    requested_mode=MODE_IDLE,
                    accepted=True,
                    override_type='',
                    override_reason='',
                    reason='Dropped piece detected during carry drive; aborted to IDLE and zeroed /cmd_vel',
                    now=now,
                )

    def update_velocity(
        self,
        linear_x: float,
        angular_z: float,
        *,
        now_mono: Optional[float] = None,
    ) -> None:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            self.linear_x = float(linear_x)
            self.angular_z = float(angular_z)
            if abs(self.linear_x) > VELOCITY_ZERO_DEADBAND or abs(self.angular_z) > VELOCITY_ZERO_DEADBAND:
                self.last_nonzero_vel_mono = now

    def update_battery(
        self,
        *,
        battery_mv: Optional[int],
        charging: bool,
        unplug_override_active: bool = False,
    ) -> None:
        with self._lock:
            self.battery_mv = int(battery_mv) if battery_mv is not None else None
            self.charging = bool(charging)
            self.unplug_override_active = bool(unplug_override_active)

    # ---------- Derived checks ----------

    def _effective_arm_state_locked(self, now: float) -> int:
        if self.last_arm_rx_mono is None:
            return STATE_UNKNOWN
        age_ms = (now - self.last_arm_rx_mono) * 1000.0
        if age_ms > self.arm_timeout_ms:
            return STATE_UNKNOWN
        return self.arm_state

    def effective_arm_state(self, now_mono: Optional[float] = None) -> int:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            return self._effective_arm_state_locked(now)

    def _is_charging_blocked_locked(self) -> bool:
        if self.charging:
            return True
        if (
            self.battery_mv is not None
            and self.battery_mv >= self.float_rail_mv
            and not self.unplug_override_active
        ):
            return True
        return False

    def _is_arm_stowed_verified_locked(self, now: float) -> tuple[bool, str]:
        eff = self._effective_arm_state_locked(now)
        if eff != STATE_STOWED:
            return False, f'arm_state is {STATE_NAMES.get(eff, eff)}, not STOWED'
        if not self.arm_gripper_empty:
            return False, 'gripper_empty is false'
        if len(self.arm_joints) != 6 or len(self.stow_joint_targets) != 6:
            return False, f'expected 6 joint positions, got {len(self.arm_joints)}'
        for i, (pos, tgt) in enumerate(zip(self.arm_joints, self.stow_joint_targets)):
            if not math.isfinite(pos) or abs(pos - tgt) > self.stow_joint_tol_rad:
                return False, f'joint[{i}]={pos:.3f} outside stow tol {self.stow_joint_tol_rad:.3f} rad'
        return True, 'ok'

    def _is_arm_carry_ready_verified_locked(self, now: float) -> tuple[bool, str]:
        eff = self._effective_arm_state_locked(now)
        if eff not in (STATE_HOLD, STATE_STOWED):
            return False, f'arm_state is {STATE_NAMES.get(eff, eff)}, must be HOLD/STOWED for carry drive'
        if not self.arm_carry_ready:
            return False, 'arm carry_ready is false'
        if self.arm_gripper_empty:
            return False, 'gripper_empty is true (no piece held)'
        if self.arm_drop_detected:
            return False, 'drop_detected is true'
        if len(self.arm_joints) != 6 or len(self.carry_joint_targets) != 6:
            return False, f'expected 6 joint positions, got {len(self.arm_joints)}'
        for i, (pos, tgt) in enumerate(zip(self.arm_joints, self.carry_joint_targets)):
            if not math.isfinite(pos) or abs(pos - tgt) > self.carry_joint_tol_rad:
                return False, f'joint[{i}]={pos:.3f} outside carry tol {self.carry_joint_tol_rad:.3f} rad'
        return True, 'ok'

    def request_carry_drive(
        self,
        *,
        caller: str = 'chess_reposition_fsm',
        now_mono: Optional[float] = None,
    ) -> ModeDecision:
        """Request MODE_DRIVE with carry_mode=True (requires tucked carry_ready, held piece, no drop)."""
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            if self._is_charging_blocked_locked():
                msg = 'CARRY_DRIVE blocked: charging or float-rail lock (>= 8200 mV) active'
                self._audit_locked(
                    event='carry_drive_rejected',
                    source=caller,
                    requested_mode=MODE_DRIVE,
                    accepted=False,
                    override_type='',
                    override_reason='',
                    reason=msg,
                    now=now,
                )
                return ModeDecision(
                    accepted=False,
                    active_mode=self.mode,
                    reason=msg,
                    estop_torque_off=self.estop_torque_off,
                    status_code=409,
                )

            ok, why = self._is_arm_carry_ready_verified_locked(now)
            if not ok:
                msg = f'CARRY_DRIVE blocked: {why}'
                self._audit_locked(
                    event='carry_drive_rejected',
                    source=caller,
                    requested_mode=MODE_DRIVE,
                    accepted=False,
                    override_type='',
                    override_reason='',
                    reason=msg,
                    now=now,
                )
                return ModeDecision(
                    accepted=False,
                    active_mode=self.mode,
                    reason=msg,
                    estop_torque_off=self.estop_torque_off,
                    status_code=409,
                )

            self.mode = MODE_DRIVE
            self.carry_mode = True
            self.estop_torque_off = False
            reason = 'CARRY_DRIVE granted (carry_ready=true, gripper holding piece)'
            self._audit_locked(
                event='carry_drive_granted',
                source=caller,
                requested_mode=MODE_DRIVE,
                accepted=True,
                override_type='',
                override_reason='',
                reason=reason,
                now=now,
            )
            return ModeDecision(
                accepted=True,
                active_mode=self.mode,
                reason=reason,
                estop_torque_off=False,
                status_code=200,
            )

    def clamp_cmd_vel(self, linear_x: float, angular_z: float) -> tuple[float, float]:
        """Arbitrate chassis /cmd_vel using current mode, carry_mode, and drop_detected state."""
        with self._lock:
            return arbitrate_cmd_vel(
                self.mode,
                self.carry_mode,
                self.arm_drop_detected,
                linear_x,
                angular_z,
                carry_max_linear=self.carry_max_linear_mps,
                carry_max_angular=self.carry_max_angular_rps,
            )

    def _velocity_settled_locked(self, now: float) -> tuple[bool, float]:
        if self.last_nonzero_vel_mono is None:
            return True, float('inf')
        elapsed_ms = (now - self.last_nonzero_vel_mono) * 1000.0
        return elapsed_ms >= self.vel_settle_ms, elapsed_ms

    def _audit_locked(
        self,
        *,
        event: str,
        source: str,
        requested_mode: int,
        accepted: bool,
        override_type: str,
        override_reason: str,
        reason: str,
        now: float,
    ) -> None:
        eff_arm = self._effective_arm_state_locked(now)
        self.audit.append({
            'event': event,
            'source': source,
            'boot_id': self.boot_id,
            'seq': self.seq,
            'mono_ns': int(now * 1e9),
            'requested_mode': int(requested_mode),
            'requested_mode_name': MODE_NAMES.get(requested_mode, str(requested_mode)),
            'active_mode': int(self.mode),
            'active_mode_name': MODE_NAMES.get(self.mode, str(self.mode)),
            'accepted': bool(accepted),
            'override_type': override_type,
            'override_reason': override_reason,
            'arm_state': int(eff_arm),
            'arm_state_name': STATE_NAMES.get(eff_arm, str(eff_arm)),
            'estop_torque_off': bool(self.estop_torque_off),
            'reason': reason,
        })

    # ---------- Mode & override handlers ----------

    def handle_ros_request_mode(
        self,
        requested_mode: int,
        *,
        override_type: str = '',
        override_reason: str = '',
        torque_off: bool = False,
        now_mono: Optional[float] = None,
    ) -> ModeDecision:
        """Plain ROS service handler — MUST ALWAYS REJECT overrides or torque_off."""
        now = self._mono() if now_mono is None else float(now_mono)
        ov_type = (override_type or '').strip()
        ov_reason = (override_reason or '').strip()
        with self._lock:
            if ov_type != '' or bool(torque_off):
                msg = (
                    'Forbidden: overrides and torque_off are always rejected on plain ROS '
                    '/trackmate/request_mode; use Bearer-authenticated POST /api/safety/override'
                )
                self._audit_locked(
                    event='ros_override_rejected',
                    source='ros_service',
                    requested_mode=requested_mode,
                    accepted=False,
                    override_type=ov_type,
                    override_reason=ov_reason,
                    reason=msg,
                    now=now,
                )
                return ModeDecision(
                    accepted=False,
                    active_mode=self.mode,
                    reason=msg,
                    estop_torque_off=self.estop_torque_off,
                    status_code=403,
                )
            return self._evaluate_mode_locked(
                requested_mode=int(requested_mode),
                override_type='',
                override_reason='',
                torque_off=False,
                authenticated=False,
                source='ros_service',
                now=now,
            )

    def handle_authenticated_override(
        self,
        requested_mode: int,
        *,
        override_type: str = '',
        override_reason: str = '',
        torque_off: bool = False,
        caller: str = 'trackmate_api',
        now_mono: Optional[float] = None,
    ) -> ModeDecision:
        """Authenticated master override entrypoint (Unix socket or in-process ONLY)."""
        now = self._mono() if now_mono is None else float(now_mono)
        ov_type = (override_type or '').strip()
        ov_reason = (override_reason or '').strip()
        with self._lock:
            if ov_type and ov_type not in ALLOWED_OVERRIDES:
                msg = f'Unknown override_type: {ov_type}'
                self._audit_locked(
                    event='auth_override_rejected',
                    source=caller,
                    requested_mode=requested_mode,
                    accepted=False,
                    override_type=ov_type,
                    override_reason=ov_reason,
                    reason=msg,
                    now=now,
                )
                return ModeDecision(
                    accepted=False,
                    active_mode=self.mode,
                    reason=msg,
                    estop_torque_off=self.estop_torque_off,
                    status_code=400,
                )
            return self._evaluate_mode_locked(
                requested_mode=int(requested_mode),
                override_type=ov_type,
                override_reason=ov_reason,
                torque_off=bool(torque_off),
                authenticated=True,
                source=caller,
                now=now,
            )

    def _evaluate_mode_locked(
        self,
        *,
        requested_mode: int,
        override_type: str,
        override_reason: str,
        torque_off: bool,
        authenticated: bool,
        source: str,
        now: float,
    ) -> ModeDecision:
        if requested_mode not in MODE_NAMES:
            msg = f'Invalid mode value: {requested_mode}'
            self._audit_locked(
                event='mode_rejected',
                source=source,
                requested_mode=requested_mode,
                accepted=False,
                override_type=override_type,
                override_reason=override_reason,
                reason=msg,
                now=now,
            )
            return ModeDecision(
                accepted=False,
                active_mode=self.mode,
                reason=msg,
                estop_torque_off=self.estop_torque_off,
                status_code=400,
            )

        eff_arm = self._effective_arm_state_locked(now)
        charging_blocked = self._is_charging_blocked_locked()
        event_name = 'auth_override' if (authenticated and (override_type or torque_off)) else 'mode_change'

        if requested_mode == MODE_ESTOP:
            self.mode = MODE_ESTOP
            self.carry_mode = False
            want_torque_off = (
                self.arm_fault_code in SEVERE_TORQUE_OFF_FAULTS
                or (authenticated and torque_off and override_type == OVERRIDE_ESTOP_TORQUE_OFF)
            )
            self.estop_torque_off = bool(want_torque_off)
            reason = 'ESTOP engaged (TORQUE_OFF)' if self.estop_torque_off else 'ESTOP engaged (HOLD)'
            self._audit_locked(
                event='estop',
                source=source,
                requested_mode=requested_mode,
                accepted=True,
                override_type=override_type,
                override_reason=override_reason,
                reason=reason,
                now=now,
            )
            return ModeDecision(
                accepted=True,
                active_mode=self.mode,
                reason=reason,
                estop_torque_off=self.estop_torque_off,
                status_code=200,
            )

        if requested_mode == MODE_IDLE:
            self.mode = MODE_IDLE
            self.carry_mode = False
            self.estop_torque_off = self.arm_fault_code in SEVERE_TORQUE_OFF_FAULTS
            reason = 'Entered IDLE mode'
            self._audit_locked(
                event=event_name,
                source=source,
                requested_mode=requested_mode,
                accepted=True,
                override_type=override_type,
                override_reason=override_reason,
                reason=reason,
                now=now,
            )
            return ModeDecision(
                accepted=True,
                active_mode=self.mode,
                reason=reason,
                estop_torque_off=self.estop_torque_off,
                status_code=200,
            )

        if requested_mode == MODE_DRIVE:
            if charging_blocked:
                msg = 'DRIVE blocked: charging or float-rail lock (>= 8200 mV) active'
                self._audit_locked(
                    event='mode_rejected',
                    source=source,
                    requested_mode=requested_mode,
                    accepted=False,
                    override_type=override_type,
                    override_reason=override_reason,
                    reason=msg,
                    now=now,
                )
                return ModeDecision(
                    accepted=False,
                    active_mode=self.mode,
                    reason=msg,
                    estop_torque_off=self.estop_torque_off,
                    status_code=409,
                )

            if eff_arm == STATE_UNKNOWN:
                if (
                    authenticated
                    and override_type == OVERRIDE_DRIVE_WITH_UNKNOWN_ARM
                    and self.last_known_arm_state == STATE_STOWED
                ):
                    self.mode = MODE_DRIVE
                    self.carry_mode = False
                    self.estop_torque_off = False
                    reason = 'DRIVE granted via authenticated drive_with_unknown_arm (last_known=STOWED)'
                    self._audit_locked(
                        event=event_name,
                        source=source,
                        requested_mode=requested_mode,
                        accepted=True,
                        override_type=override_type,
                        override_reason=override_reason,
                        reason=reason,
                        now=now,
                    )
                    return ModeDecision(
                        accepted=True,
                        active_mode=self.mode,
                        reason=reason,
                        estop_torque_off=False,
                        status_code=200,
                    )
                msg = (
                    f'DRIVE blocked: arm is UNKNOWN (last_known='
                    f'{STATE_NAMES.get(self.last_known_arm_state, self.last_known_arm_state)})'
                )
                self._audit_locked(
                    event='mode_rejected',
                    source=source,
                    requested_mode=requested_mode,
                    accepted=False,
                    override_type=override_type,
                    override_reason=override_reason,
                    reason=msg,
                    now=now,
                )
                return ModeDecision(
                    accepted=False,
                    active_mode=self.mode,
                    reason=msg,
                    estop_torque_off=self.estop_torque_off,
                    status_code=409,
                )

            stowed_ok, stow_reason = self._is_arm_stowed_verified_locked(now)
            if not stowed_ok:
                msg = f'DRIVE blocked: {stow_reason}'
                self._audit_locked(
                    event='mode_rejected',
                    source=source,
                    requested_mode=requested_mode,
                    accepted=False,
                    override_type=override_type,
                    override_reason=override_reason,
                    reason=msg,
                    now=now,
                )
                return ModeDecision(
                    accepted=False,
                    active_mode=self.mode,
                    reason=msg,
                    estop_torque_off=self.estop_torque_off,
                    status_code=409,
                )

            self.mode = MODE_DRIVE
            self.carry_mode = False
            self.estop_torque_off = False
            reason = 'DRIVE granted (arm STOWED + gripper_empty)'
            self._audit_locked(
                event=event_name,
                source=source,
                requested_mode=requested_mode,
                accepted=True,
                override_type=override_type,
                override_reason=override_reason,
                reason=reason,
                now=now,
            )
            return ModeDecision(
                accepted=True,
                active_mode=self.mode,
                reason=reason,
                estop_torque_off=False,
                status_code=200,
            )

        # MODE_MANIPULATE
        if charging_blocked and not (authenticated and override_type == OVERRIDE_BENCH_ARM_ON_CHARGER):
            msg = 'MANIPULATE blocked: charging or float-rail lock active (use authenticated bench_arm_on_charger)'
            self._audit_locked(
                event='mode_rejected',
                source=source,
                requested_mode=requested_mode,
                accepted=False,
                override_type=override_type,
                override_reason=override_reason,
                reason=msg,
                now=now,
            )
            return ModeDecision(
                accepted=False,
                active_mode=self.mode,
                reason=msg,
                estop_torque_off=self.estop_torque_off,
                status_code=409,
            )

        settled, elapsed_ms = self._velocity_settled_locked(now)
        if not settled:
            msg = f'MANIPULATE blocked: chassis velocity not zero for >= {self.vel_settle_ms} ms (settled {elapsed_ms:.0f} ms)'
            self._audit_locked(
                event='mode_rejected',
                source=source,
                requested_mode=requested_mode,
                accepted=False,
                override_type=override_type,
                override_reason=override_reason,
                reason=msg,
                now=now,
            )
            return ModeDecision(
                accepted=False,
                active_mode=self.mode,
                reason=msg,
                estop_torque_off=self.estop_torque_off,
                status_code=409,
            )

        if eff_arm == STATE_UNKNOWN:
            msg = 'MANIPULATE blocked: arm telemetry is UNKNOWN / timed out'
            self._audit_locked(
                event='mode_rejected',
                source=source,
                requested_mode=requested_mode,
                accepted=False,
                override_type=override_type,
                override_reason=override_reason,
                reason=msg,
                now=now,
            )
            return ModeDecision(
                accepted=False,
                active_mode=self.mode,
                reason=msg,
                estop_torque_off=self.estop_torque_off,
                status_code=409,
            )

        if self.arm_fault_code in SEVERE_TORQUE_OFF_FAULTS:
            msg = f'MANIPULATE blocked: severe arm fault {self.arm_fault_code} latched'
            self._audit_locked(
                event='mode_rejected',
                source=source,
                requested_mode=requested_mode,
                accepted=False,
                override_type=override_type,
                override_reason=override_reason,
                reason=msg,
                now=now,
            )
            return ModeDecision(
                accepted=False,
                active_mode=self.mode,
                reason=msg,
                estop_torque_off=self.estop_torque_off,
                status_code=409,
            )

        self.mode = MODE_MANIPULATE
        self.carry_mode = False
        self.estop_torque_off = False
        reason = (
            'MANIPULATE granted via bench_arm_on_charger override'
            if charging_blocked
            else 'MANIPULATE granted'
        )
        self._audit_locked(
            event=event_name,
            source=source,
            requested_mode=requested_mode,
            accepted=True,
            override_type=override_type,
            override_reason=override_reason,
            reason=reason,
            now=now,
        )
        return ModeDecision(
            accepted=True,
            active_mode=self.mode,
            reason=reason,
            estop_torque_off=False,
            status_code=200,
        )

    def evaluate_show_request(
        self,
        show_mode: str,
        *,
        now_mono: Optional[float] = None,
    ) -> tuple[bool, str]:
        """Interlock rule for trackmate-show (`lights_only` vs `chassis_motion`)."""
        now = self._mono() if now_mono is None else float(now_mono)
        kind = (show_mode or '').strip().lower()
        with self._lock:
            if kind == 'lights_only':
                if self.mode in (MODE_IDLE, MODE_MANIPULATE, MODE_DRIVE):
                    return True, f'lights_only allowed in {MODE_NAMES[self.mode]}'
                return False, f'lights_only blocked in {MODE_NAMES.get(self.mode, self.mode)}'
            if kind == 'chassis_motion':
                if self.mode != MODE_DRIVE:
                    return False, f'chassis_motion requires DRIVE (current: {MODE_NAMES.get(self.mode, self.mode)})'
                if self._is_charging_blocked_locked():
                    return False, 'chassis_motion blocked while charging'
                stowed_ok, stow_reason = self._is_arm_stowed_verified_locked(now)
                if not stowed_ok:
                    return False, f'chassis_motion blocked: {stow_reason}'
                return True, 'chassis_motion allowed in DRIVE (arm STOWED + gripper_empty)'
            return False, f'Unknown show_mode: {show_mode}'

    def build_lease(self, now_mono: Optional[float] = None) -> dict[str, Any]:
        """Generate the next 10 Hz /trackmate/safety_lease payload."""
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            self.seq += 1
            return {
                'boot_id': self.boot_id,
                'seq': self.seq,
                'mono_ns': int(now * 1e9),
                'mode': self.mode,
                'arm_permitted': self.mode == MODE_MANIPULATE,
                'estop_active': self.mode == MODE_ESTOP,
                'estop_torque_off': self.estop_torque_off,
                'lease_ttl_ms': self.lease_ttl_ms,
                'carry_mode': bool(self.carry_mode and self.mode == MODE_DRIVE),
            }


# ---------- Unix Domain Socket IPC (v2.3) ----------


class OverrideSocketServer:
    """Local `chmod 0600` Unix domain socket server with stale-socket recovery & live collision guard."""

    def __init__(
        self,
        sock_path: str,
        handler_fn: Callable[[dict[str, Any]], dict[str, Any]],
        logger: Optional[logging.Logger] = None,
    ) -> None:
        self.sock_path = sock_path
        self._handler_fn = handler_fn
        self._log = logger or logging.getLogger('trackmate_safety.socket')
        self._stop = threading.Event()
        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._start()

    def _start(self) -> None:
        parent = os.path.dirname(os.path.abspath(self.sock_path))
        if parent:
            os.makedirs(parent, mode=0o700, exist_ok=True)
            try:
                os.chmod(parent, 0o700)
            except OSError:
                pass

        # v2.3 stale socket recovery vs live supervisor collision rejection
        if os.path.lexists(self.sock_path):
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            probe.setblocking(False)
            try:
                probe.connect(self.sock_path)
            except (ConnectionRefusedError, FileNotFoundError):
                self._log.warning('Removing stale safety override socket: %s', self.sock_path)
                try:
                    os.unlink(self.sock_path)
                except FileNotFoundError:
                    pass
            except OSError as exc:
                if exc.errno in (errno.ECONNREFUSED, errno.ENOENT, errno.ENOTSOCK):
                    self._log.warning('Removing stale safety override socket (%s): %s', exc, self.sock_path)
                    try:
                        os.unlink(self.sock_path)
                    except FileNotFoundError:
                        pass
                else:
                    raise RuntimeError(
                        f'Live safety supervisor already active or socket busy at {self.sock_path}: {exc}'
                    ) from exc
            else:
                raise RuntimeError(
                    f'Live safety supervisor already listening on {self.sock_path}; refusing to overwrite'
                )
            finally:
                probe.close()

        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(self.sock_path)
        os.chmod(self.sock_path, 0o600)
        srv.listen(8)
        srv.settimeout(0.25)
        self._sock = srv
        self._thread = threading.Thread(target=self._serve_loop, daemon=True)
        self._thread.start()

    def _serve_loop(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                conn, _ = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                conn.settimeout(2.0)
                chunks: list[bytes] = []
                total = 0
                while total < 16384:
                    data = conn.recv(4096)
                    if not data:
                        break
                    chunks.append(data)
                    total += len(data)
                    if b'\n' in data:
                        break
                raw = b''.join(chunks).split(b'\n', 1)[0].decode('utf-8', 'ignore').strip()
                req = json.loads(raw) if raw else {}
                if not isinstance(req, dict):
                    resp = {'accepted': False, 'status_code': 400, 'reason': 'JSON object required'}
                else:
                    resp = self._handler_fn(req)
                conn.sendall((json.dumps(resp) + '\n').encode('utf-8'))
            except Exception as exc:
                try:
                    conn.sendall((json.dumps({'accepted': False, 'status_code': 500, 'reason': str(exc)}) + '\n').encode('utf-8'))
                except OSError:
                    pass
            finally:
                conn.close()

    def close(self) -> None:
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        try:
            if os.path.lexists(self.sock_path):
                os.unlink(self.sock_path)
        except OSError:
            pass


def send_unix_override(
    sock_path: str,
    payload: dict[str, Any],
    *,
    timeout_sec: float = 2.0,
) -> dict[str, Any]:
    """Send an authenticated override request to the local supervisor Unix domain socket."""
    cli = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    cli.settimeout(timeout_sec)
    try:
        cli.connect(sock_path)
        cli.sendall((json.dumps(payload) + '\n').encode('utf-8'))
        chunks: list[bytes] = []
        total = 0
        while total < 16384:
            data = cli.recv(4096)
            if not data:
                break
            chunks.append(data)
            total += len(data)
            if b'\n' in data:
                break
        raw = b''.join(chunks).split(b'\n', 1)[0].decode('utf-8', 'ignore').strip()
        return json.loads(raw) if raw else {'accepted': False, 'status_code': 502, 'reason': 'Empty response'}
    finally:
        cli.close()


# ---------- Jetson Mock Arm Core (NTP-immune local CLOCK_MONOTONIC) ----------


class MockArmCore:
    """Pure-Python Jetson arm state machine enforcing anti-replay & 300 ms local monotonic timeout."""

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

        self.active_boot_id: str = ''
        self.last_seq: int = 0
        self.last_valid_lease_mono: Optional[float] = None
        self.carry_mode: bool = False
        self.arm_state: int = STATE_STOWED
        self.gripper_empty: bool = True
        self.drop_detected: bool = False
        self.joint_positions: list[float] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.estop_latched: bool = False
        self.fault_code: int = FAULT_NONE
        self.fault_reason: str = ''
        self.status_seq: int = 0

    def on_lease(
        self,
        *,
        boot_id: str,
        seq: int,
        mono_ns: int = 0,  # informational only; never compared against local clock
        mode: int,
        arm_permitted: bool,
        estop_active: bool,
        estop_torque_off: bool,
        lease_ttl_ms: Optional[int] = None,
        carry_mode: bool = False,
        now_mono: Optional[float] = None,
    ) -> tuple[bool, str]:
        del mono_ns  # explicitly ignore sender timestamp for cross-host immunity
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
            self.carry_mode = bool(carry_mode)
            if lease_ttl_ms is not None and int(lease_ttl_ms) > 0:
                self.lease_ttl_ms = int(lease_ttl_ms)

            if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self.arm_state = STATE_TORQUE_OFF
                return True, 'fault_torque_off_latched'

            if estop_active or mode == MODE_ESTOP:
                self.estop_latched = True
                self.arm_state = STATE_TORQUE_OFF if estop_torque_off else STATE_HOLD
                return True, 'estop_applied'

            self.estop_latched = False
            if not arm_permitted and self.arm_state == STATE_MOVING:
                self.arm_state = STATE_HOLD
            return True, 'ok'

    def tick(self, now_mono: Optional[float] = None) -> None:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self.arm_state = STATE_TORQUE_OFF
                return
            if self.last_valid_lease_mono is None:
                return
            age_ms = (now - self.last_valid_lease_mono) * 1000.0
            if age_ms > self.lease_ttl_ms:
                if self.arm_state not in (STATE_STOWED, STATE_TORQUE_OFF):
                    self.arm_state = STATE_HOLD

    def inject_fault(self, fault_code: int, fault_reason: str = '') -> None:
        with self._lock:
            self.fault_code = int(fault_code)
            self.fault_reason = str(fault_reason or '')
            if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self.arm_state = STATE_TORQUE_OFF
            elif self.fault_code != FAULT_NONE:
                self.arm_state = STATE_FAULT

    def set_joints(
        self,
        joint_positions: Sequence[float],
        *,
        gripper_empty: bool = True,
        moving: bool = False,
    ) -> None:
        with self._lock:
            self.joint_positions = [float(x) for x in joint_positions]
            self.gripper_empty = bool(gripper_empty)
            if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
                self.arm_state = STATE_TORQUE_OFF
                return
            if moving:
                self.arm_state = STATE_MOVING
                return
            in_tol = (
                len(self.joint_positions) == 6
                and all(
                    abs(p - t) <= self.stow_joint_tol_rad
                    for p, t in zip(self.joint_positions, self.stow_joint_targets)
                )
            )
            if in_tol and self.gripper_empty:
                self.arm_state = STATE_STOWED
            else:
                self.arm_state = STATE_HOLD

    def set_drop_detected(self, detected: bool) -> None:
        with self._lock:
            self.drop_detected = bool(detected)
            if self.drop_detected and self.arm_state == STATE_MOVING:
                self.arm_state = STATE_HOLD

    def _is_carry_ready_locked(self) -> bool:
        if self.gripper_empty or self.drop_detected or len(self.joint_positions) != 6:
            return False
        if self.fault_code in SEVERE_TORQUE_OFF_FAULTS:
            return False
        return all(
            math.isfinite(p) and abs(p - t) <= self.carry_joint_tol_rad
            for p, t in zip(self.joint_positions, self.carry_joint_targets)
        )

    def build_status(self, now_mono: Optional[float] = None) -> dict[str, Any]:
        now = self._mono() if now_mono is None else float(now_mono)
        with self._lock:
            self.status_seq += 1
            return {
                'seq': self.status_seq,
                'mono_ns': int(now * 1e9),
                'arm_state': self.arm_state,
                'gripper_empty': self.gripper_empty,
                'estop_latched': self.estop_latched,
                'joint_positions': list(self.joint_positions),
                'fault_code': self.fault_code,
                'fault_reason': self.fault_reason,
                'carry_ready': self._is_carry_ready_locked(),
                'drop_detected': self.drop_detected,
            }
