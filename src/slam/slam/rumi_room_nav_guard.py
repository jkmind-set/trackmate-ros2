"""Scoped, fail-closed Nav2 room-goal, patrol & look-around proxy for Rumi (Steps 1–3).

Topics (exposed over rosbridge ONLY when `enable_rumi_driving:=true`):
  - Input  `/rumi/go_room`    (`std_msgs/String`): single room validated against `house_rooms.yaml`
  - Input  `/rumi/patrol`     (`std_msgs/String`): comma-separated rooms or `"all"`
  - Input  `/rumi/stop`       (`std_msgs/String`): cancel active goal/patrol/look-around and zero velocity
  - Output `/rumi/nav_status` (`std_msgs/String`): JSON status (Steps 1–3, backward compatible)

Step 3 Look-Around:
  - On patrol arrival, executes a stepped 360° scan (default 4 × 90° headings with
    4 s stationary settle per stop for clean `:8080` snapshots, synced via
    `lookaround.snapshot_ready` + `lookaround.snapshot_seq` in `/rumi/nav_status`).
  - Rotation pulses publish EXCLUSIVELY onto `/rumi/cmd_vel` (routed through
    `rumi_cmd_vel_guard` + `cmd_vel_watchdog`, never bypassing raw motor paths).
  - Pluggable `TiltController` abstraction (default `FixedTiltController` at `0.0°`)
    lets future camera tilt hardware slot in with zero interface changes.

Guardrails:
  - Fail-closed charging guard (shared by single goals, patrols, and look-around):
    refuses motion when charging, unknown, stale, or >= 8340 mV CV charging rail.
  - Patrol battery guard: refuse start < 35%; mid-patrol < 25% aborts remaining rooms
    and returns to `study` (or stops immediately if already in `study`).
  - Skip-and-continue: failed/aborted or no-progress room waits 30 s, retries once,
    then skips the room and continues the patrol.
  - Never touches, reads, or exposes TrackMate's HTTP master token.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
import urllib.request
from dataclasses import dataclass
from typing import Any, Callable

import yaml

GO_ROOM_TOPIC = '/rumi/go_room'
PATROL_TOPIC = '/rumi/patrol'
STOP_TOPIC = '/rumi/stop'
NAV_STATUS_TOPIC = '/rumi/nav_status'
LOOKAROUND_CMD_VEL_TOPIC = '/rumi/cmd_vel'  # Guarded angular pulses ONLY (never raw cmd_vel).
STOP_CMD_VEL_TOPIC = 'cmd_vel'              # Audited clamped zero-stop path ONLY.
CAMERA_SNAPSHOT_PATH = '/snapshot?topic=/ascamera/camera_publisher/rgb0/image'

VALID_NAV_STATES = ('idle', 'navigating', 'arrived', 'failed', 'cancelled')
PATROL_ALL_ORDER = ('kitchen', 'hall', 'portico', 'bedroom', 'hallway', 'study')
RETURN_ROOM_NAME = 'study'

CHARGING_CV_RAIL_MV = 8340
DEFAULT_BATTERY_STALE_SEC = 15.0
DEFAULT_STATUS_STALE_SEC = 15.0
DEFAULT_API_STATUS_URL = 'http://127.0.0.1:8090/api/status'
DEFAULT_STATUS_HEARTBEAT_SEC = 1.0
DEFAULT_CONTROL_HZ = 5.0

DEFAULT_PATROL_DWELL_SEC = 20.0
DEFAULT_PATROL_RETRY_WAIT_SEC = 30.0
DEFAULT_PATROL_NO_PROGRESS_SEC = 30.0
DEFAULT_PATROL_PROGRESS_MIN_M = 0.15
DEFAULT_PATROL_MIN_START_PCT = 35
DEFAULT_PATROL_ABORT_PCT = 25

DEFAULT_LOOKAROUND_ENABLED = False
DEFAULT_LOOKAROUND_DWELL_SEC = 40.0
DEFAULT_LOOKAROUND_STEPS = 4
DEFAULT_LOOKAROUND_SETTLE_SEC = 4.0
DEFAULT_LOOKAROUND_ANGULAR_Z = 0.38   # Inside ±0.40 guard cap and above 0.35 tank breakaway floor
MAX_LOOKAROUND_ANGULAR_Z = 0.40       # Matches rumi_cmd_vel_guard hard cap
DEFAULT_LOOKAROUND_TURN_MAX_SEC = 6.0
DEFAULT_LOOKAROUND_MAX_UNCERTAINTY_M = 0.75  # Matches trackmate_api MAX_CONFIDENT_POSE_UNCERTAINTY
LOOKAROUND_YAW_TOLERANCE_RAD = 0.05


class TiltController:
    """Hardware abstraction for future camera tilt mount (zero interface change when added)."""

    supported_tilts_deg: tuple[float, ...] = (0.0,)

    def set_tilt(self, angle_deg: float) -> float:
        return 0.0

    def current_tilt_deg(self) -> float:
        return 0.0


class FixedTiltController(TiltController):
    """Default no-tilt implementation until pan/tilt mount hardware lands."""

    supported_tilts_deg: tuple[float, ...] = (0.0,)

    def __init__(self) -> None:
        self._tilt_deg: float = 0.0

    def set_tilt(self, angle_deg: float) -> float:
        self._tilt_deg = 0.0
        return self._tilt_deg

    def current_tilt_deg(self) -> float:
        return self._tilt_deg


@dataclass(frozen=True)
class RoomTarget:
    name: str
    x: float
    y: float
    yaw: float = 0.0
    frame_id: str = 'map'


@dataclass(frozen=True)
class SafetySnapshot:
    """Point-in-time battery, charging & localization snapshot for fail-closed guards."""

    status_known: bool = False
    charging: bool | None = None
    battery_mv: int | None = None
    battery_pct: int | None = None
    battery_stale: bool = True
    battery_age_sec: float | None = None
    status_age_sec: float | None = None
    current_room: str | None = None
    pose_uncertainty: float | None = None
    pose_known: bool = True


@dataclass(frozen=True)
class RoomGoalDecision:
    """Decision returned by `request_room()` or `request_patrol()`."""

    accepted: bool
    seq: int
    target: RoomTarget | None = None
    cancel_previous: bool = False
    reason: str = 'ok'


@dataclass(frozen=True)
class StopDecision:
    """Decision returned by `request_stop()`."""

    seq: int
    had_active_goal: bool
    had_active_patrol: bool
    publish_zero: bool
    reason: str


@dataclass(frozen=True)
class PatrolTickAction:
    """Action returned by `tick()` or `on_result()` for the ROS node / mock Nav2 driver."""

    action: str = 'none'  # 'none' | 'dispatch' | 'cancel_and_stop' | 'cancel_goal' | 'lookaround_turn'
    seq: int = 0
    target: RoomTarget | None = None
    cancel_previous: bool = False
    publish_zero: bool = False
    angular_z: float = 0.0
    status_changed: bool = False
    reason: str = ''


def load_rooms_config(rooms_yaml: str) -> tuple[str, dict[str, RoomTarget], dict[str, str]]:
    """Load canonical rooms and aliases from `house_rooms.yaml`."""
    if not rooms_yaml or not os.path.isfile(rooms_yaml):
        return 'map', {}, {}
    with open(rooms_yaml, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    frame_id = str(data.get('frame_id', 'map'))
    rooms: dict[str, RoomTarget] = {}
    for raw_name, cfg in (data.get('rooms') or {}).items():
        if not isinstance(cfg, dict) or 'x' not in cfg or 'y' not in cfg:
            continue
        key = str(raw_name).strip().lower()
        rooms[key] = RoomTarget(
            name=key,
            x=float(cfg['x']),
            y=float(cfg['y']),
            yaw=float(cfg.get('yaw', 0.0)),
            frame_id=frame_id,
        )
    aliases: dict[str, str] = {}
    for raw_alias, raw_target in (data.get('aliases') or {}).items():
        alias = str(raw_alias).strip().lower()
        target = str(raw_target).strip().lower()
        if alias and target:
            aliases[alias] = target
    return frame_id, rooms, aliases


def check_charging_safety(
    safety: SafetySnapshot,
    *,
    battery_stale_sec: float = DEFAULT_BATTERY_STALE_SEC,
    status_stale_sec: float = DEFAULT_STATUS_STALE_SEC,
    cv_rail_mv: int = CHARGING_CV_RAIL_MV,
) -> tuple[bool, str]:
    """Fail-closed charging & battery telemetry gate.

    Returns `(allowed, reason)`. Movement is permitted ONLY when status is known,
    fresh, battery is known and fresh, `charging` is explicitly `False`, and
    battery voltage is below the CV charging rail.
    """
    if not safety.status_known:
        return False, 'status_unknown'
    if safety.status_age_sec is not None and safety.status_age_sec > status_stale_sec:
        return False, 'status_stale'
    if safety.charging is None:
        return False, 'charging_unknown'
    if safety.charging is True:
        return False, 'charging'
    if safety.battery_stale:
        return False, 'battery_stale'
    if safety.battery_mv is None:
        return False, 'battery_unknown'
    if safety.battery_age_sec is not None and safety.battery_age_sec > battery_stale_sec:
        return False, 'battery_stale'
    if safety.battery_mv >= cv_rail_mv:
        return False, 'charging_cv_rail'
    return True, 'ok'


class RumiRoomNavGuardState:
    """Pure-Python deterministic state machine for scoped room goals & patrols.

    Separated from rclpy so room validation, fail-closed charging checks,
    battery thresholds (35% start / 25% abort-to-study), dwell timing,
    retry-once-then-skip, and `/rumi/nav_status` payloads are thoroughly
    unit-tested with a mock Nav2 driver without moving hardware.
    """

    def __init__(
        self,
        *,
        rooms: dict[str, RoomTarget],
        aliases: dict[str, str] | None = None,
        battery_stale_sec: float = DEFAULT_BATTERY_STALE_SEC,
        status_stale_sec: float = DEFAULT_STATUS_STALE_SEC,
        patrol_dwell_sec: float = DEFAULT_PATROL_DWELL_SEC,
        patrol_retry_wait_sec: float = DEFAULT_PATROL_RETRY_WAIT_SEC,
        patrol_no_progress_sec: float = DEFAULT_PATROL_NO_PROGRESS_SEC,
        patrol_progress_min_m: float = DEFAULT_PATROL_PROGRESS_MIN_M,
        patrol_min_start_pct: int = DEFAULT_PATROL_MIN_START_PCT,
        patrol_abort_pct: int = DEFAULT_PATROL_ABORT_PCT,
        lookaround_enabled: bool = DEFAULT_LOOKAROUND_ENABLED,
        lookaround_dwell_sec: float = DEFAULT_LOOKAROUND_DWELL_SEC,
        lookaround_steps: int = DEFAULT_LOOKAROUND_STEPS,
        lookaround_settle_sec: float = DEFAULT_LOOKAROUND_SETTLE_SEC,
        lookaround_angular_z: float = DEFAULT_LOOKAROUND_ANGULAR_Z,
        lookaround_turn_max_sec: float = DEFAULT_LOOKAROUND_TURN_MAX_SEC,
        lookaround_max_uncertainty_m: float = DEFAULT_LOOKAROUND_MAX_UNCERTAINTY_M,
        tilt_controller: TiltController | None = None,
        clock: Callable[[], float] = time.time,
        mono_clock: Callable[[], float] | None = None,
    ) -> None:
        self.rooms = dict(rooms)
        self.aliases = dict(aliases or {})
        self.battery_stale_sec = float(battery_stale_sec)
        self.status_stale_sec = float(status_stale_sec)
        self.patrol_dwell_sec = max(0.0, float(patrol_dwell_sec))
        self.patrol_retry_wait_sec = max(0.0, float(patrol_retry_wait_sec))
        self.patrol_no_progress_sec = max(1.0, float(patrol_no_progress_sec))
        self.patrol_progress_min_m = max(0.01, float(patrol_progress_min_m))
        self.patrol_min_start_pct = int(patrol_min_start_pct)
        self.patrol_abort_pct = int(patrol_abort_pct)
        self.lookaround_enabled = bool(lookaround_enabled)
        self.lookaround_dwell_sec = max(5.0, float(lookaround_dwell_sec))
        self.lookaround_steps = max(1, int(lookaround_steps))
        self.lookaround_settle_sec = max(0.5, float(lookaround_settle_sec))
        self.lookaround_angular_z = min(MAX_LOOKAROUND_ANGULAR_Z, max(0.05, abs(float(lookaround_angular_z))))
        self.lookaround_turn_max_sec = max(1.0, float(lookaround_turn_max_sec))
        self.lookaround_max_uncertainty_m = max(0.1, float(lookaround_max_uncertainty_m))
        self.tilt_controller: TiltController = tilt_controller if tilt_controller is not None else FixedTiltController()
        self._clock = clock
        self._mono = mono_clock if mono_clock is not None else clock

        # Core Step 1 state
        self.state: str = 'idle'
        self.room: str | None = None
        self.reason: str = 'ready'
        self.distance_remaining: float | None = None
        self._seq: int = 0

        # Step 2 patrol state
        self.patrol_active: bool = False
        self.patrol_rooms: list[str] = []
        self._patrol_idx: int = 0
        self.skipped_rooms: list[str] = []
        self._patrol_phase: str = 'none'  # 'none' | 'navigating' | 'dwelling' | 'lookaround' | 'retry_wait' | 'abort_study'
        self._patrol_retry_count: int = 0
        self._patrol_succeeded_count: int = 0
        self._phase_deadline: float | None = None
        self._leg_started_at: float | None = None
        self._best_distance: float | None = None
        self._last_progress_xy: tuple[float, float] | None = None
        self._last_progress_at: float | None = None

        # Step 3 look-around state
        self._lookaround_plan: list[tuple[float, float]] = []
        self._lookaround_step_idx: int = 0
        self._lookaround_subphase: str = 'idle'  # 'idle' | 'settling' | 'rotating' | 'returning_yaw'
        self._lookaround_snapshot_ready: bool = False
        self._lookaround_snapshot_ready_at: float | None = None
        self._lookaround_snapshot_seq: int = 0
        self._lookaround_deadline: float | None = None
        self._turn_target_rad: float = 0.0
        self._turn_accum_rad: float = 0.0
        self._turn_last_yaw: float | None = None
        self._turn_started_at: float = 0.0

    @property
    def seq(self) -> int:
        return self._seq

    @property
    def is_navigating(self) -> bool:
        return self.state == 'navigating'

    @property
    def has_active_goal(self) -> bool:
        if self.patrol_active:
            return self._patrol_phase in ('navigating', 'abort_study')
        return self.state == 'navigating'

    @property
    def patrol_index_str(self) -> str | None:
        if not self.patrol_active or not self.patrol_rooms:
            return None
        display_idx = min(self._patrol_idx + 1, len(self.patrol_rooms))
        return f'{display_idx}/{len(self.patrol_rooms)}'

    def dwell_remaining_sec(self) -> float | None:
        if not self.patrol_active or self._phase_deadline is None:
            return None
        if self._patrol_phase == 'dwelling':
            return round(max(0.0, self._phase_deadline - self._mono()), 1)
        if self._patrol_phase == 'lookaround':
            if self._lookaround_subphase == 'settling':
                return round(max(0.0, self._phase_deadline - self._mono()), 1)
            return 0.0
        return None

    def resolve_room(self, room_raw: str) -> RoomTarget | None:
        key = str(room_raw or '').strip().lower()
        if not key:
            return None
        key = self.aliases.get(key, key)
        return self.rooms.get(key)

    def parse_patrol_rooms(self, spec_raw: str) -> tuple[list[RoomTarget] | None, str]:
        """Parse comma-separated room list or `'all'`. Rejects whole patrol if ANY entry is invalid."""
        raw = str(spec_raw or '').strip()
        if not raw:
            return None, 'empty_patrol'

        if raw.lower() == 'all':
            names = [r for r in PATROL_ALL_ORDER if r in self.rooms]
            # Include any extra rooms from house_rooms.yaml not in default order
            for r in sorted(self.rooms.keys()):
                if r not in names:
                    names.append(r)
            if not names:
                return None, 'empty_patrol'
            return [self.rooms[r] for r in names], 'ok'

        parts = raw.split(',')
        targets: list[RoomTarget] = []
        for part in parts:
            token = part.strip().lower()
            if not token:
                return None, 'empty_room_in_patrol'
            target = self.resolve_room(token)
            if target is None:
                return None, f'unknown_room:{token}'
            targets.append(target)

        if not targets:
            return None, 'empty_patrol'
        return targets, 'ok'

    def _clear_lookaround_state(self, *, reset_tilt: bool = True) -> None:
        was_active = self._lookaround_subphase != 'idle' or bool(self._lookaround_plan)
        self._lookaround_plan = []
        self._lookaround_step_idx = 0
        self._lookaround_subphase = 'idle'
        self._lookaround_snapshot_ready = False
        self._lookaround_snapshot_ready_at = None
        self._lookaround_deadline = None
        self._turn_target_rad = 0.0
        self._turn_accum_rad = 0.0
        self._turn_last_yaw = None
        self._turn_started_at = 0.0
        if reset_tilt and was_active:
            try:
                self.tilt_controller.set_tilt(0.0)
            except Exception:
                pass

    def _pose_degraded(self, safety: SafetySnapshot) -> bool:
        if not safety.pose_known:
            return True
        if safety.pose_uncertainty is not None and safety.pose_uncertainty > self.lookaround_max_uncertainty_m:
            return True
        return False

    def _clear_patrol_state(self, *, keep_history: bool = False) -> None:
        self._clear_lookaround_state(reset_tilt=True)
        self.patrol_active = False
        self._patrol_phase = 'none'
        self._patrol_retry_count = 0
        self._phase_deadline = None
        self._leg_started_at = None
        self._best_distance = None
        self._last_progress_xy = None
        self._last_progress_at = None
        if not keep_history:
            self.patrol_rooms = []
            self._patrol_idx = 0
            self.skipped_rooms = []
            self._patrol_succeeded_count = 0

    def _start_lookaround(self) -> PatrolTickAction:
        """Start a stepped 360° look-around at the arrived room (tilt-ready)."""
        step_deg = 360.0 / float(self.lookaround_steps)
        headings = [round(step_deg * i, 1) for i in range(self.lookaround_steps)]
        tilts = tuple(float(t) for t in self.tilt_controller.supported_tilts_deg) or (0.0,)
        self._lookaround_plan = [(h, t) for h in headings for t in tilts]
        self._lookaround_step_idx = 0
        now = self._mono()
        self._patrol_phase = 'lookaround'
        self._lookaround_subphase = 'settling'
        self._phase_deadline = now + self.lookaround_settle_sec
        self._lookaround_deadline = now + self.lookaround_dwell_sec
        self._lookaround_snapshot_ready = True
        self._lookaround_snapshot_ready_at = round(float(self._clock()), 3)
        self._lookaround_snapshot_seq += 1
        self.tilt_controller.set_tilt(self._lookaround_plan[0][1])
        self.reason = 'patrol_lookaround'
        return PatrolTickAction(
            action='none',
            publish_zero=True,
            status_changed=True,
            reason='patrol_lookaround',
        )

    def _reset_progress_tracker(self) -> None:
        now = self._mono()
        self._leg_started_at = now
        self._best_distance = None
        self._last_progress_xy = None
        self._last_progress_at = now

    def _start_patrol_leg(self, target: RoomTarget, *, reason: str, cancel_previous: bool) -> PatrolTickAction:
        self._seq += 1
        self.state = 'navigating'
        self.room = target.name
        self.reason = reason
        self.distance_remaining = None
        self._patrol_phase = 'navigating'
        self._phase_deadline = None
        self._reset_progress_tracker()
        return PatrolTickAction(
            action='dispatch',
            seq=self._seq,
            target=target,
            cancel_previous=cancel_previous,
            status_changed=True,
            reason=reason,
        )

    # ---------- Step 1 Single Room Goal ----------

    def request_room(self, room_raw: str, safety: SafetySnapshot) -> RoomGoalDecision:
        """Validate room + fail-closed charging guard and transition state if accepted."""
        raw_clean = str(room_raw or '').strip().lower()
        target = self.resolve_room(raw_clean)
        if target is None:
            if not self.is_navigating and not self.patrol_active:
                self.state = 'failed'
                self.room = raw_clean or None
                self.reason = f'unknown_room:{raw_clean}' if raw_clean else 'empty_room'
                self.distance_remaining = None
            return RoomGoalDecision(
                accepted=False,
                seq=self._seq,
                target=None,
                cancel_previous=False,
                reason=f'unknown_room:{raw_clean}' if raw_clean else 'empty_room',
            )

        allowed, deny_reason = check_charging_safety(
            safety,
            battery_stale_sec=self.battery_stale_sec,
            status_stale_sec=self.status_stale_sec,
        )
        if not allowed:
            if not self.is_navigating and not self.patrol_active:
                self.state = 'failed'
                self.room = target.name
                self.reason = deny_reason
                self.distance_remaining = None
            return RoomGoalDecision(
                accepted=False,
                seq=self._seq,
                target=target,
                cancel_previous=False,
                reason=deny_reason,
            )

        replacing = self.has_active_goal or self.patrol_active
        self._clear_patrol_state(keep_history=False)
        self._seq += 1
        self.state = 'navigating'
        self.room = target.name
        self.reason = 'replaced_by_new_goal' if replacing else 'goal_dispatched'
        self.distance_remaining = None
        return RoomGoalDecision(
            accepted=True,
            seq=self._seq,
            target=target,
            cancel_previous=replacing,
            reason=self.reason,
        )

    # ---------- Step 2 Patrol Primitive ----------

    def request_patrol(self, spec_raw: str, safety: SafetySnapshot) -> RoomGoalDecision:
        """Validate full room list, reuse fail-closed charging guard, check >=35% battery, start patrol."""
        targets, parse_reason = self.parse_patrol_rooms(spec_raw)
        if targets is None:
            if not self.is_navigating and not self.patrol_active:
                self.state = 'failed'
                self.room = None
                self.reason = parse_reason
                self.distance_remaining = None
            return RoomGoalDecision(
                accepted=False,
                seq=self._seq,
                target=None,
                cancel_previous=False,
                reason=parse_reason,
            )

        # Reuse Step 1 fail-closed charging & battery telemetry guard (never duplicated)
        allowed, deny_reason = check_charging_safety(
            safety,
            battery_stale_sec=self.battery_stale_sec,
            status_stale_sec=self.status_stale_sec,
        )
        if not allowed:
            if not self.is_navigating and not self.patrol_active:
                self.state = 'failed'
                self.room = targets[0].name
                self.reason = deny_reason
                self.distance_remaining = None
            return RoomGoalDecision(
                accepted=False,
                seq=self._seq,
                target=None,
                cancel_previous=False,
                reason=deny_reason,
            )

        # Patrol start battery threshold (fail-closed if pct unknown or < 35%)
        if safety.battery_pct is None:
            if not self.is_navigating and not self.patrol_active:
                self.state = 'failed'
                self.room = targets[0].name
                self.reason = 'battery_pct_unknown'
                self.distance_remaining = None
            return RoomGoalDecision(
                accepted=False,
                seq=self._seq,
                target=None,
                cancel_previous=False,
                reason='battery_pct_unknown',
            )
        if safety.battery_pct < self.patrol_min_start_pct:
            deny = 'battery_below_patrol_start_threshold'
            if not self.is_navigating and not self.patrol_active:
                self.state = 'failed'
                self.room = targets[0].name
                self.reason = deny
                self.distance_remaining = None
            return RoomGoalDecision(
                accepted=False,
                seq=self._seq,
                target=None,
                cancel_previous=False,
                reason=deny,
            )

        replacing = self.has_active_goal or self.patrol_active
        self.patrol_active = True
        self.patrol_rooms = [t.name for t in targets]
        self._patrol_idx = 0
        self.skipped_rooms = []
        self._patrol_retry_count = 0
        self._patrol_succeeded_count = 0
        first_target = targets[0]
        act = self._start_patrol_leg(
            first_target,
            reason='patrol_replaced' if replacing else 'patrol_started',
            cancel_previous=replacing,
        )
        return RoomGoalDecision(
            accepted=True,
            seq=act.seq,
            target=first_target,
            cancel_previous=replacing,
            reason=act.reason,
        )

    # ---------- Stop / Cancel ----------

    def request_stop(self) -> StopDecision:
        """Cancel any active goal and/or patrol immediately."""
        had_goal = self.has_active_goal
        had_patrol = self.patrol_active
        self._seq += 1
        self._clear_patrol_state(keep_history=had_patrol)
        if had_goal or had_patrol:
            self.state = 'cancelled'
            self.reason = 'cancelled_by_stop'
            self.distance_remaining = None
            return StopDecision(
                seq=self._seq,
                had_active_goal=had_goal,
                had_active_patrol=had_patrol,
                publish_zero=True,
                reason='cancelled_by_stop',
            )
        self.state = 'idle'
        self.room = None
        self.reason = 'stopped_idle'
        self.distance_remaining = None
        return StopDecision(
            seq=self._seq,
            had_active_goal=False,
            had_active_patrol=False,
            publish_zero=True,
            reason='stopped_idle',
        )

    # ---------- Patrol Battery Abort & Skip/Retry Helpers ----------

    def _trigger_battery_abort(self, safety: SafetySnapshot) -> PatrolTickAction:
        """Abort remaining patrol rooms below 25% and return to study (or stop if already in study)."""
        had_goal = self.has_active_goal
        was_rotating = self._patrol_phase == 'lookaround' and self._lookaround_subphase == 'rotating'
        already_in_study = (
            (safety.current_room or '').strip().lower() == RETURN_ROOM_NAME
            or (self.room == RETURN_ROOM_NAME and self._patrol_phase in ('dwelling', 'lookaround'))
        )
        self._clear_lookaround_state(reset_tilt=True)
        study_target = self.rooms.get(RETURN_ROOM_NAME)

        if already_in_study or study_target is None or safety.charging is True:
            self._seq += 1
            self._clear_patrol_state(keep_history=True)
            self.state = 'cancelled'
            self.room = RETURN_ROOM_NAME if already_in_study else self.room
            self.reason = 'battery_abort_return_study'
            self.distance_remaining = None
            return PatrolTickAction(
                action='cancel_and_stop',
                seq=self._seq,
                cancel_previous=had_goal,
                publish_zero=True,
                status_changed=True,
                reason='battery_abort_return_study',
            )

        # Dispatch study as the final return goal
        self._seq += 1
        self._patrol_phase = 'abort_study'
        self._patrol_retry_count = 0
        self._phase_deadline = None
        self.state = 'navigating'
        self.room = study_target.name
        self.reason = 'battery_abort_return_study'
        self.distance_remaining = None
        self._reset_progress_tracker()
        return PatrolTickAction(
            action='dispatch',
            seq=self._seq,
            target=study_target,
            cancel_previous=had_goal,
            publish_zero=was_rotating,
            status_changed=True,
            reason='battery_abort_return_study',
        )

    def _advance_after_room_done(self, safety: SafetySnapshot) -> PatrolTickAction:
        """Advance to the next patrol room or finish patrol cleanly."""
        self._patrol_retry_count = 0
        self._patrol_idx += 1
        if self._patrol_idx >= len(self.patrol_rooms):
            had_skips = bool(self.skipped_rooms)
            self._clear_patrol_state(keep_history=True)
            if self._patrol_succeeded_count > 0:
                self.state = 'arrived'
                self.reason = 'patrol_complete_with_skips' if had_skips else 'patrol_complete'
            else:
                self.state = 'failed'
                self.reason = 'patrol_all_rooms_skipped'
            self.distance_remaining = 0.0 if self.state == 'arrived' else None
            return PatrolTickAction(action='none', status_changed=True, reason=self.reason)

        # Before dispatching next room, check charging & <25% battery abort
        if safety.charging is True:
            self._seq += 1
            self._clear_patrol_state(keep_history=True)
            self.state = 'cancelled'
            self.reason = 'charging'
            self.distance_remaining = None
            return PatrolTickAction(
                action='cancel_and_stop',
                seq=self._seq,
                publish_zero=True,
                status_changed=True,
                reason='charging',
            )

        if safety.battery_pct is not None and safety.battery_pct < self.patrol_abort_pct:
            return self._trigger_battery_abort(safety)

        next_name = self.patrol_rooms[self._patrol_idx]
        next_target = self.rooms[next_name]
        return self._start_patrol_leg(next_target, reason='patrol_next_room', cancel_previous=False)

    def _handle_patrol_leg_failure(self, failure_reason: str, safety: SafetySnapshot) -> PatrolTickAction:
        """Wait 30s and retry once; on second failure skip room and continue patrol."""
        if self._patrol_phase == 'abort_study':
            if self._patrol_retry_count == 0:
                self._patrol_retry_count = 1
                self._patrol_phase = 'retry_wait'
                self._phase_deadline = self._mono() + self.patrol_retry_wait_sec
                self.state = 'failed'
                self.reason = 'battery_abort_return_study'
                self.distance_remaining = None
                return PatrolTickAction(action='none', status_changed=True, reason='patrol_retry_wait')
            self._clear_patrol_state(keep_history=True)
            self.state = 'failed'
            self.reason = 'battery_abort_study_failed'
            self.distance_remaining = None
            return PatrolTickAction(action='none', status_changed=True, reason=self.reason)

        current_room = self.patrol_rooms[self._patrol_idx]
        if self._patrol_retry_count == 0:
            self._patrol_retry_count = 1
            self._patrol_phase = 'retry_wait'
            self._phase_deadline = self._mono() + self.patrol_retry_wait_sec
            self.state = 'failed'
            self.room = current_room
            self.reason = f'patrol_retry_wait:{failure_reason}'
            self.distance_remaining = None
            return PatrolTickAction(action='none', status_changed=True, reason=self.reason)

        # Second failure -> skip room and continue patrol!
        if current_room not in self.skipped_rooms:
            self.skipped_rooms.append(current_room)
        return self._advance_after_room_done(safety)

    # ---------- Nav2 Callbacks & Periodic Tick ----------

    def on_nav2_unavailable(self, seq: int, safety: SafetySnapshot | None = None) -> PatrolTickAction:
        if seq != self._seq:
            return PatrolTickAction()
        if self.patrol_active:
            return self._handle_patrol_leg_failure('nav2_unavailable', safety or SafetySnapshot())
        self.state = 'failed'
        self.reason = 'nav2_unavailable'
        self.distance_remaining = None
        return PatrolTickAction(action='none', status_changed=True, reason='nav2_unavailable')

    def on_goal_rejected(self, seq: int, safety: SafetySnapshot | None = None) -> PatrolTickAction:
        if seq != self._seq:
            return PatrolTickAction()
        if self.patrol_active:
            return self._handle_patrol_leg_failure('goal_rejected', safety or SafetySnapshot())
        self.state = 'failed'
        self.reason = 'goal_rejected'
        self.distance_remaining = None
        return PatrolTickAction(action='none', status_changed=True, reason='goal_rejected')

    def on_feedback(
        self,
        seq: int,
        distance_remaining: float | None,
        pose_xy: tuple[float, float] | None = None,
    ) -> bool:
        if seq != self._seq or self.state != 'navigating':
            return False
        now = self._mono()
        if distance_remaining is not None and math.isfinite(distance_remaining):
            d = float(distance_remaining)
            self.distance_remaining = round(d, 3)
            # Ignore non-positive distance_remaining (Nav2 Humble sends 0.0 before first path computes).
            if self.patrol_active and self._patrol_phase in ('navigating', 'abort_study') and d > 0.0:
                if self._best_distance is None or (self._best_distance - d) >= self.patrol_progress_min_m:
                    self._best_distance = d
                    self._last_progress_at = now
        if (
            self.patrol_active
            and self._patrol_phase in ('navigating', 'abort_study')
            and pose_xy is not None
            and math.isfinite(pose_xy[0])
            and math.isfinite(pose_xy[1])
        ):
            px, py = float(pose_xy[0]), float(pose_xy[1])
            if self._last_progress_xy is None:
                self._last_progress_xy = (px, py)
            elif math.hypot(px - self._last_progress_xy[0], py - self._last_progress_xy[1]) >= self.patrol_progress_min_m:
                self._last_progress_xy = (px, py)
                self._last_progress_at = now
        return True

    def on_result(self, seq: int, outcome: str, safety: SafetySnapshot | None = None) -> PatrolTickAction:
        """Record terminal Nav2 outcome ('succeeded' | 'canceled' | 'aborted' | 'failed')."""
        if seq != self._seq:
            return PatrolTickAction()
        norm = str(outcome or '').strip().lower()
        snap = safety or SafetySnapshot()

        if not self.patrol_active:
            if norm == 'succeeded':
                self.state = 'arrived'
                self.reason = 'ok'
                self.distance_remaining = 0.0
            elif norm in ('canceled', 'cancelled'):
                self.state = 'cancelled'
                self.reason = 'cancelled'
                self.distance_remaining = None
            else:
                self.state = 'failed'
                self.reason = f'goal_{norm}' if norm else 'goal_failed'
                self.distance_remaining = None
            return PatrolTickAction(action='none', status_changed=True, reason=self.reason)

        # Patrol mode terminal Nav2 outcome
        if norm == 'succeeded':
            if self._patrol_phase == 'abort_study':
                self._clear_patrol_state(keep_history=True)
                self.state = 'arrived'
                self.room = RETURN_ROOM_NAME
                self.reason = 'battery_abort_return_study'
                self.distance_remaining = 0.0
                return PatrolTickAction(action='none', status_changed=True, reason=self.reason)

            self._patrol_succeeded_count += 1
            self._patrol_retry_count = 0
            self.state = 'arrived'
            self.distance_remaining = 0.0
            if self.lookaround_enabled:
                return self._start_lookaround()
            if self.patrol_dwell_sec > 0.0:
                self._patrol_phase = 'dwelling'
                self._phase_deadline = self._mono() + self.patrol_dwell_sec
                self.reason = 'patrol_dwelling'
                return PatrolTickAction(action='none', status_changed=True, reason='patrol_dwelling')
            return self._advance_after_room_done(snap)

        if norm in ('canceled', 'cancelled'):
            # External cancel (e.g. phone E-STOP) cancels the entire patrol cleanly.
            self._clear_patrol_state(keep_history=True)
            self.state = 'cancelled'
            self.reason = 'cancelled'
            self.distance_remaining = None
            return PatrolTickAction(action='none', status_changed=True, reason='cancelled')

        return self._handle_patrol_leg_failure(f'goal_{norm}' if norm else 'goal_failed', snap)

    def tick(self, safety: SafetySnapshot, *, current_yaw_rad: float | None = None) -> PatrolTickAction:
        """Advance patrol timers (battery abort, no-progress stall, look-around, dwell, retry wait)."""
        if not self.patrol_active:
            return PatrolTickAction()

        now = self._mono()

        # 1. Mid-patrol charging detection -> immediate safe stop
        if safety.charging is True:
            had_goal = self.has_active_goal
            self._seq += 1
            self._clear_patrol_state(keep_history=True)
            self.state = 'cancelled'
            self.reason = 'charging'
            self.distance_remaining = None
            return PatrolTickAction(
                action='cancel_and_stop',
                seq=self._seq,
                cancel_previous=had_goal,
                publish_zero=True,
                status_changed=True,
                reason='charging',
            )

        # 2. Mid-patrol battery abort (< 25%) -> return to study (or stop if already in study)
        if (
            self._patrol_phase != 'abort_study'
            and not (self._patrol_phase == 'retry_wait' and self.reason == 'battery_abort_return_study')
            and safety.battery_pct is not None
            and safety.battery_pct < self.patrol_abort_pct
        ):
            return self._trigger_battery_abort(safety)

        # 3. No-progress stall check while navigating a patrol leg
        if self._patrol_phase in ('navigating', 'abort_study') and self._last_progress_at is not None:
            if (now - self._last_progress_at) >= self.patrol_no_progress_sec:
                # Cancel the stalled Nav2 goal and run retry-once / skip-and-continue!
                self._seq += 1
                next_act = self._handle_patrol_leg_failure('no_progress', safety)
                if next_act.action == 'dispatch':
                    return PatrolTickAction(
                        action='dispatch',
                        seq=next_act.seq,
                        target=next_act.target,
                        cancel_previous=True,
                        status_changed=True,
                        reason=next_act.reason,
                    )
                return PatrolTickAction(
                    action='cancel_goal',
                    seq=self._seq,
                    cancel_previous=True,
                    publish_zero=True,
                    status_changed=True,
                    reason=next_act.reason or 'no_progress',
                )

        # 4. Step 3 stepped 360° look-around (settle -> guarded angular pulses -> settle -> return yaw -> next room)
        if self._patrol_phase == 'lookaround' and self._lookaround_plan:
            # Overall look-around dwell cap (default 40s)
            if self._lookaround_deadline is not None and now >= self._lookaround_deadline:
                was_turning = self._lookaround_subphase in ('rotating', 'returning_yaw')
                self._clear_lookaround_state(reset_tilt=True)
                if self._pose_degraded(safety):
                    self._seq += 1
                    self._clear_patrol_state(keep_history=True)
                    self.state = 'failed'
                    self.reason = 'lookaround_pose_degraded'
                    self.distance_remaining = None
                    return PatrolTickAction(
                        action='cancel_and_stop',
                        seq=self._seq,
                        publish_zero=True,
                        status_changed=True,
                        reason='lookaround_pose_degraded',
                    )
                next_act = self._advance_after_room_done(safety)
                if was_turning and not next_act.publish_zero:
                    return PatrolTickAction(
                        action=next_act.action,
                        seq=next_act.seq,
                        target=next_act.target,
                        cancel_previous=next_act.cancel_previous,
                        publish_zero=True,
                        status_changed=True,
                        reason=next_act.reason,
                    )
                return next_act

            if self._lookaround_subphase == 'settling' and self._phase_deadline is not None:
                if now < self._phase_deadline:
                    return PatrolTickAction()

                # Pose safety check after settling each heading: never keep turning or driving on bad pose!
                if self._pose_degraded(safety):
                    self._seq += 1
                    self._clear_patrol_state(keep_history=True)
                    self.state = 'failed'
                    self.reason = 'lookaround_pose_degraded'
                    self.distance_remaining = None
                    return PatrolTickAction(
                        action='cancel_and_stop',
                        seq=self._seq,
                        publish_zero=True,
                        status_changed=True,
                        reason='lookaround_pose_degraded',
                    )

                prev_heading, _ = self._lookaround_plan[self._lookaround_step_idx]
                self._lookaround_step_idx += 1
                if self._lookaround_step_idx >= len(self._lookaround_plan):
                    # Finished all headings -> return to arrival yaw (0 deg) if safe and within dwell budget.
                    rem_deg = (360.0 - prev_heading) % 360.0
                    rem_budget = (self._lookaround_deadline - now) if self._lookaround_deadline is not None else 0.0
                    if rem_deg > 1.0 and self.lookaround_steps > 1 and rem_budget >= 2.0:
                        self._lookaround_subphase = 'returning_yaw'
                        self._lookaround_snapshot_ready = False
                        self._turn_target_rad = math.radians(rem_deg)
                        self._turn_accum_rad = 0.0
                        self._turn_last_yaw = (
                            float(current_yaw_rad)
                            if current_yaw_rad is not None and math.isfinite(current_yaw_rad)
                            else None
                        )
                        self._turn_started_at = now
                        self._phase_deadline = min(now + self.lookaround_turn_max_sec, self._lookaround_deadline or (now + self.lookaround_turn_max_sec))
                        self.reason = 'patrol_lookaround_returning_yaw'
                        return PatrolTickAction(
                            action='lookaround_turn',
                            angular_z=self.lookaround_angular_z,
                            status_changed=True,
                            reason='patrol_lookaround_returning_yaw',
                        )
                    self._clear_lookaround_state(reset_tilt=True)
                    return self._advance_after_room_done(safety)

                next_heading, next_tilt = self._lookaround_plan[self._lookaround_step_idx]
                delta_deg = next_heading - prev_heading
                if abs(delta_deg) < 1e-3:
                    # Same heading, new tilt angle (future tilt mount slots in cleanly here).
                    self.tilt_controller.set_tilt(next_tilt)
                    self._phase_deadline = now + self.lookaround_settle_sec
                    self._lookaround_snapshot_ready = True
                    self._lookaround_snapshot_ready_at = round(float(self._clock()), 3)
                    self._lookaround_snapshot_seq += 1
                    self.reason = 'patrol_lookaround'
                    return PatrolTickAction(
                        action='none',
                        publish_zero=True,
                        status_changed=True,
                        reason='patrol_lookaround_tilt',
                    )

                self._lookaround_subphase = 'rotating'
                self._lookaround_snapshot_ready = False
                self._turn_target_rad = math.radians(abs(delta_deg))
                self._turn_accum_rad = 0.0
                self._turn_last_yaw = (
                    float(current_yaw_rad)
                    if current_yaw_rad is not None and math.isfinite(current_yaw_rad)
                    else None
                )
                self._turn_started_at = now
                self._phase_deadline = now + self.lookaround_turn_max_sec
                self.reason = 'patrol_lookaround_rotating'
                return PatrolTickAction(
                    action='lookaround_turn',
                    angular_z=self.lookaround_angular_z,
                    status_changed=True,
                    reason='patrol_lookaround_rotating',
                )

            if self._lookaround_subphase in ('rotating', 'returning_yaw'):
                if current_yaw_rad is not None and math.isfinite(current_yaw_rad):
                    yaw_val = float(current_yaw_rad)
                    if self._turn_last_yaw is None:
                        self._turn_last_yaw = yaw_val
                    else:
                        dyaw = math.atan2(
                            math.sin(yaw_val - self._turn_last_yaw),
                            math.cos(yaw_val - self._turn_last_yaw),
                        )
                        self._turn_accum_rad += abs(dyaw)
                        self._turn_last_yaw = yaw_val

                closed_loop_done = (
                    self._turn_last_yaw is not None
                    and self._turn_accum_rad >= (self._turn_target_rad - LOOKAROUND_YAW_TOLERANCE_RAD)
                )
                timed_fallback_done = (
                    self._turn_last_yaw is None
                    and (now - self._turn_started_at) >= min(
                        self._turn_target_rad / max(self.lookaround_angular_z, 0.05),
                        self.lookaround_turn_max_sec,
                    )
                )
                hard_cap_done = self._phase_deadline is not None and now >= self._phase_deadline

                if closed_loop_done or timed_fallback_done or hard_cap_done:
                    if self._lookaround_subphase == 'returning_yaw':
                        self._clear_lookaround_state(reset_tilt=True)
                        if self._pose_degraded(safety):
                            self._seq += 1
                            self._clear_patrol_state(keep_history=True)
                            self.state = 'failed'
                            self.reason = 'lookaround_pose_degraded'
                            self.distance_remaining = None
                            return PatrolTickAction(
                                action='cancel_and_stop',
                                seq=self._seq,
                                publish_zero=True,
                                status_changed=True,
                                reason='lookaround_pose_degraded',
                            )
                        next_act = self._advance_after_room_done(safety)
                        return PatrolTickAction(
                            action=next_act.action,
                            seq=next_act.seq,
                            target=next_act.target,
                            cancel_previous=next_act.cancel_previous,
                            publish_zero=True,
                            status_changed=True,
                            reason=next_act.reason,
                        )

                    _, next_tilt = self._lookaround_plan[self._lookaround_step_idx]
                    self.tilt_controller.set_tilt(next_tilt)
                    self._lookaround_subphase = 'settling'
                    self._phase_deadline = now + self.lookaround_settle_sec
                    self._lookaround_snapshot_ready = True
                    self._lookaround_snapshot_ready_at = round(float(self._clock()), 3)
                    self._lookaround_snapshot_seq += 1
                    self.reason = 'patrol_lookaround'
                    return PatrolTickAction(
                        action='none',
                        publish_zero=True,
                        status_changed=True,
                        reason='patrol_lookaround',
                    )

                return PatrolTickAction(
                    action='lookaround_turn',
                    angular_z=self.lookaround_angular_z,
                    status_changed=False,
                    reason=self.reason,
                )

        # 5. Dwell timer completion -> advance to next room (or complete patrol)
        if self._patrol_phase == 'dwelling' and self._phase_deadline is not None:
            if now >= self._phase_deadline:
                return self._advance_after_room_done(safety)
            return PatrolTickAction()

        # 5. Retry-wait timer completion -> retry the same room once
        if self._patrol_phase == 'retry_wait' and self._phase_deadline is not None:
            if now >= self._phase_deadline:
                if self.reason == 'battery_abort_return_study':
                    study_target = self.rooms.get(RETURN_ROOM_NAME)
                    if study_target is None:
                        self._clear_patrol_state(keep_history=True)
                        self.state = 'failed'
                        self.reason = 'battery_abort_study_failed'
                        return PatrolTickAction(action='none', status_changed=True, reason=self.reason)
                    self._seq += 1
                    self._patrol_phase = 'abort_study'
                    self._phase_deadline = None
                    self.state = 'navigating'
                    self.room = study_target.name
                    self.reason = 'battery_abort_return_study'
                    self.distance_remaining = None
                    self._reset_progress_tracker()
                    return PatrolTickAction(
                        action='dispatch',
                        seq=self._seq,
                        target=study_target,
                        cancel_previous=False,
                        status_changed=True,
                        reason='battery_abort_return_study',
                    )
                retry_room = self.patrol_rooms[self._patrol_idx]
                retry_target = self.rooms[retry_room]
                return self._start_patrol_leg(retry_target, reason='patrol_retry', cancel_previous=False)

        return PatrolTickAction()

    def build_status_payload(self, safety: SafetySnapshot) -> dict[str, Any]:
        allowed, _ = check_charging_safety(
            safety,
            battery_stale_sec=self.battery_stale_sec,
            status_stale_sec=self.status_stale_sec,
        )
        lookaround_active = self.patrol_active and self._patrol_phase == 'lookaround'
        if lookaround_active and self._lookaround_subphase == 'returning_yaw':
            cur_heading = 0.0
            cur_tilt = self.tilt_controller.current_tilt_deg()
            cur_step = len(self._lookaround_plan)
            total_steps = len(self._lookaround_plan)
        elif lookaround_active and self._lookaround_plan and self._lookaround_step_idx < len(self._lookaround_plan):
            cur_heading, cur_tilt = self._lookaround_plan[self._lookaround_step_idx]
            cur_step = self._lookaround_step_idx + 1
            total_steps = len(self._lookaround_plan)
        else:
            cur_heading = None
            cur_tilt = self.tilt_controller.current_tilt_deg()
            cur_step = None
            total_steps = self.lookaround_steps * max(1, len(self.tilt_controller.supported_tilts_deg))

        return {
            # Step 1 fields (backward compatible)
            'state': self.state,
            'room': self.room,
            'reason': self.reason,
            'distance_remaining': self.distance_remaining,
            'charging': safety.charging,
            'battery_pct': safety.battery_pct,
            'battery_known': bool(safety.status_known and not safety.battery_stale and safety.battery_mv is not None),
            'drive_allowed': allowed,
            'available_rooms': sorted(self.rooms.keys()),
            'timestamp': round(float(self._clock()), 3),
            # Step 2 patrol fields
            'patrol_active': self.patrol_active,
            'patrol_rooms': list(self.patrol_rooms),
            'patrol_index': self.patrol_index_str,
            'skipped_rooms': list(self.skipped_rooms),
            'dwell_remaining_sec': self.dwell_remaining_sec(),
            # Step 3 flat look-around sync fields (per Step 3 contract)
            'lookaround_active': lookaround_active,
            'lookaround_heading_deg': cur_heading,
            'snapshot_ready': bool(lookaround_active and self._lookaround_snapshot_ready),
            'snapshot_ready_at': self._lookaround_snapshot_ready_at if (lookaround_active and self._lookaround_snapshot_ready) else None,
            # Step 3 structured look-around & tilt-ready metadata
            'lookaround': {
                'enabled': self.lookaround_enabled,
                'active': lookaround_active,
                'phase': self._lookaround_subphase if lookaround_active else 'idle',
                'step': cur_step,
                'total_steps': total_steps,
                'heading_deg': cur_heading,
                'tilt_deg': cur_tilt,
                'supported_tilts_deg': list(self.tilt_controller.supported_tilts_deg),
                'snapshot_ready': bool(lookaround_active and self._lookaround_snapshot_ready),
                'snapshot_ready_at': self._lookaround_snapshot_ready_at if (lookaround_active and self._lookaround_snapshot_ready) else None,
                'snapshot_seq': self._lookaround_snapshot_seq,
                'camera_url_path': CAMERA_SNAPSHOT_PATH,
            },
        }


def main(args=None) -> None:
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String, UInt16

    class RumiRoomNavGuardNode(Node):
        def __init__(self) -> None:
            super().__init__('rumi_room_nav_guard')
            self.declare_parameter('rooms_yaml', '/home/ubuntu/ros2_ws/src/slam/maps/house_rooms.yaml')
            self.declare_parameter('api_status_url', DEFAULT_API_STATUS_URL)
            self.declare_parameter('battery_stale_sec', DEFAULT_BATTERY_STALE_SEC)
            self.declare_parameter('status_stale_sec', DEFAULT_STATUS_STALE_SEC)
            self.declare_parameter('status_heartbeat_sec', DEFAULT_STATUS_HEARTBEAT_SEC)
            self.declare_parameter('patrol_dwell_sec', DEFAULT_PATROL_DWELL_SEC)
            self.declare_parameter('patrol_retry_wait_sec', DEFAULT_PATROL_RETRY_WAIT_SEC)
            self.declare_parameter('patrol_no_progress_sec', DEFAULT_PATROL_NO_PROGRESS_SEC)
            self.declare_parameter('patrol_min_start_pct', DEFAULT_PATROL_MIN_START_PCT)
            self.declare_parameter('patrol_abort_pct', DEFAULT_PATROL_ABORT_PCT)
            self.declare_parameter('patrol_lookaround', False)
            self.declare_parameter('patrol_lookaround_dwell_sec', DEFAULT_LOOKAROUND_DWELL_SEC)
            self.declare_parameter('patrol_lookaround_steps', DEFAULT_LOOKAROUND_STEPS)
            self.declare_parameter('patrol_lookaround_settle_sec', DEFAULT_LOOKAROUND_SETTLE_SEC)
            self.declare_parameter('patrol_lookaround_angular_z', DEFAULT_LOOKAROUND_ANGULAR_Z)
            self.declare_parameter('patrol_lookaround_turn_max_sec', DEFAULT_LOOKAROUND_TURN_MAX_SEC)
            self.declare_parameter('patrol_lookaround_max_uncertainty_m', DEFAULT_LOOKAROUND_MAX_UNCERTAINTY_M)
            self.declare_parameter('control_hz', DEFAULT_CONTROL_HZ)

            rooms_yaml = str(self.get_parameter('rooms_yaml').value)
            self.api_status_url = str(self.get_parameter('api_status_url').value).strip()
            self.battery_stale_sec = float(self.get_parameter('battery_stale_sec').value)
            self.status_stale_sec = float(self.get_parameter('status_stale_sec').value)
            heartbeat_sec = max(0.5, float(self.get_parameter('status_heartbeat_sec').value))
            patrol_dwell_sec = float(self.get_parameter('patrol_dwell_sec').value)
            patrol_retry_wait_sec = float(self.get_parameter('patrol_retry_wait_sec').value)
            patrol_no_progress_sec = float(self.get_parameter('patrol_no_progress_sec').value)
            patrol_min_start_pct = int(self.get_parameter('patrol_min_start_pct').value)
            patrol_abort_pct = int(self.get_parameter('patrol_abort_pct').value)
            lookaround_enabled = bool(self.get_parameter('patrol_lookaround').value)
            lookaround_dwell_sec = float(self.get_parameter('patrol_lookaround_dwell_sec').value)
            lookaround_steps = int(self.get_parameter('patrol_lookaround_steps').value)
            lookaround_settle_sec = float(self.get_parameter('patrol_lookaround_settle_sec').value)
            lookaround_angular_z = float(self.get_parameter('patrol_lookaround_angular_z').value)
            lookaround_turn_max_sec = float(self.get_parameter('patrol_lookaround_turn_max_sec').value)
            lookaround_max_uncertainty_m = float(self.get_parameter('patrol_lookaround_max_uncertainty_m').value)
            control_hz = max(2.0, min(10.0, float(self.get_parameter('control_hz').value)))

            _, rooms, aliases = load_rooms_config(rooms_yaml)
            self.state = RumiRoomNavGuardState(
                rooms=rooms,
                aliases=aliases,
                battery_stale_sec=self.battery_stale_sec,
                status_stale_sec=self.status_stale_sec,
                patrol_dwell_sec=patrol_dwell_sec,
                patrol_retry_wait_sec=patrol_retry_wait_sec,
                patrol_no_progress_sec=patrol_no_progress_sec,
                patrol_min_start_pct=patrol_min_start_pct,
                patrol_abort_pct=patrol_abort_pct,
                lookaround_enabled=lookaround_enabled,
                lookaround_dwell_sec=lookaround_dwell_sec,
                lookaround_steps=lookaround_steps,
                lookaround_settle_sec=lookaround_settle_sec,
                lookaround_angular_z=lookaround_angular_z,
                lookaround_turn_max_sec=lookaround_turn_max_sec,
                lookaround_max_uncertainty_m=lookaround_max_uncertainty_m,
                clock=time.time,
                mono_clock=time.monotonic,
            )

            self._lock = threading.RLock()
            self._active_goal_handle: Any = None
            self._last_feedback_pub_at: float = 0.0
            self._odom_yaw_rad: float | None = None

            # Direct battery subscription (second source for fail-closed checks)
            self._ros_batt_mv: int | None = None
            self._ros_batt_updated_at: float = 0.0

            # Cached read-only /api/status snapshot from localhost trackmate_api
            self._api_online: bool = False
            self._api_charging: bool | None = None
            self._api_batt_mv: int | None = None
            self._api_batt_pct: int | None = None
            self._api_batt_stale: bool = True
            self._api_current_room: str | None = None
            self._api_pose_uncertainty: float | None = None
            self._api_pose_known: bool = True
            self._api_updated_at: float = 0.0

            status_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.status_pub = self.create_publisher(String, NAV_STATUS_TOPIC, status_qos)
            self.rumi_cmd_vel_pub = self.create_publisher(Twist, LOOKAROUND_CMD_VEL_TOPIC, 10)
            self.cmd_vel_pub = self.create_publisher(Twist, STOP_CMD_VEL_TOPIC, 10)
            self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

            self.create_subscription(String, GO_ROOM_TOPIC, self._on_go_room, 10)
            self.create_subscription(String, PATROL_TOPIC, self._on_patrol, 10)
            self.create_subscription(String, STOP_TOPIC, self._on_stop, 10)
            self.create_subscription(UInt16, '/ros_robot_controller/battery', self._on_battery, 10)
            self.create_subscription(Odometry, '/odom', self._on_odom, 10)

            self.create_timer(1.0 / control_hz, self._on_control_tick)
            self.create_timer(heartbeat_sec, self._on_heartbeat)
            self._refresh_api_status(timeout_sec=0.8)
            self._publish_status()

            self.get_logger().info(
                f'rumi_room_nav_guard active ({GO_ROOM_TOPIC}, {PATROL_TOPIC}, {STOP_TOPIC} -> {NAV_STATUS_TOPIC}, '
                f'{len(rooms)} rooms, dwell={patrol_dwell_sec:.0f}s, retry_wait={patrol_retry_wait_sec:.0f}s, '
                f'batt_guard={patrol_min_start_pct}%/{patrol_abort_pct}%, '
                f'lookaround={lookaround_enabled} [{lookaround_steps}x{360 // max(1, lookaround_steps)}deg @ {lookaround_angular_z:.2f}rad/s])'
            )

        def _on_odom(self, msg: Odometry) -> None:
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            if math.isfinite(yaw):
                with self._lock:
                    self._odom_yaw_rad = yaw

        def _on_battery(self, msg: UInt16) -> None:
            with self._lock:
                self._ros_batt_mv = int(msg.data)
                self._ros_batt_updated_at = time.monotonic()

        def _refresh_api_status(self, timeout_sec: float = 0.8) -> None:
            if not self.api_status_url:
                return
            try:
                req = urllib.request.Request(self.api_status_url, method='GET')
                with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
                    if resp.status != 200:
                        return
                    data = json.loads(resp.read().decode('utf-8'))
                now = time.monotonic()
                with self._lock:
                    self._api_online = bool(data.get('online') is True)
                    ch = data.get('charging')
                    self._api_charging = ch if isinstance(ch, bool) else None
                    mv = data.get('battery_mv')
                    self._api_batt_mv = int(mv) if isinstance(mv, (int, float)) else None
                    pct = data.get('battery_pct')
                    self._api_batt_pct = int(pct) if isinstance(pct, (int, float)) else None
                    self._api_batt_stale = bool(data.get('battery_stale', True))
                    rm = data.get('room')
                    self._api_current_room = str(rm).strip().lower() if isinstance(rm, str) and rm.strip() else None
                    pose = data.get('pose') if isinstance(data.get('pose'), dict) else {}
                    unc = pose.get('uncertainty')
                    self._api_pose_uncertainty = float(unc) if isinstance(unc, (int, float)) else None
                    self._api_pose_known = bool(pose.get('known', True))
                    self._api_updated_at = now
            except Exception:
                pass

        def _current_safety_snapshot(self) -> SafetySnapshot:
            now = time.monotonic()
            with self._lock:
                status_known = self._api_updated_at > 0.0 and self._api_online
                status_age = (now - self._api_updated_at) if self._api_updated_at > 0.0 else None

                ros_fresh = (
                    self._ros_batt_mv is not None
                    and self._ros_batt_updated_at > 0.0
                    and (now - self._ros_batt_updated_at) <= self.battery_stale_sec
                )
                batt_mv: int | None
                batt_age: float | None
                if ros_fresh and self._api_batt_mv is not None and not self._api_batt_stale:
                    batt_mv = max(self._ros_batt_mv, self._api_batt_mv)
                    batt_age = now - self._ros_batt_updated_at
                elif ros_fresh:
                    batt_mv = self._ros_batt_mv
                    batt_age = now - self._ros_batt_updated_at
                elif self._api_batt_mv is not None:
                    batt_mv = self._api_batt_mv
                    batt_age = status_age
                else:
                    batt_mv = None
                    batt_age = None

                batt_stale = bool(self._api_batt_stale or not ros_fresh)

                return SafetySnapshot(
                    status_known=status_known,
                    charging=self._api_charging,
                    battery_mv=batt_mv,
                    battery_pct=self._api_batt_pct,
                    battery_stale=batt_stale,
                    battery_age_sec=batt_age,
                    status_age_sec=status_age,
                    current_room=self._api_current_room,
                    pose_uncertainty=self._api_pose_uncertainty,
                    pose_known=self._api_pose_known,
                )

        def _publish_status(self) -> None:
            safety = self._current_safety_snapshot()
            with self._lock:
                payload = self.state.build_status_payload(safety)
            msg = String()
            msg.data = json.dumps(payload, separators=(',', ':'))
            self.status_pub.publish(msg)

        def _cancel_active_goal_locked(self) -> Any:
            cancel_future = None
            if self._active_goal_handle is not None:
                try:
                    cancel_future = self._active_goal_handle.cancel_goal_async()
                except Exception:
                    cancel_future = None
                self._active_goal_handle = None
            return cancel_future

        def _dispatch_after_cancel(
            self,
            cancel_future: Any,
            target: RoomTarget,
            seq: int,
            settle_sec: float = 0.12,
            max_wait_sec: float = 0.5,
        ) -> None:
            """Wait non-blockingly for Nav2 cancel completion (+ brief settle) before sending next goal."""
            if cancel_future is None:
                self._dispatch_nav2_goal(target, seq)
                return

            fired = [False]
            timers: list[Any] = []

            def _do_dispatch() -> None:
                with self._lock:
                    if fired[0]:
                        return
                    fired[0] = True
                    for t in timers:
                        try:
                            t.cancel()
                            self.destroy_timer(t)
                        except Exception:
                            pass
                    if seq != self.state.seq:
                        return
                self._dispatch_nav2_goal(target, seq)

            def _on_cancel_done(_fut: Any) -> None:
                # Brief settle lets bt_navigator finish halting follow_path before accepting next goal.
                settle_timer = self.create_timer(settle_sec, _do_dispatch)
                with self._lock:
                    timers.append(settle_timer)

            fallback_timer = self.create_timer(max_wait_sec, _do_dispatch)
            with self._lock:
                timers.append(fallback_timer)
            try:
                cancel_future.add_done_callback(_on_cancel_done)
            except Exception:
                pass

        def _dispatch_nav2_goal(self, target: RoomTarget, seq: int) -> None:
            if not self.nav_client.server_is_ready():
                if not self.nav_client.wait_for_server(timeout_sec=1.5):
                    self.get_logger().error('Nav2 /navigate_to_pose action server not ready')
                    safety = self._current_safety_snapshot()
                    with self._lock:
                        act = self.state.on_nav2_unavailable(seq, safety)
                    self._execute_patrol_action(act)
                    self._publish_status()
                    return

            goal = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = target.frame_id
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = target.x
            pose.pose.position.y = target.y
            pose.pose.position.z = 0.0
            pose.pose.orientation.z = math.sin(target.yaw * 0.5)
            pose.pose.orientation.w = math.cos(target.yaw * 0.5)
            goal.pose = pose

            self._publish_status()
            self.get_logger().info(
                f"Dispatching Rumi room goal '{target.name}' ({target.x:.2f}, {target.y:.2f}) [seq={seq}]"
            )
            send_future = self.nav_client.send_goal_async(
                goal,
                feedback_callback=lambda fb, s=seq: self._on_nav_feedback(fb, s),
            )
            send_future.add_done_callback(
                lambda fut, r=target.name, s=seq: self._on_goal_response(fut, r, s)
            )

        def _publish_zero_stop(self) -> None:
            zero = Twist()
            self.rumi_cmd_vel_pub.publish(zero)
            self.cmd_vel_pub.publish(zero)

        def _execute_patrol_action(self, act: PatrolTickAction) -> None:
            cancel_future = None
            if act.cancel_previous or act.action in ('cancel_and_stop', 'cancel_goal'):
                with self._lock:
                    cancel_future = self._cancel_active_goal_locked()
            if act.publish_zero:
                self._publish_zero_stop()
            if act.action == 'lookaround_turn':
                # Strictly publish angular pulses onto guarded /rumi/cmd_vel (NEVER raw cmd_vel).
                tw = Twist()
                tw.angular.z = float(act.angular_z)
                self.rumi_cmd_vel_pub.publish(tw)
                if act.status_changed:
                    self._publish_status()
            elif act.action == 'dispatch' and act.target is not None:
                self._dispatch_after_cancel(cancel_future, act.target, act.seq)
            elif act.status_changed:
                self._publish_status()

        def _on_control_tick(self) -> None:
            safety = self._current_safety_snapshot()
            with self._lock:
                yaw = self._odom_yaw_rad
                act = self.state.tick(safety, current_yaw_rad=yaw)
            if act.action != 'none' or act.publish_zero or act.status_changed:
                self._execute_patrol_action(act)

        def _on_heartbeat(self) -> None:
            self._refresh_api_status(timeout_sec=0.5)
            self._publish_status()

        def _on_go_room(self, msg: String) -> None:
            room_raw = msg.data
            self._refresh_api_status(timeout_sec=0.8)
            safety = self._current_safety_snapshot()

            with self._lock:
                decision = self.state.request_room(room_raw, safety)
                if not decision.accepted or decision.target is None:
                    self.get_logger().warning(
                        f"Rejected {GO_ROOM_TOPIC}='{room_raw}' (reason={decision.reason})"
                    )
                    self._publish_status()
                    return

                cancel_future = None
                if decision.cancel_previous:
                    self.get_logger().info(
                        f"Replacing active goal/patrol with '{decision.target.name}' [seq={decision.seq}]"
                    )
                    cancel_future = self._cancel_active_goal_locked()

                seq = decision.seq
                target = decision.target

            self._dispatch_after_cancel(cancel_future, target, seq)

        def _on_patrol(self, msg: String) -> None:
            spec_raw = msg.data
            self._refresh_api_status(timeout_sec=0.8)
            safety = self._current_safety_snapshot()

            with self._lock:
                decision = self.state.request_patrol(spec_raw, safety)
                if not decision.accepted or decision.target is None:
                    self.get_logger().warning(
                        f"Rejected {PATROL_TOPIC}='{spec_raw}' (reason={decision.reason})"
                    )
                    self._publish_status()
                    return

                cancel_future = None
                if decision.cancel_previous:
                    cancel_future = self._cancel_active_goal_locked()

                seq = decision.seq
                target = decision.target
                rooms_list = list(self.state.patrol_rooms)

            self.get_logger().info(
                f"Starting Rumi patrol {rooms_list} (first='{target.name}', seq={seq})"
            )
            self._dispatch_after_cancel(cancel_future, target, seq)

        def _on_stop(self, _msg: String) -> None:
            with self._lock:
                decision = self.state.request_stop()
                self._cancel_active_goal_locked()
            if decision.publish_zero:
                self._publish_zero_stop()
            self.get_logger().warning(
                f"Received {STOP_TOPIC} (had_active_goal={decision.had_active_goal}, "
                f"had_active_patrol={decision.had_active_patrol}, reason={decision.reason})"
            )
            self._publish_status()

        def _on_goal_response(self, future: Any, room_name: str, seq: int) -> None:
            try:
                goal_handle = future.result()
            except Exception as exc:
                self.get_logger().error(f"Rumi goal dispatch error for '{room_name}': {exc}")
                safety = self._current_safety_snapshot()
                with self._lock:
                    act = self.state.on_goal_rejected(seq, safety)
                self._execute_patrol_action(act)
                return

            rejected_act: PatrolTickAction | None = None
            with self._lock:
                if seq != self.state.seq:
                    if goal_handle and goal_handle.accepted:
                        try:
                            goal_handle.cancel_goal_async()
                        except Exception:
                            pass
                    return
                if not goal_handle or not goal_handle.accepted:
                    self.get_logger().warning(f"Nav2 rejected Rumi goal for '{room_name}'")
                    safety = self._current_safety_snapshot()
                    rejected_act = self.state.on_goal_rejected(seq, safety)
                else:
                    self._active_goal_handle = goal_handle

            if rejected_act is not None:
                self._execute_patrol_action(rejected_act)
                return

            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda fut, r=room_name, s=seq: self._on_nav_result(fut, r, s)
            )

        def _on_nav_feedback(self, feedback_msg: Any, seq: int) -> None:
            fb = feedback_msg.feedback
            dist = getattr(fb, 'distance_remaining', None)
            pose_xy: tuple[float, float] | None = None
            cur_pose = getattr(fb, 'current_pose', None)
            if cur_pose is not None:
                pos = getattr(getattr(cur_pose, 'pose', None), 'position', None)
                if pos is not None:
                    pose_xy = (float(pos.x), float(pos.y))
            now = time.monotonic()
            should_pub = False
            with self._lock:
                if self.state.on_feedback(seq, dist, pose_xy=pose_xy):
                    if (now - self._last_feedback_pub_at) >= 1.0:
                        self._last_feedback_pub_at = now
                        should_pub = True
            if should_pub:
                self._publish_status()

        def _on_nav_result(self, future: Any, room_name: str, seq: int) -> None:
            try:
                res = future.result()
                status = res.status if res else GoalStatus.STATUS_UNKNOWN
            except Exception:
                status = GoalStatus.STATUS_UNKNOWN

            if status == GoalStatus.STATUS_SUCCEEDED:
                outcome = 'succeeded'
            elif status == GoalStatus.STATUS_CANCELED:
                outcome = 'canceled'
            elif status == GoalStatus.STATUS_ABORTED:
                outcome = 'aborted'
            else:
                outcome = 'failed'

            safety = self._current_safety_snapshot()
            with self._lock:
                if seq != self.state.seq:
                    return
                self._active_goal_handle = None
                act = self.state.on_result(seq, outcome, safety)

            self.get_logger().info(f"Rumi goal '{room_name}' finished: {outcome}")
            self._execute_patrol_action(act)

    rclpy.init(args=args)
    node = RumiRoomNavGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            with node._lock:
                node._cancel_active_goal_locked()
            node._publish_zero_stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
