"""Scoped, fail-closed Nav2 room-goal proxy for Rumi embodiment (Step 1).

Topics (exposed over rosbridge ONLY when `enable_rumi_driving:=true`):
  - Input  `/rumi/go_room`    (`std_msgs/String`): room name validated against `house_rooms.yaml`
  - Input  `/rumi/stop`       (`std_msgs/String`): cancel active goal and zero `cmd_vel`
  - Output `/rumi/nav_status` (`std_msgs/String`): JSON status (`idle|navigating|arrived|failed|cancelled` + room)

Guardrails:
  - Fail-closed charging guard: refuses to dispatch goals if charging, unknown,
    stale, or above CV charging voltage rail (>= 8340 mV).
  - One goal at a time with clean replace/cancel semantics (monotonic sequence IDs).
  - Stops publish zero Twist ONLY onto audited clamped `cmd_vel` (never `/controller/cmd_vel`).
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
STOP_TOPIC = '/rumi/stop'
NAV_STATUS_TOPIC = '/rumi/nav_status'
STOP_CMD_VEL_TOPIC = 'cmd_vel'  # Audited clamped path ONLY.

VALID_NAV_STATES = ('idle', 'navigating', 'arrived', 'failed', 'cancelled')
CHARGING_CV_RAIL_MV = 8340
DEFAULT_BATTERY_STALE_SEC = 15.0
DEFAULT_STATUS_STALE_SEC = 15.0
DEFAULT_API_STATUS_URL = 'http://127.0.0.1:8090/api/status'
DEFAULT_STATUS_HEARTBEAT_SEC = 2.0


@dataclass(frozen=True)
class RoomTarget:
    name: str
    x: float
    y: float
    yaw: float = 0.0
    frame_id: str = 'map'


@dataclass(frozen=True)
class SafetySnapshot:
    """Point-in-time battery & charging snapshot used by the fail-closed guard."""

    status_known: bool = False
    charging: bool | None = None
    battery_mv: int | None = None
    battery_pct: int | None = None
    battery_stale: bool = True
    battery_age_sec: float | None = None
    status_age_sec: float | None = None


@dataclass(frozen=True)
class RoomGoalDecision:
    """Decision returned by `RumiRoomNavGuardState.request_room()`."""

    accepted: bool
    seq: int
    target: RoomTarget | None = None
    cancel_previous: bool = False
    reason: str = 'ok'


@dataclass(frozen=True)
class StopDecision:
    """Decision returned by `RumiRoomNavGuardState.request_stop()`."""

    seq: int
    had_active_goal: bool
    publish_zero: bool
    reason: str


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
    """Pure-Python deterministic state machine for scoped room goals.

    Separated from rclpy so room validation, fail-closed charging checks,
    single-goal replace/cancel semantics, and `/rumi/nav_status` payloads are
    thoroughly unit-tested without moving hardware.
    """

    def __init__(
        self,
        *,
        rooms: dict[str, RoomTarget],
        aliases: dict[str, str] | None = None,
        battery_stale_sec: float = DEFAULT_BATTERY_STALE_SEC,
        status_stale_sec: float = DEFAULT_STATUS_STALE_SEC,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self.rooms = dict(rooms)
        self.aliases = dict(aliases or {})
        self.battery_stale_sec = float(battery_stale_sec)
        self.status_stale_sec = float(status_stale_sec)
        self._clock = clock

        self.state: str = 'idle'
        self.room: str | None = None
        self.reason: str = 'ready'
        self.distance_remaining: float | None = None
        self._seq: int = 0

    @property
    def seq(self) -> int:
        return self._seq

    @property
    def is_navigating(self) -> bool:
        return self.state == 'navigating'

    def resolve_room(self, room_raw: str) -> RoomTarget | None:
        key = str(room_raw or '').strip().lower()
        if not key:
            return None
        key = self.aliases.get(key, key)
        return self.rooms.get(key)

    def request_room(self, room_raw: str, safety: SafetySnapshot) -> RoomGoalDecision:
        """Validate room + fail-closed charging guard and transition state if accepted."""
        raw_clean = str(room_raw or '').strip().lower()
        target = self.resolve_room(raw_clean)
        if target is None:
            if not self.is_navigating:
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
            if not self.is_navigating:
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

        replacing = self.is_navigating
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

    def request_stop(self) -> StopDecision:
        """Cancel any active goal and transition cleanly."""
        had_active = self.is_navigating
        self._seq += 1
        if had_active:
            self.state = 'cancelled'
            self.reason = 'cancelled_by_stop'
            self.distance_remaining = None
            return StopDecision(
                seq=self._seq,
                had_active_goal=True,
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
            publish_zero=True,
            reason='stopped_idle',
        )

    def on_nav2_unavailable(self, seq: int) -> bool:
        if seq != self._seq:
            return False
        self.state = 'failed'
        self.reason = 'nav2_unavailable'
        self.distance_remaining = None
        return True

    def on_goal_rejected(self, seq: int) -> bool:
        if seq != self._seq:
            return False
        self.state = 'failed'
        self.reason = 'goal_rejected'
        self.distance_remaining = None
        return True

    def on_feedback(self, seq: int, distance_remaining: float | None) -> bool:
        if seq != self._seq or self.state != 'navigating':
            return False
        if distance_remaining is not None and math.isfinite(distance_remaining):
            self.distance_remaining = round(float(distance_remaining), 3)
        return True

    def on_result(self, seq: int, outcome: str) -> bool:
        """Record terminal Nav2 outcome ('succeeded' | 'canceled' | 'aborted' | 'failed')."""
        if seq != self._seq:
            return False
        norm = str(outcome or '').strip().lower()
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
        return True

    def build_status_payload(self, safety: SafetySnapshot) -> dict[str, Any]:
        allowed, _ = check_charging_safety(
            safety,
            battery_stale_sec=self.battery_stale_sec,
            status_stale_sec=self.status_stale_sec,
        )
        return {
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
        }


def main(args=None) -> None:
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import NavigateToPose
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

            rooms_yaml = str(self.get_parameter('rooms_yaml').value)
            self.api_status_url = str(self.get_parameter('api_status_url').value).strip()
            self.battery_stale_sec = float(self.get_parameter('battery_stale_sec').value)
            self.status_stale_sec = float(self.get_parameter('status_stale_sec').value)
            heartbeat_sec = max(0.5, float(self.get_parameter('status_heartbeat_sec').value))

            _, rooms, aliases = load_rooms_config(rooms_yaml)
            self.state = RumiRoomNavGuardState(
                rooms=rooms,
                aliases=aliases,
                battery_stale_sec=self.battery_stale_sec,
                status_stale_sec=self.status_stale_sec,
            )

            self._lock = threading.RLock()
            self._active_goal_handle: Any = None
            self._last_feedback_pub_at: float = 0.0

            # Direct battery subscription (second source for fail-closed checks)
            self._ros_batt_mv: int | None = None
            self._ros_batt_updated_at: float = 0.0

            # Cached read-only /api/status snapshot from localhost trackmate_api
            self._api_online: bool = False
            self._api_charging: bool | None = None
            self._api_batt_mv: int | None = None
            self._api_batt_pct: int | None = None
            self._api_batt_stale: bool = True
            self._api_updated_at: float = 0.0

            status_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.status_pub = self.create_publisher(String, NAV_STATUS_TOPIC, status_qos)
            self.cmd_vel_pub = self.create_publisher(Twist, STOP_CMD_VEL_TOPIC, 10)
            self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

            self.create_subscription(String, GO_ROOM_TOPIC, self._on_go_room, 10)
            self.create_subscription(String, STOP_TOPIC, self._on_stop, 10)
            self.create_subscription(UInt16, '/ros_robot_controller/battery', self._on_battery, 10)

            self.create_timer(heartbeat_sec, self._on_heartbeat)
            self._refresh_api_status(timeout_sec=0.8)
            self._publish_status()

            self.get_logger().info(
                f'rumi_room_nav_guard active ({GO_ROOM_TOPIC}, {STOP_TOPIC} -> {NAV_STATUS_TOPIC}, '
                f'{len(rooms)} rooms loaded: {sorted(rooms.keys())})'
            )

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
                    self._api_updated_at = now
            except Exception:
                # Fail-closed: leave _api_updated_at stale so check_charging_safety denies movement.
                pass

        def _current_safety_snapshot(self) -> SafetySnapshot:
            now = time.monotonic()
            with self._lock:
                status_known = self._api_updated_at > 0.0 and self._api_online
                status_age = (now - self._api_updated_at) if self._api_updated_at > 0.0 else None

                # Prefer freshest voltage between direct ROS topic and /api/status,
                # and conservatively take the higher voltage if both are fresh (CV rail safety).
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

                # Fail-closed: battery is stale unless BOTH API and direct ROS topic agree it's fresh
                # (or API is fresh when ROS topic hasn't published yet? Require direct topic too once running).
                batt_stale = bool(self._api_batt_stale or not ros_fresh)

                return SafetySnapshot(
                    status_known=status_known,
                    charging=self._api_charging,
                    battery_mv=batt_mv,
                    battery_pct=self._api_batt_pct,
                    battery_stale=batt_stale,
                    battery_age_sec=batt_age,
                    status_age_sec=status_age,
                )

        def _publish_status(self) -> None:
            safety = self._current_safety_snapshot()
            with self._lock:
                payload = self.state.build_status_payload(safety)
            msg = String()
            msg.data = json.dumps(payload, separators=(',', ':'))
            self.status_pub.publish(msg)

        def _on_heartbeat(self) -> None:
            self._refresh_api_status(timeout_sec=0.5)
            self._publish_status()

        def _cancel_active_goal_locked(self) -> None:
            if self._active_goal_handle is not None:
                try:
                    self._active_goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._active_goal_handle = None

        def _on_go_room(self, msg: String) -> None:
            room_raw = msg.data
            # Always pull a fresh charging/battery snapshot right before allowing motion.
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

                if decision.cancel_previous:
                    self.get_logger().info(
                        f"Replacing active goal with '{decision.target.name}' [seq={decision.seq}]"
                    )
                    self._cancel_active_goal_locked()

                seq = decision.seq
                target = decision.target

            if not self.nav_client.server_is_ready():
                if not self.nav_client.wait_for_server(timeout_sec=1.5):
                    self.get_logger().error('Nav2 /navigate_to_pose action server not ready')
                    with self._lock:
                        self.state.on_nav2_unavailable(seq)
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

        def _on_stop(self, _msg: String) -> None:
            with self._lock:
                decision = self.state.request_stop()
                self._cancel_active_goal_locked()
            if decision.publish_zero:
                zero = Twist()
                self.cmd_vel_pub.publish(zero)
            self.get_logger().warning(
                f"Received {STOP_TOPIC} (had_active_goal={decision.had_active_goal}, reason={decision.reason})"
            )
            self._publish_status()

        def _on_goal_response(self, future: Any, room_name: str, seq: int) -> None:
            try:
                goal_handle = future.result()
            except Exception as exc:
                self.get_logger().error(f"Rumi goal dispatch error for '{room_name}': {exc}")
                with self._lock:
                    if self.state.on_goal_rejected(seq):
                        self._publish_status()
                return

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
                    if self.state.on_goal_rejected(seq):
                        self._publish_status()
                    return
                self._active_goal_handle = goal_handle

            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda fut, r=room_name, s=seq: self._on_nav_result(fut, r, s)
            )

        def _on_nav_feedback(self, feedback_msg: Any, seq: int) -> None:
            dist = getattr(feedback_msg.feedback, 'distance_remaining', None)
            now = time.monotonic()
            should_pub = False
            with self._lock:
                if self.state.on_feedback(seq, dist):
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

            with self._lock:
                if seq != self.state.seq:
                    return
                self._active_goal_handle = None
                self.state.on_result(seq, outcome)

            self.get_logger().info(f"Rumi goal '{room_name}' finished: {outcome}")
            self._publish_status()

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
            node.cmd_vel_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
