"""Clamped, rate-limited, dead-man-guarded cmd_vel proxy for Rumi driving.

Subscribes ONLY to `/rumi/cmd_vel` (`geometry_msgs/Twist`) and republishes
clamped velocity commands ONLY onto `cmd_vel` — the sole velocity path into
`odom_publisher_node` (`app_cmd_vel_callback`) that applies hard clamps and
the `MentorPi_Tank` proportional breakaway floor.

Never publishes to `/controller/cmd_vel`, `/app/cmd_vel`, or raw motor topics.
Runs alongside (without modifying) `cmd_vel_watchdog`, which stays active as an
independent Layer-2 dead-man switch observing `cmd_vel`.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable

INPUT_TOPIC = '/rumi/cmd_vel'
OUTPUT_TOPIC = 'cmd_vel'  # Audited clamped path (app_cmd_vel_callback) ONLY.

DEFAULT_MAX_LINEAR_X = 0.15   # m/s (tighter than Nav2's 0.35 m/s)
DEFAULT_MAX_ANGULAR_Z = 0.40  # rad/s (tighter than Nav2's 0.75 rad/s)
DEFAULT_TIMEOUT_SEC = 0.5     # Internal Layer-1 dead-man timeout
DEFAULT_MAX_RATE_HZ = 10.0    # Maximum output publish rate
DEFAULT_CHECK_HZ = 20.0       # Internal timer frequency
DEFAULT_ZERO_BURST_COUNT = 2  # Zero frames emitted on stale timeout
ZERO_EPSILON = 1e-4
_FLOAT_EPS = 1e-9


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def all_finite(*values: float) -> bool:
    return all(math.isfinite(v) for v in values)


@dataclass(frozen=True)
class GuardAction:
    """Decision returned by `RumiCmdVelGuardState.on_twist()` or `.tick()`."""

    publish: bool
    vx: float = 0.0
    wz: float = 0.0
    reason: str = 'idle'
    log_invalid: bool = False


class RumiCmdVelGuardState:
    """Pure-Python deterministic state machine for `/rumi/cmd_vel` -> `cmd_vel`.

    Separated from rclpy so clamping, NaN/inf rejection, dead-man zero bursts,
    and <=10 Hz rate limiting are unit-tested without moving hardware.
    """

    def __init__(
        self,
        *,
        max_linear_x: float = DEFAULT_MAX_LINEAR_X,
        max_angular_z: float = DEFAULT_MAX_ANGULAR_Z,
        timeout_sec: float = DEFAULT_TIMEOUT_SEC,
        max_rate_hz: float = DEFAULT_MAX_RATE_HZ,
        zero_burst_count: int = DEFAULT_ZERO_BURST_COUNT,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.max_linear_x = max(0.0, float(max_linear_x))
        self.max_angular_z = max(0.0, float(max_angular_z))
        self.timeout_sec = max(0.05, float(timeout_sec))
        self.max_rate_hz = max(1.0, float(max_rate_hz))
        self.min_period_sec = 1.0 / self.max_rate_hz
        self.zero_burst_count = max(1, int(zero_burst_count))
        self._clock = clock

        self._armed: bool = False
        self._last_rx_time: float | None = None
        self._last_pub_time: float | None = None
        self._pending_cmd: tuple[float, float] | None = None
        self._pending_zero_stop: bool = False
        self._pending_zero_bursts: int = 0
        self._invalid_logged: bool = False
        self._invalid_count: int = 0
        self._trip_count: int = 0

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def trip_count(self) -> int:
        return self._trip_count

    @property
    def invalid_count(self) -> int:
        return self._invalid_count

    def _can_publish_now(self, now: float) -> bool:
        if self._last_pub_time is None:
            return True
        return (now - self._last_pub_time) >= (self.min_period_sec - _FLOAT_EPS)

    def on_twist(
        self,
        *,
        lx: float = 0.0,
        ly: float = 0.0,
        lz: float = 0.0,
        ax: float = 0.0,
        ay: float = 0.0,
        az: float = 0.0,
    ) -> GuardAction:
        """Process one incoming Twist sample from `/rumi/cmd_vel`."""
        now = self._clock()

        # Reject NaN / +/-inf in ANY field outright -> zero velocity, log once.
        if not all_finite(lx, ly, lz, ax, ay, az):
            log_now = not self._invalid_logged
            self._invalid_logged = True
            self._invalid_count += 1
            self._armed = False
            self._last_rx_time = None
            self._pending_cmd = None
            self._pending_zero_bursts = 0
            if self._can_publish_now(now):
                self._last_pub_time = now
                self._pending_zero_stop = False
                return GuardAction(
                    publish=True,
                    vx=0.0,
                    wz=0.0,
                    reason='invalid',
                    log_invalid=log_now,
                )
            self._pending_zero_stop = True
            return GuardAction(
                publish=False,
                vx=0.0,
                wz=0.0,
                reason='invalid_rate_limited',
                log_invalid=log_now,
            )

        # Valid finite Twist: clamp linear.x and angular.z, drop ly/lz/ax/ay to 0.0.
        self._invalid_logged = False
        vx = clamp(float(lx), self.max_linear_x)
        wz = clamp(float(az), self.max_angular_z)
        nonzero = abs(vx) > ZERO_EPSILON or abs(wz) > ZERO_EPSILON

        if not nonzero:
            self._armed = False
            self._last_rx_time = None
            self._pending_cmd = None
            self._pending_zero_bursts = 0
            if self._can_publish_now(now):
                self._last_pub_time = now
                self._pending_zero_stop = False
                return GuardAction(publish=True, vx=0.0, wz=0.0, reason='zero')
            self._pending_zero_stop = True
            return GuardAction(publish=False, vx=0.0, wz=0.0, reason='zero_rate_limited')

        # Non-zero valid command: arm/refresh dead-man and respect <= max_rate_hz.
        self._armed = True
        self._last_rx_time = now
        self._pending_zero_stop = False
        self._pending_zero_bursts = 0

        if self._can_publish_now(now):
            self._last_pub_time = now
            self._pending_cmd = None
            return GuardAction(publish=True, vx=vx, wz=wz, reason='forward')

        self._pending_cmd = (vx, wz)
        return GuardAction(publish=False, vx=vx, wz=wz, reason='rate_limited')

    def tick(self) -> GuardAction:
        """Advance guard timer: enforce 0.5 s dead-man and flush deferred rate-limited outputs."""
        now = self._clock()

        # 1. Dead-man timeout takes highest priority over any deferred forward command.
        if (
            self._armed
            and self._last_rx_time is not None
            and (now - self._last_rx_time) >= (self.timeout_sec - _FLOAT_EPS)
        ):
            self._armed = False
            self._last_rx_time = None
            self._pending_cmd = None
            self._pending_zero_stop = False
            self._trip_count += 1
            self._pending_zero_bursts = self.zero_burst_count - 1
            self._last_pub_time = now
            return GuardAction(publish=True, vx=0.0, wz=0.0, reason='timeout')

        # 2. Deferred explicit-zero or invalid-rejection stop.
        if self._pending_zero_stop and self._can_publish_now(now):
            self._pending_zero_stop = False
            self._last_pub_time = now
            return GuardAction(publish=True, vx=0.0, wz=0.0, reason='zero_deferred')

        # 3. Follow-up zero burst frames after a dead-man trip (also rate-limited <= 10 Hz).
        if self._pending_zero_bursts > 0 and self._can_publish_now(now):
            self._pending_zero_bursts -= 1
            self._last_pub_time = now
            return GuardAction(publish=True, vx=0.0, wz=0.0, reason='burst')

        # 4. Deferred rate-limited forward command while still fresh.
        if self._pending_cmd is not None and self._armed and self._can_publish_now(now):
            vx, wz = self._pending_cmd
            self._pending_cmd = None
            self._last_pub_time = now
            return GuardAction(publish=True, vx=vx, wz=wz, reason='forward_deferred')

        return GuardAction(publish=False, vx=0.0, wz=0.0, reason='idle')


def build_clamped_twist(vx: float, wz: float):
    """Build a `geometry_msgs/Twist` with only linear.x and angular.z populated."""
    from geometry_msgs.msg import Twist

    msg = Twist()
    msg.linear.x = float(vx)
    msg.linear.y = 0.0
    msg.linear.z = 0.0
    msg.angular.x = 0.0
    msg.angular.y = 0.0
    msg.angular.z = float(wz)
    return msg


def main(args=None) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node

    class RumiCmdVelGuardNode(Node):
        def __init__(self) -> None:
            super().__init__('rumi_cmd_vel_guard')
            self.declare_parameter('max_linear_x', DEFAULT_MAX_LINEAR_X)
            self.declare_parameter('max_angular_z', DEFAULT_MAX_ANGULAR_Z)
            self.declare_parameter('timeout_sec', DEFAULT_TIMEOUT_SEC)
            self.declare_parameter('max_rate_hz', DEFAULT_MAX_RATE_HZ)
            self.declare_parameter('check_hz', DEFAULT_CHECK_HZ)
            self.declare_parameter('zero_burst_count', DEFAULT_ZERO_BURST_COUNT)

            max_linear_x = float(self.get_parameter('max_linear_x').value)
            max_angular_z = float(self.get_parameter('max_angular_z').value)
            timeout_sec = float(self.get_parameter('timeout_sec').value)
            max_rate_hz = float(self.get_parameter('max_rate_hz').value)
            check_hz = max(10.0, float(self.get_parameter('check_hz').value))
            zero_burst_count = int(self.get_parameter('zero_burst_count').value)

            self.state = RumiCmdVelGuardState(
                max_linear_x=max_linear_x,
                max_angular_z=max_angular_z,
                timeout_sec=timeout_sec,
                max_rate_hz=max_rate_hz,
                zero_burst_count=zero_burst_count,
            )

            self.cmd_vel_pub = self.create_publisher(Twist, OUTPUT_TOPIC, 10)
            self.create_subscription(Twist, INPUT_TOPIC, self._on_rumi_twist, 10)
            self.create_timer(1.0 / check_hz, self._on_timer)

            self.get_logger().info(
                f'rumi_cmd_vel_guard active ({INPUT_TOPIC} -> {OUTPUT_TOPIC}, '
                f'caps: vx<=±{max_linear_x:.2f} m/s, wz<=±{max_angular_z:.2f} rad/s, '
                f'timeout={timeout_sec:.2f}s, max_rate={max_rate_hz:.0f}Hz)'
            )

        def _emit(self, action: GuardAction) -> None:
            if action.log_invalid:
                self.get_logger().warning(
                    f'Rejected non-finite Twist on {INPUT_TOPIC} (NaN/inf) — published zero velocity'
                )
            if not action.publish:
                return
            self.cmd_vel_pub.publish(build_clamped_twist(action.vx, action.wz))
            if action.reason == 'timeout':
                self.get_logger().warning(
                    f'No fresh {INPUT_TOPIC} for {self.state.timeout_sec:.2f}s — '
                    f'zeroed {OUTPUT_TOPIC} (guard trip #{self.state.trip_count})'
                )

        def _on_rumi_twist(self, msg: Twist) -> None:
            action = self.state.on_twist(
                lx=msg.linear.x,
                ly=msg.linear.y,
                lz=msg.linear.z,
                ax=msg.angular.x,
                ay=msg.angular.y,
                az=msg.angular.z,
            )
            self._emit(action)

        def _on_timer(self) -> None:
            self._emit(self.state.tick())

    rclpy.init(args=args)
    node = RumiCmdVelGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Safety stop on node shutdown
        try:
            node.cmd_vel_pub.publish(build_clamped_twist(0.0, 0.0))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
