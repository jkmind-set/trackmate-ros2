"""ROS 2 cmd_vel dead-man's-switch watchdog for TrackMate.

Monitors all chassis velocity command topics (`cmd_vel`, `/controller/cmd_vel`,
and `/app/cmd_vel`) and publishes zero `Twist` to both `cmd_vel` and
`/controller/cmd_vel` if no fresh velocity command arrives within `timeout_sec`
(default 0.5 s).

Prevents runaway tank movement when a remote teleop client (e.g., over Tailscale,
Wi-Fi, or voice) drops mid-drive, while staying completely transparent to Nav2's
20 Hz velocity_smoother stream and avoiding zero-publish feedback loops.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable

DEFAULT_TIMEOUT_SEC = 0.5
DEFAULT_CHECK_HZ = 20.0
DEFAULT_ZERO_BURST_COUNT = 2
ZERO_EPSILON = 1e-4


def is_nonzero_twist_values(
    lx: float = 0.0,
    ly: float = 0.0,
    lz: float = 0.0,
    ax: float = 0.0,
    ay: float = 0.0,
    az: float = 0.0,
    eps: float = ZERO_EPSILON,
) -> bool:
    """Return True if any linear or angular velocity component exceeds `eps`."""
    return (
        abs(lx) > eps
        or abs(ly) > eps
        or abs(lz) > eps
        or abs(ax) > eps
        or abs(ay) > eps
        or abs(az) > eps
    )


@dataclass
class WatchdogSnapshot:
    active: bool
    last_topic: str
    last_vx: float
    last_wz: float
    elapsed_sec: float | None
    trip_count: int


class CmdVelWatchdogState:
    """Pure-Python deterministic state machine for the cmd_vel dead-man watchdog.

    Separated from rclpy so every timing and edge-case transition is unit-tested
    without requiring a running ROS 2 graph.
    """

    def __init__(
        self,
        *,
        timeout_sec: float = DEFAULT_TIMEOUT_SEC,
        zero_burst_count: int = DEFAULT_ZERO_BURST_COUNT,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.timeout_sec = max(0.05, float(timeout_sec))
        self.zero_burst_count = max(1, int(zero_burst_count))
        self._clock = clock

        self._armed: bool = False
        self._last_cmd_time: float | None = None
        self._last_topic: str = ''
        self._last_vx: float = 0.0
        self._last_wz: float = 0.0
        self._pending_zero_bursts: int = 0
        self._trip_count: int = 0

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def trip_count(self) -> int:
        return self._trip_count

    def on_twist(
        self,
        *,
        topic: str,
        lx: float = 0.0,
        ly: float = 0.0,
        lz: float = 0.0,
        ax: float = 0.0,
        ay: float = 0.0,
        az: float = 0.0,
    ) -> None:
        """Record an incoming Twist sample from any monitored velocity topic."""
        now = self._clock()
        if is_nonzero_twist_values(lx, ly, lz, ax, ay, az):
            self._armed = True
            self._last_cmd_time = now
            self._last_topic = topic
            self._last_vx = float(lx)
            self._last_wz = float(az)
            self._pending_zero_bursts = 0
        else:
            # Explicit zero velocity disarms the watchdog (and prevents self-echo loops).
            self._armed = False
            self._last_cmd_time = None
            self._last_vx = 0.0
            self._last_wz = 0.0

    def tick(self) -> tuple[bool, str]:
        """Advance watchdog by one timer tick.

        Returns `(should_publish_zero, reason)`:
          - `(True, 'timeout')` on the initial watchdog trip (after `timeout_sec` silence)
          - `(True, 'burst')` for any follow-up confirmation zero frame(s)
          - `(False, '')` when idle or receiving fresh commands within `timeout_sec`
        """
        if self._pending_zero_bursts > 0:
            self._pending_zero_bursts -= 1
            return True, 'burst'

        if not self._armed or self._last_cmd_time is None:
            return False, ''

        elapsed = self._clock() - self._last_cmd_time
        if elapsed < self.timeout_sec:
            return False, ''

        # Watchdog tripped: disarm and schedule zero velocity publication!
        self._armed = False
        self._last_cmd_time = None
        self._trip_count += 1
        self._pending_zero_bursts = self.zero_burst_count - 1
        return True, 'timeout'

    def snapshot(self) -> WatchdogSnapshot:
        elapsed = (
            round(self._clock() - self._last_cmd_time, 3)
            if self._armed and self._last_cmd_time is not None
            else None
        )
        return WatchdogSnapshot(
            active=self._armed,
            last_topic=self._last_topic,
            last_vx=self._last_vx,
            last_wz=self._last_wz,
            elapsed_sec=elapsed,
            trip_count=self._trip_count,
        )


def main(args=None) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node

    class CmdVelWatchdogNode(Node):
        def __init__(self) -> None:
            super().__init__('cmd_vel_watchdog')
            self.declare_parameter('timeout_sec', DEFAULT_TIMEOUT_SEC)
            self.declare_parameter('check_hz', DEFAULT_CHECK_HZ)
            self.declare_parameter('zero_burst_count', DEFAULT_ZERO_BURST_COUNT)

            timeout_sec = float(self.get_parameter('timeout_sec').value)
            check_hz = max(5.0, float(self.get_parameter('check_hz').value))
            zero_burst_count = int(self.get_parameter('zero_burst_count').value)

            self.state = CmdVelWatchdogState(
                timeout_sec=timeout_sec,
                zero_burst_count=zero_burst_count,
            )

            self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
            self.ctrl_cmd_vel_pub = self.create_publisher(Twist, '/controller/cmd_vel', 10)

            self.create_subscription(
                Twist, 'cmd_vel', lambda msg: self._handle_twist('cmd_vel', msg), 10
            )
            self.create_subscription(
                Twist,
                '/controller/cmd_vel',
                lambda msg: self._handle_twist('/controller/cmd_vel', msg),
                10,
            )
            self.create_subscription(
                Twist,
                '/app/cmd_vel',
                lambda msg: self._handle_twist('/app/cmd_vel', msg),
                10,
            )

            self.create_timer(1.0 / check_hz, self._on_timer)
            self.get_logger().info(
                f'cmd_vel_watchdog active (timeout={timeout_sec:.2f}s, check={check_hz:.0f}Hz, '
                f'burst={zero_burst_count}, topics=[cmd_vel, /controller/cmd_vel, /app/cmd_vel])'
            )

        def _handle_twist(self, topic: str, msg: Twist) -> None:
            self.state.on_twist(
                topic=topic,
                lx=msg.linear.x,
                ly=msg.linear.y,
                lz=msg.linear.z,
                ax=msg.angular.x,
                ay=msg.angular.y,
                az=msg.angular.z,
            )

        def _on_timer(self) -> None:
            snap_before = self.state.snapshot()
            should_zero, reason = self.state.tick()
            if not should_zero:
                return
            zero = Twist()
            self.cmd_vel_pub.publish(zero)
            self.ctrl_cmd_vel_pub.publish(zero)
            if reason == 'timeout':
                self.get_logger().warning(
                    f'No fresh cmd_vel for {snap_before.elapsed_sec or self.state.timeout_sec:.2f}s '
                    f'(last: vx={snap_before.last_vx:.2f}, wz={snap_before.last_wz:.2f} on {snap_before.last_topic}) '
                    f'— zeroed velocity (trip #{self.state.trip_count})'
                )

    rclpy.init(args=args)
    node = CmdVelWatchdogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Safety stop on node shutdown too
        try:
            zero = Twist()
            node.cmd_vel_pub.publish(zero)
            node.ctrl_cmd_vel_pub.publish(zero)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
