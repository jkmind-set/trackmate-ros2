#!/usr/bin/env python3
"""Jetson Mock Arm ROS 2 node (Humble <-> Jazzy compatible).

Publishes /trackmate/arm_status at 10 Hz.
Subscribes /trackmate/safety_lease (Best-Effort, Volatile, Keep Last depth=1).
Enforces boot_id + monotonic seq anti-replay and local CLOCK_MONOTONIC 300 ms lease timeout -> HOLD.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from trackmate_safety_msgs.msg import ArmStatus, SafetyLease

from trackmate_safety.safety_core import (
    DEFAULT_LEASE_TTL_MS,
    DEFAULT_STOW_TOL_RAD,
    MockArmCore,
)

LEASE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class MockArmNode(Node):
    def __init__(self) -> None:
        super().__init__('mock_arm_node')
        self.declare_parameter('stow_joint_tol_rad', DEFAULT_STOW_TOL_RAD)
        self.declare_parameter('lease_ttl_ms', DEFAULT_LEASE_TTL_MS)

        self.core = MockArmCore(
            stow_joint_tol_rad=float(self.get_parameter('stow_joint_tol_rad').value),
            lease_ttl_ms=int(self.get_parameter('lease_ttl_ms').value),
        )

        self.status_pub = self.create_publisher(ArmStatus, '/trackmate/arm_status', 10)
        self.create_subscription(SafetyLease, '/trackmate/safety_lease', self._lease_cb, LEASE_QOS)
        self.create_timer(0.1, self._publish_status)
        self.create_timer(0.05, self._timeout_tick)

        self.get_logger().info(
            f'MockArmNode active (lease_ttl_ms={self.core.lease_ttl_ms}, stow_tol={self.core.stow_joint_tol_rad}rad)'
        )

    def _lease_cb(self, msg: SafetyLease) -> None:
        ok, reason = self.core.on_lease(
            boot_id=str(msg.boot_id),
            seq=int(msg.seq),
            mono_ns=int(msg.mono_ns),
            mode=int(msg.mode),
            arm_permitted=bool(msg.arm_permitted),
            estop_active=bool(msg.estop_active),
            estop_torque_off=bool(msg.estop_torque_off),
            lease_ttl_ms=int(msg.lease_ttl_ms),
            carry_mode=bool(msg.carry_mode),
        )
        if not ok:
            self.get_logger().warn(f'Rejected SafetyLease: {reason}')

    def _timeout_tick(self) -> None:
        self.core.tick()

    def _publish_status(self) -> None:
        data = self.core.build_status()
        msg = ArmStatus()
        msg.seq = int(data['seq'])
        msg.mono_ns = int(data['mono_ns'])
        msg.arm_state = int(data['arm_state'])
        msg.gripper_empty = bool(data['gripper_empty'])
        msg.estop_latched = bool(data['estop_latched'])
        msg.joint_positions = [float(x) for x in data['joint_positions']]
        msg.fault_code = int(data['fault_code'])
        msg.fault_reason = str(data['fault_reason'])
        msg.carry_ready = bool(data.get('carry_ready', False))
        msg.drop_detected = bool(data.get('drop_detected', False))
        self.status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockArmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
