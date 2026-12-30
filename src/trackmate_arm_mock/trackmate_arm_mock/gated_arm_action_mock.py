#!/usr/bin/env python3
"""Safety-lease-gated mock DOFBOT SE arm trajectory executor node (Humble & Jazzy).

Subscribes /trackmate/safety_lease (Best-Effort, Volatile, Keep Last depth=1).
Publishes /trackmate/arm_status (10 Hz) with exact ArmStatus enum codes:
  UNKNOWN=0, STOWED=1, HOLD=2, MOVING=3, TORQUE_OFF=4, FAULT=5
Optionally exposes /arm_controller/follow_joint_trajectory when control_msgs is installed.
"""

from __future__ import annotations

import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from trackmate_safety_msgs.msg import ArmStatus, SafetyLease

from trackmate_arm_mock.gated_arm_core import GatedArmExecutorCore, TrajectoryPoint

try:
    from control_msgs.action import FollowJointTrajectory
except ImportError:  # pragma: no cover - optional on Jetson Jazzy before control_msgs install
    FollowJointTrajectory = None

LEASE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class GatedArmActionMockNode(Node):
    def __init__(self) -> None:
        super().__init__('gated_arm_action_mock')
        self.core = GatedArmExecutorCore()
        self.status_pub = self.create_publisher(ArmStatus, '/trackmate/arm_status', 10)
        self.create_subscription(SafetyLease, '/trackmate/safety_lease', self._lease_cb, LEASE_QOS)
        self.create_timer(0.05, self._step_cb)
        self.create_timer(0.10, self._publish_status_cb)

        self._action_server = None
        if FollowJointTrajectory is not None:
            self._action_server = ActionServer(
                self,
                FollowJointTrajectory,
                '/arm_controller/follow_joint_trajectory',
                execute_callback=self._execute_cb,
                goal_callback=self._goal_cb,
                cancel_callback=self._cancel_cb,
            )
            self.get_logger().info('FollowJointTrajectory mock server ready on /arm_controller/follow_joint_trajectory')
        else:
            self.get_logger().info('control_msgs not installed; running lease-gated /trackmate/arm_status mock only')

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

    def _step_cb(self) -> None:
        self.core.step()

    def _publish_status_cb(self) -> None:
        data = self.core.step()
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

    def _goal_cb(self, _goal_request) -> GoalResponse:
        ok, reason = self.core.is_lease_valid_for_motion()
        if not ok:
            self.get_logger().warn(f'Rejected FollowJointTrajectory goal: {reason}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        points = [
            TrajectoryPoint(
                positions=tuple(float(x) for x in pt.positions[:6]),
                time_from_start_sec=float(pt.time_from_start.sec) + float(pt.time_from_start.nanosec) * 1e-9,
            )
            for pt in goal_handle.request.trajectory.points
        ]
        dec = self.core.submit_trajectory(points)
        result = FollowJointTrajectory.Result()
        if not dec.accepted:
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = dec.reason
            return result

        while True:
            snap = self.core.step()
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_string = 'canceled'
                return result
            if not snap['active_trajectory']:
                if snap['last_cancel_reason']:
                    goal_handle.abort()
                    result.error_code = FollowJointTrajectory.Result.ABORTED
                    result.error_string = snap['last_cancel_reason']
                    return result
                goal_handle.succeed()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                return result
            time.sleep(0.05)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GatedArmActionMockNode()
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
