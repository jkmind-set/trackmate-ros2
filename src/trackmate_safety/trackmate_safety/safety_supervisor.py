#!/usr/bin/env python3
"""Pi 5 Safety Supervisor ROS 2 node (Humble <-> Jazzy compatible).

Publishes /trackmate/safety_lease at 10 Hz (Best-Effort, Volatile, depth=1).
Subscribes /trackmate/arm_status (500 ms timeout -> UNKNOWN), /cmd_vel, and battery.
Serves /trackmate/request_mode (ALWAYS rejects overrides and torque_off).
Listens on chmod 0600 local Unix domain socket for authenticated overrides from trackmate_api.
"""

from __future__ import annotations

import signal
import sys
from typing import Any

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt16
from trackmate_safety_msgs.msg import ArmStatus, SafetyLease
from trackmate_safety_msgs.srv import RequestMode

from trackmate_safety.safety_core import (
    DEFAULT_ARM_TIMEOUT_MS,
    DEFAULT_AUDIT_LOG,
    DEFAULT_LEASE_TTL_MS,
    DEFAULT_OVERRIDE_SOCK,
    DEFAULT_STATE_DIR,
    DEFAULT_STOW_TOL_RAD,
    DEFAULT_VEL_SETTLE_MS,
    OverrideSocketServer,
    SafetySupervisorCore,
    check_state_dir_persistence,
)

LEASE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class SafetySupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__('safety_supervisor')
        self.declare_parameter('state_dir', DEFAULT_STATE_DIR)
        self.declare_parameter('override_socket_path', DEFAULT_OVERRIDE_SOCK)
        self.declare_parameter('audit_log_path', DEFAULT_AUDIT_LOG)
        self.declare_parameter('stow_joint_tol_rad', DEFAULT_STOW_TOL_RAD)
        self.declare_parameter('lease_ttl_ms', DEFAULT_LEASE_TTL_MS)
        self.declare_parameter('arm_timeout_ms', DEFAULT_ARM_TIMEOUT_MS)
        self.declare_parameter('vel_settle_ms', DEFAULT_VEL_SETTLE_MS)

        sock_path = str(self.get_parameter('override_socket_path').value).strip() or DEFAULT_OVERRIDE_SOCK
        audit_path = str(self.get_parameter('audit_log_path').value).strip() or DEFAULT_AUDIT_LOG

        check = check_state_dir_persistence(audit_path)
        if not check.exists or not check.writable:
            self.get_logger().error(f'Safety state dir check FAILED: {check.warning}')
        elif not check.persistent:
            self.get_logger().warn(f'Safety state dir persistence WARN: {check.warning}')
        else:
            self.get_logger().info(
                f'Safety state dir OK ({check.fstype} @ {check.mountpoint}): {audit_path}'
            )

        self.core = SafetySupervisorCore(
            audit_log_path=audit_path,
            stow_joint_tol_rad=float(self.get_parameter('stow_joint_tol_rad').value),
            lease_ttl_ms=int(self.get_parameter('lease_ttl_ms').value),
            arm_timeout_ms=int(self.get_parameter('arm_timeout_ms').value),
            vel_settle_ms=int(self.get_parameter('vel_settle_ms').value),
        )

        self._override_server = OverrideSocketServer(sock_path, self._handle_socket_override)

        self.lease_pub = self.create_publisher(SafetyLease, '/trackmate/safety_lease', LEASE_QOS)
        self.create_subscription(ArmStatus, '/trackmate/arm_status', self._arm_status_cb, 10)
        self.create_subscription(Twist, 'cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(UInt16, '/ros_robot_controller/battery', self._battery_cb, 10)
        self.create_service(RequestMode, '/trackmate/request_mode', self._request_mode_cb)
        self.create_timer(0.1, self._publish_lease)

        self.get_logger().info(
            f'SafetySupervisor active (boot_id={self.core.boot_id}, sock={sock_path}, ttl={self.core.lease_ttl_ms}ms)'
        )

    def _arm_status_cb(self, msg: ArmStatus) -> None:
        self.core.update_arm_status(
            arm_state=int(msg.arm_state),
            gripper_empty=bool(msg.gripper_empty),
            joint_positions=list(msg.joint_positions),
            fault_code=int(msg.fault_code),
            fault_reason=str(msg.fault_reason),
            carry_ready=bool(msg.carry_ready),
            drop_detected=bool(msg.drop_detected),
        )

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.core.update_velocity(float(msg.linear.x), float(msg.angular.z))

    def _battery_cb(self, msg: UInt16) -> None:
        mv = int(msg.data)
        self.core.update_battery(battery_mv=mv, charging=False)

    def _request_mode_cb(self, req: RequestMode.Request, resp: RequestMode.Response) -> RequestMode.Response:
        dec = self.core.handle_ros_request_mode(
            int(req.requested_mode),
            override_type=str(req.override_type),
            override_reason=str(req.override_reason),
            torque_off=bool(req.torque_off),
        )
        resp.accepted = bool(dec.accepted)
        resp.active_mode = int(dec.active_mode)
        resp.reason = str(dec.reason)
        return resp

    def _handle_socket_override(self, req: dict[str, Any]) -> dict[str, Any]:
        dec = self.core.handle_authenticated_override(
            requested_mode=int(req.get('requested_mode', 0)),
            override_type=str(req.get('override_type') or ''),
            override_reason=str(req.get('override_reason') or ''),
            torque_off=bool(req.get('torque_off', False)),
            caller=str(req.get('caller') or 'trackmate_api'),
        )
        out = dec.to_dict()
        out['status_code'] = dec.status_code
        return out

    def _publish_lease(self) -> None:
        data = self.core.build_lease()
        msg = SafetyLease()
        msg.boot_id = data['boot_id']
        msg.seq = int(data['seq'])
        msg.mono_ns = int(data['mono_ns'])
        msg.mode = int(data['mode'])
        msg.arm_permitted = bool(data['arm_permitted'])
        msg.estop_active = bool(data['estop_active'])
        msg.estop_torque_off = bool(data['estop_torque_off'])
        msg.lease_ttl_ms = int(data['lease_ttl_ms'])
        msg.carry_mode = bool(data.get('carry_mode', False))
        self.lease_pub.publish(msg)

    def destroy_node(self) -> bool:
        try:
            self._override_server.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = SafetySupervisorNode()
    except RuntimeError as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(1)

    def _sigterm_handler(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _sigterm_handler)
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
