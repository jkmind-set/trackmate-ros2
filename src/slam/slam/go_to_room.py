#!/usr/bin/env python3
# encoding: utf-8
"""
Send TrackMate to a named room from house_rooms.yaml using Nav2 NavigateToPose.

Usage:
  ros2 run slam go_to_room kitchen
  ros2 run slam go_to_room --list
"""
import argparse
import math
import os
import sys
import time
import yaml

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


DEFAULT_ROOMS_YAML = '/home/ubuntu/ros2_ws/src/slam/maps/house_rooms.yaml'


class GoToRoomNode(Node):
    def __init__(self):
        super().__init__('go_to_room')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._last_fb_log = 0.0

    def navigate(self, room_name: str, x: float, y: float, yaw: float, frame_id: str, timeout_sec: float) -> bool:
        self.get_logger().info('Waiting for Nav2 /navigate_to_pose action server...')
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 /navigate_to_pose action server is not available. Is SLAM or Nav2 running?')
            return False

        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal.pose = pose

        self.get_logger().info(f"Sending TrackMate to '{room_name}' -> ({x:.2f}, {y:.2f}, yaw={yaw:.2f}) in '{frame_id}'")
        send_future = self.client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        if not send_future.done():
            self.get_logger().error('Timed out waiting for goal acceptance.')
            return False

        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"Goal for '{room_name}' was rejected by Nav2.")
            return False

        self.get_logger().info(f"Goal accepted! Navigating to '{room_name}'...")
        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            if time.monotonic() > deadline:
                self.get_logger().warn(f"Navigation to '{room_name}' timed out after {timeout_sec:.0f}s; canceling goal.")
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
                return False

        result = result_future.result()
        status = result.status if result else GoalStatus.STATUS_UNKNOWN
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Arrived at '{room_name}'!")
            return True
        self.get_logger().error(f"Navigation to '{room_name}' ended with status={status}.")
        return False

    def _feedback_cb(self, feedback_msg):
        now = time.monotonic()
        if now - self._last_fb_log >= 2.0:
            self._last_fb_log = now
            fb = feedback_msg.feedback
            pos = fb.current_pose.pose.position
            self.get_logger().info(
                f"Progress: pos=({pos.x:.2f}, {pos.y:.2f}) | remaining={fb.distance_remaining:.2f}m | recoveries={fb.number_of_recoveries}"
            )


def load_rooms(yaml_path: str):
    if not os.path.isfile(yaml_path):
        raise FileNotFoundError(f'Rooms YAML not found: {yaml_path}')
    with open(yaml_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return data.get('frame_id', 'map'), data.get('rooms', {}), data.get('aliases', {})


def main(argv=None):
    parser = argparse.ArgumentParser(description='Navigate TrackMate to a named room.')
    parser.add_argument('room', nargs='?', help='Target room name (e.g., kitchen, study, hallway)')
    parser.add_argument('--list', action='store_true', help='List all configured rooms')
    parser.add_argument('--file', default=DEFAULT_ROOMS_YAML, help='Path to rooms YAML file')
    parser.add_argument('--timeout', type=float, default=150.0, help='Navigation timeout in seconds')
    args, _ = parser.parse_known_args(argv)

    frame_id, rooms, aliases = load_rooms(args.file)

    if args.list or not args.room:
        print(f"Configured rooms ({args.file}):")
        for name, cfg in rooms.items():
            desc = cfg.get('description', '')
            print(f"  - {name:10s} ({cfg['x']:+5.2f}, {cfg['y']:+5.2f})  {desc}")
        if aliases:
            alias_str = ', '.join(f'{k}->{v}' for k, v in aliases.items())
            print(f"Aliases: {alias_str}")
        return 0

    key = args.room.strip().lower()
    key = aliases.get(key, key)
    if key not in rooms:
        valid = ', '.join(sorted(rooms.keys()))
        print(f"Unknown room '{args.room}'. Available rooms: {valid}", file=sys.stderr)
        return 2

    target = rooms[key]
    rclpy.init()
    node = GoToRoomNode()
    try:
        ok = node.navigate(
            room_name=key,
            x=target['x'],
            y=target['y'],
            yaw=target.get('yaw', 0.0),
            frame_id=frame_id,
            timeout_sec=args.timeout,
        )
        return 0 if ok else 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
