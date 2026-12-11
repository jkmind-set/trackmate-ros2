#!/usr/bin/env python3
# encoding: utf-8
"""
Autonomous 2D Frontier Explorer for TrackMate (MentorPi Tank).

Subscribes to /map from slam_toolbox, finds reachable boundaries between
known free space and unknown space (frontiers) with obstacle clearance,
and dispatches Nav2 NavigateToPose goals until the room is mapped.
"""
import math
import os
import subprocess
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        # Configurable parameters
        self.declare_parameter('auto_start', False)
        self.declare_parameter('map_name', 'room_01')
        self.declare_parameter('maps_dir', '/home/ubuntu/ros2_ws/src/slam/maps')
        self.declare_parameter('auto_save', True)
        self.declare_parameter('return_home', True)
        self.declare_parameter('min_frontier_cells', 6)
        self.declare_parameter('obstacle_clearance_m', 0.24)
        self.declare_parameter('min_goal_distance_m', 0.35)
        self.declare_parameter('blacklist_radius_m', 0.45)
        self.declare_parameter('goal_timeout_sec', 60.0)
        self.declare_parameter('size_weight', 0.04)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.active = bool(self.get_parameter('auto_start').value)
        self.map_name = str(self.get_parameter('map_name').value)
        self.maps_dir = str(self.get_parameter('maps_dir').value)
        self.auto_save = bool(self.get_parameter('auto_save').value)
        self.return_home = bool(self.get_parameter('return_home').value)
        self.min_frontier_cells = int(self.get_parameter('min_frontier_cells').value)
        self.obstacle_clearance_m = float(self.get_parameter('obstacle_clearance_m').value)
        self.min_goal_distance_m = float(self.get_parameter('min_goal_distance_m').value)
        self.blacklist_radius_m = float(self.get_parameter('blacklist_radius_m').value)
        self.goal_timeout_sec = float(self.get_parameter('goal_timeout_sec').value)
        self.size_weight = float(self.get_parameter('size_weight').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        # State
        self.latest_map = None
        self.blacklist = []          # list of (x, y)
        self.goal_handle = None
        self.current_goal = None     # (x, y)
        self.goal_sent_time = 0.0
        self.current_goal_timeout = self.goal_timeout_sec
        self.goal_in_flight = False
        self.returning_home = False
        self.no_frontier_streak = 0
        self.goals_completed = 0
        self.map_saved = False

        # TF listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Map subscriber (compatible with slam_toolbox transient_local / volatile)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        # Publishers
        self.marker_pub = self.create_publisher(MarkerArray, '/frontier_markers', 1)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.ctrl_vel_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)

        # Nav2 NavigateToPose action client
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Control services
        self.create_service(Trigger, '~/start', self.start_cb)
        self.create_service(Trigger, '~/stop', self.stop_cb)
        self.create_service(Trigger, '~/save_map', self.save_map_cb)
        self.create_service(Trigger, '~/clear_blacklist', self.clear_blacklist_cb)

        # Main exploration loop (1 Hz)
        self.timer = self.create_timer(1.0, self.control_loop)

        state_str = 'ACTIVE (auto_start=True)' if self.active else 'STANDBY (call /frontier_explorer/start to begin)'
        self.get_logger().info(f'FrontierExplorer ready — {state_str} | map_name={self.map_name}')

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def start_cb(self, _req, resp):
        self.active = True
        self.returning_home = False
        self.no_frontier_streak = 0
        self.map_saved = False
        self.get_logger().info('Autonomous frontier exploration STARTED.')
        resp.success = True
        resp.message = 'Autonomous frontier exploration started.'
        return resp

    def stop_cb(self, _req, resp):
        self.active = False
        self.returning_home = False
        self.cancel_current_goal()
        self.stop_motors()
        self.get_logger().info('Autonomous frontier exploration STOPPED.')
        resp.success = True
        resp.message = 'Exploration stopped and active goal cancelled.'
        return resp

    def save_map_cb(self, _req, resp):
        ok, msg = self.save_map_now()
        resp.success = ok
        resp.message = msg
        return resp

    def clear_blacklist_cb(self, _req, resp):
        n = len(self.blacklist)
        self.blacklist.clear()
        resp.success = True
        resp.message = f'Cleared {n} blacklisted frontier(s).'
        return resp

    # ------------------------------------------------------------------
    # Callbacks & Helpers
    # ------------------------------------------------------------------
    def map_callback(self, msg: OccupancyGrid):
        self.latest_map = msg

    def stop_motors(self):
        zero = Twist()
        self.cmd_vel_pub.publish(zero)
        self.ctrl_vel_pub.publish(zero)

    def get_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.5),
            )
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return x, y, yaw
        except Exception as exc:
            self.get_logger().warn(f'Waiting for TF {self.map_frame}->{self.base_frame}: {exc}', throttle_duration_sec=5.0)
            return None

    def is_blacklisted(self, x, y):
        r2 = self.blacklist_radius_m ** 2
        for bx, by in self.blacklist:
            if (x - bx) ** 2 + (y - by) ** 2 <= r2:
                return True
        return False

    # ------------------------------------------------------------------
    # Frontier Detection (Vectorized NumPy + 8-connected BFS clustering)
    # ------------------------------------------------------------------
    def find_frontiers(self, grid_msg: OccupancyGrid, robot_x: float, robot_y: float):
        w = grid_msg.info.width
        h = grid_msg.info.height
        res = grid_msg.info.resolution
        ox = grid_msg.info.origin.position.x
        oy = grid_msg.info.origin.position.y

        if w < 3 or h < 3:
            return []

        grid = np.asarray(grid_msg.data, dtype=np.int16).reshape((h, w))
        free = (grid == 0)
        unknown = (grid == -1)
        occupied = (grid >= 50)

        # Free cells adjacent (4-connected) to unknown cells
        adj_unknown = np.zeros_like(free, dtype=bool)
        adj_unknown[1:, :] |= unknown[:-1, :]
        adj_unknown[:-1, :] |= unknown[1:, :]
        adj_unknown[:, 1:] |= unknown[:, :-1]
        adj_unknown[:, :-1] |= unknown[:, 1:]

        frontier_mask = free & adj_unknown

        # Dilate occupied cells by obstacle_clearance_m so goals stay safely away from walls
        pad = max(1, int(math.ceil(self.obstacle_clearance_m / res)))
        blocked = np.zeros_like(occupied, dtype=bool)
        occ_y, occ_x = np.nonzero(occupied)
        for dy in range(-pad, pad + 1):
            for dx in range(-pad, pad + 1):
                if dx * dx + dy * dy <= pad * pad:
                    ny = occ_y + dy
                    nx = occ_x + dx
                    valid = (ny >= 0) & (ny < h) & (nx >= 0) & (nx < w)
                    blocked[ny[valid], nx[valid]] = True

        safe_frontier_mask = frontier_mask & (~blocked)
        ys, xs = np.nonzero(safe_frontier_mask)
        if len(xs) == 0:
            return []

        # Cluster connected safe frontier cells (8-connected)
        frontier_set = set(zip(ys.tolist(), xs.tolist()))
        visited = set()
        clusters = []

        for cell in frontier_set:
            if cell in visited:
                continue
            cluster = []
            queue = deque([cell])
            visited.add(cell)
            while queue:
                cy, cx = queue.popleft()
                cluster.append((cy, cx))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        if dy == 0 and dx == 0:
                            continue
                        nb = (cy + dy, cx + dx)
                        if nb in frontier_set and nb not in visited:
                            visited.add(nb)
                            queue.append(nb)
            if len(cluster) >= self.min_frontier_cells:
                clusters.append(cluster)

        # Convert each cluster into a candidate (score, x, y, size, dist)
        candidates = []
        for cluster in clusters:
            arr = np.asarray(cluster, dtype=np.float64)
            mean_y, mean_x = arr.mean(axis=0)
            # Pick the cluster cell closest to its geometric centroid so goal is guaranteed free & obstacle-cleared
            d2 = (arr[:, 0] - mean_y) ** 2 + (arr[:, 1] - mean_x) ** 2
            best_y, best_x = cluster[int(np.argmin(d2))]
            wx = ox + (best_x + 0.5) * res
            wy = oy + (best_y + 0.5) * res

            dist = math.hypot(wx - robot_x, wy - robot_y)
            if dist < self.min_goal_distance_m:
                continue
            if self.is_blacklisted(wx, wy):
                continue

            score = dist - self.size_weight * len(cluster)
            candidates.append((score, wx, wy, len(cluster), dist))

        candidates.sort(key=lambda item: item[0])
        return candidates

    def publish_markers(self, candidates, active_goal=None):
        markers = MarkerArray()
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        markers.markers.append(clear_m)

        now = self.get_clock().now().to_msg()
        for idx, (_score, wx, wy, size, _dist) in enumerate(candidates[:30]):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now
            m.ns = 'frontiers'
            m.id = idx + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = wx
            m.pose.position.y = wy
            m.pose.position.z = 0.08
            m.pose.orientation.w = 1.0
            scale = min(0.28, 0.10 + size * 0.005)
            m.scale.x = scale
            m.scale.y = scale
            m.scale.z = scale
            m.color.r = 0.0
            m.color.g = 0.8
            m.color.b = 1.0
            m.color.a = 0.75
            markers.markers.append(m)

        if active_goal is not None:
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now
            m.ns = 'active_goal'
            m.id = 999
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = active_goal[0]
            m.pose.position.y = active_goal[1]
            m.pose.position.z = 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = 0.22
            m.scale.y = 0.22
            m.scale.z = 0.30
            m.color.r = 0.1
            m.color.g = 1.0
            m.color.b = 0.2
            m.color.a = 0.9
            markers.markers.append(m)

        self.marker_pub.publish(markers)

    # ------------------------------------------------------------------
    # Nav2 Goal Execution
    # ------------------------------------------------------------------
    def send_nav_goal(self, gx: float, gy: float, rx: float, ry: float, label: str = 'frontier'):
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('Nav2 navigate_to_pose action server not ready yet...', throttle_duration_sec=5.0)
            return False

        yaw = math.atan2(gy - ry, gx - rx)
        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(gx)
        pose.pose.position.y = float(gy)
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal_msg.pose = pose

        self.current_goal = (gx, gy)
        self.goal_sent_time = time.monotonic()
        dist = math.hypot(gx - rx, gy - ry)
        self.current_goal_timeout = min(180.0, max(self.goal_timeout_sec, dist / 0.08 + 20.0))
        self.goal_in_flight = True

        self.get_logger().info(
            f'Dispatching Nav2 {label} goal -> ({gx:.2f}, {gy:.2f}) [timeout={self.current_goal_timeout:.0f}s]'
        )
        send_future = self.nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._goal_response_cb)
        return True

    def _goal_response_cb(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Failed to send Nav2 goal: {exc}')
            self.goal_in_flight = False
            return

        if not handle.accepted:
            self.get_logger().warn(f'Nav2 rejected goal {self.current_goal}; blacklisting.')
            if self.current_goal is not None and not self.returning_home:
                self.blacklist.append(self.current_goal)
            self.goal_in_flight = False
            self.goal_handle = None
            return

        self.goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future):
        try:
            res = future.result()
            status = res.status
        except Exception as exc:
            self.get_logger().error(f'Nav2 result error: {exc}')
            status = GoalStatus.STATUS_ABORTED

        goal = self.current_goal
        self.goal_in_flight = False
        self.goal_handle = None
        self.current_goal = None

        if self.returning_home:
            self.returning_home = False
            self.active = False
            self.get_logger().info(f'Return-to-home finished (status={status}). Exploration complete!')
            if self.auto_save and not self.map_saved:
                self.save_map_now()
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.goals_completed += 1
            self.get_logger().info(f'Reached frontier {goal} (total reached: {self.goals_completed}).')
            if self.auto_save and self.goals_completed % 5 == 0:
                self.save_map_now()
                self.map_saved = False  # allow final map save after exploration completes
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info(f'Frontier goal {goal} canceled.')
        else:
            self.get_logger().warn(f'Nav2 failed on frontier {goal} (status={status}); blacklisting.')
            if goal is not None:
                self.blacklist.append(goal)

    def cancel_current_goal(self):
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
        self.goal_handle = None
        self.goal_in_flight = False
        self.current_goal = None

    def save_map_now(self):
        os.makedirs(self.maps_dir, exist_ok=True)
        out_prefix = os.path.join(self.maps_dir, self.map_name)
        cmd = [
            'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
            '-f', out_prefix,
            '--ros-args',
            '-p', 'map_subscribe_transient_local:=true',
            '-p', 'save_map_timeout:=10.0',
        ]
        self.get_logger().info(f'Saving map to {out_prefix}.pgm / .yaml ...')
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
            if proc.returncode == 0:
                self.map_saved = True
                msg = f'Saved map to {out_prefix}.pgm and {out_prefix}.yaml'
                self.get_logger().info(msg)
                return True, msg
            err = (proc.stderr or proc.stdout).strip()
            self.get_logger().error(f'map_saver_cli failed: {err}')
            return False, f'map_saver_cli failed: {err}'
        except Exception as exc:
            self.get_logger().error(f'map_saver_cli exception: {exc}')
            return False, str(exc)

    # ------------------------------------------------------------------
    # Main Exploration Loop
    # ------------------------------------------------------------------
    def control_loop(self):
        if self.latest_map is None:
            return

        pose = self.get_robot_pose()
        if pose is None:
            return
        rx, ry, _ryaw = pose

        candidates = self.find_frontiers(self.latest_map, rx, ry)
        self.publish_markers(candidates, self.current_goal)

        if not self.active:
            return

        if self.goal_in_flight:
            elapsed = time.monotonic() - self.goal_sent_time
            if elapsed > self.current_goal_timeout:
                self.get_logger().warn(f'Goal {self.current_goal} timed out after {elapsed:.0f}s; blacklisting.')
                if self.current_goal is not None and not self.returning_home:
                    self.blacklist.append(self.current_goal)
                self.cancel_current_goal()
            return

        if not candidates:
            self.no_frontier_streak += 1
            self.get_logger().info(
                f'No reachable frontiers found (check {self.no_frontier_streak}/3).',
                throttle_duration_sec=2.0,
            )
            if self.no_frontier_streak >= 3:
                if self.auto_save and not self.map_saved:
                    self.save_map_now()
                if self.return_home and math.hypot(rx, ry) > 0.4:
                    self.returning_home = True
                    self.get_logger().info('Exploration finished! Returning to start pose (0, 0)...')
                    self.send_nav_goal(0.0, 0.0, rx, ry, label='return_home')
                else:
                    self.active = False
                    self.stop_motors()
                    self.get_logger().info('Autonomous room exploration COMPLETE!')
            return

        self.no_frontier_streak = 0
        _score, gx, gy, size, dist = candidates[0]
        self.get_logger().info(
            f'Found {len(candidates)} frontier(s); selecting best ({gx:.2f}, {gy:.2f}) '
            f'[size={size} cells, dist={dist:.2f}m]'
        )
        self.send_nav_goal(gx, gy, rx, ry, label='frontier')


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel_current_goal()
        node.stop_motors()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
