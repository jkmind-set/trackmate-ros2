#!/usr/bin/env python3
# encoding: utf-8
"""
Lightweight HTTP/JSON telemetry & control bridge for TrackMate (port 8090).

Designed for companion displays such as rasp-display (480x320 SPI touchscreen)
over Wi-Fi with zero extra pip dependencies beyond ROS 2 + Python stdlib.

Endpoints:
  GET  /api/health          -> liveness check
  GET  /api/status          -> live telemetry, battery, pose, nearest room, mood
  GET  /api/rooms           -> configured named rooms from house_rooms.yaml
  GET  /api/map.png         -> dark-themed PNG rendered from house.pgm
  POST /api/go/<room>       -> send Nav2 NavigateToPose goal to a named room
  POST /api/stop            -> emergency stop (cancel Nav2 goal + zero cmd_vel)
  POST /api/explore/start   -> start frontier_explorer (if running)
  POST /api/explore/stop    -> stop frontier_explorer (if running)
"""
from __future__ import annotations

import json
import math
import os
import struct
import threading
import time
import urllib.parse
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import UInt16
from std_srvs.srv import Trigger

try:
    import tf2_ros
except ImportError:  # pragma: no cover
    tf2_ros = None


DEFAULT_ROOMS_YAML = '/home/ubuntu/ros2_ws/src/slam/maps/house_rooms.yaml'
DEFAULT_MAP_YAML = '/home/ubuntu/ros2_ws/src/slam/maps/house.yaml'
DEFAULT_PORT = 8090

# 2S LiPo linear calibration (6900 mV = 0%, 8400 mV = 100%)
BATTERY_MIN_MV = 6900
BATTERY_MAX_MV = 8400
LOW_BATTERY_PCT = 20


def battery_mv_to_pct(mv: int) -> int:
    if mv <= 0:
        return 0
    pct = (mv - BATTERY_MIN_MV) / float(BATTERY_MAX_MV - BATTERY_MIN_MV) * 100.0
    return max(0, min(100, int(round(pct))))


def quaternion_to_yaw(z: float, w: float) -> float:
    return 2.0 * math.atan2(z, w)


def _read_pgm(path: str) -> tuple[int, int, bytes]:
    """Read binary (P5) or ASCII (P2) PGM file using pure Python stdlib."""
    with open(path, 'rb') as f:
        data = f.read()

    idx = 0
    n = len(data)
    tokens: list[bytes] = []

    while len(tokens) < 4 and idx < n:
        ch = data[idx:idx + 1]
        if ch in b' \t\r\n':
            idx += 1
            continue
        if ch == b'#':
            while idx < n and data[idx:idx + 1] != b'\n':
                idx += 1
            continue
        start = idx
        while idx < n and data[idx:idx + 1] not in b' \t\r\n#':
            idx += 1
        tokens.append(data[start:idx])

    if len(tokens) < 4:
        raise ValueError(f'Invalid PGM header in {path}')

    magic = tokens[0]
    width = int(tokens[1])
    height = int(tokens[2])
    maxval = int(tokens[3])
    if maxval <= 0 or maxval > 255:
        raise ValueError(f'Unsupported PGM maxval {maxval}')

    # Skip single whitespace byte after maxval for P5
    if magic == b'P5':
        if idx < n and data[idx:idx + 1] in b' \t\r\n':
            idx += 1
        pixels = data[idx:idx + width * height]
        if len(pixels) < width * height:
            raise ValueError('Truncated P5 PGM payload')
        return width, height, pixels

    if magic == b'P2':
        vals = [int(tok) for tok in data[idx:].split()[:width * height]]
        return width, height, bytes(vals)

    raise ValueError(f'Unsupported PGM magic: {magic!r}')


def _encode_rgb_png(width: int, height: int, rgb_rows: list[bytes]) -> bytes:
    """Encode an RGB8 PNG using pure Python stdlib (zlib + struct)."""
    def chunk(tag: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
        return struct.pack('>I', len(payload)) + tag + payload + struct.pack('>I', crc)

    raw = bytearray()
    for row in rgb_rows:
        raw.append(0)  # Filter type 0 (None)
        raw.extend(row)

    ihdr = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    return (
        b'\x89PNG\r\n\x1a\n'
        + chunk(b'IHDR', ihdr)
        + chunk(b'IDAT', zlib.compress(bytes(raw), level=6))
        + chunk(b'IEND', b'')
    )


def render_map_png(map_yaml_path: str) -> tuple[bytes | None, dict[str, Any]]:
    """Render a Nav2 occupancy PGM map into a dark-theme PNG + metadata dict."""
    meta: dict[str, Any] = {}
    if not map_yaml_path or not os.path.isfile(map_yaml_path):
        return None, meta

    with open(map_yaml_path, 'r', encoding='utf-8') as f:
        ydata = yaml.safe_load(f) or {}

    image_rel = ydata.get('image', '')
    pgm_path = image_rel if os.path.isabs(image_rel) else os.path.join(os.path.dirname(map_yaml_path), image_rel)
    if not os.path.isfile(pgm_path):
        return None, meta

    width, height, pixels = _read_pgm(pgm_path)
    origin = ydata.get('origin', [0.0, 0.0, 0.0])
    resolution = float(ydata.get('resolution', 0.05))
    meta = {
        'width': width,
        'height': height,
        'resolution': resolution,
        'origin_x': float(origin[0]),
        'origin_y': float(origin[1]),
    }

    # Dark theme palette matching rasp-display:
    # Free floor -> #1d293d, Walls/occupied -> #7dd3fc, Unknown -> #090c12
    c_unknown = bytes((9, 12, 18))
    c_floor = bytes((30, 41, 59))
    c_wall = bytes((148, 163, 184))

    rows: list[bytes] = []
    for r in range(height):
        row_start = r * width
        row_bytes = bytearray(width * 3)
        for c in range(width):
            val = pixels[row_start + c]
            if val >= 230:
                color = c_floor
            elif val <= 60:
                color = c_wall
            else:
                color = c_unknown
            o = c * 3
            row_bytes[o:o + 3] = color
        rows.append(bytes(row_bytes))

    return _encode_rgb_png(width, height, rows), meta


class TrackMateApiNode(Node):
    """ROS 2 node exposing telemetry & room navigation over a local HTTP/JSON API."""

    def __init__(self) -> None:
        super().__init__('trackmate_api')
        self.declare_parameter('port', DEFAULT_PORT)
        self.declare_parameter('bind_host', '0.0.0.0')
        self.declare_parameter('rooms_yaml', DEFAULT_ROOMS_YAML)
        self.declare_parameter('map_yaml', DEFAULT_MAP_YAML)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.port = int(self.get_parameter('port').value)
        self.bind_host = str(self.get_parameter('bind_host').value)
        self.rooms_yaml = str(self.get_parameter('rooms_yaml').value)
        self.map_yaml = str(self.get_parameter('map_yaml').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        self._lock = threading.RLock()

        # Load rooms and pre-render map PNG once at startup
        self.frame_id = 'map'
        self.rooms: dict[str, dict[str, Any]] = {}
        self.aliases: dict[str, str] = {}
        self._load_rooms()

        self.map_png: bytes | None = None
        self.map_meta: dict[str, Any] = {}
        self._load_map()

        # Live telemetry state
        self.battery_mv: int | None = None
        self.battery_pct: int | None = None
        self.battery_updated_at: float = 0.0

        self.pose_x: float = 0.0
        self.pose_y: float = 0.0
        self.pose_yaw: float = 0.0
        self.pose_known: bool = False
        self.pose_updated_at: float = 0.0

        self.linear_x: float = 0.0
        self.angular_z: float = 0.0
        self.cmd_updated_at: float = 0.0

        # Navigation & explorer state
        self.nav_state: str = 'idle'  # idle | navigating | recovering | arrived | failed | stopped
        self.target_room: str | None = None
        self.distance_remaining: float | None = None
        self.recoveries: int = 0
        self._last_recovery_at: float = 0.0
        self._state_changed_at: float = time.monotonic()
        self._active_goal_handle: Any = None
        self.exploring: bool = False

        # ROS subscriptions
        self.create_subscription(UInt16, '/ros_robot_controller/battery', self._battery_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._amcl_pose_cb, 10)
        self.create_subscription(Twist, 'cmd_vel', self._cmd_vel_cb, 10)

        # ROS publishers for E-STOP
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.ctrl_cmd_vel_pub = self.create_publisher(Twist, '/controller/cmd_vel', 10)

        # Nav2 & frontier explorer clients
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.explore_start_client = self.create_client(Trigger, '/frontier_explorer/start')
        self.explore_stop_client = self.create_client(Trigger, '/frontier_explorer/stop')

        # TF2 listener fallback (covers slam_toolbox mode where /amcl_pose isn't published)
        self.tf_buffer = None
        self.tf_listener = None
        if tf2_ros is not None:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            self.create_timer(0.5, self._poll_tf_pose)

        # Start HTTP server in background thread
        self._httpd = self._create_http_server()
        self._http_thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._http_thread.start()
        self.get_logger().info(
            f'TrackMate API listening on http://{self.bind_host}:{self.port} '
            f'({len(self.rooms)} rooms loaded, map={"ok" if self.map_png else "missing"})'
        )

    def _load_rooms(self) -> None:
        if not os.path.isfile(self.rooms_yaml):
            self.get_logger().warn(f'Rooms YAML not found: {self.rooms_yaml}')
            return
        try:
            with open(self.rooms_yaml, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            self.frame_id = str(data.get('frame_id', 'map'))
            self.rooms = dict(data.get('rooms', {}))
            self.aliases = dict(data.get('aliases', {}))
        except Exception as exc:
            self.get_logger().error(f'Failed to load rooms YAML: {exc}')

    def _load_map(self) -> None:
        try:
            self.map_png, self.map_meta = render_map_png(self.map_yaml)
        except Exception as exc:
            self.get_logger().warn(f'Could not render map PNG from {self.map_yaml}: {exc}')

    # ---------- ROS Callbacks ----------

    def _battery_cb(self, msg: UInt16) -> None:
        mv = int(msg.data)
        with self._lock:
            self.battery_mv = mv
            self.battery_pct = battery_mv_to_pct(mv)
            self.battery_updated_at = time.monotonic()

    def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        with self._lock:
            self.pose_x = float(p.x)
            self.pose_y = float(p.y)
            self.pose_yaw = quaternion_to_yaw(q.z, q.w)
            self.pose_known = True
            self.pose_updated_at = time.monotonic()

    def _cmd_vel_cb(self, msg: Twist) -> None:
        with self._lock:
            self.linear_x = float(msg.linear.x)
            self.angular_z = float(msg.angular.z)
            self.cmd_updated_at = time.monotonic()

    def _poll_tf_pose(self) -> None:
        if self.tf_buffer is None:
            return
        # If /amcl_pose updated recently, prefer it; otherwise query TF
        with self._lock:
            if self.pose_known and (time.monotonic() - self.pose_updated_at) < 1.5:
                return
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
            t = tf.transform.translation
            r = tf.transform.rotation
            with self._lock:
                self.pose_x = float(t.x)
                self.pose_y = float(t.y)
                self.pose_yaw = quaternion_to_yaw(r.z, r.w)
                self.pose_known = True
                self.pose_updated_at = time.monotonic()
        except Exception:
            pass

    # ---------- Telemetry & Mood Computation ----------

    def _nearest_room(self, x: float, y: float) -> tuple[str | None, float | None]:
        if not self.rooms:
            return None, None
        best_name: str | None = None
        best_dist = float('inf')
        for name, cfg in self.rooms.items():
            dx = x - float(cfg['x'])
            dy = y - float(cfg['y'])
            d = math.hypot(dx, dy)
            if d < best_dist:
                best_dist = d
                best_name = name
        return best_name, round(best_dist, 2)

    def get_rooms_payload(self) -> dict[str, Any]:
        out = []
        for room_id, cfg in self.rooms.items():
            out.append({
                'id': room_id,
                'name': room_id.replace('_', ' ').title(),
                'x': float(cfg['x']),
                'y': float(cfg['y']),
                'yaw': float(cfg.get('yaw', 0.0)),
                'description': str(cfg.get('description', '')),
            })
        return {'rooms': out, 'aliases': self.aliases, 'map_meta': self.map_meta}

    def get_status_payload(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            # Decay transient arrived/failed/stopped states back to idle after 10s
            if self.nav_state in ('arrived', 'failed', 'stopped') and (now - self._state_changed_at) > 10.0:
                self.nav_state = 'idle'
                self.target_room = None
                self.distance_remaining = None

            # Decay cmd_vel if stale (> 1.5s since last command)
            vel_fresh = (now - self.cmd_updated_at) < 1.5
            lin_x = self.linear_x if vel_fresh else 0.0
            ang_z = self.angular_z if vel_fresh else 0.0
            cmd_moving = abs(lin_x) > 0.015 or abs(ang_z) > 0.06

            room_id, room_dist = self._nearest_room(self.pose_x, self.pose_y) if self.pose_known else (None, None)
            room_label = room_id.replace('_', ' ').title() if room_id else 'Unknown'
            target_label = self.target_room.replace('_', ' ').title() if self.target_room else None

            low_battery = self.battery_pct is not None and self.battery_pct < LOW_BATTERY_PCT
            recent_recovery = self.nav_state == 'navigating' and (now - self._last_recovery_at) < 4.5
            moving = self.nav_state in ('navigating', 'recovering') or self.exploring or cmd_moving

            if recent_recovery or self.nav_state == 'recovering':
                mood = 'recovering'
                status_text = f'Rerouting to {target_label}...' if target_label else 'Rerouting...'
            elif self.exploring:
                mood = 'exploring'
                status_text = 'Exploring the house...'
            elif self.nav_state == 'navigating':
                mood = 'navigating'
                if target_label and self.distance_remaining is not None:
                    status_text = f'Heading to {target_label} · {self.distance_remaining:.1f} m'
                elif target_label:
                    status_text = f'Heading to {target_label}...'
                else:
                    status_text = 'Navigating...'
            elif self.nav_state == 'arrived':
                mood = 'arrived'
                status_text = f'Arrived at {target_label}!' if target_label else 'Arrived!'
            elif self.nav_state == 'stopped':
                mood = 'idle'
                status_text = 'Stopped'
            elif cmd_moving:
                mood = 'navigating'
                status_text = f'Driving · {room_label}'
            elif low_battery:
                mood = 'sleepy'
                v_str = f'{self.battery_mv / 1000.0:.2f} V' if self.battery_mv else ''
                status_text = f'Low battery · {v_str}'.strip(' ·')
            else:
                mood = 'idle'
                if self.pose_known and room_id:
                    status_text = f'In {room_label}'
                else:
                    status_text = 'Standing by'

            return {
                'online': True,
                'demo': False,
                'battery_mv': self.battery_mv,
                'battery_v': round(self.battery_mv / 1000.0, 2) if self.battery_mv else None,
                'battery_pct': self.battery_pct,
                'low_battery': low_battery,
                'room': room_id,
                'room_label': room_label,
                'room_distance': room_dist,
                'pose': {
                    'x': round(self.pose_x, 3),
                    'y': round(self.pose_y, 3),
                    'yaw': round(self.pose_yaw, 3),
                    'known': self.pose_known,
                },
                'velocity': {
                    'linear_x': round(lin_x, 3),
                    'angular_z': round(ang_z, 3),
                },
                'moving': moving,
                'nav_state': self.nav_state,
                'target_room': self.target_room,
                'target_label': target_label,
                'distance_remaining': round(self.distance_remaining, 2) if self.distance_remaining is not None else None,
                'recoveries': self.recoveries,
                'exploring': self.exploring,
                'mood': mood,
                'status_text': status_text,
                'map_meta': self.map_meta,
                'timestamp': time.time(),
            }

    # ---------- Control Actions ----------

    def go_to_room(self, room_raw: str) -> tuple[int, dict[str, Any]]:
        key = room_raw.strip().lower()
        key = self.aliases.get(key, key)
        if key not in self.rooms:
            return 404, {'ok': False, 'error': f"Unknown room '{room_raw}'", 'rooms': sorted(self.rooms.keys())}

        if not self.nav_client.server_is_ready():
            if not self.nav_client.wait_for_server(timeout_sec=1.5):
                return 503, {'ok': False, 'error': 'Nav2 /navigate_to_pose is not active (launch house_nav.launch.py)'}

        target = self.rooms[key]
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(target['x'])
        pose.pose.position.y = float(target['y'])
        pose.pose.position.z = 0.0
        yaw = float(target.get('yaw', 0.0))
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal.pose = pose

        with self._lock:
            # Cancel existing goal cleanly if one is active
            if self._active_goal_handle is not None:
                try:
                    self._active_goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._active_goal_handle = None

            self.nav_state = 'navigating'
            self.target_room = key
            self.distance_remaining = None
            self.recoveries = 0
            self._state_changed_at = time.monotonic()

        send_future = self.nav_client.send_goal_async(goal, feedback_callback=self._nav_feedback_cb)
        send_future.add_done_callback(lambda fut, r=key: self._nav_goal_response_cb(fut, r))
        self.get_logger().info(f"HTTP API: Sending TrackMate to '{key}' ({target['x']:.2f}, {target['y']:.2f})")
        return 202, {'ok': True, 'room': key, 'message': f"Heading to {key.replace('_', ' ').title()}"}

    def _nav_goal_response_cb(self, future: Any, room_key: str) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Goal dispatch error for '{room_key}': {exc}")
            with self._lock:
                self.nav_state = 'failed'
                self._state_changed_at = time.monotonic()
            return

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn(f"Nav2 rejected goal for '{room_key}'")
            with self._lock:
                self.nav_state = 'failed'
                self._state_changed_at = time.monotonic()
            return

        with self._lock:
            self._active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda fut, r=room_key: self._nav_result_cb(fut, r))

    def _nav_feedback_cb(self, feedback_msg: Any) -> None:
        fb = feedback_msg.feedback
        pos = fb.current_pose.pose.position
        ori = fb.current_pose.pose.orientation
        with self._lock:
            self.distance_remaining = float(fb.distance_remaining)
            new_rec = int(fb.number_of_recoveries)
            if new_rec > self.recoveries:
                self._last_recovery_at = time.monotonic()
            self.recoveries = new_rec
            self.pose_x = float(pos.x)
            self.pose_y = float(pos.y)
            self.pose_yaw = quaternion_to_yaw(ori.z, ori.w)
            self.pose_known = True
            self.pose_updated_at = time.monotonic()

    def _nav_result_cb(self, future: Any, room_key: str) -> None:
        try:
            res = future.result()
            status = res.status if res else GoalStatus.STATUS_UNKNOWN
        except Exception:
            status = GoalStatus.STATUS_UNKNOWN

        with self._lock:
            self._active_goal_handle = None
            self._state_changed_at = time.monotonic()
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.nav_state = 'arrived'
                self.distance_remaining = 0.0
                self.get_logger().info(f"Arrived at '{room_key}'")
            elif status == GoalStatus.STATUS_CANCELED:
                self.nav_state = 'stopped'
            else:
                self.nav_state = 'failed'
                self.get_logger().warn(f"Navigation to '{room_key}' ended with status={status}")

    def emergency_stop(self) -> tuple[int, dict[str, Any]]:
        self.get_logger().warn('HTTP API: E-STOP triggered!')
        with self._lock:
            if self._active_goal_handle is not None:
                try:
                    self._active_goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._active_goal_handle = None
            self.nav_state = 'stopped'
            self.target_room = None
            self.distance_remaining = None
            self.exploring = False
            self._state_changed_at = time.monotonic()

        # Also stop frontier_explorer if available
        if self.explore_stop_client.service_is_ready():
            try:
                self.explore_stop_client.call_async(Trigger.Request())
            except Exception:
                pass

        zero = Twist()
        for _ in range(3):
            self.cmd_vel_pub.publish(zero)
            self.ctrl_cmd_vel_pub.publish(zero)

        return 200, {'ok': True, 'message': 'E-STOP triggered'}

    def set_explore(self, start: bool) -> tuple[int, dict[str, Any]]:
        client = self.explore_start_client if start else self.explore_stop_client
        if not client.wait_for_service(timeout_sec=1.0):
            return 503, {'ok': False, 'error': 'frontier_explorer service not available'}
        client.call_async(Trigger.Request())
        with self._lock:
            self.exploring = start
            self._state_changed_at = time.monotonic()
        return 200, {'ok': True, 'exploring': start, 'message': 'Exploration started' if start else 'Exploration stopped'}

    # ---------- HTTP Server ----------

    def _create_http_server(self) -> ThreadingHTTPServer:
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt: str, *args: Any) -> None:  # silence noisy per-poll logs
                return

            def _send_json(self, code: int, payload: dict[str, Any]) -> None:
                body = json.dumps(payload).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Access-Control-Allow-Origin', '*')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def _send_bytes(self, code: int, content_type: str, body: bytes) -> None:
                self.send_response(code)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Access-Control-Allow-Origin', '*')
                self.send_header('Cache-Control', 'public, max-age=60')
                self.end_headers()
                self.wfile.write(body)

            def do_OPTIONS(self) -> None:
                self.send_response(204)
                self.send_header('Access-Control-Allow-Origin', '*')
                self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
                self.send_header('Access-Control-Allow-Headers', 'Content-Type')
                self.end_headers()

            def do_GET(self) -> None:
                path = urllib.parse.urlparse(self.path).path.rstrip('/')
                if path == '/api/health':
                    self._send_json(200, {'status': 'ok', 'app': 'trackmate_api'})
                elif path == '/api/status':
                    self._send_json(200, node.get_status_payload())
                elif path == '/api/rooms':
                    self._send_json(200, node.get_rooms_payload())
                elif path == '/api/map.png':
                    if node.map_png:
                        self._send_bytes(200, 'image/png', node.map_png)
                    else:
                        self._send_json(404, {'ok': False, 'error': 'Map PNG not available'})
                else:
                    self._send_json(404, {'ok': False, 'error': f'Not found: {path}'})

            def do_POST(self) -> None:
                path = urllib.parse.urlparse(self.path).path.rstrip('/')
                # Drain any request body cleanly
                length = int(self.headers.get('Content-Length', '0') or '0')
                if length > 0:
                    self.rfile.read(length)

                if path.startswith('/api/go/'):
                    room = urllib.parse.unquote(path[len('/api/go/'):])
                    code, payload = node.go_to_room(room)
                    self._send_json(code, payload)
                elif path == '/api/stop':
                    code, payload = node.emergency_stop()
                    self._send_json(code, payload)
                elif path == '/api/explore/start':
                    code, payload = node.set_explore(True)
                    self._send_json(code, payload)
                elif path == '/api/explore/stop':
                    code, payload = node.set_explore(False)
                    self._send_json(code, payload)
                else:
                    self._send_json(404, {'ok': False, 'error': f'Not found: {path}'})

        ThreadingHTTPServer.allow_reuse_address = True
        return ThreadingHTTPServer((self.bind_host, self.port), Handler)

    def destroy_node(self) -> bool:
        try:
            self._httpd.shutdown()
            self._httpd.server_close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrackMateApiNode()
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
