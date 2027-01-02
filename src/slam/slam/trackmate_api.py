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
  POST /api/localize        -> global AMCL localization ("Find Me" scan-match)
  POST /api/pose/<room>     -> manually seed AMCL pose to a named room
  POST /api/explore/start   -> start frontier_explorer (if running)
  POST /api/explore/stop    -> stop frontier_explorer (if running)
"""
from __future__ import annotations

import collections
import hmac
import json
import math
import os
import struct
import threading
import time
import urllib.parse
import zlib
from http.server import BaseHTTPRequestHandler
from typing import Any

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt16
from std_srvs.srv import Empty, Trigger

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

try:
    import tf2_ros
except ImportError:  # pragma: no cover
    tf2_ros = None

try:
    from ros_robot_controller_msgs.msg import BuzzerState, RGBState, RGBStates
except ImportError:  # pragma: no cover
    BuzzerState = None  # type: ignore[assignment]
    RGBState = None  # type: ignore[assignment]
    RGBStates = None  # type: ignore[assignment]


try:
    from slam.api_auth import (
        ApiAuthPolicy,
        DEFAULT_GUEST_TOKEN_FILE,
        DEFAULT_TOKEN_FILE,
        SAFE_GUEST_SHOWS,
        extract_token_from_headers,
        load_token_file,
    )
    from slam.charging_detector import (
        CHARGING_FLOAT_RAIL_MV,
        CHARGING_UNPLUG_OVERRIDE_SEC,
        CONFIRMABLE_CHARGING_SOURCES,
        ChargingDetector,
        DEFAULT_CHARGING_STATE_PATH,
    )
    from slam.drive_guard import (
        ManualDriveGuard,
        SCAN_STALE_SEC,
        compute_sector_clearances,
    )
    from slam.memory_store import (
        DEFAULT_MEMORY_DB_PATH,
        TrackMateMemoryStore,
        VALID_NOTE_TYPES,
        compute_params_hash,
        compute_sector_mins,
    )
    from slam.show_guard import (
        BRIDGE_SHOW_BY_NAME,
        DANCE_MIN_CLEARANCE_M,
        catalog_payload,
        evaluate_show_start,
        hsv_rgb,
        play_melody_sequence,
        should_run_patrol_lights,
    )
    from slam.rumi_room_nav_guard import (
        RoomTarget,
        SafetySnapshot,
        load_doorways_config,
        plan_room_transit_waypoints,
    )
    from slam.system_metrics import read_system_metrics
    from slam.health_diagnostics import (
        build_pi5_health_report,
        count_recent_failures,
        derive_peer_health_url,
        run_live_flood_probe,
    )
    from slam.http_server_utils import (
        DEFAULT_WEB_APP_DIR,
        IdempotencyCache,
        MAX_CONCURRENT_CAMERA_STREAMS,
        TrackMateThreadingHTTPServer,
        parse_camera_quality,
        proxy_camera_snapshot,
        proxy_camera_stream,
        sanitize_camera_topic,
        serve_static_webapp,
        write_http_response,
    )
    from slam.wifi_heatmap_logger import (
        DEFAULT_CSV_PATH as DEFAULT_WIFI_CSV_PATH,
        DEFAULT_WIFI_IFACE,
        PoseSample,
        WifiSurveyLogger,
        collect_wifi_sample,
        compute_tf_age_ms,
    )
    from slam.wifi_heatmap_plot import (
        load_wifi_csv_samples,
        render_wifi_heatmap_overlay_png,
    )
    from slam.scan_match_guard import (
        DEFAULT_FULL_HOUSE_MIN_MARGIN,
        DEFAULT_FULL_HOUSE_MIN_SCORE,
        DEFAULT_OVERRIDE_MIN_IMPROVEMENT,
        DEFAULT_VERIFY_MIN_SCORE,
        MapScanMatcher,
        ScanMatchResult,
        evaluate_auto_localize_override,
    )
except ImportError:  # pragma: no cover
    from api_auth import (  # type: ignore
        ApiAuthPolicy,
        DEFAULT_GUEST_TOKEN_FILE,
        DEFAULT_TOKEN_FILE,
        SAFE_GUEST_SHOWS,
        extract_token_from_headers,
        load_token_file,
    )
    from charging_detector import (  # type: ignore
        CHARGING_FLOAT_RAIL_MV,
        CHARGING_UNPLUG_OVERRIDE_SEC,
        CONFIRMABLE_CHARGING_SOURCES,
        ChargingDetector,
        DEFAULT_CHARGING_STATE_PATH,
    )
    from drive_guard import (  # type: ignore
        ManualDriveGuard,
        SCAN_STALE_SEC,
        compute_sector_clearances,
    )
    from memory_store import (  # type: ignore
        DEFAULT_MEMORY_DB_PATH,
        TrackMateMemoryStore,
        VALID_NOTE_TYPES,
        compute_params_hash,
        compute_sector_mins,
    )
    from show_guard import (  # type: ignore
        BRIDGE_SHOW_BY_NAME,
        DANCE_MIN_CLEARANCE_M,
        catalog_payload,
        evaluate_show_start,
        hsv_rgb,
        play_melody_sequence,
        should_run_patrol_lights,
    )
    from rumi_room_nav_guard import (  # type: ignore
        RoomTarget,
        SafetySnapshot,
        load_doorways_config,
        plan_room_transit_waypoints,
    )
    from system_metrics import read_system_metrics  # type: ignore
    from health_diagnostics import (  # type: ignore
        build_pi5_health_report,
        count_recent_failures,
        derive_peer_health_url,
        run_live_flood_probe,
    )
    from http_server_utils import (  # type: ignore
        DEFAULT_WEB_APP_DIR,
        IdempotencyCache,
        MAX_CONCURRENT_CAMERA_STREAMS,
        TrackMateThreadingHTTPServer,
        parse_camera_quality,
        proxy_camera_snapshot,
        proxy_camera_stream,
        sanitize_camera_topic,
        serve_static_webapp,
        write_http_response,
    )
    from wifi_heatmap_logger import (  # type: ignore
        DEFAULT_CSV_PATH as DEFAULT_WIFI_CSV_PATH,
        DEFAULT_WIFI_IFACE,
        PoseSample,
        WifiSurveyLogger,
        collect_wifi_sample,
        compute_tf_age_ms,
    )
    from wifi_heatmap_plot import (  # type: ignore
        load_wifi_csv_samples,
        render_wifi_heatmap_overlay_png,
    )
    from scan_match_guard import (  # type: ignore
        DEFAULT_FULL_HOUSE_MIN_MARGIN,
        DEFAULT_FULL_HOUSE_MIN_SCORE,
        DEFAULT_OVERRIDE_MIN_IMPROVEMENT,
        DEFAULT_VERIFY_MIN_SCORE,
        MapScanMatcher,
        ScanMatchResult,
        evaluate_auto_localize_override,
    )

DEFAULT_ROOMS_YAML = '/home/ubuntu/ros2_ws/src/slam/maps/house_rooms.yaml'
DEFAULT_MAP_YAML = '/home/ubuntu/ros2_ws/src/slam/maps/house.yaml'
DEFAULT_LAST_POSE_YAML = '/home/ubuntu/.trackmate_last_pose.yaml'
DEFAULT_TOKEN_FILE = '/home/ubuntu/.trackmate_api_token'
DEFAULT_PORT = 8090
DEFAULT_MIN_SCAN_MATCH_SCORE = DEFAULT_FULL_HOUSE_MIN_SCORE    # 0.72 (rejects weak 0.665 matches)
DEFAULT_MIN_SCAN_MATCH_MARGIN = DEFAULT_FULL_HOUSE_MIN_MARGIN  # 0.08 (rejects weak 0.051 margins)
DEFAULT_CHARGER_ROOM = 'study'
DEFAULT_CHARGER_ROOM_RADIUS_M = 2.0
DEFAULT_CHARGER_MIN_SCORE = 0.70
DEFAULT_AUTO_LOCALIZE_BATT_WAIT_SEC = 8.0
MAX_CONFIDENT_POSE_UNCERTAINTY = 0.75
MAX_HTTP_BODY_BYTES = 65536

# 2S LiPo linear calibration (6900 mV = 0%, 8400 mV = 100%)
BATTERY_MIN_MV = 6900
BATTERY_MAX_MV = 8400
LOW_BATTERY_PCT = 20
DEFAULT_BATTERY_STALE_SEC = 15.0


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
        self.declare_parameter('last_pose_yaml', DEFAULT_LAST_POSE_YAML)
        self.declare_parameter('auto_localize', False)
        self.declare_parameter('min_scan_match_score', DEFAULT_MIN_SCAN_MATCH_SCORE)
        self.declare_parameter('min_scan_match_margin', DEFAULT_MIN_SCAN_MATCH_MARGIN)
        self.declare_parameter('charger_room', DEFAULT_CHARGER_ROOM)
        self.declare_parameter('charger_room_radius_m', DEFAULT_CHARGER_ROOM_RADIUS_M)
        self.declare_parameter('charger_min_scan_match_score', DEFAULT_CHARGER_MIN_SCORE)
        self.declare_parameter('auto_localize_batt_wait_sec', DEFAULT_AUTO_LOCALIZE_BATT_WAIT_SEC)
        self.declare_parameter('api_token', os.environ.get('TRACKMATE_API_TOKEN', ''))
        self.declare_parameter('api_token_file', DEFAULT_TOKEN_FILE)
        self.declare_parameter('api_guest_token', os.environ.get('TRACKMATE_GUEST_TOKEN', ''))
        self.declare_parameter('api_guest_token_file', DEFAULT_GUEST_TOKEN_FILE)
        self.declare_parameter('battery_stale_sec', DEFAULT_BATTERY_STALE_SEC)
        self.declare_parameter('charging_state_path', DEFAULT_CHARGING_STATE_PATH)
        self.declare_parameter('memory_db_path', DEFAULT_MEMORY_DB_PATH)
        self.declare_parameter('safety_override_socket', '/home/ubuntu/.trackmate_state/safety_override.sock')
        self.declare_parameter('patrol_lights', False)
        self.declare_parameter('wifi_survey_csv', DEFAULT_WIFI_CSV_PATH)
        self.declare_parameter('wifi_iface', DEFAULT_WIFI_IFACE)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('web_app_dir', DEFAULT_WEB_APP_DIR)

        self.port = int(self.get_parameter('port').value)
        self.bind_host = str(self.get_parameter('bind_host').value)
        self.rooms_yaml = str(self.get_parameter('rooms_yaml').value)
        self.map_yaml = str(self.get_parameter('map_yaml').value)
        self.last_pose_yaml = str(self.get_parameter('last_pose_yaml').value)
        self.auto_localize = bool(self.get_parameter('auto_localize').value)
        self.min_scan_match_score = float(self.get_parameter('min_scan_match_score').value)
        self.min_scan_match_margin = float(self.get_parameter('min_scan_match_margin').value)
        self.charger_room = str(self.get_parameter('charger_room').value).strip().lower()
        self.charger_room_radius_m = float(self.get_parameter('charger_room_radius_m').value)
        self.charger_min_scan_match_score = float(self.get_parameter('charger_min_scan_match_score').value)
        self.auto_localize_batt_wait_sec = float(self.get_parameter('auto_localize_batt_wait_sec').value)
        self.web_app_dir = str(self.get_parameter('web_app_dir').value).strip()
        self.api_token = str(self.get_parameter('api_token').value).strip()
        token_file = str(self.get_parameter('api_token_file').value).strip()
        if not self.api_token and token_file:
            try:
                self.api_token = load_token_file(token_file)
            except Exception as exc:
                self.get_logger().warn(f'Could not read api_token_file {token_file}: {exc}')

        self.api_guest_token = str(self.get_parameter('api_guest_token').value).strip()
        guest_token_file = str(self.get_parameter('api_guest_token_file').value).strip()
        if not self.api_guest_token and guest_token_file:
            try:
                self.api_guest_token = load_token_file(guest_token_file)
            except Exception as exc:
                self.get_logger().warn(f'Could not read api_guest_token_file {guest_token_file}: {exc}')

        self.auth_policy = ApiAuthPolicy(
            master_token=self.api_token,
            guest_token=self.api_guest_token,
        )
        self.battery_stale_sec = float(self.get_parameter('battery_stale_sec').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        self._lock = threading.RLock()
        self._go_idempotency = IdempotencyCache(ttl_sec=30.0, max_entries=256)

        # Load rooms, doorways, and pre-render map PNG once at startup
        self.frame_id = 'map'
        self.rooms: dict[str, dict[str, Any]] = {}
        self.aliases: dict[str, str] = {}
        self.doorways: list[Any] = []
        self._nav_waypoints: list[Any] = []
        self._nav_wp_idx: int = 0
        self._load_rooms()

        self.map_png: bytes | None = None
        self.map_meta: dict[str, Any] = {}
        self._map_free: Any = None
        self._map_walls: Any = None
        self._map_field: Any = None
        self._scan_matcher: MapScanMatcher | None = None
        self._latest_scan: Any = None
        self._load_map()

        # Live telemetry state
        self.battery_mv: int | None = None
        self.battery_pct: int | None = None
        self.battery_updated_at: float = 0.0
        self.charging_state_path = str(self.get_parameter('charging_state_path').value).strip() or DEFAULT_CHARGING_STATE_PATH
        self._charger = ChargingDetector(state_path=self.charging_state_path)
        self.charging: bool = self._charger.charging
        self.charging_source: str | None = self._charger.charging_source
        if self.charging:
            self.get_logger().info(
                f'Restored persisted charger lock ({self.charging_source}, peak={self._charger.peak_mv:.0f} mV) from {self.charging_state_path}'
            )

        self.pose_x: float = 0.0
        self.pose_y: float = 0.0
        self.pose_yaw: float = 0.0
        self.pose_uncertainty: float | None = None
        self.pose_cov_x: float = 0.0
        self.pose_cov_y: float = 0.0
        self.pose_cov_yaw: float = 0.0
        self.yaw_std: float | None = None
        self.pose_known: bool = False
        self.pose_updated_at: float = 0.0
        self._last_pose_saved_at: float = 0.0

        self.linear_x: float = 0.0
        self.angular_z: float = 0.0
        self.cmd_updated_at: float = 0.0

        # Navigation, localization & explorer state
        self.nav_state: str = 'idle'  # idle | navigating | recovering | arrived | failed | stopped | localized | low_confidence
        self.target_room: str | None = None
        self.distance_remaining: float | None = None
        self.recoveries: int = 0
        self._last_recovery_at: float = 0.0
        self._state_changed_at: float = time.monotonic()
        self._active_goal_handle: Any = None
        self._nav_seq: int = 0
        self._estop_cancel = threading.Event()
        self.exploring: bool = False
        self._started_at: float = time.monotonic()
        self.localizing: bool = False
        self._localize_cancel = threading.Event()
        self._auto_localize_triggered: bool = False
        self._pending_charger_localize: bool = False
        self._camera_stream_sem = threading.BoundedSemaphore(MAX_CONCURRENT_CAMERA_STREAMS)

        # ROS subscriptions
        self.create_subscription(UInt16, '/ros_robot_controller/battery', self._battery_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._amcl_pose_cb, 10)
        self.create_subscription(Twist, 'cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(LaserScan, 'scan_raw', self._scan_cb, 10)

        # ROS publishers for E-STOP, instant AMCL pose seeding, and light/tune shows
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.ctrl_cmd_vel_pub = self.create_publisher(Twist, '/controller/cmd_vel', 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.rgb_pub = self.create_publisher(RGBStates, '/ros_robot_controller/set_rgb', 10) if RGBStates is not None else None
        self.buzzer_pub = self.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 10) if BuzzerState is not None else None

        # Active show runner & optional patrol personality lights
        self.patrol_lights_enabled: bool = bool(self.get_parameter('patrol_lights').value)
        self._patrol_lights_active: bool = False
        self._patrol_lights_phase: float = 0.0
        self._show_stop_event = threading.Event()
        self._show_thread: threading.Thread | None = None
        self._active_show: dict[str, Any] | None = None
        self._show_seq: int = 0

        # Nav2, AMCL global localization & frontier explorer clients
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.global_loc_client = self.create_client(Empty, '/reinitialize_global_localization')
        self.explore_start_client = self.create_client(Trigger, '/frontier_explorer/start')
        self.explore_stop_client = self.create_client(Trigger, '/frontier_explorer/stop')

        # Periodic pose persistence + optional auto-localize check
        self.create_timer(2.0, self._maintenance_tick)

        # Manual joystick drive guard + 20 Hz dead-man watchdog (0.5 s expiry)
        self._drive_guard = ManualDriveGuard()
        self._latest_scan_at = 0.0
        self._scan_times: collections.deque[float] = collections.deque(maxlen=25)
        self._health_probe_lock = threading.Lock()
        self._last_health_probe: dict[str, Any] | None = None
        self._joystick_session_active = False
        self._last_obstacle_fail_at = 0.0
        self._low_battery_logged = False
        self._last_logged_room: str | None = None
        self.memory_db_path = str(self.get_parameter('memory_db_path').value).strip() or DEFAULT_MEMORY_DB_PATH
        self.safety_override_socket = str(self.get_parameter('safety_override_socket').value).strip() or '/home/ubuntu/.trackmate_state/safety_override.sock'
        try:
            self.memory: TrackMateMemoryStore | None = TrackMateMemoryStore(self.memory_db_path)
        except Exception as exc:
            self.get_logger().warn(f'Could not open memory DB {self.memory_db_path}: {exc}')
            self.memory = None
        slam_cfg_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(self.rooms_yaml))), 'config')
        self._params_hash = compute_params_hash([
            self.rooms_yaml,
            os.path.join(slam_cfg_dir, 'explore_dwb_params.yaml'),
            os.path.join(slam_cfg_dir, 'explore_nav2_params.yaml'),
        ])
        self.create_timer(0.05, self._drive_deadman_tick)

        # Manual Wi-Fi signal survey logger (disabled by default; manual start/stop only)
        self.wifi_survey_csv = str(self.get_parameter('wifi_survey_csv').value).strip() or DEFAULT_WIFI_CSV_PATH
        self.wifi_iface = str(self.get_parameter('wifi_iface').value).strip() or DEFAULT_WIFI_IFACE
        self.wifi_logger = WifiSurveyLogger(csv_path=self.wifi_survey_csv)
        self._wifi_heatmap_cache: tuple[tuple[int, int, str], bytes] | None = None
        self.create_timer(1.0, self._wifi_survey_tick)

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
        if not self.auth_policy.has_master:
            self.get_logger().warn(
                'SECURITY: No master api_token configured — master POST endpoints are FAIL-CLOSED (HTTP 403). '
                f'Create {DEFAULT_TOKEN_FILE} or set TRACKMATE_API_TOKEN to enable POST control.'
            )
        self.get_logger().info(
            f'TrackMate API listening on http://{self.bind_host}:{self.port} '
            f'({len(self.rooms)} rooms loaded, map={"ok" if self.map_png else "missing"}, '
            f'post_auth={"master+guest" if (self.auth_policy.has_master and self.auth_policy.has_guest) else ("master" if self.auth_policy.has_master else "FAIL-CLOSED")})'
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
            self.doorways = load_doorways_config(self.rooms_yaml)
        except Exception as exc:
            self.get_logger().error(f'Failed to load rooms YAML: {exc}')

    def _load_map(self) -> None:
        try:
            self.map_png, self.map_meta = render_map_png(self.map_yaml)
            self._build_scan_match_field()
            self._scan_matcher = MapScanMatcher(self.map_yaml)
        except Exception as exc:
            self.get_logger().warn(f'Could not render map PNG from {self.map_yaml}: {exc}')

    def _build_scan_match_field(self) -> None:
        """Precompute true Gaussian wall likelihood field (no additive saturation)."""
        if np is None or not self.map_yaml or not os.path.isfile(self.map_yaml):
            return
        with open(self.map_yaml, 'r', encoding='utf-8') as f:
            ydata = yaml.safe_load(f) or {}
        image_rel = ydata.get('image', '')
        pgm_path = image_rel if os.path.isabs(image_rel) else os.path.join(os.path.dirname(self.map_yaml), image_rel)
        if not os.path.isfile(pgm_path):
            return
        w, h, pix = _read_pgm(pgm_path)
        grid = np.frombuffer(pix, dtype=np.uint8).reshape((h, w))
        walls = (grid <= 60)
        self._map_walls = walls
        self._map_free = (grid >= 230)

        sigma = 1.6  # pixels (~8 cm)
        field = np.zeros((h, w), dtype=np.float32)
        wy, wx = np.where(walls)
        for dr in range(-5, 6):
            for dc in range(-5, 6):
                val = math.exp(-0.5 * (dr * dr + dc * dc) / (sigma * sigma))
                if val < 0.02:
                    continue
                rr = wy + dr
                cc = wx + dc
                ok = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
                field[rr[ok], cc[ok]] = np.maximum(field[rr[ok], cc[ok]], val)
        self._map_field = field

    def _scan_cb(self, msg: LaserScan) -> None:
        now = time.monotonic()
        with self._lock:
            self._latest_scan = msg
            self._latest_scan_at = now
            self._scan_times.append(now)

    def _publish_drive_zero(self) -> None:
        zero = Twist()
        for _ in range(2):
            self.cmd_vel_pub.publish(zero)
            self.ctrl_cmd_vel_pub.publish(zero)

    def _current_scan_sectors_locked(self) -> dict[str, float | None]:
        scan = self._latest_scan
        if scan is None or (time.monotonic() - self._latest_scan_at) > SCAN_STALE_SEC:
            return {'scan_min': None, 'front': None, 'left': None, 'right': None, 'rear': None}
        return compute_sector_mins(
            scan.ranges,
            scan.angle_min,
            scan.angle_increment,
            scan.range_min,
            scan.range_max,
        )

    def _log_event_safe(
        self,
        event_type: str,
        *,
        room: str | None = None,
        detail: dict[str, Any] | None = None,
    ) -> None:
        if self.memory is None:
            return
        with self._lock:
            px = self.pose_x if self.pose_known else None
            py = self.pose_y if self.pose_known else None
            pyaw = self.pose_yaw if self.pose_known else None
            bmv = self.battery_mv
            rm = room
            if rm is None and self.pose_known:
                rm, _ = self._nearest_room(self.pose_x, self.pose_y)
        try:
            self.memory.log_event(
                event_type,
                room=rm,
                x=px,
                y=py,
                yaw=pyaw,
                battery_mv=bmv,
                detail=detail,
            )
        except Exception as exc:
            self.get_logger().warn(f'Memory log_event({event_type}) failed: {exc}')

    def _log_failure_safe(
        self,
        *,
        reason: str,
        goal_room: str | None = None,
        outcome: str = 'stopped',
        detail: dict[str, Any] | None = None,
    ) -> None:
        if self.memory is None:
            return
        with self._lock:
            pose = (
                {'x': self.pose_x, 'y': self.pose_y, 'yaw': self.pose_yaw}
                if self.pose_known
                else None
            )
            unc = self.pose_uncertainty
            bmv = self.battery_mv
            sectors = self._current_scan_sectors_locked()
            g_room = goal_room if goal_room is not None else self.target_room
        scan_min = sectors.get('scan_min')
        sector_mins = {k: sectors[k] for k in ('front', 'left', 'right', 'rear')}
        try:
            self.memory.log_failure(
                reason=reason,
                goal_room=g_room,
                pose=pose,
                uncertainty=unc,
                scan_min=scan_min,
                sector_mins=sector_mins,
                battery_mv=bmv,
                params_hash=self._params_hash,
                outcome=outcome,
                detail=detail,
            )
        except Exception as exc:
            self.get_logger().warn(f'Memory log_failure({reason}) failed: {exc}')

    def _drive_deadman_tick(self) -> None:
        ended_session = False
        with self._lock:
            expired = self._drive_guard.check_deadman(time.monotonic())
            if expired and self._joystick_session_active:
                self._joystick_session_active = False
                ended_session = True
        if expired:
            self._publish_drive_zero()
            self.get_logger().info('Manual drive dead-man expired (0.5s) — velocity zeroed')
        if ended_session:
            self._log_event_safe('joystick_end', detail={'reason': 'deadman_timeout'})

    def manual_drive(
        self,
        raw_linear: Any,
        raw_angular: Any,
        *,
        unplugged_confirmed: bool = False,
    ) -> tuple[int, dict[str, Any]]:
        now = time.monotonic()
        started_session = False
        log_obstacle = False
        obstacle_detail: dict[str, Any] | None = None
        with self._lock:
            nav_busy = (
                self.nav_state in ('navigating', 'recovering')
                or self.exploring
                or self.localizing
            )
            nav_state = self.nav_state
            scan = self._latest_scan
            scan_fresh = scan is not None and (now - self._latest_scan_at) <= SCAN_STALE_SEC
            front_m: Optional[float] = None
            rear_m: Optional[float] = None
            if scan_fresh and scan is not None:
                front_m, rear_m = compute_sector_clearances(
                    scan.ranges,
                    scan.angle_min,
                    scan.angle_increment,
                    scan.range_min,
                    scan.range_max,
                )
            charger_block = self._check_drive_charger_guard(
                unplugged_confirmed=unplugged_confirmed,
            )
            decision = self._drive_guard.evaluate_command(
                raw_linear,
                raw_angular,
                now=now,
                nav_busy=nav_busy,
                nav_state=nav_state,
                charger_block=charger_block,
                front_clearance_m=front_m,
                rear_clearance_m=rear_m,
                scan_fresh=scan_fresh,
            )
            if decision.allowed and not decision.should_zero and (
                abs(decision.linear_x) > 0.0 or abs(decision.angular_z) > 0.0
            ):
                if not self._joystick_session_active:
                    self._joystick_session_active = True
                    started_session = True
            blocked_reason = str(decision.payload.get('blocked_reason') or '')
            if blocked_reason.startswith('obstacle_') and (now - self._last_obstacle_fail_at) >= 3.0:
                self._last_obstacle_fail_at = now
                log_obstacle = True
                obstacle_detail = {
                    'blocked_reason': blocked_reason,
                    'clearance_m': decision.payload.get('clearance_m'),
                    'halt_distance_m': decision.payload.get('halt_distance_m'),
                }

        if decision.allowed and not decision.should_zero and (
            abs(decision.linear_x) > 0.0 or abs(decision.angular_z) > 0.0
        ):
            cmd = Twist()
            cmd.linear.x = decision.linear_x
            cmd.angular.z = decision.angular_z
            self.cmd_vel_pub.publish(cmd)
        elif decision.should_zero:
            self._publish_drive_zero()

        if started_session:
            self._log_event_safe('joystick_start')
        if log_obstacle:
            self._log_failure_safe(
                reason='obstacle_halt',
                goal_room=None,
                outcome='stopped',
                detail=obstacle_detail,
            )

        return decision.status_code, decision.payload

    def manual_drive_stop(self) -> tuple[int, dict[str, Any]]:
        ended_session = False
        with self._lock:
            decision = self._drive_guard.stop()
            if self._joystick_session_active:
                self._joystick_session_active = False
                ended_session = True
        self._publish_drive_zero()
        if ended_session:
            self._log_event_safe('joystick_end', detail={'reason': 'explicit_stop'})
        return decision.status_code, decision.payload

    # ---------- ROS Callbacks ----------

    def _battery_cb(self, msg: UInt16) -> None:
        mv = int(msg.data)
        now = time.monotonic()
        low_batt_edge = False
        charge_event: str | None = None
        charge_src: str | None = None
        with self._lock:
            self.battery_mv = mv
            self.battery_pct = battery_mv_to_pct(mv)
            self.battery_updated_at = now
            charge_event = self._update_charging_state_locked(now, mv)
            charge_src = self.charging_source
            if self.battery_pct < LOW_BATTERY_PCT and not self._low_battery_logged:
                self._low_battery_logged = True
                low_batt_edge = True
            elif self.battery_pct >= LOW_BATTERY_PCT + 5:
                self._low_battery_logged = False
        if charge_event == 'detected':
            self._log_event_safe('charging_start', detail={'source': charge_src})
        elif charge_event == 'disconnected':
            self._log_event_safe('charging_stop')
        if low_batt_edge:
            self._log_event_safe('low_battery', detail={'battery_pct': self.battery_pct})

    def _update_charging_state_locked(self, now: float, mv: int) -> str | None:
        """Detect charger connection from voltage jump, sustained CC rise, or >=8200 mV float rail."""
        vel_fresh = (now - self.cmd_updated_at) < 1.5
        cmd_moving = vel_fresh and (abs(self.linear_x) > 0.015 or abs(self.angular_z) > 0.06)
        moving = self.localizing or self.nav_state in ('navigating', 'recovering') or self.exploring or cmd_moving
        event, recent_avg, span = self._charger.update(now, mv, moving=moving)
        self.charging = self._charger.charging
        self.charging_source = self._charger.charging_source
        if event == 'detected':
            self._pending_charger_localize = True
            self.get_logger().info(
                f'Charger detected ({self.charging_source}, recent={recent_avg:.0f} mV, span={span:.0f}s)'
            )
        elif event == 'disconnected':
            self.get_logger().info(f'Charger disconnected (recent={recent_avg:.0f} mV)')
        return event

    def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        cov = msg.pose.covariance
        cov_x = float(cov[0]) if len(cov) > 0 else 0.0
        cov_y = float(cov[7]) if len(cov) > 7 else 0.0
        cov_yaw = float(cov[35]) if len(cov) > 35 else 0.0
        with self._lock:
            self.pose_x = float(p.x)
            self.pose_y = float(p.y)
            self.pose_yaw = quaternion_to_yaw(q.z, q.w)
            self.pose_cov_x = cov_x
            self.pose_cov_y = cov_y
            self.pose_cov_yaw = cov_yaw
            self.pose_uncertainty = math.sqrt(max(0.0, cov_x + cov_y))
            self.yaw_std = math.sqrt(max(0.0, cov_yaw))
            self.pose_known = True
            self.pose_updated_at = time.monotonic()

    def _save_last_pose(self, force: bool = False) -> None:
        if not self.last_pose_yaml:
            return
        now = time.monotonic()
        with self._lock:
            if not self.pose_known:
                return
            if not force:
                if (now - self._last_pose_saved_at) < 5.0:
                    return
                if self.pose_uncertainty is None or self.pose_uncertainty > 0.35:
                    return
            room_id, _ = self._nearest_room(self.pose_x, self.pose_y)
            payload = {
                'x': round(self.pose_x, 4),
                'y': round(self.pose_y, 4),
                'yaw': round(self.pose_yaw, 4),
                'room': room_id,
                'uncertainty': round(self.pose_uncertainty, 4) if self.pose_uncertainty is not None else None,
                'updated_at': time.time(),
            }
            self._last_pose_saved_at = now
        try:
            tmp_path = f'{self.last_pose_yaml}.tmp'
            with open(tmp_path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(payload, f, sort_keys=False)
            os.replace(tmp_path, self.last_pose_yaml)
        except Exception as exc:
            self.get_logger().warn(f'Could not persist last pose: {exc}')

    def _resolve_charger_room(self) -> tuple[str, float, float] | None:
        if not self.charger_room:
            return None
        key = self.aliases.get(self.charger_room, self.charger_room)
        cfg = self.rooms.get(key)
        if not cfg:
            return None
        return key, float(cfg['x']), float(cfg['y'])

    def _publish_rgb(self, c1: tuple[int, int, int], c2: tuple[int, int, int]) -> None:
        if self.rgb_pub is None or RGBStates is None or RGBState is None:
            return
        msg = RGBStates()
        msg.states = [
            RGBState(index=1, red=int(c1[0]), green=int(c1[1]), blue=int(c1[2])),
            RGBState(index=2, red=int(c2[0]), green=int(c2[1]), blue=int(c2[2])),
        ]
        try:
            self.rgb_pub.publish(msg)
        except Exception:
            pass

    def _publish_beep(self, freq: int, on_sec: float) -> None:
        if self.buzzer_pub is None or BuzzerState is None:
            return
        b = BuzzerState()
        b.freq = int(max(0, freq))
        b.on_time = float(max(0.0, on_sec))
        b.off_time = 0.02
        b.repeat = 1
        try:
            self.buzzer_pub.publish(b)
        except Exception:
            pass

    def _silence_buzzer(self) -> None:
        if self.buzzer_pub is None or BuzzerState is None:
            return
        b = BuzzerState()
        b.freq = 0
        b.on_time = 0.0
        b.off_time = 0.0
        b.repeat = 1
        try:
            self.buzzer_pub.publish(b)
        except Exception:
            pass

    def get_shows_payload(self) -> dict[str, Any]:
        with self._lock:
            active = dict(self._active_show) if self._active_show else None
            patrol_on = self.patrol_lights_enabled
        payload = catalog_payload(active_show=active)
        payload['patrol_lights'] = patrol_on
        return payload

    def stop_show(self, *, reason: str = 'manual_stop') -> tuple[int, dict[str, Any]]:
        prev_show: dict[str, Any] | None = None
        with self._lock:
            prev_show = dict(self._active_show) if self._active_show else None
            self._show_seq += 1
            self._show_stop_event.set()
            self._active_show = None
            self._patrol_lights_active = False
        self._silence_buzzer()
        self._publish_rgb((0, 0, 0), (0, 0, 0))
        if prev_show and prev_show.get('dance'):
            self._publish_drive_zero()
        if prev_show is not None:
            self._log_event_safe(
                'show_end',
                detail={
                    'show': prev_show.get('name'),
                    'dance': bool(prev_show.get('dance')),
                    'reason': reason,
                },
            )
        return 200, {'ok': True, 'stopped': prev_show is not None, 'message': 'Show stopped'}

    def start_show(
        self,
        show_name: str,
        *,
        role: str,
        dance: bool = False,
        tune: bool | None = None,
        tune_name: str | None = None,
        quiet_override: bool = False,
        source: str = 'api',
        unplugged_confirmed: bool = False,
    ) -> tuple[int, dict[str, Any]]:
        now = time.monotonic()
        with self._lock:
            nav_busy = (
                self.nav_state in ('navigating', 'recovering')
                or self.exploring
                or self.localizing
            )
            joystick_active = self._joystick_session_active
            batt_pct = self.battery_pct if (
                self.battery_mv is not None
                and self.battery_updated_at > 0.0
                and (now - self.battery_updated_at) <= self.battery_stale_sec
            ) else None
            scan_fresh = self._latest_scan is not None and (now - self._latest_scan_at) <= SCAN_STALE_SEC
            sectors = self._current_scan_sectors_locked() if scan_fresh else None
            charger_block = (
                self._check_drive_charger_guard(unplugged_confirmed=unplugged_confirmed)
                if dance
                else None
            )

        decision = evaluate_show_start(
            show_name,
            role=role,
            dance=dance,
            tune=tune,
            tune_name=tune_name,
            quiet_override=quiet_override,
            source=source,
            nav_busy=nav_busy,
            joystick_active=joystick_active,
            charger_block=charger_block,
            battery_pct=batt_pct,
            sector_mins=sectors,
            scan_fresh=scan_fresh,
        )
        if not decision.allowed or decision.show is None:
            return decision.status_code, decision.payload

        # Stop any currently running show cleanly before starting the new one
        self.stop_show(reason='replaced')

        stop_ev = threading.Event()
        with self._lock:
            self._show_seq += 1
            seq = self._show_seq
            self._show_stop_event = stop_ev
            self._active_show = {
                'name': decision.show.name,
                'title': decision.show.title,
                'dance': decision.dance,
                'tune': decision.tune_enabled,
                'tune_name': decision.tune_name,
                'quiet_hours_overridden': decision.quiet_hours_overridden,
                'started_at': time.time(),
            }
        self._log_event_safe(
            'show_start',
            detail={
                'show': decision.show.name,
                'dance': decision.dance,
                'tune': decision.tune_enabled,
                'tune_name': decision.tune_name,
                'quiet_hours_overridden': decision.quiet_hours_overridden,
                'role': role,
                'source': source,
            },
        )
        th = threading.Thread(
            target=self._run_show_thread,
            args=(seq, stop_ev, decision.show.name, decision.dance, decision.tune_enabled, decision.tune_name, decision.show.duration_sec),
            daemon=True,
        )
        self._show_thread = th
        th.start()
        return decision.status_code, decision.payload

    def _run_show_thread(
        self,
        seq: int,
        stop_ev: threading.Event,
        name: str,
        dance: bool,
        tune_enabled: bool,
        tune_name: str | None,
        duration_sec: float,
    ) -> None:
        try:
            def _dance_clearance_ok() -> bool:
                with self._lock:
                    sectors = self._current_scan_sectors_locked()
                return not any(
                    sectors.get(k) is not None and sectors[k] < DANCE_MIN_CLEARANCE_M  # type: ignore[operator]
                    for k in ('front', 'left', 'right', 'rear')
                )

            def _stream_dance_wait(dur_sec: float, ang_z: float, *, rainbow_chase: bool = False) -> bool:
                """Stream angular Twist at ~15 Hz for dur_sec; returns True if stopped early."""
                if not dance:
                    return stop_ev.wait(dur_sec)
                t_end = time.monotonic() + max(0.0, float(dur_sec))
                tick = 0
                while True:
                    rem = t_end - time.monotonic()
                    if rem <= 0.0:
                        return False
                    if stop_ev.is_set():
                        self._publish_drive_zero()
                        return True
                    if not _dance_clearance_ok():
                        self._publish_drive_zero()
                    else:
                        tw = Twist()
                        tw.angular.z = float(ang_z)
                        self.cmd_vel_pub.publish(tw)
                    if rainbow_chase:
                        self._publish_rgb(hsv_rgb(tick * 0.04), hsv_rgb(tick * 0.04 + 0.5))
                    tick += 1
                    if stop_ev.wait(min(0.065, rem)):
                        self._publish_drive_zero()
                        return True

            if tune_enabled and tune_name:
                # Pair full-chorus melody notes with themed LEDs + smooth 15 Hz dance wiggle
                palette = {
                    'christmas': [((255, 0, 0), (0, 255, 0)), ((0, 255, 0), (255, 0, 0)), ((255, 180, 0), (255, 180, 0))],
                    'disco': [((255, 0, 220), (0, 255, 255)), ((0, 255, 100), (255, 180, 0)), ((80, 120, 255), (255, 40, 80))],
                }
                note_wz = [0.75]

                def _on_note(idx: int, _freq: int) -> None:
                    if name == 'christmas':
                        c1, c2 = palette['christmas'][idx % 3]
                        self._publish_rgb(c1, c2)
                    elif name == 'birthday':
                        self._publish_rgb(hsv_rgb(idx * 0.14), hsv_rgb(idx * 0.14 + 0.5))
                    elif name == 'disco':
                        c1, c2 = palette['disco'][idx % 3]
                        self._publish_rgb(c1, c2)
                    else:
                        self._publish_rgb(hsv_rgb(idx * 0.12), hsv_rgb(idx * 0.12 + 0.35))
                    # Flip rhythm wiggle direction every 2 notes so each sway is clearly visible
                    note_wz[0] = 0.75 if ((idx // 2) % 2 == 0) else -0.75

                completed_tune = play_melody_sequence(
                    tune_name,
                    beep_fn=self._publish_beep,
                    silence_fn=self._silence_buzzer,
                    wait_fn=lambda sec: _stream_dance_wait(sec, note_wz[0]),
                    on_note_fn=_on_note,
                )
                if dance and completed_tune and not stop_ev.is_set():
                    # LiDAR-guarded 360-deg rainbow spin finale
                    _stream_dance_wait(5.5, 0.85, rainbow_chase=True)
                if dance:
                    self._publish_drive_zero()
            else:
                # Pure visual (or non-melody) show loop
                t0 = time.monotonic()
                step = 0
                while not stop_ev.is_set() and (time.monotonic() - t0) < duration_sec:
                    if name == 'police':
                        if step % 4 < 2:
                            self._publish_rgb((255, 0, 0), (0, 0, 0))
                        else:
                            self._publish_rgb((0, 0, 0), (0, 40, 255))
                        if stop_ev.wait(0.14):
                            break
                    elif name == 'radar':
                        with self._lock:
                            sec = self._current_scan_sectors_locked()
                        dmin = sec.get('scan_min')
                        if dmin is not None and dmin < 0.45:
                            self._publish_rgb((255, 0, 0), (255, 0, 0))
                        elif dmin is not None and dmin < 0.90:
                            self._publish_rgb((255, 160, 0), (255, 160, 0))
                        else:
                            self._publish_rgb((0, 220, 80), (0, 220, 80))
                        if stop_ev.wait(0.18):
                            break
                    elif name == 'redlight':
                        phase = int((time.monotonic() - t0) // 4.0) % 3
                        if phase == 0:
                            self._publish_rgb((0, 255, 40), (0, 255, 40))
                        elif phase == 1:
                            self._publish_rgb((255, 190, 0), (255, 190, 0))
                        else:
                            self._publish_rgb((255, 0, 0), (255, 0, 0))
                        if stop_ev.wait(0.20):
                            break
                    elif name == 'breathing':
                        v = 0.15 + 0.85 * (0.5 + 0.5 * math.sin(step * 0.22))
                        c = hsv_rgb(0.55 + 0.08 * math.sin(step * 0.05), 0.9, v)
                        self._publish_rgb(c, c)
                        if stop_ev.wait(0.10):
                            break
                    elif name == 'morse':
                        # SOS: ... --- ...
                        pat = (0.15, 0.15, 0.15, 0.40, 0.40, 0.40, 0.15, 0.15, 0.15)
                        on_t = pat[step % len(pat)]
                        self._publish_rgb((0, 220, 255), (255, 180, 0))
                        if stop_ev.wait(on_t):
                            break
                        self._publish_rgb((0, 0, 0), (0, 0, 0))
                        if stop_ev.wait(0.15):
                            break
                    elif name == 'fireworks':
                        c = hsv_rgb((step * 0.27) % 1.0)
                        self._publish_rgb((255, 255, 255) if step % 3 == 0 else c, c)
                        if _stream_dance_wait(0.32, 0.80 if (step // 2) % 2 == 0 else -0.80):
                            break
                    else:
                        # christmas / birthday / rainbow / disco (lights-only or tune=false dance)
                        self._publish_rgb(hsv_rgb(step * 0.07), hsv_rgb(step * 0.07 + 0.5))
                        if _stream_dance_wait(0.22, 0.80):
                            break
                    step += 1
        finally:
            self._silence_buzzer()
            self._publish_rgb((0, 0, 0), (0, 0, 0))
            if dance:
                self._publish_drive_zero()
            completed_cleanly = False
            with self._lock:
                if self._show_seq == seq and self._active_show is not None:
                    self._active_show = None
                    completed_cleanly = True
            if completed_cleanly:
                self._log_event_safe(
                    'show_end',
                    detail={'show': name, 'dance': dance, 'reason': 'completed'},
                )

    def _maintenance_tick(self) -> None:
        self._save_last_pose(force=False)
        # Optional patrol personality lights (lights-only during nav/roam, off on arrival/dock/low batt)
        run_patrol_led = False
        turn_off_patrol_led = False
        with self._lock:
            has_manual_show = self._active_show is not None
            if not has_manual_show:
                want_patrol = should_run_patrol_lights(
                    patrol_lights_enabled=self.patrol_lights_enabled,
                    nav_state=self.nav_state,
                    exploring=self.exploring,
                    charging=self.charging,
                    battery_pct=self.battery_pct,
                )
                if want_patrol:
                    self._patrol_lights_active = True
                    self._patrol_lights_phase = (self._patrol_lights_phase + 0.12) % 1.0
                    run_patrol_led = True
                elif self._patrol_lights_active:
                    self._patrol_lights_active = False
                    turn_off_patrol_led = True
        if run_patrol_led:
            c1 = hsv_rgb(0.52 + 0.06 * math.sin(self._patrol_lights_phase * math.tau), 0.9, 0.55)
            c2 = hsv_rgb(0.58 + 0.06 * math.cos(self._patrol_lights_phase * math.tau), 0.9, 0.55)
            self._publish_rgb(c1, c2)
        elif turn_off_patrol_led:
            self._publish_rgb((0, 0, 0), (0, 0, 0))
        departed_room: str | None = None
        arrived_room: str | None = None
        with self._lock:
            pose_confident = self.pose_known and (
                self.pose_uncertainty is None
                or self.pose_uncertainty <= MAX_CONFIDENT_POSE_UNCERTAINTY
            )
            if pose_confident:
                cur_rm, _ = self._nearest_room(self.pose_x, self.pose_y)
                if cur_rm and cur_rm != self._last_logged_room:
                    departed_room = self._last_logged_room
                    self._last_logged_room = cur_rm
                    arrived_room = cur_rm
        if departed_room:
            self._log_event_safe('room_departure', room=departed_room)
        if arrived_room:
            self._log_event_safe('room_arrival', room=arrived_room)
        now = time.monotonic()
        if self.auto_localize and not self._auto_localize_triggered:
            with self._lock:
                has_scan = self._latest_scan is not None
                batt_ready = (
                    self.charging
                    or len(self._charger.history) >= 5
                    or (now - self._started_at) >= self.auto_localize_batt_wait_sec
                )
            if has_scan and self._map_field is not None and batt_ready:
                self._auto_localize_triggered = True
                self._pending_charger_localize = False
                self.get_logger().info('auto_localize enabled: running instant LiDAR scan-matching...')
                self.start_global_localization(from_auto=True)
                return

        # If charging was detected later (e.g., 60s CC climb) while localized outside
        # the configured dock room, re-run scan-matching with the charger-room prior.
        dock = self._resolve_charger_room()
        if dock is not None and self._map_field is not None:
            should_reanchor = False
            cur_room: str | None = None
            with self._lock:
                if (
                    self._pending_charger_localize
                    and self.charging
                    and self._latest_scan is not None
                    and not self.localizing
                    and not self.exploring
                    and self.nav_state not in ('navigating', 'recovering')
                ):
                    self._pending_charger_localize = False
                    pose_confident = self.pose_known and (
                        self.pose_uncertainty is None
                        or self.pose_uncertainty <= MAX_CONFIDENT_POSE_UNCERTAINTY
                    )
                    cur_room, _ = self._nearest_room(self.pose_x, self.pose_y) if pose_confident else (None, None)
                    if cur_room != dock[0]:
                        should_reanchor = True
            if should_reanchor:
                self.get_logger().info(
                    f"Charger detected while localized in '{cur_room or 'unknown'}' "
                    f"(expected dock '{dock[0]}') — running charger-room prior scan-match..."
                )
                self.start_global_localization(from_auto=True)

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
        # Sample host procfs/sysfs/statvfs metrics outside self._lock so slow I/O never stalls ROS callbacks or HTTP control requests.
        sys_metrics = read_system_metrics()
        with self._lock:
            # Decay transient arrived/failed/stopped/localized/low_confidence states back to idle after 12s
            if self.nav_state in ('arrived', 'failed', 'stopped', 'localized', 'low_confidence') and (now - self._state_changed_at) > 12.0:
                self.nav_state = 'idle'
                self.target_room = None
                self.distance_remaining = None

            # Expire stale battery readings so a wedged topic doesn't freeze a false %
            batt_fresh = (
                self.battery_mv is not None
                and self.battery_updated_at > 0.0
                and (now - self.battery_updated_at) <= self.battery_stale_sec
            )
            batt_mv = self.battery_mv if batt_fresh else None
            batt_pct = self.battery_pct if batt_fresh else None
            batt_stale = self.battery_mv is not None and not batt_fresh
            charging_now = bool(self.charging and batt_fresh)
            charging_source_now = self.charging_source if charging_now else None
            unplug_override_now = self._charger.unplug_override_active(now)

            # Decay cmd_vel if stale (> 1.5s since last command)
            vel_fresh = (now - self.cmd_updated_at) < 1.5
            lin_x = self.linear_x if vel_fresh else 0.0
            ang_z = self.angular_z if vel_fresh else 0.0
            cmd_moving = abs(lin_x) > 0.015 or abs(ang_z) > 0.06

            pose_confident = self.pose_known and (
                self.pose_uncertainty is None
                or self.pose_uncertainty <= MAX_CONFIDENT_POSE_UNCERTAINTY
            )
            room_id, room_dist = self._nearest_room(self.pose_x, self.pose_y) if pose_confident else (None, None)
            room_label = room_id.replace('_', ' ').title() if room_id else 'Unknown'
            target_label = self.target_room.replace('_', ' ').title() if self.target_room else None

            low_battery = batt_pct is not None and batt_pct < LOW_BATTERY_PCT
            recent_recovery = self.nav_state == 'navigating' and (now - self._last_recovery_at) < 4.5
            moving = self.localizing or self.nav_state in ('navigating', 'recovering') or self.exploring or cmd_moving

            if self.localizing:
                mood = 'exploring'
                status_text = 'Finding my room...'
            elif recent_recovery or self.nav_state == 'recovering':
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
            elif self.nav_state == 'localized':
                mood = 'arrived'
                status_text = f'Found myself in {room_label}!' if room_id else 'Localized!'
            elif self.nav_state == 'low_confidence':
                mood = 'recovering'
                status_text = 'Uncertain room — AMCL reset'
            elif self.nav_state == 'arrived':
                mood = 'arrived'
                status_text = f'Arrived at {target_label}!' if target_label else 'Arrived!'
            elif self.nav_state == 'failed':
                mood = 'recovering'
                status_text = f"Couldn't reach {target_label}" if target_label else 'Navigation blocked'
            elif self.nav_state == 'stopped':
                mood = 'idle'
                status_text = 'Stopped'
            elif cmd_moving:
                mood = 'navigating'
                status_text = f'Driving · {room_label}'
            elif charging_now:
                mood = 'charging'
                if batt_pct is not None and batt_pct >= 98:
                    status_text = f'Fully charged! · {batt_pct}%'
                elif batt_pct is not None and batt_mv is not None:
                    status_text = f'Charging · {batt_pct}% ({batt_mv / 1000.0:.2f} V)'
                else:
                    status_text = 'Charging...'
            elif low_battery:
                mood = 'sleepy'
                v_str = f'{batt_mv / 1000.0:.2f} V' if batt_mv else ''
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
                'battery_mv': batt_mv,
                'battery_v': round(batt_mv / 1000.0, 2) if batt_mv else None,
                'battery_pct': batt_pct,
                'battery_stale': batt_stale,
                'charging': charging_now,
                'charging_source': charging_source_now,
                'unplug_override_active': unplug_override_now,
                'low_battery': low_battery,
                'room': room_id,
                'room_label': room_label,
                'room_distance': room_dist,
                'pose': {
                    'x': round(self.pose_x, 3),
                    'y': round(self.pose_y, 3),
                    'yaw': round(self.pose_yaw, 3),
                    'known': pose_confident,
                    'uncertainty': round(self.pose_uncertainty, 3) if self.pose_uncertainty is not None else None,
                },
                'velocity': {
                    'linear_x': round(lin_x, 3),
                    'angular_z': round(ang_z, 3),
                },
                'moving': moving,
                'localizing': self.localizing,
                'nav_state': self.nav_state,
                'target_room': self.target_room,
                'target_label': target_label,
                'distance_remaining': round(self.distance_remaining, 2) if self.distance_remaining is not None else None,
                'recoveries': self.recoveries,
                'exploring': self.exploring,
                'active_show': dict(self._active_show) if self._active_show else None,
                'patrol_lights': self.patrol_lights_enabled,
                'mood': mood,
                'status_text': status_text,
                'map_meta': self.map_meta,
                'system': sys_metrics,
                'timestamp': time.time(),
            }

    # ---------- Control Actions ----------

    def confirm_unplugged(self, duration_sec: float = CHARGING_UNPLUG_OVERRIDE_SEC) -> tuple[int, dict[str, Any]]:
        now = time.monotonic()
        with self._lock:
            ok, reason = self._charger.confirm_unplugged(now, duration_sec=duration_sec)
            self.charging = self._charger.charging
            self.charging_source = self._charger.charging_source
            batt_mv = self.battery_mv
        if not ok:
            return 409, {
                'ok': False,
                'blocked_reason': reason,
                'error': 'Active charging detected (voltage jump/climb). Unplug the charger before confirming.',
            }
        self.get_logger().info(
            f'HTTP API: Unplug confirmed (float-rail override active for {int(duration_sec)}s, battery={batt_mv} mV)'
        )
        return 200, {
            'ok': True,
            'unplug_override_active': True,
            'unplug_override_sec': int(duration_sec),
            'message': 'Confirmed unplugged — float-rail charger lock cleared temporarily.',
        }

    def _check_drive_charger_guard(self, *, unplugged_confirmed: bool = False) -> tuple[int, dict[str, Any]] | None:
        """Server-side fail-closed charger guard for room navigation and exploration."""
        now = time.monotonic()
        with self._lock:
            batt_fresh = (
                self.battery_mv is not None
                and self.battery_updated_at > 0.0
                and (now - self.battery_updated_at) <= self.battery_stale_sec
            )
            batt_mv = self.battery_mv if batt_fresh else None
            if not batt_fresh:
                return 409, {
                    'ok': False,
                    'blocked_reason': 'charging_unknown',
                    'error': 'Cannot verify charger state (battery telemetry stale/unavailable). Refusing to drive.',
                }

            if self.charging and unplugged_confirmed and self.charging_source in CONFIRMABLE_CHARGING_SOURCES:
                prev_src = self.charging_source
                ok, _ = self._charger.confirm_unplugged(now)
                if ok:
                    self.charging = False
                    self.charging_source = None
                    self.get_logger().info(
                        f'HTTP API: Cleared {prev_src} lock via explicit unplug confirmation (battery={batt_mv} mV)'
                    )

            if self.charging:
                src = self.charging_source
                can_confirm = src in CONFIRMABLE_CHARGING_SOURCES
                if src == 'float_rail' and batt_mv is not None:
                    msg = (
                        f'Battery is at {batt_mv / 1000.0:.2f}V (>= {CHARGING_FLOAT_RAIL_MV / 1000.0:.2f}V float rail) — '
                        'TrackMate may be plugged into the charger. Unplug first, or confirm unplugged (POST /api/unplug).'
                    )
                elif src == 'persisted':
                    msg = (
                        'TrackMate was charging before restart — unplug first, '
                        'or confirm unplugged (POST /api/unplug).'
                    )
                else:
                    msg = 'TrackMate is currently plugged into the charger. Please unplug the charging cable before driving.'
                return 409, {
                    'ok': False,
                    'blocked_reason': 'charging',
                    'charging_source': src,
                    'battery_mv': batt_mv,
                    'can_confirm_unplugged': can_confirm,
                    'error': msg,
                }
        return None

    def go_to_room(
        self,
        room_raw: str,
        *,
        unplugged_confirmed: bool = False,
        idempotency_key: str | None = None,
        auth_role: str = 'master',
    ) -> tuple[int, dict[str, Any]]:
        key = room_raw.strip().lower()
        key = self.aliases.get(key, key)
        if key not in self.rooms:
            return 404, {'ok': False, 'error': f"Unknown room '{room_raw}'", 'rooms': sorted(self.rooms.keys())}

        idem_scope = f'{auth_role}:go:{key}'
        cached_go = self._go_idempotency.get(idem_scope, idempotency_key)
        if cached_go is not None:
            return cached_go

        blocked = self._check_drive_charger_guard(unplugged_confirmed=unplugged_confirmed)
        if blocked is not None:
            return blocked

        if not self.nav_client.server_is_ready():
            if not self.nav_client.wait_for_server(timeout_sec=1.5):
                return 503, {'ok': False, 'error': 'Nav2 /navigate_to_pose is not active (launch house_nav.launch.py)'}

        target = self.rooms[key]
        room_target = RoomTarget(
            name=key,
            x=float(target['x']),
            y=float(target['y']),
            yaw=float(target.get('yaw', 0.0)),
            frame_id=self.frame_id,
        )

        with self._lock:
            cur_room = self._nearest_room(self.pose_x, self.pose_y)[0] if self.pose_known else None
            safety = SafetySnapshot(
                pose_x=self.pose_x if self.pose_known else None,
                pose_y=self.pose_y if self.pose_known else None,
                current_room=cur_room,
            )
            waypoints = plan_room_transit_waypoints(room_target, safety, self.doorways)
            self._nav_seq += 1
            seq = self._nav_seq
            self._nav_waypoints = list(waypoints)
            self._nav_wp_idx = 0
            self._estop_cancel.set()  # stop any active E-STOP zero-burst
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

        self._dispatch_nav_waypoint(waypoints[0], key, seq, 0, len(waypoints))
        self._log_event_safe(
            'nav_goal',
            room=key,
            detail={'from_room': cur_room, 'waypoints': len(waypoints), 'seq': seq},
        )
        self.get_logger().info(
            f"HTTP API: Sending TrackMate to '{key}' via {len(waypoints)} waypoint(s) [seq={seq}]"
        )
        resp_payload = {
            'ok': True,
            'room': key,
            'waypoints': len(waypoints),
            'message': f"Heading to {key.replace('_', ' ').title()}",
        }
        self._go_idempotency.put(idem_scope, idempotency_key, 202, resp_payload)
        return 202, resp_payload

    def _dispatch_nav_waypoint(
        self, wp: Any, room_key: str, seq: int, idx: int, total: int
    ) -> None:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = wp.frame_id or self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(wp.x)
        pose.pose.position.y = float(wp.y)
        pose.pose.position.z = 0.0
        yaw = float(wp.yaw)
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal.pose = pose

        send_future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=lambda fb, s=seq: self._nav_feedback_cb(fb, s),
        )
        send_future.add_done_callback(
            lambda fut, r=room_key, s=seq: self._nav_goal_response_cb(fut, r, s)
        )
        self.get_logger().info(
            f"Nav waypoint {idx + 1}/{total} '{wp.name}' ({wp.x:.2f}, {wp.y:.2f}, "
            f"yaw={math.degrees(yaw):.0f}deg) for '{room_key}' [seq={seq}]"
        )

    def _nav_goal_response_cb(self, future: Any, room_key: str, seq: int) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Goal dispatch error for '{room_key}': {exc}")
            with self._lock:
                if seq == self._nav_seq:
                    self.nav_state = 'failed'
                    self._state_changed_at = time.monotonic()
            return

        with self._lock:
            if seq != self._nav_seq:
                # A newer goal or E-STOP superseded this request before acceptance
                if goal_handle and goal_handle.accepted:
                    try:
                        goal_handle.cancel_goal_async()
                    except Exception:
                        pass
                return

            if not goal_handle or not goal_handle.accepted:
                self.get_logger().warn(f"Nav2 rejected goal for '{room_key}'")
                self.nav_state = 'failed'
                self._state_changed_at = time.monotonic()
                return

            self._active_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda fut, r=room_key, s=seq: self._nav_result_cb(fut, r, s))

    def _nav_feedback_cb(self, feedback_msg: Any, seq: int) -> None:
        fb = feedback_msg.feedback
        pos = fb.current_pose.pose.position
        ori = fb.current_pose.pose.orientation
        recovery_hit = False
        goal_room: str | None = None
        rec_count = 0
        with self._lock:
            if seq != self._nav_seq:
                return
            self.distance_remaining = float(fb.distance_remaining)
            new_rec = int(fb.number_of_recoveries)
            if new_rec > self.recoveries:
                self._last_recovery_at = time.monotonic()
                recovery_hit = True
                goal_room = self.target_room
                rec_count = new_rec
            self.recoveries = new_rec
            self.pose_x = float(pos.x)
            self.pose_y = float(pos.y)
            self.pose_yaw = quaternion_to_yaw(ori.z, ori.w)
            self.pose_known = True
            self.pose_updated_at = time.monotonic()
        if recovery_hit:
            self._log_failure_safe(
                reason='recovery_triggered',
                goal_room=goal_room,
                outcome='recovered',
                detail={'recoveries': rec_count},
            )

    def _nav_result_cb(self, future: Any, room_key: str, seq: int) -> None:
        try:
            res = future.result()
            status = res.status if res else GoalStatus.STATUS_UNKNOWN
        except Exception:
            status = GoalStatus.STATUS_UNKNOWN

        next_wp = None
        next_idx = 0
        total_wps = 0
        outcome_event: tuple[str, dict[str, Any]] | None = None
        failure_reason: str | None = None
        with self._lock:
            if seq != self._nav_seq:
                return
            self._active_goal_handle = None
            self._state_changed_at = time.monotonic()
            if status == GoalStatus.STATUS_SUCCEEDED:
                if self._nav_wp_idx + 1 < len(self._nav_waypoints):
                    self._nav_wp_idx += 1
                    next_idx = self._nav_wp_idx
                    total_wps = len(self._nav_waypoints)
                    next_wp = self._nav_waypoints[next_idx]
                else:
                    self._nav_waypoints = []
                    self.nav_state = 'arrived'
                    self.distance_remaining = 0.0
                    outcome_event = ('arrived', {'recoveries': self.recoveries, 'seq': seq})
                    self.get_logger().info(f"Arrived at '{room_key}'")
            elif status == GoalStatus.STATUS_CANCELED:
                self._nav_waypoints = []
                self.nav_state = 'stopped'
                outcome_event = ('canceled', {'seq': seq})
            else:
                self._nav_waypoints = []
                self.nav_state = 'failed'
                outcome_event = ('failed', {'status': int(status), 'recoveries': self.recoveries, 'seq': seq})
                failure_reason = 'plan_failure' if self.recoveries >= 1 else 'nav_aborted'
                self.get_logger().warn(f"Navigation to '{room_key}' ended with status={status}")

        if outcome_event is not None:
            out_name, out_detail = outcome_event
            self._log_event_safe('nav_outcome', room=room_key, detail={'outcome': out_name, **out_detail})
        if failure_reason is not None:
            self._log_failure_safe(
                reason=failure_reason,
                goal_room=room_key,
                outcome='stopped',
                detail={'status': int(status), 'recoveries': self.recoveries},
            )

        if next_wp is not None:
            self._dispatch_nav_waypoint(next_wp, room_key, seq, next_idx, total_wps)

    def emergency_stop(self) -> tuple[int, dict[str, Any]]:
        self.get_logger().warn('HTTP API: E-STOP triggered!')
        self._localize_cancel.set()
        was_navigating = False
        prev_target: str | None = None
        with self._lock:
            was_navigating = self.nav_state in ('navigating', 'recovering')
            prev_target = self.target_room
            self._nav_seq += 1
            stop_seq = self._nav_seq
            self._estop_cancel.clear()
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
            self.localizing = False
            self._state_changed_at = time.monotonic()

        if was_navigating:
            self._log_failure_safe(
                reason='estop_during_nav',
                goal_room=prev_target,
                outcome='manual',
            )
        self.stop_show(reason='estop')

        # Also stop frontier_explorer if available
        if self.explore_stop_client.service_is_ready():
            try:
                self.explore_stop_client.call_async(Trigger.Request())
            except Exception:
                pass

        # Publish immediate zero Twist and repeat every 50ms for 0.6s so velocity_smoother
        # cannot overwrite the stop before Nav2 goal cancellation takes effect.
        zero = Twist()
        self.cmd_vel_pub.publish(zero)
        self.ctrl_cmd_vel_pub.publish(zero)
        threading.Thread(target=self._estop_zero_burst, args=(stop_seq,), daemon=True).start()

        return 200, {'ok': True, 'message': 'E-STOP triggered'}

    def _estop_zero_burst(self, stop_seq: int) -> None:
        zero = Twist()
        for _ in range(12):
            if self._estop_cancel.wait(0.05):
                return
            with self._lock:
                if self._nav_seq != stop_seq:
                    return
            try:
                self.cmd_vel_pub.publish(zero)
                self.ctrl_cmd_vel_pub.publish(zero)
            except Exception:
                return

    def _run_lidar_scan_match(
        self,
        center: tuple[float, float] | None = None,
        radius_m: float | None = None,
    ) -> tuple[float, float, float, float, float] | None:
        """Coarse-to-fine 2D correlative scan matching against house.pgm (~0.2s on Pi 5).

        When center & radius_m are provided, restricts search to that local room neighborhood
        to lock exact (x, y, yaw) without cross-room symmetry confusion.
        Returns (x, y, yaw, best_score, margin_over_second_peak) or None.
        """
        if np is None or self._map_field is None or self._map_free is None or self._map_walls is None:
            return None
        with self._lock:
            msg = self._latest_scan
        if msg is None:
            return None

        w = int(self.map_meta['width'])
        h = int(self.map_meta['height'])
        res = float(self.map_meta['resolution'])
        ox = float(self.map_meta['origin_x'])
        oy = float(self.map_meta['origin_y'])
        free = self._map_free
        walls = self._map_walls
        field = self._map_field

        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        ranges = np.array(msg.ranges, dtype=np.float32)
        valid = np.isfinite(ranges) & (ranges > 0.15) & (ranges < 8.0)
        n_valid = int(valid.sum())
        if n_valid < 30:
            return None
        stride = max(1, n_valid // 90)
        angles = angles[valid][::stride]
        ranges = ranges[valid][::stride]
        long_ray = ranges[None, :] > 0.6

        def score_batch(cand_c_arr: Any, cand_r_arr: Any, deg: int) -> Any:
            th = math.radians(deg)
            a = angles + th
            dc = np.round((ranges * np.cos(a)) / res).astype(np.int32)
            dr = np.round(-(ranges * np.sin(a)) / res).astype(np.int32)
            cc = cand_c_arr[:, None] + dc[None, :]
            rr = cand_r_arr[:, None] + dr[None, :]
            inb = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
            ep = field[np.clip(rr, 0, h - 1), np.clip(cc, 0, w - 1)] * inb

            # Penalize rays passing through solid walls at 1/3 or 2/3 of range
            c1 = np.clip(cand_c_arr[:, None] + (dc // 3)[None, :], 0, w - 1)
            r1 = np.clip(cand_r_arr[:, None] + (dr // 3)[None, :], 0, h - 1)
            c2 = np.clip(cand_c_arr[:, None] + ((dc * 2) // 3)[None, :], 0, w - 1)
            r2 = np.clip(cand_r_arr[:, None] + ((dr * 2) // 3)[None, :], 0, h - 1)
            blocked = (walls[r1, c1] | walls[r2, c2]) & long_ray
            return (ep - 0.6 * blocked).mean(axis=1)

        # Stage 1: Coarse search across entire house floor (25cm) or local room neighborhood (15cm)
        step = 3 if (center is not None and radius_m is not None) else 5
        ys, xs = np.where(free[::step, ::step])
        if len(xs) == 0:
            return None
        cand_c = xs * step
        cand_r = ys * step
        if center is not None and radius_m is not None:
            sc = (center[0] - ox) / res
            sr = (h - 1) - (center[1] - oy) / res
            near = np.hypot(cand_c - sc, cand_r - sr) <= (radius_m / res)
            if near.any():
                cand_c = cand_c[near]
                cand_r = cand_r[near]

        cell_best = np.full(len(cand_c), -1.0, dtype=np.float32)
        cell_deg = np.zeros(len(cand_c), dtype=np.int32)
        for deg in range(0, 360, 5):
            scores = score_batch(cand_c, cand_r, deg)
            better = scores > cell_best
            cell_best[better] = scores[better]
            cell_deg[better] = deg

        # Select top-3 spatially distinct coarse peaks (>= 1.0m apart)
        sep_px = max(1.0, 1.0 / res)
        order = np.argsort(cell_best)[::-1]
        peaks: list[tuple[int, int, int]] = []
        for idx in order:
            c0, r0, d0 = int(cand_c[idx]), int(cand_r[idx]), int(cell_deg[idx])
            if all(math.hypot(c0 - pc, r0 - pr) >= sep_px for pc, pr, _ in peaks):
                peaks.append((c0, r0, d0))
                if len(peaks) >= 3:
                    break

        if not peaks:
            return None

        # Stage 2: Fine search around each top distinct peak at 5cm x 1deg
        refined: list[tuple[float, int, int, int]] = []
        for bc, br, bdeg in peaks:
            fc_list = np.arange(max(0, bc - 5), min(w, bc + 6))
            fr_list = np.arange(max(0, br - 5), min(h, br + 6))
            fc, fr = np.meshgrid(fc_list, fr_list)
            fc, fr = fc.ravel(), fr.ravel()
            keep = free[fr, fc]
            if keep.any():
                fc, fr = fc[keep], fr[keep]

            peak_score = -1.0
            peak_pose = (bc, br, bdeg)
            for deg in range(bdeg - 6, bdeg + 7, 1):
                scores = score_batch(fc, fr, deg)
                idx = int(np.argmax(scores))
                sc = float(scores[idx])
                if sc > peak_score:
                    peak_score = sc
                    peak_pose = (int(fc[idx]), int(fr[idx]), deg)
            refined.append((peak_score, peak_pose[0], peak_pose[1], peak_pose[2]))

        refined.sort(key=lambda item: item[0], reverse=True)
        best_score, c, r, deg = refined[0]
        second_score = refined[1][0] if len(refined) > 1 else 0.0

        wx = ox + c * res
        wy = oy + (h - 1 - r) * res
        wyaw = math.atan2(math.sin(math.radians(deg)), math.cos(math.radians(deg)))
        margin = best_score - second_score
        return wx, wy, wyaw, best_score, margin

    def _publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.frame_id
        # Zero timestamp tells AMCL to use the latest available TF (avoids future-extrapolation drops).
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        cov = [0.0] * 36
        cov[0] = 0.04   # ~20cm x std
        cov[7] = 0.04   # ~20cm y std
        cov[35] = 0.03  # ~10deg yaw std
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)

    def start_global_localization(self, from_auto: bool = False) -> tuple[int, dict[str, Any]]:
        with self._lock:
            if self.localizing:
                return 200, {'ok': True, 'message': 'Already finding room...'}
            if self._latest_scan is None or self._map_field is None:
                return 503, {'ok': False, 'error': 'Waiting for /scan_raw and house map'}
            if self._active_goal_handle is not None:
                try:
                    self._active_goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._active_goal_handle = None
            self.localizing = True
            self.nav_state = 'idle'
            self.target_room = None
            self.distance_remaining = None
            self._state_changed_at = time.monotonic()
            self._localize_cancel.clear()

        self.get_logger().info('HTTP API: Running instant 360-deg LiDAR correlative scan-matching...')
        threading.Thread(target=self._localize_worker, args=(from_auto,), daemon=True).start()
        return 202, {'ok': True, 'message': 'Finding my room via LiDAR...'}

    def _fallback_amcl_global_localization(self, reason: str, from_auto: bool = False) -> None:
        if from_auto and self.last_pose_yaml and os.path.isfile(self.last_pose_yaml):
            self.get_logger().info(f'{reason} — keeping saved pose from {self.last_pose_yaml}')
            return
        self.get_logger().warn(f'{reason} — falling back to AMCL /reinitialize_global_localization')
        if self.global_loc_client.service_is_ready() or self.global_loc_client.wait_for_service(timeout_sec=1.0):
            try:
                self.global_loc_client.call_async(Empty.Request())
            except Exception as exc:
                self.get_logger().warn(f'AMCL global localization fallback call failed: {exc}')
        with self._lock:
            self.nav_state = 'low_confidence'
            self._state_changed_at = time.monotonic()

    def _score_current_pose_against_scan(self) -> tuple[float | None, bool]:
        """Score the current/saved AMCL pose against the live LiDAR scan (zero motion)."""
        with self._lock:
            msg = self._latest_scan
            known = self.pose_known
            px, py, pyaw = self.pose_x, self.pose_y, self.pose_yaw
            unc = self.pose_uncertainty
        if (
            not known
            or msg is None
            or self._scan_matcher is None
            or not self._scan_matcher.ready
            or (unc is not None and unc > MAX_CONFIDENT_POSE_UNCERTAINTY)
        ):
            return None, False
        res = self._scan_matcher.score_pose_from_scan(
            msg.angle_min, msg.angle_increment, msg.ranges, px, py, pyaw
        )
        if res is None:
            return None, False
        return float(res[0]), bool(res[1])

    def _load_and_score_saved_pose(self) -> tuple[tuple[float, float, float] | None, float | None, bool]:
        """Read last persisted pose YAML and score it against the live LiDAR scan (zero motion)."""
        if not self.last_pose_yaml or not os.path.isfile(self.last_pose_yaml):
            return None, None, False
        with self._lock:
            msg = self._latest_scan
        if msg is None or self._scan_matcher is None or not self._scan_matcher.ready:
            return None, None, False
        try:
            with open(self.last_pose_yaml, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            sx = float(data['x'])
            sy = float(data['y'])
            syaw = float(data['yaw'])
            if not (math.isfinite(sx) and math.isfinite(sy) and math.isfinite(syaw)):
                return None, None, False
        except Exception:
            return None, None, False
        res = self._scan_matcher.score_pose_from_scan(
            msg.angle_min, msg.angle_increment, msg.ranges, sx, sy, syaw
        )
        if res is None:
            return (sx, sy, syaw), None, False
        return (sx, sy, syaw), float(res[0]), bool(res[1])

    def _localize_worker(self, from_auto: bool = False) -> None:
        try:
            t0 = time.monotonic()
            used_charger_prior: str | None = None
            match = None

            # Evaluate current/saved pose first so a weak match NEVER overrides a valid pose.
            cur_score, cur_free = self._score_current_pose_against_scan()
            cur_valid = bool(cur_free and cur_score is not None and cur_score >= DEFAULT_VERIFY_MIN_SCORE)
            saved_pose, saved_score, saved_free = self._load_and_score_saved_pose()
            saved_valid = bool(
                saved_pose is not None
                and saved_free
                and saved_score is not None
                and saved_score >= DEFAULT_VERIFY_MIN_SCORE
            )

            with self._lock:
                now = time.monotonic()
                batt_fresh = (
                    self.battery_mv is not None
                    and self.battery_updated_at > 0.0
                    and (now - self.battery_updated_at) <= self.battery_stale_sec
                )
                charging_now = bool(self.charging and batt_fresh)

            dock = self._resolve_charger_room() if charging_now else None
            if dock is not None:
                dock_room, dock_x, dock_y = dock
                local_match = self._run_lidar_scan_match(
                    center=(dock_x, dock_y),
                    radius_m=self.charger_room_radius_m,
                )
                if self._localize_cancel.is_set():
                    return
                local_accepted = False
                if local_match is not None and local_match[3] >= self.charger_min_scan_match_score:
                    if local_match[4] >= 0.06:
                        local_accepted = True
                    else:
                        local_cand = ScanMatchResult(
                            x=local_match[0],
                            y=local_match[1],
                            yaw=local_match[2],
                            score=local_match[3],
                            margin=local_match[4],
                            on_free_cell=(
                                self._scan_matcher.is_free_world(local_match[0], local_match[1])
                                if (self._scan_matcher is not None and self._scan_matcher.ready)
                                else True
                            ),
                            scope='room_scoped',
                        )
                        local_accepted, _ = evaluate_auto_localize_override(
                            candidate=local_cand,
                            current_score=None,
                            current_on_free_cell=False,
                            min_score=self.charger_min_scan_match_score,
                            min_margin=0.06,
                            verify_min_score=DEFAULT_VERIFY_MIN_SCORE,
                            saved_pose=saved_pose,
                            saved_score=saved_score,
                            saved_on_free_cell=saved_free,
                        )
                if local_accepted:
                    match = local_match
                    used_charger_prior = dock_room
                else:
                    lscore = local_match[3] if local_match is not None else -1.0
                    lmargin = local_match[4] if local_match is not None else -1.0
                    self.get_logger().warn(
                        f"Charger-room prior ('{dock_room}') scan-match below gate "
                        f'(score={lscore:.3f} < {self.charger_min_scan_match_score:.2f} '
                        f'or margin={lmargin:.3f} < 0.06) — '
                        'falling back to full-house scan-match'
                    )

            if match is None:
                match = self._run_lidar_scan_match()
                if self._localize_cancel.is_set():
                    return
                if match is None:
                    if cur_valid:
                        self.get_logger().info(
                            f'LiDAR scan-match had insufficient rays — keeping verified current pose '
                            f'(score={cur_score:.3f})'
                        )
                        return
                    self._fallback_amcl_global_localization(
                        'LiDAR scan-match had insufficient scan rays', from_auto=from_auto
                    )
                    return

            wx, wy, wyaw, score, margin = match
            elapsed = time.monotonic() - t0
            cand = ScanMatchResult(
                x=wx,
                y=wy,
                yaw=wyaw,
                score=score,
                margin=margin,
                on_free_cell=(
                    self._scan_matcher.is_free_world(wx, wy)
                    if (self._scan_matcher is not None and self._scan_matcher.ready)
                    else True
                ),
                scope='room_scoped' if used_charger_prior else 'full_house',
            )

            min_sc = self.charger_min_scan_match_score if used_charger_prior else self.min_scan_match_score
            min_mg = 0.06 if used_charger_prior else self.min_scan_match_margin
            accept, decision_reason = evaluate_auto_localize_override(
                candidate=cand,
                current_score=cur_score if from_auto else None,
                current_on_free_cell=cur_free if from_auto else False,
                min_score=min_sc,
                min_margin=min_mg,
                verify_min_score=DEFAULT_VERIFY_MIN_SCORE,
                min_improvement=DEFAULT_OVERRIDE_MIN_IMPROVEMENT,
                saved_pose=saved_pose,
                saved_score=saved_score,
                saved_on_free_cell=saved_free,
            )
            if not accept:
                if cur_valid and from_auto:
                    self.get_logger().info(
                        f'Auto-localize skipped override ({decision_reason}): keeping verified pose '
                        f'(cur_score={cur_score:.3f}, cand_score={score:.3f}, cand_margin={margin:.3f})'
                    )
                    return
                if charging_now and saved_valid and saved_pose is not None and saved_score is not None:
                    sx, sy, syaw = saved_pose
                    self._publish_initial_pose(sx, sy, syaw)
                    with self._lock:
                        self.pose_x = sx
                        self.pose_y = sy
                        self.pose_yaw = syaw
                        self.pose_uncertainty = round(max(0.05, 1.0 - saved_score), 3)
                        self.yaw_std = 0.1
                        self.pose_known = True
                        self.pose_updated_at = time.monotonic()
                        room_id, _ = self._nearest_room(sx, sy)
                        self.nav_state = 'localized'
                        self._state_changed_at = time.monotonic()
                    self.get_logger().info(
                        f'Scan-match rejected ({decision_reason}: score={score:.3f}, margin={margin:.3f}) '
                        f'while charging — restored verified saved pose '
                        f'room={room_id} pose=({sx:.2f}, {sy:.2f}, yaw={math.degrees(syaw):.0f}deg) '
                        f'saved_score={saved_score:.3f}'
                    )
                    return
                self._fallback_amcl_global_localization(
                    f'LiDAR scan-match rejected ({decision_reason}: score={score:.3f} < {min_sc:.2f} '
                    f'or margin={margin:.3f} < {min_mg:.2f})',
                    from_auto=from_auto,
                )
                return

            self._publish_initial_pose(wx, wy, wyaw)

            with self._lock:
                self.pose_x = wx
                self.pose_y = wy
                self.pose_yaw = wyaw
                self.pose_uncertainty = round(max(0.05, 1.0 - score), 3)
                self.yaw_std = 0.1
                self.pose_known = True
                self.pose_updated_at = time.monotonic()
                room_id, _ = self._nearest_room(wx, wy)
                self.nav_state = 'localized'
                self._state_changed_at = time.monotonic()

            self._save_last_pose(force=True)
            prior_note = f" via charger-room prior ('{used_charger_prior}')" if used_charger_prior else ''
            self.get_logger().info(
                f'LiDAR scan-match locked{prior_note} ({decision_reason}) in {elapsed:.2f}s! '
                f'room={room_id} pose=({wx:.2f}, {wy:.2f}, yaw={math.degrees(wyaw):.0f}deg) '
                f'score={score:.3f} margin={margin:.3f}'
            )
        finally:
            with self._lock:
                self.localizing = False

    def set_pose_room(self, room_raw: str) -> tuple[int, dict[str, Any]]:
        """Seed AMCL /initialpose to a named room, refined with room-scoped LiDAR scan-match."""
        key = room_raw.strip().lower()
        key = self.aliases.get(key, key)
        if key not in self.rooms:
            return 404, {'ok': False, 'error': f"Unknown room '{room_raw}'", 'rooms': sorted(self.rooms.keys())}

        target = self.rooms[key]
        wx = float(target['x'])
        wy = float(target['y'])
        wyaw = float(target.get('yaw', 0.0))
        refined_score: float | None = None

        match = self._run_lidar_scan_match(center=(wx, wy), radius_m=1.8)
        if match is not None and match[3] >= 0.45:
            wx, wy, wyaw, refined_score, _ = match

        self._publish_initial_pose(wx, wy, wyaw)

        with self._lock:
            self.pose_x = wx
            self.pose_y = wy
            self.pose_yaw = wyaw
            self.pose_uncertainty = 0.20 if refined_score is not None else 0.30
            self.yaw_std = 0.12 if refined_score is not None else 0.25
            self.pose_known = True
            self.pose_updated_at = time.monotonic()
            self.nav_state = 'localized'
            self._state_changed_at = time.monotonic()

        self._save_last_pose(force=True)
        label = key.replace('_', ' ').title()
        self.get_logger().info(
            f"HTTP API: Seeded AMCL pose to room '{key}' ({wx:.2f}, {wy:.2f}, "
            f"yaw={math.degrees(wyaw):.0f}deg, score={refined_score})"
        )
        return 200, {'ok': True, 'room': key, 'message': f'Location locked in {label}'}

    def set_explore(self, start: bool, *, unplugged_confirmed: bool = False) -> tuple[int, dict[str, Any]]:
        if start:
            blocked = self._check_drive_charger_guard(unplugged_confirmed=unplugged_confirmed)
            if blocked is not None:
                return blocked
        client = self.explore_start_client if start else self.explore_stop_client
        if not client.wait_for_service(timeout_sec=1.0):
            return 503, {'ok': False, 'error': 'frontier_explorer service not available'}
        client.call_async(Trigger.Request())
        with self._lock:
            self.exploring = start
            self._state_changed_at = time.monotonic()
        return 200, {'ok': True, 'exploring': start, 'message': 'Exploration started' if start else 'Exploration stopped'}

    # ---------- HTTP Server ----------

    def _create_http_server(self) -> TrackMateThreadingHTTPServer:
        node = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'
            timeout = 10.0

            def log_message(self, fmt: str, *args: Any) -> None:  # silence noisy per-poll logs
                return

            def _send_json(self, code: int, payload: dict[str, Any]) -> None:
                body = json.dumps(payload).encode('utf-8')
                self._headers_sent = True
                write_http_response(self, code, 'application/json', body, cache_control='no-store')

            def _send_bytes(self, code: int, content_type: str, body: bytes) -> None:
                self._headers_sent = True
                write_http_response(self, code, content_type, body, cache_control='public, max-age=60')

            def _authorize_post(self, path: str):
                provided = extract_token_from_headers(
                    authorization=self.headers.get('Authorization', ''),
                    x_trackmate_token=self.headers.get('X-TrackMate-Token', ''),
                )
                return node.auth_policy.authorize_post(path, provided)

            def _authorize_master(self):
                provided = extract_token_from_headers(
                    authorization=self.headers.get('Authorization', ''),
                    x_trackmate_token=self.headers.get('X-TrackMate-Token', ''),
                )
                return node.auth_policy.authorize_master(provided)

            def do_OPTIONS(self) -> None:
                self._headers_sent = False
                try:
                    self._headers_sent = True
                    self.send_response(204)
                    self.send_header('Content-Length', '0')
                    self.send_header('Connection', 'close')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
                    self.send_header(
                        'Access-Control-Allow-Headers',
                        'Content-Type, Authorization, X-TrackMate-Token, Idempotency-Key, X-Idempotency-Key',
                    )
                    self.end_headers()
                    self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
                    return
                except Exception as exc:
                    node.get_logger().error(f'HTTP OPTIONS error on {self.path}: {exc}')
                    if not self._headers_sent:
                        self._send_json(500, {'ok': False, 'error': 'Internal server error'})

            def do_GET(self) -> None:
                self._headers_sent = False
                try:
                    self._handle_get()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
                    return
                except Exception as exc:
                    node.get_logger().error(f'HTTP GET error on {self.path}: {exc}')
                    if not self._headers_sent:
                        self._send_json(500, {'ok': False, 'error': 'Internal server error'})

            def _handle_get(self) -> None:
                parsed_url = urllib.parse.urlparse(self.path)
                path = parsed_url.path.rstrip('/')
                query = urllib.parse.parse_qs(parsed_url.query)
                if path == '/api/health':
                    health = {'status': 'ok', 'app': 'trackmate_api'}
                    health.update(read_system_metrics())
                    self._send_json(200, health)
                elif path == '/api/health/full':
                    decision = self._authorize_master()
                    if not decision.allowed:
                        self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                        return
                    self._send_json(200, node.get_full_health_payload())
                elif path == '/api/camera/snapshot':
                    decision = self._authorize_master()
                    if not decision.allowed:
                        self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                        return
                    topic = sanitize_camera_topic((query.get('topic') or [None])[0])
                    if topic is None:
                        self._send_json(400, {'ok': False, 'error': 'Invalid camera topic'})
                        return
                    self._headers_sent = True
                    proxy_camera_snapshot(self, topic=topic)
                elif path == '/api/camera/stream':
                    decision = self._authorize_master()
                    if not decision.allowed:
                        self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                        return
                    topic = sanitize_camera_topic((query.get('topic') or [None])[0])
                    if topic is None:
                        self._send_json(400, {'ok': False, 'error': 'Invalid camera topic'})
                        return
                    quality = parse_camera_quality((query.get('quality') or [None])[0])
                    self._headers_sent = True
                    proxy_camera_stream(
                        self,
                        topic=topic,
                        quality=quality,
                        stream_semaphore=node._camera_stream_sem,
                    )
                elif path == '/api/status':
                    self._send_json(200, node.get_status_payload())
                elif path == '/api/rooms':
                    self._send_json(200, node.get_rooms_payload())
                elif path == '/api/show/list':
                    self._send_json(200, node.get_shows_payload())
                elif path == '/api/map.png':
                    if node.map_png:
                        self._send_bytes(200, 'image/png', node.map_png)
                    else:
                        self._send_json(404, {'ok': False, 'error': 'Map PNG not available'})
                elif path == '/api/memory/recent':
                    decision = self._authorize_master()
                    if not decision.allowed:
                        self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                        return
                    if node.memory is None:
                        self._send_json(503, {'ok': False, 'error': 'Memory store unavailable'})
                        return
                    try:
                        lim = int((query.get('limit') or ['50'])[0])
                    except ValueError:
                        lim = 50
                    ev_type = (query.get('type') or [''])[0].strip() or None
                    events = node.memory.get_recent(limit=lim, event_type=ev_type)
                    self._send_json(200, {'ok': True, 'count': len(events), 'events': events})
                elif path == '/api/memory/failures':
                    decision = self._authorize_master()
                    if not decision.allowed:
                        self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                        return
                    if node.memory is None:
                        self._send_json(503, {'ok': False, 'error': 'Memory store unavailable'})
                        return
                    try:
                        lim = int((query.get('limit') or ['20'])[0])
                    except ValueError:
                        lim = 20
                    failures = node.memory.get_failures(limit=lim)
                    self._send_json(200, {'ok': True, 'count': len(failures), 'failures': failures})
                elif path == '/api/wifi_survey/status':
                    decision = self._authorize_master()
                    if not decision.allowed:
                        self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                        return
                    payload = {'ok': True}
                    payload.update(node.wifi_logger.get_status())
                    self._send_json(200, payload)
                elif path == '/api/wifi_heatmap.png':
                    decision = self._authorize_master()
                    if not decision.allowed:
                        self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                        return
                    band = (query.get('band') or [''])[0].strip() or None
                    png_bytes = node.get_wifi_heatmap_png(band_filter=band)
                    if png_bytes:
                        self._send_bytes(200, 'image/png', png_bytes)
                    else:
                        self._send_json(404, {'ok': False, 'error': 'No Wi-Fi survey samples available'})
                else:
                    if (
                        path != '/api'
                        and not path.startswith('/api/')
                        and node.web_app_dir
                        and serve_static_webapp(self, node.web_app_dir, parsed_url.path)
                    ):
                        return
                    self._send_json(404, {'ok': False, 'error': f'Not found: {path}'})

            def do_POST(self) -> None:
                self._headers_sent = False
                try:
                    self._handle_post()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
                    return
                except Exception as exc:
                    node.get_logger().error(f'HTTP POST error on {self.path}: {exc}')
                    if not self._headers_sent:
                        self._send_json(500, {'ok': False, 'error': 'Internal server error'})

            def _handle_post(self) -> None:
                parsed_url = urllib.parse.urlparse(self.path)
                path = parsed_url.path.rstrip('/')
                query = urllib.parse.parse_qs(parsed_url.query)
                decision = self._authorize_post(path)
                if not decision.allowed:
                    self._send_json(decision.status_code, {'ok': False, 'error': decision.error})
                    return
                # Safely parse & drain request body
                body_data: dict[str, Any] = {}
                raw_len = self.headers.get('Content-Length')
                if raw_len is not None and raw_len.strip() != '':
                    try:
                        length = int(raw_len.strip())
                    except ValueError:
                        self._send_json(400, {'ok': False, 'error': 'Invalid Content-Length header'})
                        return
                    if length < 0 or length > MAX_HTTP_BODY_BYTES:
                        self._send_json(400, {'ok': False, 'error': 'Content-Length out of bounds'})
                        return
                    if length > 0:
                        raw_body = self.rfile.read(length)
                        try:
                            parsed_body = json.loads(raw_body.decode('utf-8', 'ignore'))
                            if isinstance(parsed_body, dict):
                                body_data = parsed_body
                        except Exception:
                            pass

                q_unplugged = (query.get('unplugged') or [''])[0].strip().lower() in ('1', 'true', 'yes')
                unplugged_confirmed = bool(q_unplugged or body_data.get('unplugged') is True)

                if path.startswith('/api/go/'):
                    room = urllib.parse.unquote(path[len('/api/go/'):])
                    idem_key = (
                        self.headers.get('Idempotency-Key')
                        or self.headers.get('X-Idempotency-Key')
                        or ''
                    ).strip() or None
                    code, payload = node.go_to_room(
                        room,
                        unplugged_confirmed=unplugged_confirmed,
                        idempotency_key=idem_key,
                        auth_role=decision.role,
                    )
                    self._send_json(code, payload)
                elif path == '/api/unplug':
                    code, payload = node.confirm_unplugged()
                    self._send_json(code, payload)
                elif path == '/api/drive':
                    code, payload = node.manual_drive(
                        body_data.get('linear', 0.0),
                        body_data.get('angular', 0.0),
                        unplugged_confirmed=unplugged_confirmed,
                    )
                    self._send_json(code, payload)
                elif path == '/api/drive/stop':
                    code, payload = node.manual_drive_stop()
                    self._send_json(code, payload)
                elif path == '/api/stop':
                    with node._lock:
                        node._drive_guard.stop()
                    code, payload = node.emergency_stop()
                    self._send_json(code, payload)
                elif path == '/api/localize':
                    code, payload = node.start_global_localization()
                    self._send_json(code, payload)
                elif path.startswith('/api/pose/'):
                    room = urllib.parse.unquote(path[len('/api/pose/'):])
                    code, payload = node.set_pose_room(room)
                    self._send_json(code, payload)
                elif path == '/api/explore/start':
                    code, payload = node.set_explore(True, unplugged_confirmed=unplugged_confirmed)
                    self._send_json(code, payload)
                elif path == '/api/explore/stop':
                    code, payload = node.set_explore(False)
                    self._send_json(code, payload)
                elif path == '/api/memory/note':
                    if node.memory is None:
                        self._send_json(503, {'ok': False, 'error': 'Memory store unavailable'})
                        return
                    text = str(body_data.get('text') or '').strip()
                    if not text:
                        self._send_json(400, {'ok': False, 'error': 'Non-empty "text" field required'})
                        return
                    note_type = str(body_data.get('type') or 'note').strip().lower()
                    if note_type not in VALID_NOTE_TYPES:
                        note_type = 'note'
                    note_room = str(body_data.get('room') or '').strip().lower() or None
                    detail: dict[str, Any] = {'text': text[:500]}
                    if isinstance(body_data.get('detail'), dict):
                        detail.update(body_data['detail'])
                    node._log_event_safe(note_type, room=note_room, detail=detail)
                    self._send_json(201, {'ok': True, 'type': note_type, 'text': detail['text']})
                elif path == '/api/show/start':
                    show_name = str(body_data.get('name') or '').strip().lower()
                    want_dance = bool(body_data.get('dance') is True)
                    raw_tune = body_data.get('tune')
                    want_tune = bool(raw_tune) if isinstance(raw_tune, bool) else None
                    tune_name = str(body_data.get('tune_name') or '').strip().lower() or None
                    quiet_override = bool(
                        body_data.get('quiet_override') is True
                        or body_data.get('override_quiet_hours') is True
                    )
                    source = str(body_data.get('source') or 'api').strip().lower()
                    code, payload = node.start_show(
                        show_name,
                        role=decision.role,
                        dance=want_dance,
                        tune=want_tune,
                        tune_name=tune_name,
                        quiet_override=quiet_override,
                        source=source,
                        unplugged_confirmed=unplugged_confirmed,
                    )
                    self._send_json(code, payload)
                elif path == '/api/show/stop':
                    code, payload = node.stop_show(reason='api_stop')
                    self._send_json(code, payload)
                elif path == '/api/show/patrol_lights':
                    if decision.role != 'master':
                        self._send_json(403, {'ok': False, 'error': 'Forbidden: master token required'})
                    else:
                        enabled = bool(body_data.get('enabled') is True)
                        with node._lock:
                            node.patrol_lights_enabled = enabled
                        if not enabled:
                            node._publish_rgb((0, 0, 0), (0, 0, 0))
                        self._send_json(200, {'ok': True, 'patrol_lights': enabled})
                elif path == '/api/safety/override':
                    if decision.role != 'master':
                        self._send_json(403, {'ok': False, 'error': 'Forbidden: master token required'})
                    else:
                        code, payload = node.send_safety_override(body_data, caller=f'trackmate_api:{decision.role}')
                        self._send_json(code, payload)
                elif path == '/api/wifi_survey/start':
                    if decision.role != 'master':
                        self._send_json(403, {'ok': False, 'error': 'Forbidden: master token required'})
                    else:
                        mode = str(body_data.get('mode') or 'continuous').strip().lower()
                        if mode == 'waypoint':
                            try:
                                n_samples = int(body_data.get('samples', 5))
                            except (TypeError, ValueError):
                                n_samples = 5
                            res = node.record_wifi_waypoint(samples=n_samples)
                            node.invalidate_wifi_heatmap_cache()
                            payload = {
                                'ok': bool(res.accepted),
                                'accepted': bool(res.accepted),
                                'drop_reason': res.drop_reason,
                                'message': 'Waypoint recorded' if res.accepted else f'Waypoint dropped: {res.drop_reason}',
                            }
                            payload.update(node.wifi_logger.get_status())
                            self._send_json(200 if res.accepted else 409, payload)
                        else:
                            node.wifi_logger.start('continuous')
                            payload = {'ok': True, 'message': 'Manual Wi-Fi survey started'}
                            payload.update(node.wifi_logger.get_status())
                            self._send_json(200, payload)
                elif path == '/api/wifi_survey/stop':
                    if decision.role != 'master':
                        self._send_json(403, {'ok': False, 'error': 'Forbidden: master token required'})
                    else:
                        node.wifi_logger.stop()
                        node.invalidate_wifi_heatmap_cache()
                        payload = {'ok': True, 'message': 'Manual Wi-Fi survey stopped'}
                        payload.update(node.wifi_logger.get_status())
                        self._send_json(200, payload)
                elif path == '/api/health/probe':
                    if decision.role != 'master':
                        self._send_json(403, {'ok': False, 'error': 'Forbidden: master token required'})
                    else:
                        code, payload = node.run_health_probe_payload()
                        self._send_json(code, payload)
                elif path.startswith('/api/show/'):
                    show_name = urllib.parse.unquote(path[len('/api/show/'):]).strip().lower()
                    if show_name in ('off', 'stop'):
                        code, payload = node.stop_show(reason='api_stop')
                        self._send_json(code, payload)
                    else:
                        code, payload = node.start_show(
                            show_name,
                            role=decision.role,
                            dance=False,
                            tune=None,
                            unplugged_confirmed=unplugged_confirmed,
                        )
                        self._send_json(code, payload)
                else:
                    if (
                        path != '/api'
                        and not path.startswith('/api/')
                        and node.web_app_dir
                        and serve_static_webapp(self, node.web_app_dir, parsed_url.path)
                    ):
                        return
                    self._send_json(404, {'ok': False, 'error': f'Not found: {path}'})

        return TrackMateThreadingHTTPServer((self.bind_host, self.port), Handler)

    def get_full_health_payload(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            batt_fresh = (
                self.battery_mv is not None
                and self.battery_updated_at > 0.0
                and (now - self.battery_updated_at) <= self.battery_stale_sec
            )
            batt_mv = self.battery_mv if batt_fresh else None
            batt_pct = self.battery_pct if batt_fresh else None
            batt_stale = self.battery_mv is not None and not batt_fresh
            charging_now = bool(self.charging and batt_fresh)
            charging_src = self.charging_source if charging_now else None
            low_batt = batt_pct is not None and batt_pct < LOW_BATTERY_PCT
            scan_age = (now - self._latest_scan_at) if self._latest_scan_at > 0.0 else None
            scan_hz: float | None = None
            if len(self._scan_times) >= 2:
                dt = self._scan_times[-1] - self._scan_times[0]
                if dt > 0.0:
                    scan_hz = round((len(self._scan_times) - 1) / dt, 1)
            pose_confident = self.pose_known and (
                self.pose_uncertainty is None
                or self.pose_uncertainty <= MAX_CONFIDENT_POSE_UNCERTAINTY
            )
            room_id, _ = self._nearest_room(self.pose_x, self.pose_y) if pose_confident else (None, None)
            ros_ctx: dict[str, Any] = {
                'battery_mv': batt_mv,
                'battery_pct': batt_pct,
                'battery_stale': batt_stale,
                'charging': charging_now,
                'charging_source': charging_src,
                'low_battery': low_batt,
                'pose_known': self.pose_known,
                'pose_uncertainty': self.pose_uncertainty,
                'room': room_id or 'unknown',
                'moving': self.localizing or self.nav_state in ('navigating', 'recovering') or self.exploring,
                'nav_state': self.nav_state,
                'scan_age_sec': scan_age,
                'scan_hz': scan_hz,
            }
            last_probe = self._last_health_probe

        recent_failures_count = 0
        if self.memory is not None:
            try:
                recent_failures_count = count_recent_failures(
                    self.memory.get_failures(limit=50),
                    max_age_sec=86400.0,
                )
            except Exception:
                recent_failures_count = 0
        ros_ctx['recent_failures_count'] = recent_failures_count
        ros_ctx['system'] = read_system_metrics()

        jetson_url = derive_peer_health_url(iface='eth0', peer_last_octet=2, port=8091)
        return build_pi5_health_report(
            ros_ctx,
            jetson_base_url=jetson_url,
            last_probe=last_probe,
        )

    def run_health_probe_payload(self) -> tuple[int, dict[str, Any]]:
        if not self._health_probe_lock.acquire(blocking=False):
            return 409, {'ok': False, 'error': 'Flood probe already running'}
        try:
            jetson_url = derive_peer_health_url(iface='eth0', peer_last_octet=2, port=8091)
            result = run_live_flood_probe(jetson_base_url=jetson_url, duration_sec=2.0)
            with self._lock:
                self._last_health_probe = result
            return 200, result
        finally:
            self._health_probe_lock.release()

    def _current_wifi_pose_sample(self) -> PoseSample | None:
        with self._lock:
            if not self.pose_known or self.pose_updated_at <= 0.0 or self.pose_uncertainty is None:
                return None
            age_ms = max(0.0, (time.monotonic() - self.pose_updated_at) * 1000.0)
            px, py = self.pose_x, self.pose_y
            cov_x, cov_y, cov_yaw = self.pose_cov_x, self.pose_cov_y, self.pose_cov_yaw
            tf_buf = self.tf_buffer

        if age_ms > 500.0 and tf_buf is not None:
            try:
                tf = tf_buf.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
                now_msg = self.get_clock().now().to_msg()
                tf_age_ms = compute_tf_age_ms(
                    tf.header.stamp.sec,
                    tf.header.stamp.nanosec,
                    now_msg.sec,
                    now_msg.nanosec,
                )
                return PoseSample(
                    x=float(tf.transform.translation.x),
                    y=float(tf.transform.translation.y),
                    cov_x=cov_x,
                    cov_y=cov_y,
                    cov_yaw=cov_yaw,
                    pose_age_ms=tf_age_ms,
                )
            except Exception:
                pass

        return PoseSample(
            x=px,
            y=py,
            cov_x=cov_x,
            cov_y=cov_y,
            cov_yaw=cov_yaw,
            pose_age_ms=age_ms,
        )

    def _wifi_survey_tick(self) -> None:
        if not (self.wifi_logger.active and self.wifi_logger.mode == 'continuous'):
            return
        pose = self._current_wifi_pose_sample()
        rf = collect_wifi_sample(iface=self.wifi_iface)
        self.wifi_logger.record_sample(pose, rf, mode='continuous')

    def record_wifi_waypoint(self, *, samples: int = 5):
        return self.wifi_logger.record_waypoint_average(
            self._current_wifi_pose_sample,
            lambda: collect_wifi_sample(iface=self.wifi_iface),
            samples=samples,
            interval_sec=0.2,
        )

    def invalidate_wifi_heatmap_cache(self) -> None:
        with self._lock:
            self._wifi_heatmap_cache = None

    def get_wifi_heatmap_png(self, *, band_filter: str | None = None) -> bytes | None:
        csv_path = self.wifi_logger.csv_path
        if not csv_path or not os.path.isfile(csv_path):
            return None
        try:
            st = os.stat(csv_path)
            key = (int(st.st_mtime_ns), int(st.st_size), (band_filter or 'all').strip().lower())
        except OSError:
            return None
        with self._lock:
            if self._wifi_heatmap_cache is not None and self._wifi_heatmap_cache[0] == key:
                return self._wifi_heatmap_cache[1]
        samples = load_wifi_csv_samples(csv_path, band_filter=band_filter)
        png_bytes, _stats = render_wifi_heatmap_overlay_png(
            self.map_yaml,
            samples,
            band_filter=band_filter,
        )
        if png_bytes is not None:
            with self._lock:
                self._wifi_heatmap_cache = (key, png_bytes)
        return png_bytes

    def send_safety_override(
        self,
        body_data: dict[str, Any],
        *,
        caller: str = 'trackmate_api:master',
    ) -> tuple[int, dict[str, Any]]:
        """Forward a Bearer-authenticated override strictly over local chmod-0600 Unix domain socket."""
        import socket as _socket

        payload = {
            'requested_mode': int(body_data.get('requested_mode', 0)),
            'override_type': str(body_data.get('override_type') or ''),
            'override_reason': str(body_data.get('override_reason') or ''),
            'torque_off': bool(body_data.get('torque_off', False)),
            'caller': caller,
        }
        sock_path = self.safety_override_socket
        cli = _socket.socket(_socket.AF_UNIX, _socket.SOCK_STREAM)
        cli.settimeout(2.0)
        try:
            cli.connect(sock_path)
            cli.sendall((json.dumps(payload) + '\n').encode('utf-8'))
            chunks: list[bytes] = []
            total = 0
            while total < 16384:
                data = cli.recv(4096)
                if not data:
                    break
                chunks.append(data)
                total += len(data)
                if b'\n' in data:
                    break
            raw = b''.join(chunks).split(b'\n', 1)[0].decode('utf-8', 'ignore').strip()
            resp = json.loads(raw) if raw else {'accepted': False, 'status_code': 502, 'reason': 'Empty response'}
            status_code = int(resp.get('status_code', 200 if resp.get('accepted') else 409))
            resp['ok'] = bool(resp.get('accepted', False))
            return status_code, resp
        except OSError as exc:
            return 503, {
                'ok': False,
                'accepted': False,
                'error': f'Safety supervisor Unix socket unavailable ({sock_path}): {exc}',
            }
        except Exception as exc:
            return 500, {
                'ok': False,
                'accepted': False,
                'error': f'Safety override forwarding error: {exc}',
            }
        finally:
            cli.close()

    def destroy_node(self) -> bool:
        try:
            self._httpd.shutdown()
            self._httpd.server_close()
        except Exception:
            pass
        if getattr(self, 'memory', None) is not None:
            self.memory.close()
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
