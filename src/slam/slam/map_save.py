#!/usr/bin/env python3
# encoding: utf-8
"""ROS 2 service wrapper around nav2_map_server map_saver_cli.

Honours the requested map name, avoids shell interpolation, and checks
map_saver_cli's return code so failures are reported honestly.
"""

from __future__ import annotations

import os
import re
import subprocess
from pathlib import Path

try:
    import rclpy
    from rclpy.node import Node
    from slam_toolbox.srv import SaveMap
    from std_srvs.srv import Trigger
except ImportError:  # pragma: no cover - unit tests without ROS runtime
    rclpy = None  # type: ignore
    Node = object  # type: ignore
    SaveMap = None  # type: ignore
    Trigger = None  # type: ignore

DEFAULT_MAPS_DIR = os.path.expanduser('~/ros2_ws/src/slam/maps')
_SAFE_NAME_RE = re.compile(r'^[A-Za-z0-9._-]+$')


def resolve_map_target(requested_name: str, maps_dir: str = DEFAULT_MAPS_DIR) -> Path:
    """Resolve and validate the target map file prefix inside `maps_dir`."""
    cleaned = (requested_name or '').strip()
    if not cleaned:
        cleaned = 'map_01'
    # Strip optional .yaml/.pgm suffix if caller passed a filename
    for ext in ('.yaml', '.pgm'):
        if cleaned.endswith(ext):
            cleaned = cleaned[: -len(ext)]
    base = Path(cleaned).name
    if not base or base in ('.', '..') or not _SAFE_NAME_RE.match(base):
        raise ValueError(f'Invalid map name: {requested_name!r}')
    return Path(maps_dir) / base


def save_map_cli(
    requested_name: str,
    *,
    maps_dir: str = DEFAULT_MAPS_DIR,
    timeout_sec: float = 30.0,
    run_fn=subprocess.run,
) -> tuple[bool, str]:
    """Run nav2_map_server map_saver_cli without shell interpolation and check exit code."""
    try:
        target = resolve_map_target(requested_name, maps_dir=maps_dir)
    except ValueError as exc:
        return False, str(exc)

    os.makedirs(target.parent, exist_ok=True)
    cmd = [
        'ros2',
        'run',
        'nav2_map_server',
        'map_saver_cli',
        '-f',
        str(target),
        '--ros-args',
        '-p',
        'map_subscribe_transient_local:=true',
    ]
    try:
        proc = run_fn(cmd, capture_output=True, text=True, timeout=timeout_sec, check=False)
    except Exception as exc:
        return False, f'map_saver_cli exception: {exc}'

    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout or '').strip()
        return False, f'map_saver_cli failed (rc={proc.returncode}): {err}'
    return True, f'Saved map to {target}'


class MapSaveNode(Node):
    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.create_service(SaveMap, '/slam_toolbox/save_map', self.save_srv_callback)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('map_save_node ready')

    def get_node_state(self, _request, response):
        response.success = True
        return response

    def save_srv_callback(self, request, response):
        requested = getattr(getattr(request, 'name', None), 'data', '') or ''
        ok, msg = save_map_cli(requested)
        if ok:
            self.get_logger().info(msg)
            if hasattr(response, 'result'):
                response.result = getattr(SaveMap.Response, 'RESULT_SUCCESS', 0)
        else:
            self.get_logger().error(msg)
            if hasattr(response, 'result'):
                response.result = getattr(SaveMap.Response, 'RESULT_UNDEFINED_FAILURE', 255)
        return response


def main() -> None:
    rclpy.init()
    node = MapSaveNode('map_save_node')
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
