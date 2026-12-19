"""Unit tests for TrackMate's guarded Rumi driving proxy (`rumi_cmd_vel_guard`).

Covers clamping, NaN/inf rejection, dead-man zero bursts, <=10 Hz rate limiting,
output-path invariants, and `enable_rumi_driving=false` launch behavior with
zero hardware/tank movement.
"""

from __future__ import annotations

import ast
import importlib.util
import math
import os
import sys
import unittest

SLAM_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'slam'))
LAUNCH_FILE = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'launch', 'house_nav.launch.py')
)
sys.path.insert(0, SLAM_DIR)

from rumi_cmd_vel_guard import (
    DEFAULT_MAX_ANGULAR_Z,
    DEFAULT_MAX_LINEAR_X,
    INPUT_TOPIC,
    OUTPUT_TOPIC,
    RumiCmdVelGuardState,
)


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, sec: float) -> None:
        self.now += sec


def _collect_nodes_and_params(actions):
    """Recursively collect ROS 2 Node actions from LaunchDescription actions."""
    found = []
    for action in actions:
        sub = []
        if hasattr(action, 'get_sub_entities'):
            try:
                sub = list(action.get_sub_entities())
            except Exception:
                sub = []
        if hasattr(action, '_Node__node_executable') or action.__class__.__name__ == 'Node':
            found.append(action)
        if sub:
            found.extend(_collect_nodes_and_params(sub))
    return found


class RumiCmdVelGuardTests(unittest.TestCase):
    def test_topic_invariants_use_audited_clamped_path_only(self):
        self.assertEqual(INPUT_TOPIC, '/rumi/cmd_vel')
        self.assertEqual(OUTPUT_TOPIC, 'cmd_vel')
        self.assertNotIn('controller', OUTPUT_TOPIC)
        self.assertNotIn('app', OUTPUT_TOPIC)
        self.assertNotIn('motor', OUTPUT_TOPIC)

    def test_over_cap_linear_and_angular_clamped(self):
        clock = FakeClock()
        guard = RumiCmdVelGuardState(clock=clock)

        # Positive over-cap
        act = guard.on_twist(lx=0.80, ly=0.5, lz=0.3, ax=1.0, ay=-1.0, az=1.25)
        self.assertTrue(act.publish)
        self.assertAlmostEqual(act.vx, DEFAULT_MAX_LINEAR_X, places=6)
        self.assertAlmostEqual(act.wz, DEFAULT_MAX_ANGULAR_Z, places=6)

        # Negative over-cap after rate window
        clock.advance(0.11)
        act = guard.on_twist(lx=-0.50, az=-0.95)
        self.assertTrue(act.publish)
        self.assertAlmostEqual(act.vx, -0.15, places=6)
        self.assertAlmostEqual(act.wz, -0.40, places=6)

        # In-range values pass through unchanged
        clock.advance(0.11)
        act = guard.on_twist(lx=0.12, az=-0.25)
        self.assertTrue(act.publish)
        self.assertAlmostEqual(act.vx, 0.12, places=6)
        self.assertAlmostEqual(act.wz, -0.25, places=6)

    def test_non_planar_fields_forced_to_zero(self):
        clock = FakeClock()
        guard = RumiCmdVelGuardState(clock=clock)

        # Only non-planar fields non-zero -> treated as zero, stays disarmed
        act = guard.on_twist(lx=0.0, ly=0.2, lz=0.5, ax=0.4, ay=0.3, az=0.0)
        self.assertTrue(act.publish)
        self.assertEqual(act.vx, 0.0)
        self.assertEqual(act.wz, 0.0)
        self.assertFalse(guard.armed)

    def test_nan_and_inf_rejected_to_zero_and_logged_once(self):
        bad_cases = [
            {'lx': float('nan')},
            {'lx': float('inf')},
            {'lx': float('-inf')},
            {'az': float('nan')},
            {'az': float('inf')},
            {'ly': float('nan'), 'lx': 0.10},
            {'lz': float('inf'), 'lx': 0.10},
            {'ax': float('-inf'), 'az': 0.20},
            {'ay': float('nan'), 'az': 0.20},
        ]
        for kwargs in bad_cases:
            with self.subTest(kwargs=kwargs):
                clock = FakeClock()
                guard = RumiCmdVelGuardState(clock=clock)

                # First arm with a valid drive command
                ok = guard.on_twist(lx=0.10, az=0.20)
                self.assertTrue(ok.publish)
                self.assertTrue(guard.armed)

                # Invalid Twist arrives after rate interval -> zero published, log_invalid=True
                clock.advance(0.15)
                bad = guard.on_twist(**kwargs)
                self.assertTrue(bad.publish)
                self.assertEqual(bad.vx, 0.0)
                self.assertEqual(bad.wz, 0.0)
                self.assertTrue(bad.log_invalid)
                self.assertFalse(guard.armed)

                # Repeated invalid Twist -> still zero, log_invalid=False (log once)
                clock.advance(0.15)
                bad2 = guard.on_twist(**kwargs)
                self.assertTrue(bad2.publish)
                self.assertEqual(bad2.vx, 0.0)
                self.assertEqual(bad2.wz, 0.0)
                self.assertFalse(bad2.log_invalid)
                self.assertEqual(guard.invalid_count, 2)

                # Valid Twist clears log-once latch
                clock.advance(0.15)
                ok2 = guard.on_twist(lx=0.05, az=0.0)
                self.assertTrue(ok2.publish)
                clock.advance(0.15)
                bad3 = guard.on_twist(**kwargs)
                self.assertTrue(bad3.log_invalid)
                self.assertEqual(bad3.vx, 0.0)
                self.assertEqual(bad3.wz, 0.0)

    def test_stale_input_produces_zero_burst_then_silence(self):
        clock = FakeClock()
        guard = RumiCmdVelGuardState(timeout_sec=0.5, max_rate_hz=10.0, zero_burst_count=2, clock=clock)

        act = guard.on_twist(lx=0.12, az=0.0)
        self.assertTrue(act.publish)
        self.assertTrue(guard.armed)

        # Within 0.5s: no timeout
        clock.advance(0.45)
        self.assertFalse(guard.tick().publish)

        # Crosses 0.5s: emits first zero ('timeout'), disarms
        clock.advance(0.06)
        t1 = guard.tick()
        self.assertTrue(t1.publish)
        self.assertEqual(t1.reason, 'timeout')
        self.assertEqual((t1.vx, t1.wz), (0.0, 0.0))
        self.assertFalse(guard.armed)
        self.assertEqual(guard.trip_count, 1)

        # Too early for second burst (< 0.10s) -> held for <=10 Hz rate limit
        clock.advance(0.05)
        self.assertFalse(guard.tick().publish)

        # At >= 0.10s: emits follow-up zero burst
        clock.advance(0.05)
        t2 = guard.tick()
        self.assertTrue(t2.publish)
        self.assertEqual(t2.reason, 'burst')
        self.assertEqual((t2.vx, t2.wz), (0.0, 0.0))

        # Afterward: complete silence indefinitely
        for _ in range(40):
            clock.advance(0.1)
            t = guard.tick()
            self.assertFalse(t.publish)
            self.assertEqual(t.reason, 'idle')

    def test_rate_limit_caps_output_at_10hz_and_flushes_latest(self):
        clock = FakeClock()
        guard = RumiCmdVelGuardState(max_rate_hz=10.0, timeout_sec=0.5, clock=clock)

        publish_times: list[float] = []
        published_vx: list[float] = []

        # Feed 50 Hz stream for 1.0 second (50 samples, 20 ms apart)
        for i in range(50):
            vx_in = 0.05 + 0.002 * i
            act = guard.on_twist(lx=vx_in, az=0.0)
            if act.publish:
                publish_times.append(clock.now)
                published_vx.append(act.vx)
            clock.advance(0.02)
            t = guard.tick()
            if t.publish:
                publish_times.append(clock.now)
                published_vx.append(t.vx)

        # Must never exceed 10 Hz (every adjacent pair >= 0.10 s apart)
        self.assertGreaterEqual(len(publish_times), 9)
        self.assertLessEqual(len(publish_times), 11)
        for t_prev, t_curr in zip(publish_times, publish_times[1:]):
            self.assertGreaterEqual(t_curr - t_prev, 0.10 - 1e-6)
        # All emitted values must remain within cap
        for vx in published_vx:
            self.assertLessEqual(abs(vx), DEFAULT_MAX_LINEAR_X + 1e-9)

    def test_explicit_zero_disarms_and_stays_silent(self):
        clock = FakeClock()
        guard = RumiCmdVelGuardState(timeout_sec=0.5, max_rate_hz=10.0, clock=clock)

        guard.on_twist(lx=0.10, az=0.20)
        clock.advance(0.20)
        stop = guard.on_twist(lx=0.0, az=0.0)
        self.assertTrue(stop.publish)
        self.assertEqual((stop.vx, stop.wz), (0.0, 0.0))
        self.assertFalse(guard.armed)

        for _ in range(20):
            clock.advance(0.1)
            self.assertFalse(guard.tick().publish)
        self.assertEqual(guard.trip_count, 0)


class HouseNavLaunchRumiFlagTests(unittest.TestCase):
    def test_launch_file_default_flag_is_false(self):
        with open(LAUNCH_FILE, 'r', encoding='utf-8') as f:
            src = f.read()
        self.assertIn("DeclareLaunchArgument('enable_rumi_driving', default_value='false')", src)
        self.assertIn("DeclareLaunchArgument('patrol_lookaround', default_value='false')", src)

    def test_rosbridge_topics_glob_helper_and_launch_actions(self):
        # Always verify topics_glob logic cleanly even without ROS 2 installed locally.
        with open(LAUNCH_FILE, 'r', encoding='utf-8') as f:
            src = f.read()

        # Check static rosbridge allowlist structure when ROS 2 launch packages aren't imported
        try:
            spec = importlib.util.spec_from_file_location('house_nav_launch', LAUNCH_FILE)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            ros_launch_available = True
        except ImportError:
            ros_launch_available = False

        if not ros_launch_available:
            # Parse and execute only the pure-Python constants & build_rosbridge_topics_glob helper
            tree = ast.parse(src, filename=LAUNCH_FILE)
            ns = {}
            for node in tree.body:
                if isinstance(node, ast.Assign):
                    names = [t.id for t in node.targets if isinstance(t, ast.Name)]
                    if any(
                        n in ('ROSBRIDGE_TELEMETRY_TOPICS', 'RUMI_CMD_VEL_TOPIC', 'RUMI_DRIVING_TOPICS')
                        for n in names
                    ):
                        exec(compile(ast.Module(body=[node], type_ignores=[]), LAUNCH_FILE, 'exec'), ns)
                elif isinstance(node, ast.FunctionDef) and node.name == 'build_rosbridge_topics_glob':
                    exec(compile(ast.Module(body=[node], type_ignores=[]), LAUNCH_FILE, 'exec'), ns)
            build_glob = ns['build_rosbridge_topics_glob']
        else:
            build_glob = mod.build_rosbridge_topics_glob

        disabled_topics = ast.literal_eval(build_glob(False))
        expected_telemetry = [
            '/ros_robot_controller/battery',
            '/scan_raw',
            '/odom',
            '/odom_raw',
            '/amcl_pose',
            '/imu',
            '/map',
            '/tf',
            '/tf_static',
        ]
        rumi_topics = [
            '/rumi/cmd_vel',
            '/rumi/go_room',
            '/rumi/patrol',
            '/rumi/stop',
            '/rumi/nav_status',
        ]
        self.assertEqual(set(disabled_topics), set(expected_telemetry))
        for rumi_topic in rumi_topics:
            self.assertNotIn(rumi_topic, disabled_topics)
        self.assertEqual(len(disabled_topics), 9)

        enabled_topics = ast.literal_eval(build_glob(True))
        self.assertEqual(set(enabled_topics), set(expected_telemetry) | set(rumi_topics))
        self.assertEqual(len(enabled_topics), 14)
        for blocked in ('/cmd_vel', 'cmd_vel', '/controller/cmd_vel', '/app/cmd_vel', '/ros_robot_controller/set_motor'):
            self.assertNotIn(blocked, enabled_topics)

        # When running inside ROS 2 (e.g., MentorPi container), execute real launch_setup(context)!
        if ros_launch_available:
            from launch import LaunchContext

            # Case 1: default (enable_rumi_driving=false) -> no Rumi guard nodes, no /rumi/*
            ctx_off = LaunchContext()
            actions_off = mod.launch_setup(ctx_off)
            nodes_off = _collect_nodes_and_params(actions_off)
            execs_off = [getattr(n, '_Node__node_executable', '') for n in nodes_off]
            self.assertNotIn('rumi_cmd_vel_guard', execs_off)
            self.assertNotIn('rumi_room_nav_guard', execs_off)
            self.assertIn('cmd_vel_watchdog', execs_off)

            # Case 2: enable_rumi_driving=true -> both Rumi guard nodes launch
            ctx_on = LaunchContext()
            ctx_on.launch_configurations['enable_rumi_driving'] = 'true'
            actions_on = mod.launch_setup(ctx_on)
            nodes_on = _collect_nodes_and_params(actions_on)
            execs_on = [getattr(n, '_Node__node_executable', '') for n in nodes_on]
            self.assertIn('rumi_cmd_vel_guard', execs_on)
            self.assertIn('rumi_room_nav_guard', execs_on)
            self.assertIn('cmd_vel_watchdog', execs_on)


if __name__ == '__main__':
    unittest.main()
