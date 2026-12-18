"""Unit tests for TrackMate Pi-side low-battery auto-shutdown watchdog."""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from trackmate_battery_watchdog import BatteryWatchdog, WatchdogConfig


class FakeClock:
    def __init__(self, start: float = 1000.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, sec: float) -> None:
        self.now += sec


class BatteryWatchdogTests(unittest.TestCase):
    def _make_wd(self, clock: FakeClock, **overrides):
        cmds: list[tuple[str, ...]] = []
        stops: list[bool] = []
        statuses: list[dict | None] = []

        def fetch():
            return statuses.pop(0) if statuses else {'moving': False, 'nav_state': 'idle'}

        def post_stop():
            stops.append(True)
            return True

        def run_cmd(cmd, _timeout):
            cmds.append(cmd)
            return 0, ''

        cfg = WatchdogConfig(
            warn_pct=20,
            warn_reset_pct=25,
            shutdown_pct=15,
            sustain_sec=60.0,
            boot_grace_sec=120.0,
            standstill_timeout_sec=5.0,
            **overrides,
        )
        wd = BatteryWatchdog(
            cfg,
            clock=clock,
            fetch_status=fetch,
            post_stop=post_stop,
            run_cmd=run_cmd,
        )
        return wd, cmds, stops, statuses

    def test_boot_grace_prevents_immediate_shutdown(self):
        clock = FakeClock()
        wd, _, _, _ = self._make_wd(clock)

        # Even at 10% unplugged during the first 120s, must hold off
        for _ in range(10):
            res = wd.evaluate({'battery_pct': 10, 'battery_mv': 7050, 'charging': False, 'battery_stale': False})
            self.assertEqual(res, 'boot_grace')
            self.assertFalse(wd.shutdown_triggered)
            clock.advance(10.0)

    def test_sustained_15_pct_triggers_shutdown_after_60s(self):
        clock = FakeClock()
        wd, cmds, stops, _ = self._make_wd(clock)
        clock.advance(125.0)  # past boot grace

        # 20% -> warn only, no countdown
        self.assertEqual(
            wd.evaluate({'battery_pct': 20, 'battery_mv': 7200, 'charging': False, 'battery_stale': False}),
            'warn',
        )
        self.assertIsNone(wd.low_since)

        # 15% -> starts 60s countdown
        self.assertEqual(
            wd.evaluate({'battery_pct': 15, 'battery_mv': 7125, 'charging': False, 'battery_stale': False}),
            'counting',
        )
        self.assertIsNotNone(wd.low_since)

        # Still counting at 50s
        clock.advance(50.0)
        self.assertEqual(
            wd.evaluate({'battery_pct': 14, 'battery_mv': 7110, 'charging': False, 'battery_stale': False}),
            'counting',
        )
        self.assertFalse(wd.shutdown_triggered)

        # Crosses 60s sustained -> triggers shutdown!
        clock.advance(10.0)
        self.assertEqual(
            wd.evaluate({'battery_pct': 14, 'battery_mv': 7110, 'charging': False, 'battery_stale': False}),
            'shutdown',
        )
        self.assertTrue(wd.shutdown_triggered)

        actions = wd.execute_graceful_shutdown(last_status={'moving': False, 'nav_state': 'idle'})
        self.assertEqual(stops, [])  # stationary, no /api/stop needed
        self.assertEqual(len(cmds), 2)
        self.assertEqual(cmds[0][:4], ('docker', 'exec', '-u', 'ubuntu'))
        self.assertEqual(cmds[1], ('sudo', '-n', '/usr/sbin/shutdown', '-h', 'now'))
        self.assertIn('shutdown:rc=0', actions)

    def test_transient_sag_charging_or_stale_resets_countdown(self):
        clock = FakeClock()
        wd, _, _, _ = self._make_wd(clock)
        clock.advance(130.0)

        # Start countdown at 14%
        self.assertEqual(
            wd.evaluate({'battery_pct': 14, 'battery_mv': 7110, 'charging': False, 'battery_stale': False}),
            'counting',
        )
        clock.advance(40.0)

        # Recovery to 18% (e.g. motors stopped) resets timer
        self.assertEqual(
            wd.evaluate({'battery_pct': 18, 'battery_mv': 7170, 'charging': False, 'battery_stale': False}),
            'warn',
        )
        self.assertIsNone(wd.low_since)

        # Start again, then plug in charger -> resets timer
        self.assertEqual(
            wd.evaluate({'battery_pct': 12, 'battery_mv': 7080, 'charging': False, 'battery_stale': False}),
            'counting',
        )
        self.assertEqual(
            wd.evaluate({'battery_pct': 12, 'battery_mv': 7080, 'charging': True, 'battery_stale': False}),
            'skip_charging',
        )
        self.assertIsNone(wd.low_since)

        # Stale or unreachable bridge resets timer (never false-shuts down)
        self.assertEqual(
            wd.evaluate({'battery_pct': 12, 'battery_mv': 7080, 'charging': False, 'battery_stale': False}),
            'counting',
        )
        self.assertEqual(
            wd.evaluate({'battery_pct': 12, 'battery_mv': 7080, 'charging': False, 'battery_stale': True}),
            'skip_stale',
        )
        self.assertIsNone(wd.low_since)
        self.assertEqual(wd.evaluate(None), 'skip_unreachable')

    def test_moving_robot_sends_stop_before_teardown(self):
        clock = FakeClock()
        wd, cmds, stops, statuses = self._make_wd(clock)
        statuses.append({'moving': False, 'nav_state': 'idle'})

        actions = wd.execute_graceful_shutdown(last_status={'moving': True, 'nav_state': 'navigating'})
        self.assertEqual(stops, [True])
        self.assertIn('post_stop:True', actions)
        self.assertIn('standstill_wait_done', actions)
        self.assertEqual(len(cmds), 2)

    def test_dry_run_never_executes_ros_stop_or_shutdown(self):
        clock = FakeClock()
        wd, cmds, _, _ = self._make_wd(clock, dry_run=True)
        actions = wd.execute_graceful_shutdown(last_status={'moving': False, 'nav_state': 'idle'})
        self.assertEqual(cmds, [])
        self.assertEqual(actions, ['dry_run_ros_stop', 'dry_run_shutdown'])


if __name__ == '__main__':
    unittest.main()
