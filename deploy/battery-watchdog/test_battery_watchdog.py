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
    def _make_wd(self, clock: FakeClock, speak_results: list[bool] | None = None, **overrides):
        cmds: list[tuple[str, ...]] = []
        stops: list[bool] = []
        statuses: list[dict | None] = []
        spoken: list[str] = []
        res_queue = list(speak_results) if speak_results is not None else []

        def fetch():
            return statuses.pop(0) if statuses else {'moving': False, 'nav_state': 'idle'}

        def post_stop():
            stops.append(True)
            return True

        def run_cmd(cmd, _timeout):
            cmds.append(cmd)
            return 0, ''

        def speak(text: str) -> bool:
            spoken.append(text)
            return res_queue.pop(0) if res_queue else True

        cfg = WatchdogConfig(
            warn_pct=20,
            warn2_pct=17,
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
            speak_fn=speak,
        )
        return wd, cmds, stops, statuses, spoken

    def test_boot_grace_prevents_immediate_shutdown(self):
        clock = FakeClock()
        wd, _, _, _, _ = self._make_wd(clock)

        # Even at 10% unplugged during the first 120s, must hold off
        for _ in range(10):
            res = wd.evaluate({'battery_pct': 10, 'battery_mv': 7050, 'charging': False, 'battery_stale': False})
            self.assertEqual(res, 'boot_grace')
            self.assertFalse(wd.shutdown_triggered)
            clock.advance(10.0)

    def test_sustained_15_pct_triggers_shutdown_after_60s(self):
        clock = FakeClock()
        wd, cmds, stops, _, spoken = self._make_wd(clock)
        clock.advance(125.0)  # past boot grace

        # 20% -> warn only, speaks once, no countdown
        self.assertEqual(
            wd.evaluate({'battery_pct': 20, 'battery_mv': 7200, 'charging': False, 'battery_stale': False}),
            'warn',
        )
        self.assertIsNone(wd.low_since)
        self.assertEqual(len(spoken), 1)
        self.assertIn('20 percent', spoken[0])

        # Second poll at 19% does NOT spam speech
        self.assertEqual(
            wd.evaluate({'battery_pct': 19, 'battery_mv': 7185, 'charging': False, 'battery_stale': False}),
            'warn',
        )
        self.assertEqual(len(spoken), 1)

        # 17% -> repeats spoken warning once
        self.assertEqual(
            wd.evaluate({'battery_pct': 17, 'battery_mv': 7155, 'charging': False, 'battery_stale': False}),
            'warn',
        )
        self.assertEqual(len(spoken), 2)
        self.assertIn('17 percent', spoken[1])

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
        self.assertIn('speak_shutdown:True', actions)
        self.assertIn('shutdown:rc=0', actions)
        self.assertIn('Shutting down safely now', spoken[-1])

    def test_spoken_warning_retries_when_speaker_busy_and_resets_on_charge(self):
        clock = FakeClock()
        # First speak fails (speaker busy during voice session), second succeeds
        wd, _, _, _, spoken = self._make_wd(clock, speak_results=[False, True, True])
        clock.advance(130.0)

        wd.evaluate({'battery_pct': 20, 'battery_mv': 7200, 'charging': False, 'battery_stale': False})
        self.assertEqual(len(spoken), 1)
        # Retries on next poll since speaker was busy!
        wd.evaluate({'battery_pct': 19, 'battery_mv': 7185, 'charging': False, 'battery_stale': False})
        self.assertEqual(len(spoken), 2)
        # Succeeds on poll 2 -> poll 3 stays quiet!
        wd.evaluate({'battery_pct': 19, 'battery_mv': 7185, 'charging': False, 'battery_stale': False})
        self.assertEqual(len(spoken), 2)

        # Plugging in resets warning state so next discharge warns again
        wd.evaluate({'battery_pct': 22, 'battery_mv': 7230, 'charging': True, 'battery_stale': False})
        wd.evaluate({'battery_pct': 20, 'battery_mv': 7200, 'charging': False, 'battery_stale': False})
        self.assertEqual(len(spoken), 3)

    def test_transient_sag_charging_or_stale_resets_countdown(self):
        clock = FakeClock()
        wd, _, _, _, _ = self._make_wd(clock)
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
        wd, cmds, stops, statuses, _ = self._make_wd(clock)
        statuses.append({'moving': False, 'nav_state': 'idle'})

        actions = wd.execute_graceful_shutdown(last_status={'moving': True, 'nav_state': 'navigating'})
        self.assertEqual(stops, [True])
        self.assertIn('post_stop:True', actions)
        self.assertIn('standstill_wait_done', actions)
        self.assertEqual(len(cmds), 2)

    def test_dry_run_never_executes_ros_stop_or_shutdown(self):
        clock = FakeClock()
        wd, cmds, _, _, _ = self._make_wd(clock, dry_run=True)
        actions = wd.execute_graceful_shutdown(last_status={'moving': False, 'nav_state': 'idle'})
        self.assertEqual(cmds, [])
        self.assertEqual(actions, ['speak_shutdown:True', 'dry_run_ros_stop', 'dry_run_shutdown'])


if __name__ == '__main__':
    unittest.main()
