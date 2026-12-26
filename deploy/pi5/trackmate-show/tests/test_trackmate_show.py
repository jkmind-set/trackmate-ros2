"""Unit tests for trackmate-show safety logic, CLI parsing, and light/LiDAR helpers."""

from __future__ import annotations

import io
import math
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import show_runner  # noqa: E402
import trackmate_show_cli as cli  # noqa: E402


class SafetyGateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.christmas = show_runner.SHOW_MAP['christmas']
        self.fireworks = show_runner.SHOW_MAP['fireworks']
        self.radar = show_runner.SHOW_MAP['radar']

    def test_default_is_lights_only_even_when_unplugged(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.fireworks,
            dance=False,
            lights_only=False,
            status={'charging': False, 'battery_mv': 7800, 'battery_pct': 60, 'nav_state': 'idle'},
        )
        self.assertFalse(dec.allow_motion)
        self.assertIn('safe default', dec.reason.lower())

    def test_stationary_show_never_moves_even_with_dance(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.radar,
            dance=True,
            lights_only=False,
            status={'charging': False, 'battery_mv': 7800, 'battery_pct': 60, 'nav_state': 'idle'},
        )
        self.assertFalse(dec.allow_motion)

    def test_lights_only_overrides_dance(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            lights_only=True,
            status={'charging': False, 'battery_mv': 7800, 'battery_pct': 60, 'nav_state': 'idle'},
        )
        self.assertFalse(dec.allow_motion)
        self.assertIn('--lights-only', dec.reason)

    def test_charger_connected_blocks_motion_even_with_unplugged_flag(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            unplugged_confirmed=True,
            status={'charging': True, 'battery_mv': 8350, 'battery_pct': 97, 'nav_state': 'idle'},
        )
        self.assertFalse(dec.allow_motion)
        self.assertIn('CHARGER LOCK', dec.reason)

    def test_high_voltage_float_blocks_dance_without_unplugged_confirm(self) -> None:
        # Exact real-world failure mode: plugged in near full at 8271 mV while bridge reports charging=False
        dec = cli.evaluate_motion_safety(
            self.fireworks,
            dance=True,
            unplugged_confirmed=False,
            status={'charging': False, 'battery_mv': 8271, 'battery_pct': 91, 'nav_state': 'idle'},
        )
        self.assertFalse(dec.allow_motion)
        self.assertIn('CHARGER FLOAT LOCK', dec.reason)

    def test_high_voltage_float_allows_dance_when_unplugged_confirmed(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.fireworks,
            dance=True,
            unplugged_confirmed=True,
            status={'charging': False, 'battery_mv': 8271, 'battery_pct': 91, 'nav_state': 'idle'},
        )
        self.assertTrue(dec.allow_motion)

    def test_unreachable_bridge_fails_closed(self) -> None:
        dec = cli.evaluate_motion_safety(self.christmas, dance=True, status=None)
        self.assertFalse(dec.allow_motion)
        self.assertIn('SAFETY LOCK', dec.reason)

    def test_unknown_charging_state_fails_closed(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            status={'charging': None, 'battery_mv': 7800, 'battery_pct': 60, 'nav_state': 'idle'},
        )
        self.assertFalse(dec.allow_motion)
        self.assertIn('unknown', dec.reason.lower())

    def test_stale_or_missing_mv_fails_closed(self) -> None:
        dec1 = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            status={'charging': False, 'battery_stale': True, 'battery_mv': 7800, 'battery_pct': 60, 'nav_state': 'idle'},
        )
        self.assertFalse(dec1.allow_motion)
        dec2 = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            status={'charging': False, 'battery_stale': False, 'battery_pct': 60, 'nav_state': 'idle'},
        )
        self.assertFalse(dec2.allow_motion)

    def test_low_battery_blocks_motion(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            status={'charging': False, 'battery_mv': 7100, 'battery_pct': 14, 'nav_state': 'idle'},
        )
        self.assertFalse(dec.allow_motion)
        self.assertIn('BATTERY LOCK', dec.reason)

    def test_active_navigation_blocks_motion(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            status={'charging': False, 'battery_mv': 7800, 'battery_pct': 60, 'nav_state': 'navigating'},
        )
        self.assertFalse(dec.allow_motion)
        self.assertIn('NAV LOCK', dec.reason)

    def test_unplugged_idle_below_float_allows_dance(self) -> None:
        dec = cli.evaluate_motion_safety(
            self.christmas,
            dance=True,
            status={'charging': False, 'battery_stale': False, 'battery_mv': 7850, 'battery_pct': 63, 'nav_state': 'idle'},
        )
        self.assertTrue(dec.allow_motion)
        self.assertEqual(dec.battery_pct, 63)


class HelperTests(unittest.TestCase):
    def test_all_catalog_shows_have_handlers(self) -> None:
        for spec in show_runner.SHOW_CATALOG:
            self.assertIn(spec.name, show_runner.SHOW_HANDLERS)

    def test_hsv_primary_colors(self) -> None:
        self.assertEqual(show_runner.hsv_to_rgb255(0.0), (255, 0, 0))
        self.assertEqual(show_runner.hsv_to_rgb255(1.0 / 3.0), (0, 255, 0))
        self.assertEqual(show_runner.hsv_to_rgb255(2.0 / 3.0), (0, 0, 255))

    def test_morse_encoding_sos(self) -> None:
        self.assertEqual(''.join(show_runner.encode_morse('SOS')), '... --- ...')
        self.assertEqual(''.join(show_runner.encode_morse('hi a')), '.... ../.-')

    def test_lidar_sectors(self) -> None:
        angles = [0.0, math.radians(60), math.radians(-60), math.pi]
        n = 360
        angle_min = -math.pi
        inc = 2.0 * math.pi / n
        ranges = [float('inf')] * n
        for ang, dist in zip(angles, [0.45, 0.70, 0.85, 1.20]):
            idx = int(round((ang - angle_min) / inc)) % n
            ranges[idx] = dist
        sectors = show_runner.summarize_lidar_sectors(ranges, angle_min, inc, 0.12, 12.0)
        self.assertAlmostEqual(sectors['front'], 0.45, places=2)
        self.assertAlmostEqual(sectors['left'], 0.70, places=2)
        self.assertAlmostEqual(sectors['right'], 0.85, places=2)
        self.assertAlmostEqual(sectors['back'], 1.20, places=2)

    def test_redlight_motion_detection(self) -> None:
        self.assertFalse(show_runner.detect_front_motion(1.20, 1.23))
        self.assertTrue(show_runner.detect_front_motion(1.20, 1.05))
        self.assertTrue(show_runner.detect_front_motion(float('inf'), 1.50))
        self.assertFalse(show_runner.detect_front_motion(float('inf'), float('inf')))

    def test_cli_list_and_dry_run_default_lights_only(self) -> None:
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli.main(['--list'])
        self.assertEqual(rc, 0)
        out = buf.getvalue()
        for name in ('christmas', 'police', 'radar', 'fireworks', 'redlight', 'rainbow'):
            self.assertIn(name, out)

        buf2 = io.StringIO()
        with redirect_stdout(buf2):
            rc2 = cli.main(['fireworks', '--dry-run'])
        self.assertEqual(rc2, 0)
        self.assertIn('[DRY-RUN]', buf2.getvalue())
        self.assertNotIn('--allow-motion', buf2.getvalue())


if __name__ == '__main__':
    unittest.main()
