"""Unit tests for TrackMate voltage-based ChargingDetector (float rail & unplug override)."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

SLAM_PKG = Path(__file__).resolve().parents[1] / 'slam'
if str(SLAM_PKG) not in sys.path:
    sys.path.insert(0, str(SLAM_PKG))

from charging_detector import (  # noqa: E402
    CHARGING_FLOAT_RAIL_MV,
    ChargingDetector,
)


class ChargingDetectorTests(unittest.TestCase):
    def test_detects_steady_float_on_charger_at_8265mv_and_does_not_flap(self) -> None:
        det = ChargingDetector()
        t = 100.0
        events = []
        # 120 seconds steady at ~8265 mV (exact real-world Dec 26 plugged-in float)
        for i in range(120):
            ev, _, _ = det.update(t + i, 8265 + (i % 6), moving=False)
            if ev:
                events.append((i, ev, det.charging_source))
        self.assertTrue(det.charging)
        self.assertEqual(det.charging_source, 'float_rail')
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0][1], 'detected')

    def test_unplugged_normal_voltage_stays_false(self) -> None:
        det = ChargingDetector()
        for i in range(60):
            det.update(10.0 + i, 7920 - (i // 10), moving=False)
        self.assertFalse(det.charging)
        self.assertIsNone(det.charging_source)

    def test_confirm_unplugged_clears_float_rail_for_freshly_unplugged_full_pack(self) -> None:
        det = ChargingDetector()
        for i in range(10):
            det.update(10.0 + i, 8280, moving=False)
        self.assertTrue(det.charging)
        self.assertEqual(det.charging_source, 'float_rail')

        ok, reason = det.confirm_unplugged(now=25.0, duration_sec=300.0)
        self.assertTrue(ok)
        self.assertEqual(reason, 'ok')
        self.assertFalse(det.charging)
        self.assertTrue(det.unplug_override_active(30.0))

        # Continued steady 8280 mV during override stays unblocked
        for i in range(15):
            det.update(30.0 + i, 8280, moving=False)
        self.assertFalse(det.charging)

    def test_confirm_unplugged_refused_during_active_fast_jump(self) -> None:
        det = ChargingDetector()
        # 25 s baseline at 7700 mV, then plug-in jump to 7900 mV (+200 mV)
        for i in range(25):
            det.update(10.0 + i, 7700, moving=False)
        for i in range(8):
            det.update(35.0 + i, 7900, moving=False)
        self.assertTrue(det.charging)
        self.assertEqual(det.charging_source, 'fast_jump')

        ok, reason = det.confirm_unplugged(now=45.0)
        self.assertFalse(ok)
        self.assertIn('active_charging', reason)
        self.assertTrue(det.charging)

    def test_new_plug_in_jump_cancels_active_unplug_override(self) -> None:
        det = ChargingDetector()
        det.confirm_unplugged(now=10.0, duration_sec=600.0)
        self.assertTrue(det.unplug_override_active(15.0))

        for i in range(25):
            det.update(20.0 + i, 8000, moving=False)
        self.assertFalse(det.charging)

        # Plug back in -> +160 mV jump immediately cancels override & locks charging
        for i in range(9):
            det.update(45.0 + i, 8160, moving=False)
        self.assertTrue(det.charging)
        self.assertEqual(det.charging_source, 'fast_jump')
        self.assertFalse(det.unplug_override_active(55.0))

    def test_unplug_drop_clears_charging_below_rail(self) -> None:
        det = ChargingDetector()
        for i in range(10):
            det.update(10.0 + i, int(CHARGING_FLOAT_RAIL_MV) + 80, moving=False)
        self.assertTrue(det.charging)
        # Drop by 100 mV (unplugged under load)
        for i in range(8):
            det.update(25.0 + i, int(CHARGING_FLOAT_RAIL_MV) - 20, moving=False)
        self.assertFalse(det.charging)
        self.assertIsNone(det.charging_source)


if __name__ == '__main__':
    unittest.main()
