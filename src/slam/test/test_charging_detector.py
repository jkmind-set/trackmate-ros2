"""Unit tests for TrackMate voltage-based ChargingDetector (CV taper, persistence & unplug override)."""

from __future__ import annotations

import os
import stat
import sys
import tempfile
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

    def test_no_false_disconnect_on_slow_upper_cc_plateau_8050mv(self) -> None:
        """Regression (Dec 31 18:52->18:54): flat/slowly rising plateau < 8180 mV stays locked."""
        det = ChargingDetector()
        # Establish cc_climb: 7990 -> 8040 mV over 75 s
        for i in range(75):
            mv = 7990 + int(i * 50 / 74)
            det.update(100.0 + i, mv, moving=False)
        self.assertTrue(det.charging)
        self.assertEqual(det.charging_source, 'cc_climb')

        # Hold flat / +2 mV over next 180 s at ~8050 mV (below 8180 mV rail)
        for i in range(180):
            mv = 8048 + (i % 3)
            ev, _, _ = det.update(175.0 + i, mv, moving=False)
            self.assertNotEqual(ev, 'disconnected')
            self.assertTrue(det.charging)

    def test_detects_slow_cv_taper_climb_8050_to_8123_and_blocks_confirm(self) -> None:
        """Regression (Dec 31 18:54->19:01): +73 mV over 300 s triggers cv_taper lock."""
        det = ChargingDetector()
        # Climb gently (~14.6 mV/min — never triggers 40 mV/60s cc_climb, catches cv_taper)
        for i in range(300):
            mv = 8050 + int(i * 73 / 299)
            det.update(10.0 + i, mv, moving=False)
        self.assertTrue(det.charging)
        self.assertIn(det.charging_source, ('cv_taper', 'cc_climb'))

        # Verify pure cv_taper case (+24 mV over 150 s at 8060 mV)
        det2 = ChargingDetector()
        for i in range(150):
            mv = 8060 + int(i * 24 / 149)
            det2.update(10.0 + i, mv, moving=False)
        self.assertTrue(det2.charging)
        self.assertEqual(det2.charging_source, 'cv_taper')
        ok, reason = det2.confirm_unplugged(now=165.0)
        self.assertFalse(ok)
        self.assertEqual(reason, 'active_charging:cv_taper')
        self.assertTrue(det2.charging)

    def test_unplugged_slow_drop_stays_false_and_clears_active_lock(self) -> None:
        det = ChargingDetector()
        for i in range(65):
            det.update(10.0 + i, 8050 - int(i * 20 / 64), moving=False)
        self.assertFalse(det.charging)

        # If previously charging, sustained -20 mV drop over >= 50 s clears charging cleanly
        det2 = ChargingDetector()
        for i in range(75):
            det2.update(10.0 + i, 7990 + int(i * 60 / 74), moving=False)
        self.assertTrue(det2.charging)
        for i in range(70):
            det2.update(85.0 + i, 8050 - int(i * 25 / 69), moving=False)
        self.assertFalse(det2.charging)
        self.assertIsNone(det2.charging_source)

    def test_restart_persistence_restores_lock_clears_on_drop_confirm_or_stale(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            state_file = os.path.join(tmp, 'charging_state.json')
            wall = [1798715000.0]

            # 1. Detector A detects charging and persists chmod 0600 file
            det_a = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            for i in range(75):
                det_a.update(10.0 + i, 7990 + int(i * 60 / 74), moving=False)
            self.assertTrue(det_a.charging)
            self.assertTrue(os.path.isfile(state_file))
            mode = stat.S_IMODE(os.stat(state_file).st_mode)
            self.assertEqual(mode, 0o600)

            # 2. Restart within 30 min -> restored as 'persisted'
            wall[0] += 60.0
            det_b = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            self.assertTrue(det_b.charging)
            self.assertEqual(det_b.charging_source, 'persisted')
            self.assertGreaterEqual(det_b.peak_mv, 8045.0)

            # Still plugged in at 8055 mV -> remains locked
            for i in range(10):
                det_b.update(100.0 + i, 8055, moving=False)
            self.assertTrue(det_b.charging)

            # 3. Unplugged during restart (7970 mV, -80 mV drop) -> clears cleanly
            det_c = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            self.assertTrue(det_c.charging)
            for i in range(6):
                det_c.update(200.0 + i, 7970, moving=False)
            self.assertFalse(det_c.charging)

            # Subsequent restart sees charging: false
            det_d = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            self.assertFalse(det_d.charging)

            # 4. Explicit confirm_unplugged clears persisted lock and writes false
            det_e = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            for i in range(75):
                det_e.update(10.0 + i, 7990 + int(i * 60 / 74), moving=False)
            self.assertTrue(det_e.charging)
            det_f = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            self.assertEqual(det_f.charging_source, 'persisted')
            ok, reason = det_f.confirm_unplugged(now=50.0)
            self.assertTrue(ok)
            self.assertEqual(reason, 'ok')
            self.assertFalse(det_f.charging)
            det_g = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            self.assertFalse(det_g.charging)

            # 5. Stale state file (> 30 min) is NOT restored
            det_h = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            for i in range(75):
                det_h.update(10.0 + i, 7990 + int(i * 60 / 74), moving=False)
            self.assertTrue(det_h.charging)
            wall[0] += 1801.0
            det_stale = ChargingDetector(state_path=state_file, wall_clock=lambda: wall[0])
            self.assertFalse(det_stale.charging)


if __name__ == '__main__':
    unittest.main()
