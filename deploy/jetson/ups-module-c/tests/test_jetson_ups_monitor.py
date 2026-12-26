import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import jetson_ups_monitor as ups


class _FakeReader:
    def __init__(self, open_ok=True, readings=None):
        self.open_ok = open_ok
        self.readings = list(readings or [])
        self.closed = False

    def open(self):
        return self.open_ok

    def read(self):
        if not self.readings:
            raise OSError('simulated I2C disconnect')
        return self.readings.pop(0)

    def close(self):
        self.closed = True


class UpsMonitorTests(unittest.TestCase):
    def test_absent_i2c_exits_gracefully_without_shutdown(self):
        shutdown_called = []
        rc = ups.run_monitor(
            _FakeReader(open_ok=False),
            ups.ShutdownConfig(dry_run=False),
            shutdown_fn=lambda dry: shutdown_called.append(dry),
        )
        self.assertEqual(rc, 0)
        self.assertEqual(shutdown_called, [])

    def test_i2c_read_errors_fail_safe_no_shutdown(self):
        shutdown_called = []
        rc = ups.run_monitor(
            _FakeReader(open_ok=True, readings=[]),
            ups.ShutdownConfig(dry_run=False),
            poll_sec=0.0,
            max_consecutive_errors=2,
            shutdown_fn=lambda dry: shutdown_called.append(dry),
        )
        self.assertEqual(rc, 0)
        self.assertEqual(shutdown_called, [])

    def test_hysteresis_resets_on_recovery_and_fires_after_sustained_hold(self):
        sm = ups.LowBatteryStateMachine(ups.ShutdownConfig(hold_sec=60.0))
        low = ups.UpsReading(9.5, -1200.0, 11.4, 6.0, charging=False)
        mid = ups.UpsReading(9.75, -1000.0, 9.75, 13.6, charging=False)
        recovered = ups.UpsReading(10.4, -800.0, 8.3, 33.3, charging=False)

        self.assertEqual(sm.evaluate(low, 0.0), 'low_hold')
        self.assertEqual(sm.evaluate(low, 30.0), 'low_hold')
        # Still below recover_v -> does NOT reset timer yet, but not low either
        self.assertEqual(sm.evaluate(mid, 35.0), 'warn')
        # Above recover_v + recover_pct -> resets hold timer
        self.assertEqual(sm.evaluate(recovered, 40.0), 'ok')
        self.assertIsNone(sm.low_since)

        # Now hold continuously for 60s -> triggers shutdown
        self.assertEqual(sm.evaluate(low, 100.0), 'low_hold')
        self.assertEqual(sm.evaluate(low, 159.0), 'low_hold')
        self.assertEqual(sm.evaluate(low, 160.0), 'shutdown')

    def test_charging_suppresses_low_battery_shutdown(self):
        sm = ups.LowBatteryStateMachine(ups.ShutdownConfig(hold_sec=60.0))
        low_charging = ups.UpsReading(9.4, +1500.0, 14.1, 3.0, charging=True)
        self.assertEqual(sm.evaluate(low_charging, 0.0), 'ok')
        self.assertEqual(sm.evaluate(low_charging, 120.0), 'ok')
        self.assertFalse(sm.shutdown_triggered)

    def test_voltage_to_pct_clamping(self):
        self.assertEqual(ups.voltage_to_pct(13.0), 100.0)
        self.assertEqual(ups.voltage_to_pct(8.0), 0.0)
        self.assertAlmostEqual(ups.voltage_to_pct(10.95), 50.0, places=1)


if __name__ == '__main__':
    unittest.main()
