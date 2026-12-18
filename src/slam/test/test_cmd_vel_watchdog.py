"""Unit tests for TrackMate's cmd_vel dead-man's-switch watchdog."""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'slam')))
from cmd_vel_watchdog import CmdVelWatchdogState, is_nonzero_twist_values


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, sec: float) -> None:
        self.now += sec


class CmdVelWatchdogTests(unittest.TestCase):
    def test_idle_never_publishes_zero(self):
        clock = FakeClock()
        wd = CmdVelWatchdogState(timeout_sec=0.5, clock=clock)
        for _ in range(20):
            clock.advance(0.1)
            self.assertEqual(wd.tick(), (False, ''))
        self.assertEqual(wd.trip_count, 0)

    def test_dropped_drive_command_zeroes_after_timeout_and_disarms(self):
        clock = FakeClock()
        wd = CmdVelWatchdogState(timeout_sec=0.5, zero_burst_count=2, clock=clock)

        wd.on_twist(topic='cmd_vel', lx=0.22, az=0.0)
        self.assertTrue(wd.armed)

        # Still within 0.5s -> do not interfere
        clock.advance(0.45)
        self.assertEqual(wd.tick(), (False, ''))

        # Crosses 0.5s with no fresh command -> trips and publishes zero + 1 confirmation burst!
        clock.advance(0.06)
        self.assertEqual(wd.tick(), (True, 'timeout'))
        self.assertEqual(wd.trip_count, 1)
        self.assertFalse(wd.armed)

        # Self-echo of published zero Twist must NOT re-arm or loop
        wd.on_twist(topic='cmd_vel', lx=0.0, az=0.0)
        wd.on_twist(topic='/controller/cmd_vel', lx=0.0, az=0.0)
        self.assertFalse(wd.armed)

        # Second confirmation burst fires cleanly, then goes completely silent
        clock.advance(0.05)
        self.assertEqual(wd.tick(), (True, 'burst'))
        clock.advance(1.0)
        self.assertEqual(wd.tick(), (False, ''))

    def test_continuous_fresh_commands_never_trip(self):
        clock = FakeClock()
        wd = CmdVelWatchdogState(timeout_sec=0.5, clock=clock)

        # Simulate 5 Hz teleop / 20 Hz Nav2 stream for 5 seconds
        for _ in range(25):
            wd.on_twist(topic='/controller/cmd_vel', lx=0.18, az=0.35)
            clock.advance(0.20)
            self.assertEqual(wd.tick(), (False, ''))
        self.assertEqual(wd.trip_count, 0)
        self.assertTrue(wd.armed)

        # Link drops -> trips 0.5s after last command
        clock.advance(0.35)
        self.assertEqual(wd.tick(), (True, 'timeout'))
        self.assertEqual(wd.trip_count, 1)

    def test_explicit_zero_command_disarms_cleanly(self):
        clock = FakeClock()
        wd = CmdVelWatchdogState(timeout_sec=0.5, clock=clock)

        wd.on_twist(topic='/app/cmd_vel', lx=0.0, az=0.5)
        self.assertTrue(wd.armed)
        clock.advance(0.2)
        wd.on_twist(topic='/app/cmd_vel', lx=0.0, az=0.0)
        self.assertFalse(wd.armed)

        clock.advance(1.0)
        self.assertEqual(wd.tick(), (False, ''))
        self.assertEqual(wd.trip_count, 0)

    def test_tiny_noise_treated_as_zero(self):
        self.assertFalse(is_nonzero_twist_values(lx=0.0, az=0.0))
        self.assertFalse(is_nonzero_twist_values(lx=1e-6, az=-1e-6))
        self.assertTrue(is_nonzero_twist_values(lx=0.01))
        self.assertTrue(is_nonzero_twist_values(az=-0.02))


if __name__ == '__main__':
    unittest.main()
