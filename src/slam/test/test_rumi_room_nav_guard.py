"""Unit tests for TrackMate's scoped Rumi room-goal guard (`rumi_room_nav_guard`).

Covers room validation vs house_rooms.yaml, fail-closed charging/unknown/stale
guards, single-goal replace/cancel semantics, late-callback sequence protection,
and `/rumi/nav_status` payload invariants — with zero tank movement.
"""

from __future__ import annotations

import os
import sys
import unittest

SLAM_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'slam'))
ROOMS_YAML = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'maps', 'house_rooms.yaml')
)
sys.path.insert(0, SLAM_DIR)

from rumi_room_nav_guard import (
    CHARGING_CV_RAIL_MV,
    GO_ROOM_TOPIC,
    NAV_STATUS_TOPIC,
    STOP_CMD_VEL_TOPIC,
    STOP_TOPIC,
    VALID_NAV_STATES,
    RumiRoomNavGuardState,
    SafetySnapshot,
    check_charging_safety,
    load_rooms_config,
)


def _safe_snapshot(mv: int = 7950, pct: int = 70) -> SafetySnapshot:
    return SafetySnapshot(
        status_known=True,
        charging=False,
        battery_mv=mv,
        battery_pct=pct,
        battery_stale=False,
        battery_age_sec=0.5,
        status_age_sec=0.5,
    )


class RumiRoomNavGuardTests(unittest.TestCase):
    def setUp(self) -> None:
        self.frame_id, self.rooms, self.aliases = load_rooms_config(ROOMS_YAML)
        self.guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            clock=lambda: 1700000000.0,
        )

    def test_topic_invariants_and_house_rooms_loaded(self):
        self.assertEqual(GO_ROOM_TOPIC, '/rumi/go_room')
        self.assertEqual(STOP_TOPIC, '/rumi/stop')
        self.assertEqual(NAV_STATUS_TOPIC, '/rumi/nav_status')
        self.assertEqual(STOP_CMD_VEL_TOPIC, 'cmd_vel')
        self.assertNotIn('controller', STOP_CMD_VEL_TOPIC)

        self.assertEqual(self.frame_id, 'map')
        for expected in ('study', 'kitchen', 'hallway', 'hall', 'bedroom', 'portico'):
            self.assertIn(expected, self.rooms)
        self.assertEqual(self.guard.resolve_room('home').name, 'hallway')
        self.assertEqual(self.guard.resolve_room('  KiTcHeN  ').name, 'kitchen')

    def test_unknown_and_empty_rooms_rejected(self):
        safe = _safe_snapshot()
        for bad in ('', '   ', 'garage', 'mars', '../etc/passwd'):
            dec = self.guard.request_room(bad, safe)
            self.assertFalse(dec.accepted)
            self.assertIsNone(dec.target)
            self.assertEqual(self.guard.state, 'failed')
            self.assertIn(self.guard.state, VALID_NAV_STATES)

    def test_fail_closed_charging_and_unknown_states_block_goals(self):
        blocked_cases = [
            ('status_unknown', SafetySnapshot(status_known=False, charging=False, battery_mv=7900, battery_stale=False)),
            ('status_stale', SafetySnapshot(status_known=True, charging=False, battery_mv=7900, battery_stale=False, status_age_sec=20.0)),
            ('charging_unknown', SafetySnapshot(status_known=True, charging=None, battery_mv=7900, battery_stale=False)),
            ('charging', SafetySnapshot(status_known=True, charging=True, battery_mv=8200, battery_stale=False)),
            ('battery_stale', SafetySnapshot(status_known=True, charging=False, battery_mv=7900, battery_stale=True)),
            ('battery_unknown', SafetySnapshot(status_known=True, charging=False, battery_mv=None, battery_stale=False)),
            ('battery_age_stale', SafetySnapshot(status_known=True, charging=False, battery_mv=7900, battery_stale=False, battery_age_sec=25.0)),
            ('charging_cv_rail', SafetySnapshot(status_known=True, charging=False, battery_mv=CHARGING_CV_RAIL_MV, battery_stale=False)),
        ]
        for label, snap in blocked_cases:
            with self.subTest(case=label):
                allowed, reason = check_charging_safety(snap)
                self.assertFalse(allowed)
                self.assertTrue(reason)

                guard = RumiRoomNavGuardState(rooms=self.rooms, aliases=self.aliases)
                dec = guard.request_room('kitchen', snap)
                self.assertFalse(dec.accepted)
                self.assertEqual(guard.state, 'failed')
                self.assertEqual(guard.room, 'kitchen')
                self.assertEqual(guard.reason, reason)
                payload = guard.build_status_payload(snap)
                self.assertFalse(payload['drive_allowed'])

    def test_single_goal_lifecycle_and_arrival(self):
        safe = _safe_snapshot()
        dec = self.guard.request_room('kitchen', safe)
        self.assertTrue(dec.accepted)
        self.assertFalse(dec.cancel_previous)
        self.assertEqual(dec.target.name, 'kitchen')
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'kitchen')

        # Feedback updates distance_remaining
        self.assertTrue(self.guard.on_feedback(dec.seq, 3.4567))
        self.assertAlmostEqual(self.guard.distance_remaining, 3.457, places=3)

        # Arrival transitions to arrived with distance 0.0
        self.assertTrue(self.guard.on_result(dec.seq, 'succeeded'))
        self.assertEqual(self.guard.state, 'arrived')
        self.assertEqual(self.guard.room, 'kitchen')
        self.assertEqual(self.guard.distance_remaining, 0.0)

        payload = self.guard.build_status_payload(safe)
        self.assertEqual(payload['state'], 'arrived')
        self.assertEqual(payload['room'], 'kitchen')
        self.assertTrue(payload['drive_allowed'])
        self.assertTrue(payload['battery_known'])

    def test_replace_goal_cancels_previous_and_ignores_stale_callbacks(self):
        safe = _safe_snapshot()
        g1 = self.guard.request_room('kitchen', safe)
        self.assertTrue(g1.accepted)
        self.assertFalse(g1.cancel_previous)

        # Replace mid-drive with study
        g2 = self.guard.request_room('study', safe)
        self.assertTrue(g2.accepted)
        self.assertTrue(g2.cancel_previous)
        self.assertGreater(g2.seq, g1.seq)
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'study')

        # Late canceled result & feedback from g1 must be ignored!
        self.assertFalse(self.guard.on_feedback(g1.seq, 1.23))
        self.assertFalse(self.guard.on_result(g1.seq, 'canceled'))
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'study')

        # Invalid room request mid-drive must NOT disrupt active goal!
        bad = self.guard.request_room('nonexistent', safe)
        self.assertFalse(bad.accepted)
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'study')

        # g2 succeeds
        self.assertTrue(self.guard.on_result(g2.seq, 'succeeded'))
        self.assertEqual(self.guard.state, 'arrived')
        self.assertEqual(self.guard.room, 'study')

    def test_stop_cancels_active_goal_and_invalidates_callbacks(self):
        safe = _safe_snapshot()
        g1 = self.guard.request_room('kitchen', safe)
        self.assertTrue(g1.accepted)

        stop = self.guard.request_stop()
        self.assertTrue(stop.had_active_goal)
        self.assertTrue(stop.publish_zero)
        self.assertEqual(self.guard.state, 'cancelled')
        self.assertEqual(self.guard.room, 'kitchen')
        self.assertEqual(self.guard.reason, 'cancelled_by_stop')

        # Late Nav2 result from cancelled goal must not overwrite state
        self.assertFalse(self.guard.on_result(g1.seq, 'succeeded'))
        self.assertEqual(self.guard.state, 'cancelled')

        # Stopping while already idle stays idle and still publishes safety zero
        stop2 = self.guard.request_stop()
        self.assertFalse(stop2.had_active_goal)
        self.assertTrue(stop2.publish_zero)
        self.assertEqual(self.guard.state, 'idle')

    def test_nav2_unavailable_and_goal_aborted_states(self):
        safe = _safe_snapshot()
        g1 = self.guard.request_room('hall', safe)
        self.assertTrue(self.guard.on_nav2_unavailable(g1.seq))
        self.assertEqual(self.guard.state, 'failed')
        self.assertEqual(self.guard.reason, 'nav2_unavailable')

        g2 = self.guard.request_room('bedroom', safe)
        self.assertTrue(self.guard.on_result(g2.seq, 'aborted'))
        self.assertEqual(self.guard.state, 'failed')
        self.assertEqual(self.guard.room, 'bedroom')
        self.assertEqual(self.guard.reason, 'goal_aborted')


if __name__ == '__main__':
    unittest.main()
