"""Unit tests for TrackMate's scoped Rumi room-goal & patrol guard (`rumi_room_nav_guard`).

Covers Step 1 room validation, fail-closed charging/unknown/stale guards,
single-goal replace/cancel semantics, AND Step 2 mock-Nav2 patrol sequencing,
dwell timing, stop cancellation, 35%/25% battery guards, retry-once + skip,
no-progress stall handling, and `/rumi/nav_status` payload invariants.
"""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import json
import os
import sys
import unittest

SLAM_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'slam'))
ROOMS_YAML = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'maps', 'house_rooms.yaml')
)
POLICY_YAML = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'config', 'rumi_patrol_policy.yaml')
)
sys.path.insert(0, SLAM_DIR)

from rumi_room_nav_guard import (
    CAMERA_SNAPSHOT_PATH,
    CHARGING_CV_RAIL_MV,
    DEFAULT_PATROL_LEG_TIMEOUT_SEC,
    DEFAULT_PATROL_NO_PROGRESS_SEC,
    DEFAULT_PEOPLE_ANNOUNCEMENT,
    GO_ROOM_TOPIC,
    LOOKAROUND_CMD_VEL_TOPIC,
    MAX_LOOKAROUND_ANGULAR_Z,
    NAV_STATUS_TOPIC,
    PATROL_TOPIC,
    STOP_CMD_VEL_TOPIC,
    STOP_TOPIC,
    VALID_NAV_STATES,
    LogOnlyPeopleAnnouncer,
    PatrolPolicyConfig,
    PatrolTickAction,
    PeopleAnnouncer,
    RumiRoomNavGuardState,
    SafetySnapshot,
    TiltController,
    check_charging_safety,
    load_patrol_policy_config,
    load_rooms_config,
)


class FakeClock:
    def __init__(self, start: float = 1700000000.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, sec: float) -> None:
        self.now += sec


def _safe_snapshot(
    mv: int = 7950,
    pct: int = 70,
    current_room: str | None = 'study',
) -> SafetySnapshot:
    return SafetySnapshot(
        status_known=True,
        charging=False,
        battery_mv=mv,
        battery_pct=pct,
        battery_stale=False,
        battery_age_sec=0.5,
        status_age_sec=0.5,
        current_room=current_room,
    )


class MockNav2Driver:
    """Lightweight mock Nav2 action server harness driving `RumiRoomNavGuardState`."""

    def __init__(self, guard: RumiRoomNavGuardState, clock: FakeClock) -> None:
        self.guard = guard
        self.clock = clock
        self.dispatched: list[tuple[int, str]] = []
        self.cancelled: list[int] = []
        self.zero_publishes: int = 0
        self.active_seq: int | None = None

    def _apply(self, act: PatrolTickAction) -> None:
        if act.cancel_previous or act.action in ('cancel_and_stop', 'cancel_goal'):
            if self.active_seq is not None:
                self.cancelled.append(self.active_seq)
                self.active_seq = None
        if act.publish_zero:
            self.zero_publishes += 1
        if act.action == 'dispatch' and act.target is not None:
            self.active_seq = act.seq
            self.dispatched.append((act.seq, act.target.name))

    def send_patrol(self, spec: str, safety: SafetySnapshot):
        dec = self.guard.request_patrol(spec, safety)
        if dec.accepted and dec.target is not None:
            if dec.cancel_previous and self.active_seq is not None:
                self.cancelled.append(self.active_seq)
            self.active_seq = dec.seq
            self.dispatched.append((dec.seq, dec.target.name))
        return dec

    def send_stop(self):
        dec = self.guard.request_stop()
        if self.active_seq is not None:
            self.cancelled.append(self.active_seq)
            self.active_seq = None
        if dec.publish_zero:
            self.zero_publishes += 1
        return dec

    def complete_active(self, outcome: str, safety: SafetySnapshot) -> None:
        assert self.active_seq is not None, 'No active Nav2 goal to complete'
        seq = self.active_seq
        self.active_seq = None
        act = self.guard.on_result(seq, outcome, safety)
        self._apply(act)

    def tick_for(self, seconds: float, safety: SafetySnapshot, step: float = 1.0) -> None:
        elapsed = 0.0
        while elapsed < seconds - 1e-9:
            dt = min(step, seconds - elapsed)
            self.clock.advance(dt)
            elapsed += dt
            act = self.guard.tick(safety)
            self._apply(act)


class RumiRoomNavGuardTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FakeClock()
        self.frame_id, self.rooms, self.aliases = load_rooms_config(ROOMS_YAML)
        self.guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            clock=self.clock,
            mono_clock=self.clock,
        )

    def test_topic_invariants_and_house_rooms_loaded(self):
        self.assertEqual(GO_ROOM_TOPIC, '/rumi/go_room')
        self.assertEqual(PATROL_TOPIC, '/rumi/patrol')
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

        self.assertTrue(self.guard.on_feedback(dec.seq, 3.4567))
        self.assertAlmostEqual(self.guard.distance_remaining, 3.457, places=3)

        act = self.guard.on_result(dec.seq, 'succeeded', safe)
        self.assertTrue(act.status_changed)
        self.assertEqual(self.guard.state, 'arrived')
        self.assertEqual(self.guard.room, 'kitchen')
        self.assertEqual(self.guard.distance_remaining, 0.0)

        payload = self.guard.build_status_payload(safe)
        self.assertEqual(payload['state'], 'arrived')
        self.assertEqual(payload['room'], 'kitchen')
        self.assertTrue(payload['drive_allowed'])
        self.assertTrue(payload['battery_known'])
        self.assertFalse(payload['patrol_active'])
        self.assertEqual(payload['patrol_rooms'], [])
        self.assertIsNone(payload['patrol_index'])
        self.assertEqual(payload['skipped_rooms'], [])
        self.assertIsNone(payload['dwell_remaining_sec'])

    def test_replace_goal_cancels_previous_and_ignores_stale_callbacks(self):
        safe = _safe_snapshot()
        g1 = self.guard.request_room('kitchen', safe)
        self.assertTrue(g1.accepted)
        self.assertFalse(g1.cancel_previous)

        g2 = self.guard.request_room('study', safe)
        self.assertTrue(g2.accepted)
        self.assertTrue(g2.cancel_previous)
        self.assertGreater(g2.seq, g1.seq)
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'study')

        self.assertFalse(self.guard.on_feedback(g1.seq, 1.23))
        self.assertFalse(self.guard.on_result(g1.seq, 'canceled', safe).status_changed)
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'study')

        bad = self.guard.request_room('nonexistent', safe)
        self.assertFalse(bad.accepted)
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'study')

        self.guard.on_result(g2.seq, 'succeeded', safe)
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

        self.assertFalse(self.guard.on_result(g1.seq, 'succeeded', safe).status_changed)
        self.assertEqual(self.guard.state, 'cancelled')

        stop2 = self.guard.request_stop()
        self.assertFalse(stop2.had_active_goal)
        self.assertTrue(stop2.publish_zero)
        self.assertEqual(self.guard.state, 'idle')


class RumiPatrolTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FakeClock()
        _, self.rooms, self.aliases = load_rooms_config(ROOMS_YAML)
        self.guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            patrol_dwell_sec=20.0,
            patrol_retry_wait_sec=30.0,
            patrol_no_progress_sec=30.0,
            patrol_leg_timeout_sec=90.0,
            patrol_min_start_pct=40,
            patrol_abort_pct=20,
            clock=self.clock,
            mono_clock=self.clock,
        )
        self.nav = MockNav2Driver(self.guard, self.clock)

    def test_patrol_all_expansion_and_alias_parsing(self):
        targets, reason = self.guard.parse_patrol_rooms('all')
        self.assertEqual(reason, 'ok')
        self.assertEqual(
            [t.name for t in targets],
            ['kitchen', 'hall', 'portico', 'bedroom', 'hallway', 'study'],
        )

        targets2, reason2 = self.guard.parse_patrol_rooms(' Home , Kitchen , STUDY ')
        self.assertEqual(reason2, 'ok')
        self.assertEqual([t.name for t in targets2], ['hallway', 'kitchen', 'study'])

    def test_patrol_unknown_room_rejects_whole_patrol_no_motion(self):
        safe = _safe_snapshot(pct=75)
        for bad in ('', '   ', 'kitchen,garage,study', 'kitchen,,study', 'mars'):
            with self.subTest(spec=bad):
                dec = self.nav.send_patrol(bad, safe)
                self.assertFalse(dec.accepted)
                self.assertEqual(self.nav.dispatched, [])
                self.assertFalse(self.guard.patrol_active)
                self.assertEqual(self.guard.state, 'failed')
                status = self.guard.build_status_payload(safe)
                self.assertFalse(status['patrol_active'])
                self.assertIn(self.guard.reason, status['reason'])

    def test_patrol_sequencing_and_20s_dwell_with_nav_status(self):
        safe = _safe_snapshot(pct=75)
        dec = self.nav.send_patrol('kitchen,hall,study', safe)
        self.assertTrue(dec.accepted)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen'])

        s1 = self.guard.build_status_payload(safe)
        self.assertTrue(s1['patrol_active'])
        self.assertEqual(s1['patrol_rooms'], ['kitchen', 'hall', 'study'])
        self.assertEqual(s1['patrol_index'], '1/3')
        self.assertEqual(s1['room'], 'kitchen')
        self.assertEqual(s1['state'], 'navigating')
        self.assertIsNone(s1['dwell_remaining_sec'])

        # Arrive at kitchen -> dwell 20s
        self.nav.complete_active('succeeded', safe)
        self.assertEqual(self.guard.state, 'arrived')
        self.assertTrue(self.guard.patrol_active)
        self.assertAlmostEqual(self.guard.dwell_remaining_sec(), 20.0, places=1)

        # Mid-dwell (10s elapsed) -> still in kitchen, 10s left, hall not dispatched yet
        self.nav.tick_for(10.0, safe)
        s_dwell = self.guard.build_status_payload(safe)
        self.assertAlmostEqual(s_dwell['dwell_remaining_sec'], 10.0, places=1)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen'])

        # Dwell finishes -> automatically dispatches hall (2/3)
        self.nav.tick_for(10.0, safe)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen', 'hall'])
        s2 = self.guard.build_status_payload(safe)
        self.assertEqual(s2['patrol_index'], '2/3')
        self.assertEqual(s2['room'], 'hall')
        self.assertEqual(s2['state'], 'navigating')

        # Arrive at hall -> dwell 20s -> dispatches study (3/3)
        self.nav.complete_active('succeeded', safe)
        self.nav.tick_for(20.0, safe)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen', 'hall', 'study'])
        self.assertEqual(self.guard.patrol_index_str, '3/3')

        # Arrive at study -> dwell 20s -> patrol completes cleanly
        self.nav.complete_active('succeeded', safe)
        self.nav.tick_for(20.0, safe)
        s_end = self.guard.build_status_payload(safe)
        self.assertFalse(s_end['patrol_active'])
        self.assertEqual(s_end['state'], 'arrived')
        self.assertEqual(s_end['room'], 'study')
        self.assertEqual(s_end['reason'], 'patrol_complete')
        self.assertEqual(s_end['skipped_rooms'], [])
        self.assertIsNone(s_end['dwell_remaining_sec'])

    def test_stop_cancels_whole_patrol_immediately(self):
        safe = _safe_snapshot(pct=75)
        self.nav.send_patrol('kitchen,hall,study', safe)
        self.nav.complete_active('succeeded', safe)  # now dwelling in kitchen
        self.nav.tick_for(5.0, safe)
        self.assertTrue(self.guard.patrol_active)

        # /rumi/stop during dwell clears whole patrol so hall is never dispatched
        stop = self.nav.send_stop()
        self.assertTrue(stop.had_active_patrol)
        self.assertTrue(stop.publish_zero)
        self.assertFalse(self.guard.patrol_active)
        self.assertEqual(self.guard.state, 'cancelled')
        self.assertEqual(self.guard.reason, 'cancelled_by_stop')
        self.assertIsNone(self.guard.dwell_remaining_sec())

        self.nav.tick_for(30.0, safe)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen'])

        # Also test /rumi/stop mid-navigation cancels active Nav2 goal and patrol
        self.nav.send_patrol('hall,portico', safe)
        active_before = self.nav.active_seq
        stop2 = self.nav.send_stop()
        self.assertTrue(stop2.had_active_goal)
        self.assertTrue(stop2.had_active_patrol)
        self.assertIn(active_before, self.nav.cancelled)
        self.assertFalse(self.guard.patrol_active)
        self.assertEqual(self.guard.state, 'cancelled')

    def test_patrol_start_refused_below_40_pct_and_when_charging(self):
        for pct in (39, 34, 20, 15, None):
            with self.subTest(pct=pct):
                snap = _safe_snapshot(pct=pct)
                dec = self.nav.send_patrol('kitchen,study', snap)
                self.assertFalse(dec.accepted)
                self.assertEqual(self.nav.dispatched, [])
                self.assertFalse(self.guard.patrol_active)
                self.assertEqual(self.guard.state, 'failed')

        # Charging guard reused -> charging=True refuses even at 85%
        charging_snap = SafetySnapshot(
            status_known=True,
            charging=True,
            battery_mv=8250,
            battery_pct=85,
            battery_stale=False,
        )
        dec_chg = self.nav.send_patrol('kitchen,study', charging_snap)
        self.assertFalse(dec_chg.accepted)
        self.assertEqual(dec_chg.reason, 'charging')
        self.assertEqual(self.nav.dispatched, [])

        # Exactly 40% unplugged is allowed
        ok_40 = _safe_snapshot(pct=40)
        dec_ok = self.nav.send_patrol('kitchen,study', ok_40)
        self.assertTrue(dec_ok.accepted)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen'])

    def test_patrol_battery_abort_at_or_below_20_returns_to_study(self):
        safe = _safe_snapshot(pct=45, current_room='study')
        self.nav.send_patrol('kitchen,hall,portico', safe)
        self.nav.complete_active('succeeded', _safe_snapshot(pct=25, current_room='kitchen'))

        # At 21% -> still above abort threshold, continues dwelling without aborting
        ok_21 = _safe_snapshot(pct=21, mv=7230, current_room='kitchen')
        self.nav.tick_for(1.0, ok_21)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen'])
        self.assertEqual(self.guard.reason, 'patrol_dwelling')

        # Battery drops to exactly 20% while dwelling in kitchen -> abort remaining rooms, return to study!
        low_snap = _safe_snapshot(pct=20, mv=7200, current_room='kitchen')
        self.nav.tick_for(1.0, low_snap)

        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen', 'study'])
        status = self.guard.build_status_payload(low_snap)
        self.assertTrue(status['patrol_active'])
        self.assertEqual(status['state'], 'navigating')
        self.assertEqual(status['room'], 'study')
        self.assertEqual(status['reason'], 'battery_abort_return_study')

        # Arrives back at study -> patrol ends cleanly without dwelling or continuing
        self.nav.complete_active('succeeded', _safe_snapshot(pct=19, mv=7180, current_room='study'))
        self.assertFalse(self.guard.patrol_active)
        self.assertEqual(self.guard.state, 'arrived')
        self.assertEqual(self.guard.room, 'study')
        self.assertEqual(self.guard.reason, 'battery_abort_return_study')

    def test_patrol_battery_abort_when_already_in_study_just_stops(self):
        safe = _safe_snapshot(pct=45, current_room='study')
        self.nav.send_patrol('kitchen,hall', safe)
        # Before leaving study, battery drops to 20% while still physically in study
        low_in_study = _safe_snapshot(pct=20, mv=7200, current_room='study')
        self.nav.tick_for(1.0, low_in_study)

        # Must cancel active goal, publish zero, NOT dispatch a redundant study goal
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen'])
        self.assertGreaterEqual(len(self.nav.cancelled), 1)
        self.assertGreaterEqual(self.nav.zero_publishes, 1)
        self.assertFalse(self.guard.patrol_active)
        self.assertEqual(self.guard.state, 'cancelled')
        self.assertEqual(self.guard.room, 'study')
        self.assertEqual(self.guard.reason, 'battery_abort_return_study')

    def test_patrol_retry_once_after_30s_then_skip_and_continue(self):
        safe = _safe_snapshot(pct=75, current_room='study')
        self.nav.send_patrol('kitchen,hall,study', safe)

        # Kitchen blocked -> first abort enters 30s retry wait
        self.nav.complete_active('aborted', safe)
        self.assertTrue(self.guard.patrol_active)
        self.assertEqual(self.guard.skipped_rooms, [])
        self.assertIn('patrol_retry_wait', self.guard.reason)

        # 29s later -> still waiting, no retry yet
        self.nav.tick_for(29.0, safe)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen'])

        # At 30s -> retries kitchen once
        self.nav.tick_for(1.0, safe)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen', 'kitchen'])
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.reason, 'patrol_retry')

        # Second abort on kitchen -> skips kitchen, records in skipped_rooms, dispatches hall!
        self.nav.complete_active('aborted', safe)
        self.assertEqual(self.guard.skipped_rooms, ['kitchen'])
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen', 'kitchen', 'hall'])
        self.assertEqual(self.guard.patrol_index_str, '2/3')

        # Hall & study succeed
        self.nav.complete_active('succeeded', safe)
        self.nav.tick_for(20.0, safe)
        self.nav.complete_active('succeeded', safe)
        self.nav.tick_for(20.0, safe)

        status = self.guard.build_status_payload(safe)
        self.assertFalse(status['patrol_active'])
        self.assertEqual(status['state'], 'arrived')
        self.assertEqual(status['skipped_rooms'], ['kitchen'])
        self.assertEqual(status['reason'], 'patrol_complete_with_skips')

    def test_patrol_no_progress_triggers_retry_and_recovers(self):
        safe = _safe_snapshot(pct=75, current_room='study')
        dec = self.nav.send_patrol('kitchen,study', safe)

        # Feed stuck distance_remaining for 30s -> triggers no-progress cancel + 30s wait
        self.guard.on_feedback(dec.seq, 2.50)
        self.nav.tick_for(15.0, safe)
        self.guard.on_feedback(dec.seq, 2.48)  # < 0.15m progress -> does NOT reset timer
        self.nav.tick_for(15.0, safe)

        self.assertIn(dec.seq, self.nav.cancelled)
        self.assertIn('patrol_retry_wait:no_progress', self.guard.reason)

        # After 30s wait -> retries kitchen and this time succeeds!
        self.nav.tick_for(30.0, safe)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen', 'kitchen'])
        self.nav.complete_active('succeeded', safe)
        self.nav.tick_for(20.0, safe)
        self.assertEqual([r for _, r in self.nav.dispatched], ['kitchen', 'kitchen', 'study'])
        self.nav.complete_active('succeeded', safe)
        self.nav.tick_for(20.0, safe)
        self.assertEqual(self.guard.skipped_rooms, [])
        self.assertEqual(self.guard.reason, 'patrol_complete')

    def test_patrol_zero_initial_distance_does_not_false_trip_no_progress(self):
        """Regression: Nav2 Humble emits distance_remaining=0.0 before first path computes."""
        safe = _safe_snapshot(pct=75, current_room='study')
        dec = self.nav.send_patrol('kitchen,study', safe)

        # First feedback frames have distance_remaining=0.0 (or negative) before path computed
        self.guard.on_feedback(dec.seq, 0.0, pose_xy=(2.0, 0.6))
        self.guard.on_feedback(dec.seq, -0.5, pose_xy=(2.0, 0.6))
        self.nav.tick_for(10.0, safe)

        # Real decreasing distance arrives and keeps progressing past 45s (> 30s timeout)
        for step_idx, dist in enumerate((4.5, 4.1, 3.6, 3.1, 2.5, 1.9, 1.2, 0.6)):
            self.guard.on_feedback(dec.seq, dist)
            self.nav.tick_for(5.0, safe)

        # Must NEVER have false-tripped no_progress!
        self.assertEqual(self.nav.cancelled, [])
        self.assertEqual(self.guard.state, 'navigating')
        self.assertEqual(self.guard.room, 'kitchen')

    def test_patrol_xy_pose_movement_resets_no_progress_even_when_distance_flat(self):
        """Regression: moving >=0.15m in XY (e.g. detouring) prevents false no_progress cancel."""
        safe = _safe_snapshot(pct=75, current_room='study')
        dec = self.nav.send_patrol('hallway,study', safe)

        # Even if distance_remaining stays stuck at 0.0 or rises during detour, XY motion keeps alive
        x = 1.40
        for _ in range(8):
            self.guard.on_feedback(dec.seq, 0.0, pose_xy=(x, -0.15))
            self.nav.tick_for(5.0, safe)
            x -= 0.20  # 0.20m >= 0.15m per 5s (40s total > 30s timeout)

        self.assertEqual(self.nav.cancelled, [])
        self.assertEqual(self.guard.state, 'navigating')

        # Now actually stall in place for 30s -> MUST trip no_progress and cancel!
        for _ in range(6):
            self.guard.on_feedback(dec.seq, 0.0, pose_xy=(x + 0.02, -0.15))
            self.nav.tick_for(5.0, safe)
        self.assertIn(dec.seq, self.nav.cancelled)
        self.assertIn('patrol_retry_wait:no_progress', self.guard.reason)


class MockServoTiltController(TiltController):
    supported_tilts_deg = (0.0, -15.0, 15.0)

    def __init__(self) -> None:
        self._tilt = 0.0
        self.history: list[float] = []

    def set_tilt(self, angle_deg: float) -> float:
        self._tilt = float(angle_deg)
        self.history.append(self._tilt)
        return self._tilt

    def current_tilt_deg(self) -> float:
        return self._tilt


class RumiLookAroundTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FakeClock()
        _, self.rooms, self.aliases = load_rooms_config(ROOMS_YAML)

    def test_lookaround_topic_and_angular_speed_cap_invariants(self):
        self.assertEqual(LOOKAROUND_CMD_VEL_TOPIC, '/rumi/cmd_vel')
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            lookaround_enabled=True,
            lookaround_angular_z=2.5,  # Over-cap attempt must be clamped to <= 0.40 rad/s
            clock=self.clock,
            mono_clock=self.clock,
        )
        self.assertLessEqual(guard.lookaround_angular_z, MAX_LOOKAROUND_ANGULAR_Z)

    def test_stepped_360_lookaround_with_closed_loop_yaw_and_snapshot_sync(self):
        import math

        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            lookaround_enabled=True,
            lookaround_steps=4,
            lookaround_settle_sec=4.0,
            lookaround_angular_z=0.38,
            lookaround_turn_max_sec=6.0,
            clock=self.clock,
            mono_clock=self.clock,
        )
        safe = _safe_snapshot(pct=75, current_room='study')
        dec = guard.request_patrol('kitchen,study', safe)
        self.assertTrue(dec.accepted)

        # Arrive at kitchen -> immediately settles at 0 deg (step 1/4, snapshot_ready=True)
        act0 = guard.on_result(dec.seq, 'succeeded', safe)
        self.assertTrue(act0.publish_zero)
        st = guard.build_status_payload(safe)
        self.assertTrue(st['lookaround_active'])
        self.assertEqual(st['lookaround_heading_deg'], 0.0)
        self.assertTrue(st['snapshot_ready'])
        self.assertIsNotNone(st['snapshot_ready_at'])
        la = st['lookaround']
        self.assertTrue(la['enabled'])
        self.assertTrue(la['active'])
        self.assertEqual(la['phase'], 'settling')
        self.assertEqual((la['step'], la['total_steps']), (1, 4))
        self.assertEqual(la['heading_deg'], 0.0)
        self.assertEqual(la['tilt_deg'], 0.0)
        self.assertTrue(la['snapshot_ready'])
        self.assertIsNotNone(la['snapshot_ready_at'])
        self.assertEqual(la['snapshot_seq'], 1)
        self.assertEqual(la['camera_url_path'], CAMERA_SNAPSHOT_PATH)

        # Simulate closed-loop 90-deg turns across ±pi boundary for steps 2, 3, 4 + return to arrival yaw
        yaw = 2.5  # rad (will wrap across +pi -> -pi during turns!)
        seen_headings = [0.0]
        seen_seqs = [1]
        saw_return_yaw = False
        turn_pulses = 0
        dispatched_next = None

        for _ in range(250):  # up to 50s at 5 Hz
            self.clock.advance(0.2)
            act = guard.tick(safe, current_yaw_rad=yaw)
            if act.action == 'lookaround_turn':
                self.assertAlmostEqual(act.angular_z, 0.38, places=6)
                turn_pulses += 1
                if act.reason == 'patrol_lookaround_returning_yaw':
                    saw_return_yaw = True
                # Advance simulated yaw and wrap into [-pi, pi]
                yaw = math.atan2(math.sin(yaw + act.angular_z * 0.2), math.cos(yaw + act.angular_z * 0.2))
            elif act.action == 'dispatch':
                dispatched_next = act.target.name
                break
            st_now = guard.build_status_payload(safe)['lookaround']
            if st_now['snapshot_ready'] and st_now['snapshot_seq'] not in seen_seqs:
                seen_seqs.append(st_now['snapshot_seq'])
                seen_headings.append(st_now['heading_deg'])

        self.assertEqual(seen_headings, [0.0, 90.0, 180.0, 270.0])
        self.assertEqual(seen_seqs, [1, 2, 3, 4])
        self.assertTrue(saw_return_yaw)
        self.assertGreater(turn_pulses, 40)
        self.assertEqual(dispatched_next, 'study')
        self.assertFalse(guard.build_status_payload(safe)['lookaround_active'])
        self.assertFalse(guard.build_status_payload(safe)['lookaround']['active'])

    def test_lookaround_hard_time_cap_prevents_endless_spin_on_stalled_odom(self):
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            lookaround_enabled=True,
            lookaround_steps=2,
            lookaround_settle_sec=2.0,
            lookaround_angular_z=0.38,
            lookaround_turn_max_sec=5.0,
            clock=self.clock,
            mono_clock=self.clock,
        )
        safe = _safe_snapshot(pct=75)
        dec = guard.request_patrol('kitchen', safe)
        guard.on_result(dec.seq, 'succeeded', safe)

        # Finish step 1 settle (2s) -> starts rotating with stalled odom yaw = 0.0
        self.clock.advance(2.0)
        act_rot = guard.tick(safe, current_yaw_rad=0.0)
        self.assertEqual(act_rot.action, 'lookaround_turn')

        # Keep yaw frozen at 0.0 for 5.0s -> hard cap MUST stop turn and settle step 2!
        stopped = False
        for _ in range(30):
            self.clock.advance(0.2)
            act = guard.tick(safe, current_yaw_rad=0.0)
            if act.publish_zero:
                stopped = True
                break
        self.assertTrue(stopped)
        la = guard.build_status_payload(safe)['lookaround']
        self.assertEqual(la['phase'], 'settling')
        self.assertEqual(la['step'], 2)
        self.assertTrue(la['snapshot_ready'])

    def test_stop_and_battery_abort_interrupt_lookaround_mid_rotation(self):
        # Case A: /rumi/stop mid-rotation
        tilt = MockServoTiltController()
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            lookaround_enabled=True,
            lookaround_steps=4,
            lookaround_settle_sec=2.0,
            tilt_controller=tilt,
            clock=self.clock,
            mono_clock=self.clock,
        )
        safe = _safe_snapshot(pct=75, current_room='kitchen')
        dec = guard.request_patrol('kitchen,study', safe)
        guard.on_result(dec.seq, 'succeeded', safe)
        # Advance through all 3 tilts at heading 0 -> starts rotating to 90 deg
        for _ in range(3):
            self.clock.advance(2.0)
            act = guard.tick(safe, current_yaw_rad=0.0)
        self.assertEqual(act.action, 'lookaround_turn')

        stop = guard.request_stop()
        self.assertTrue(stop.publish_zero)
        self.assertFalse(guard.patrol_active)
        self.assertFalse(guard.build_status_payload(safe)['lookaround']['active'])
        self.assertEqual(tilt.current_tilt_deg(), 0.0)

        # Case B: battery <= 20% mid-rotation -> zeroes turn, resets tilt, returns to study
        dec2 = guard.request_patrol('kitchen,hall', safe)
        guard.on_result(dec2.seq, 'succeeded', safe)
        for _ in range(3):
            self.clock.advance(2.0)
            act2 = guard.tick(safe, current_yaw_rad=0.0)
        self.assertEqual(act2.action, 'lookaround_turn')

        low_batt = _safe_snapshot(pct=20, mv=7200, current_room='kitchen')
        self.clock.advance(0.2)
        abort_act = guard.tick(low_batt, current_yaw_rad=0.1)
        self.assertEqual(abort_act.action, 'dispatch')
        self.assertEqual(abort_act.target.name, 'study')
        self.assertTrue(abort_act.publish_zero)
        self.assertEqual(abort_act.reason, 'battery_abort_return_study')
        self.assertEqual(tilt.current_tilt_deg(), 0.0)

    def test_future_tilt_mount_slots_in_without_interface_change(self):
        tilt = MockServoTiltController()
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            lookaround_enabled=True,
            lookaround_steps=2,  # 0 deg and 180 deg x 3 tilts = 6 total steps
            lookaround_settle_sec=2.0,
            lookaround_turn_max_sec=4.0,
            tilt_controller=tilt,
            clock=self.clock,
            mono_clock=self.clock,
        )
        safe = _safe_snapshot(pct=75, current_room='kitchen')
        dec = guard.request_patrol('kitchen', safe)
        guard.on_result(dec.seq, 'succeeded', safe)

        captured: list[tuple[float, float]] = []
        last_seq = 0
        # Open-loop (current_yaw_rad=None) exercises timed fallback too!
        for _ in range(150):
            st = guard.build_status_payload(safe)['lookaround']
            if st['snapshot_ready'] and st['snapshot_seq'] != last_seq:
                last_seq = st['snapshot_seq']
                captured.append((st['heading_deg'], st['tilt_deg']))
            if not guard.patrol_active:
                break
            self.clock.advance(0.2)
            guard.tick(safe, current_yaw_rad=None)

        self.assertEqual(
            captured,
            [
                (0.0, 0.0),
                (0.0, -15.0),
                (0.0, 15.0),
                (180.0, 0.0),
                (180.0, -15.0),
                (180.0, 15.0),
            ],
        )
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.reason, 'patrol_complete')
        self.assertEqual(tilt.current_tilt_deg(), 0.0)

    def test_amcl_pose_degradation_aborts_lookaround_and_never_drives_on_bad_pose(self):
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            lookaround_enabled=True,
            lookaround_steps=4,
            lookaround_settle_sec=2.0,
            lookaround_max_uncertainty_m=0.75,
            clock=self.clock,
            mono_clock=self.clock,
        )
        safe = _safe_snapshot(pct=75, current_room='kitchen')
        dec = guard.request_patrol('kitchen,study', safe)
        guard.on_result(dec.seq, 'succeeded', safe)

        # After step 1 settles, AMCL uncertainty degrades to 0.92 m (> 0.75 m threshold)
        degraded = SafetySnapshot(
            status_known=True,
            charging=False,
            battery_mv=7950,
            battery_pct=75,
            battery_stale=False,
            current_room='kitchen',
            pose_uncertainty=0.92,
            pose_known=True,
        )
        self.clock.advance(2.0)
        act = guard.tick(degraded, current_yaw_rad=0.0)
        self.assertEqual(act.action, 'cancel_and_stop')
        self.assertTrue(act.publish_zero)
        self.assertEqual(act.reason, 'lookaround_pose_degraded')
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.state, 'failed')
        self.assertFalse(guard.build_status_payload(degraded)['lookaround_active'])


class FailingPeopleAnnouncer(PeopleAnnouncer):
    name = 'failing'

    def announce(self, text: str, *, room: str | None = None, context: str = 'people_present') -> bool:
        raise RuntimeError('TTS audio backend offline')


class RumiPatrolPolicyTests(unittest.TestCase):
    SGT = timezone(timedelta(hours=8))

    def setUp(self) -> None:
        # Default wall clock: 2026-12-20 14:00:00 SGT (inside 07:00-23:59 SGT)
        self.sgt_1400 = datetime(2026, 12, 20, 14, 0, 0, tzinfo=self.SGT).timestamp()
        self.clock = FakeClock(start=self.sgt_1400)
        _, self.rooms, self.aliases = load_rooms_config(ROOMS_YAML)

    def test_yaml_policy_defaults_match_step4_rules(self):
        cfg = load_patrol_policy_config(POLICY_YAML)
        self.assertFalse(cfg.auto_patrol_enabled)
        self.assertEqual(cfg.start_battery_pct, 40)
        self.assertEqual(cfg.abort_battery_pct, 20)
        self.assertEqual(cfg.min_interval_sec, 10800.0)
        self.assertEqual(cfg.allowed_hours_start, '07:00')
        self.assertEqual(cfg.allowed_hours_end, '23:59')
        self.assertEqual(cfg.timezone_name, 'Asia/Singapore')
        self.assertEqual(cfg.allowed_rooms, ())
        self.assertEqual(cfg.leg_timeout_sec, DEFAULT_PATROL_LEG_TIMEOUT_SEC)
        self.assertEqual(cfg.no_progress_sec, DEFAULT_PATROL_NO_PROGRESS_SEC)
        self.assertEqual(cfg.people_present_announcement, DEFAULT_PEOPLE_ANNOUNCEMENT)

    def test_self_initiated_refused_when_auto_disabled_and_nav_status_policy_field(self):
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            policy=load_patrol_policy_config(POLICY_YAML),
            clock=self.clock,
            mono_clock=self.clock,
        )
        nav = MockNav2Driver(guard, self.clock)
        safe = _safe_snapshot(pct=80)

        # nav_status exposes required Step 4 policy object
        st = guard.build_status_payload(safe)
        pol = st['policy']
        self.assertIn('allowed_now', pol)
        self.assertIn('reason', pol)
        self.assertIn('next_allowed_at', pol)
        self.assertIn('auto_patrol_enabled', pol)
        self.assertFalse(pol['allowed_now'])
        self.assertEqual(pol['reason'], 'auto_patrol_disabled')
        self.assertIsNone(pol['next_allowed_at'])
        self.assertFalse(pol['auto_patrol_enabled'])
        self.assertTrue(pol['manual_allowed_now'])

        # JSON self_initiated payload refused with zero motion
        payload = json.dumps({'rooms': 'kitchen,study', 'source': 'self_initiated'})
        dec = nav.send_patrol(payload, safe)
        self.assertFalse(dec.accepted)
        self.assertEqual(dec.reason, 'auto_patrol_disabled')
        self.assertEqual(nav.dispatched, [])
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.state, 'failed')
        self.assertEqual(guard.reason, 'auto_patrol_disabled')

    def test_self_initiated_hours_refusal_and_allowed_edges_sgt(self):
        policy = PatrolPolicyConfig(
            auto_patrol_enabled=True,
            start_battery_pct=40,
            abort_battery_pct=20,
            min_interval_sec=10800.0,
            allowed_hours_start='07:00',
            allowed_hours_end='23:59',
            timezone_name='Asia/Singapore',
        )
        # 03:15 SGT -> outside allowed hours -> refused with next_allowed_at = 07:00 SGT
        t_0315 = datetime(2026, 12, 20, 3, 15, 0, tzinfo=self.SGT).timestamp()
        clock = FakeClock(start=t_0315)
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            policy=policy,
            clock=clock,
            mono_clock=clock,
        )
        nav = MockNav2Driver(guard, clock)
        safe = _safe_snapshot(pct=80)

        st = guard.build_status_payload(safe)
        self.assertFalse(st['policy']['allowed_now'])
        self.assertEqual(st['policy']['reason'], 'outside_patrol_hours')
        self.assertEqual(st['policy']['next_allowed_at'], '2026-12-20T07:00:00+08:00')

        dec = nav.send_patrol(json.dumps({'rooms': ['kitchen', 'study'], 'source': 'self_initiated'}), safe)
        self.assertFalse(dec.accepted)
        self.assertEqual(dec.reason, 'outside_patrol_hours')
        self.assertEqual(nav.dispatched, [])

        # Advance to 07:00 SGT -> allowed!
        clock.now = datetime(2026, 12, 20, 7, 0, 0, tzinfo=self.SGT).timestamp()
        st_open = guard.build_status_payload(safe)
        self.assertTrue(st_open['policy']['allowed_now'])
        self.assertEqual(st_open['policy']['reason'], 'ok')
        self.assertIsNone(st_open['policy']['next_allowed_at'])

        # 23:59:30 SGT -> still allowed!
        clock.now = datetime(2026, 12, 20, 23, 59, 30, tzinfo=self.SGT).timestamp()
        self.assertTrue(guard.build_status_payload(safe)['policy']['allowed_now'])

    def test_self_initiated_frequency_refusal_and_recovery_after_3h(self):
        policy = PatrolPolicyConfig(
            auto_patrol_enabled=True,
            min_interval_sec=10800.0,  # 3 hours
            allowed_hours_start='07:00',
            allowed_hours_end='23:59',
            timezone_name='Asia/Singapore',
        )
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            policy=policy,
            patrol_dwell_sec=0.0,
            clock=self.clock,
            mono_clock=self.clock,
        )
        nav = MockNav2Driver(guard, self.clock)
        safe = _safe_snapshot(pct=80)

        # First self-initiated patrol at 14:00 SGT succeeds
        req = json.dumps({'rooms': 'bedroom,study', 'source': 'self_initiated'})
        dec1 = nav.send_patrol(req, safe)
        self.assertTrue(dec1.accepted)
        self.assertEqual(guard.patrol_source, 'self_initiated')
        nav.complete_active('succeeded', safe)
        nav.complete_active('succeeded', safe)
        self.assertFalse(guard.patrol_active)

        # 1 hour later (15:00 SGT) -> refused due to 3h frequency limit; next_allowed_at = 17:00 SGT
        self.clock.advance(3600.0)
        st_wait = guard.build_status_payload(safe)
        self.assertFalse(st_wait['policy']['allowed_now'])
        self.assertEqual(st_wait['policy']['reason'], 'patrol_interval_active')
        self.assertEqual(st_wait['policy']['next_allowed_at'], '2026-12-20T17:00:00+08:00')

        dec2 = nav.send_patrol(req, safe)
        self.assertFalse(dec2.accepted)
        self.assertEqual(dec2.reason, 'patrol_interval_active')
        self.assertEqual(len(nav.dispatched), 2)  # zero new dispatch

        # 2 more hours later (17:00 SGT, total 3h elapsed) -> allowed again!
        self.clock.advance(7200.0)
        dec3 = nav.send_patrol(req, safe)
        self.assertTrue(dec3.accepted)
        self.assertEqual(nav.dispatched[-1][1], 'bedroom')

    def test_manual_patrol_exempt_from_hours_frequency_and_auto_disabled_but_not_battery_or_charging(self):
        # 02:30 SGT, auto_patrol_enabled=False, min_interval_sec=3h
        t_0230 = datetime(2026, 12, 20, 2, 30, 0, tzinfo=self.SGT).timestamp()
        clock = FakeClock(start=t_0230)
        policy = PatrolPolicyConfig(
            auto_patrol_enabled=False,
            start_battery_pct=40,
            abort_battery_pct=20,
            min_interval_sec=10800.0,
            allowed_hours_start='07:00',
            allowed_hours_end='23:59',
            timezone_name='Asia/Singapore',
        )
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            policy=policy,
            patrol_dwell_sec=0.0,
            clock=clock,
            mono_clock=clock,
        )
        nav = MockNav2Driver(guard, clock)

        # Manual patrol at 39% -> REFUSED (battery guard NOT exempted)
        dec_low = nav.send_patrol('bedroom,study', _safe_snapshot(pct=39))
        self.assertFalse(dec_low.accepted)
        self.assertEqual(dec_low.reason, 'battery_below_patrol_start_threshold')
        self.assertEqual(nav.dispatched, [])

        # Manual patrol while charging at 85% -> REFUSED (charging guard NOT exempted)
        chg = SafetySnapshot(status_known=True, charging=True, battery_mv=8200, battery_pct=85, battery_stale=False)
        dec_chg = nav.send_patrol('bedroom,study', chg)
        self.assertFalse(dec_chg.accepted)
        self.assertEqual(dec_chg.reason, 'charging')
        self.assertEqual(nav.dispatched, [])

        # Manual plain string at 02:30 SGT with 40% unplugged -> PASSES (exempt from auto/hours/interval)
        dec_ok1 = nav.send_patrol('bedroom', _safe_snapshot(pct=40))
        self.assertTrue(dec_ok1.accepted)
        self.assertEqual(guard.patrol_source, 'manual')
        self.assertEqual(nav.dispatched, [(dec_ok1.seq, 'bedroom')])
        nav.complete_active('succeeded', _safe_snapshot(pct=40))

        # Immediate second manual patrol (JSON source=manual) 10s later at 02:30 SGT -> ALSO PASSES!
        clock.advance(10.0)
        dec_ok2 = nav.send_patrol(json.dumps({'rooms': 'kitchen,study', 'source': 'manual'}), _safe_snapshot(pct=55))
        self.assertTrue(dec_ok2.accepted)
        self.assertEqual(guard.patrol_source, 'manual')

    def test_people_present_announcer_default_noop_and_non_blocking_on_failure(self):
        # Default announcer is LogOnlyPeopleAnnouncer with exact Step 4 phrase
        logged: list[str] = []
        noop = LogOnlyPeopleAnnouncer(logger=logged.append)
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            people_announcer=noop,
            clock=self.clock,
            mono_clock=self.clock,
        )
        nav = MockNav2Driver(guard, self.clock)
        safe = _safe_snapshot(pct=75)
        nav.send_patrol('kitchen,study', safe)

        # Trigger people-present announcement mid-navigation -> logs phrase, does NOT stop/cancel patrol
        self.assertTrue(guard.notify_people_present())
        self.assertEqual(len(noop.messages), 1)
        self.assertEqual(noop.messages[0], ('kitchen', 'people_present', DEFAULT_PEOPLE_ANNOUNCEMENT))
        self.assertEqual(len(logged), 1)
        self.assertIn('I am just doing a routine task', logged[0])
        self.assertTrue(guard.patrol_active)
        self.assertEqual(guard.state, 'navigating')
        self.assertEqual(nav.cancelled, [])

        # Cooldown suppresses spam within 60s, allows again after 60s
        self.clock.advance(10.0)
        self.assertFalse(guard.notify_people_present())
        self.clock.advance(55.0)
        self.assertTrue(guard.notify_people_present())
        self.assertEqual(guard.announcement_count, 2)

        # Failing announcer exception is caught and NEVER blocks or aborts patrol
        guard_fail = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            people_announcer=FailingPeopleAnnouncer(),
            clock=self.clock,
            mono_clock=self.clock,
        )
        nav_fail = MockNav2Driver(guard_fail, self.clock)
        nav_fail.send_patrol('kitchen,study', safe)
        self.assertFalse(guard_fail.notify_people_present())
        self.assertTrue(guard_fail.patrol_active)
        self.assertEqual(guard_fail.state, 'navigating')
        self.assertEqual(nav_fail.cancelled, [])

    def test_per_leg_timeout_tuned_to_90s_while_keeping_30s_no_progress(self):
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            patrol_no_progress_sec=30.0,
            patrol_leg_timeout_sec=90.0,
            clock=self.clock,
            mono_clock=self.clock,
        )
        nav = MockNav2Driver(guard, self.clock)
        safe = _safe_snapshot(pct=75, current_room='kitchen')
        dec = nav.send_patrol('study', safe)

        # Continuously moving leg crosses 65s (> old 60s, < new 90s) without cancellation
        dist = 7.0
        for _ in range(13):  # 65s total
            dist -= 0.3
            guard.on_feedback(dec.seq, dist)
            nav.tick_for(5.0, safe)
        self.assertEqual(nav.cancelled, [])
        self.assertEqual(guard.state, 'navigating')

        # Crossing 90s total leg duration cancels cleanly with leg_timeout and enters 30s retry wait
        for _ in range(5):  # +25s = 90s total
            dist = max(0.3, dist - 0.2)
            guard.on_feedback(dec.seq, dist)
            nav.tick_for(5.0, safe)
        self.assertIn(dec.seq, nav.cancelled)
        self.assertIn('patrol_retry_wait:leg_timeout', guard.reason)


if __name__ == '__main__':
    unittest.main()
