"""Unit tests for TrackMate's pose-drift / LiDAR scan-match guard.

Covers:
  - 19 Dec regression: weak match 0.665 / 0.051 must NEVER override a valid Study pose
    (neither in trackmate_api auto_localize nor in rumi_room_nav_guard).
  - 20 Dec regression: AMCL 1.1 m drift caught pre-flight via stationary room-scoped
    then full-house scan-match with strict score + margin.
  - Fail-closed `pose_unverified` refusal (zero motion) on patrol start, next leg, and retry.
  - Immediate planner failure: re-verify/re-localize once, clear costmaps, retry; else skip.
  - `/rumi/nav_status` `pose_verified`, `pose_score`, `pose_margin`, `pose_attempts` & `pose_verification`.
  - Real `house.yaml` / `house.pgm` MapScanMatcher sanity check (when numpy available).
"""

from __future__ import annotations

import os
import sys
import unittest

SLAM_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'slam'))
ROOMS_YAML = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'maps', 'house_rooms.yaml')
)
MAP_YAML = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'maps', 'house.yaml')
)
sys.path.insert(0, SLAM_DIR)

from rumi_room_nav_guard import (
    DoorwayCorridor,
    PatrolTickAction,
    RumiRoomNavGuardState,
    SafetySnapshot,
    load_doorways_config,
    load_rooms_config,
    plan_room_transit_waypoints,
)
from scan_match_guard import (
    MapScanMatcher,
    ScanMatchResult,
    evaluate_auto_localize_override,
    verify_or_relocalize_pose,
)


class FakeClock:
    def __init__(self, start: float = 1797744000.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, sec: float) -> None:
        self.now += sec


class MockScanMatchBackend:
    """Deterministic backend double for stationary LiDAR scan-match tests."""

    def __init__(
        self,
        *,
        current_score: tuple[float, bool] | None = (0.78, True),
        room_match: ScanMatchResult | None = None,
        full_match: ScanMatchResult | None = None,
    ) -> None:
        self.current_score = current_score
        self.room_match = room_match
        self.full_match = full_match
        self.calls: list[tuple[str, tuple]] = []

    def score_current_pose(self, x: float, y: float, yaw: float) -> tuple[float, bool] | None:
        self.calls.append(('score_current_pose', (x, y, yaw)))
        return self.current_score

    def match_room_scoped(self, center_x: float, center_y: float, radius_m: float) -> ScanMatchResult | None:
        self.calls.append(('match_room_scoped', (center_x, center_y, radius_m)))
        return self.room_match

    def match_full_house(self) -> ScanMatchResult | None:
        self.calls.append(('match_full_house', ()))
        return self.full_match


def _safe_snapshot(
    *,
    pct: int = 75,
    current_room: str = 'study',
    pose_x: float = 1.75,
    pose_y: float = 0.74,
    pose_yaw: float = 3.10,
    pose_known: bool = True,
    pose_uncertainty: float = 0.20,
) -> SafetySnapshot:
    return SafetySnapshot(
        status_known=True,
        charging=False,
        battery_mv=7950,
        battery_pct=pct,
        battery_stale=False,
        battery_age_sec=0.5,
        status_age_sec=0.5,
        current_room=current_room,
        pose_known=pose_known,
        pose_uncertainty=pose_uncertainty,
        pose_x=pose_x,
        pose_y=pose_y,
        pose_yaw=pose_yaw,
    )


class PoseDriftDriver:
    """Mock Nav2 driver recording dispatches, relocalized /initialpose publishes, and costmap clears."""

    def __init__(self, guard: RumiRoomNavGuardState, clock: FakeClock) -> None:
        self.guard = guard
        self.clock = clock
        self.dispatched: list[tuple[int, str]] = []
        self.relocalized_poses: list[tuple[float, float, float]] = []
        self.costmap_clears: int = 0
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
        if act.relocalized_pose is not None:
            self.relocalized_poses.append(act.relocalized_pose)
        if act.clear_costmaps:
            self.costmap_clears += 1
        if act.action == 'dispatch' and act.target is not None:
            self.active_seq = act.seq
            self.dispatched.append((act.seq, act.target.name))

    def send_patrol(self, spec: str, safety: SafetySnapshot):
        dec = self.guard.request_patrol(spec, safety)
        if dec.accepted and dec.target is not None:
            if dec.relocalized_pose is not None:
                self.relocalized_poses.append(dec.relocalized_pose)
            if dec.clear_costmaps:
                self.costmap_clears += 1
            self.active_seq = dec.seq
            self.dispatched.append((dec.seq, dec.target.name))
        return dec

    def complete_active(self, outcome: str, safety: SafetySnapshot) -> None:
        assert self.active_seq is not None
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


class ScanMatchGuardTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = FakeClock()
        _, self.rooms, self.aliases = load_rooms_config(ROOMS_YAML)

    def test_19_dec_regression_weak_0665_0051_never_overrides_valid_study_pose(self):
        """Regression (19 Dec): weak full-house match 0.665 / 0.051 must NEVER override valid Study pose."""
        weak_hall_match = ScanMatchResult(
            x=-0.93,
            y=-2.53,
            yaw=1.20,
            score=0.665,
            margin=0.051,
            on_free_cell=True,
            scope='full_house',
        )

        # 1. Direct trackmate_api override evaluator rejects 0.665/0.051 WITH valid current pose
        accept_with_valid, reason_valid = evaluate_auto_localize_override(
            candidate=weak_hall_match,
            current_score=0.76,
            current_on_free_cell=True,
        )
        self.assertFalse(accept_with_valid)
        self.assertEqual(reason_valid, 'weak_match_kept_valid_pose')

        # 2. Rejects 0.665/0.051 EVEN WITHOUT a current valid pose (fails strict 0.72 / 0.08 gate)
        accept_no_cur, reason_no_cur = evaluate_auto_localize_override(
            candidate=weak_hall_match,
            current_score=None,
            current_on_free_cell=False,
        )
        self.assertFalse(accept_no_cur)
        self.assertEqual(reason_no_cur, 'scan_match_below_gate')

        # 3. Stationary verify_or_relocalize_pose keeps valid Study pose even under force_relocalize=True
        backend = MockScanMatchBackend(
            current_score=(0.74, True),
            room_match=ScanMatchResult(x=1.80, y=0.70, yaw=3.10, score=0.665, margin=0.051, on_free_cell=True, scope='room_scoped'),
            full_match=weak_hall_match,
        )
        res = verify_or_relocalize_pose(
            backend,
            current_x=1.75,
            current_y=0.74,
            current_yaw=3.10,
            pose_known=True,
            pose_uncertainty=0.22,
            room_center_xy=(2.00, 0.60),
            force_relocalize=True,
        )
        self.assertTrue(res.verified)
        self.assertEqual(res.action, 'keep_current')
        self.assertEqual(res.reason, 'weak_match_kept_valid_pose')
        self.assertFalse(res.should_publish_initial_pose)
        self.assertAlmostEqual(res.x, 1.75, places=3)
        self.assertAlmostEqual(res.y, 0.74, places=3)
        self.assertEqual(res.attempts, 3)

    def test_20_dec_regression_amcl_drift_relocalizes_room_scoped_then_full_house(self):
        """Regression (20 Dec): AMCL drifted ~1.1m south to (1.60, -0.37) -> stationary room-scoped recovery."""
        # Case A: room-scoped scan-match finds strong Study pose -> recovers in 2 attempts
        backend_room = MockScanMatchBackend(
            current_score=(0.24, False),  # Drifted into blocked/low-score cell
            room_match=ScanMatchResult(
                x=1.76, y=0.72, yaw=3.12, score=0.84, margin=0.18, on_free_cell=True, scope='room_scoped'
            ),
            full_match=None,
        )
        res_room = verify_or_relocalize_pose(
            backend_room,
            current_x=1.60,
            current_y=-0.37,
            current_yaw=3.12,
            pose_known=True,
            pose_uncertainty=0.25,
            room_center_xy=(2.00, 0.60),
        )
        self.assertTrue(res_room.verified)
        self.assertEqual(res_room.action, 'relocalized')
        self.assertEqual(res_room.reason, 'relocalized_room_scoped')
        self.assertTrue(res_room.should_publish_initial_pose)
        self.assertEqual(res_room.attempts, 2)
        self.assertAlmostEqual(res_room.x, 1.76, places=2)
        self.assertEqual([c[0] for c in backend_room.calls], ['score_current_pose', 'match_room_scoped'])

        # Case B: room-scoped fails (e.g. robot carried to another room) -> escalates to full-house
        backend_full = MockScanMatchBackend(
            current_score=(0.18, True),
            room_match=ScanMatchResult(
                x=1.80, y=0.60, yaw=0.0, score=0.52, margin=0.03, on_free_cell=True, scope='room_scoped'
            ),
            full_match=ScanMatchResult(
                x=-2.75, y=-2.15, yaw=0.20, score=0.86, margin=0.22, on_free_cell=True, scope='full_house'
            ),
        )
        res_full = verify_or_relocalize_pose(
            backend_full,
            current_x=1.60,
            current_y=-0.37,
            current_yaw=3.12,
            pose_known=True,
            pose_uncertainty=0.30,
            room_center_xy=(2.00, 0.60),
        )
        self.assertTrue(res_full.verified)
        self.assertEqual(res_full.action, 'relocalized')
        self.assertEqual(res_full.reason, 'relocalized_full_house')
        self.assertTrue(res_full.should_publish_initial_pose)
        self.assertEqual(res_full.attempts, 3)
        self.assertAlmostEqual(res_full.x, -2.75, places=2)
        self.assertEqual(
            [c[0] for c in backend_full.calls],
            ['score_current_pose', 'match_room_scoped', 'match_full_house'],
        )

    def test_preflight_refuses_pose_unverified_with_zero_motion_and_populates_nav_status(self):
        """If current pose is bad and room/full scan-matches are weak (0.665/0.051), refuse pose_unverified zero motion."""
        backend = MockScanMatchBackend(
            current_score=(0.22, False),
            room_match=ScanMatchResult(x=1.70, y=0.60, yaw=0.0, score=0.55, margin=0.04, on_free_cell=True, scope='room_scoped'),
            full_match=ScanMatchResult(x=-0.93, y=-2.53, yaw=1.2, score=0.665, margin=0.051, on_free_cell=True, scope='full_house'),
        )
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            pose_verifier=lambda snap, center, force: verify_or_relocalize_pose(
                backend,
                current_x=snap.pose_x,
                current_y=snap.pose_y,
                current_yaw=snap.pose_yaw,
                pose_known=snap.pose_known,
                pose_uncertainty=snap.pose_uncertainty,
                room_center_xy=center,
                force_relocalize=force,
            ),
            clock=self.clock,
            mono_clock=self.clock,
        )
        driver = PoseDriftDriver(guard, self.clock)
        drifted_snap = _safe_snapshot(pose_x=1.60, pose_y=-0.37)

        dec = driver.send_patrol('kitchen,study', drifted_snap)
        self.assertFalse(dec.accepted)
        self.assertEqual(dec.reason, 'pose_unverified')
        self.assertEqual(driver.dispatched, [])
        self.assertEqual(driver.relocalized_poses, [])
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.state, 'failed')

        st = guard.build_status_payload(drifted_snap)
        self.assertFalse(st['pose_verified'])
        self.assertAlmostEqual(st['pose_score'], 0.665, places=3)
        self.assertAlmostEqual(st['pose_margin'], 0.051, places=3)
        self.assertEqual(st['pose_attempts'], 3)
        pv = st['pose_verification']
        self.assertFalse(pv['pose_verified'])
        self.assertAlmostEqual(pv['score'], 0.665, places=3)
        self.assertAlmostEqual(pv['margin'], 0.051, places=3)
        self.assertEqual(pv['attempts'], 3)
        self.assertEqual(pv['reason'], 'pose_unverified')

    def test_immediate_planner_failure_relocalizes_once_clears_costmaps_and_retries(self):
        """After immediate planner abort (0 progress), re-verify/re-localize once, clear costmaps, retry -> succeeds."""
        # Pre-flight passes cleanly at start; then pose drifts and kitchen aborts immediately!
        backend = MockScanMatchBackend(
            current_score=(0.80, True),
            room_match=ScanMatchResult(
                x=1.78, y=0.72, yaw=3.10, score=0.88, margin=0.20, on_free_cell=True, scope='room_scoped'
            ),
        )
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            patrol_dwell_sec=0.0,
            pose_verifier=lambda snap, center, force: verify_or_relocalize_pose(
                backend,
                current_x=snap.pose_x,
                current_y=snap.pose_y,
                current_yaw=snap.pose_yaw,
                pose_known=snap.pose_known,
                pose_uncertainty=snap.pose_uncertainty,
                room_center_xy=center,
                force_relocalize=force,
            ),
            clock=self.clock,
            mono_clock=self.clock,
        )
        driver = PoseDriftDriver(guard, self.clock)
        snap_ok = _safe_snapshot(pose_x=1.75, pose_y=0.74)

        dec = driver.send_patrol('kitchen,study', snap_ok)
        self.assertTrue(dec.accepted)
        self.assertEqual(driver.dispatched, [(dec.seq, 'kitchen')])
        self.assertEqual(driver.costmap_clears, 0)

        # Simulate AMCL drift + immediate GridBased planner abort (no progress made!)
        backend.current_score = (0.20, False)
        snap_drifted = _safe_snapshot(pose_x=1.60, pose_y=-0.37)
        driver.complete_active('aborted', snap_drifted)

        # Must immediately re-localize, clear costmaps, and retry kitchen ONCE!
        self.assertEqual([r for _, r in driver.dispatched], ['kitchen', 'kitchen'])
        self.assertEqual(len(driver.relocalized_poses), 1)
        self.assertAlmostEqual(driver.relocalized_poses[0][0], 1.78, places=2)
        self.assertEqual(driver.costmap_clears, 1)
        self.assertEqual(guard.reason, 'patrol_planner_abort_relocalized_retry')

        # Retry succeeds -> pre-flight verifies next leg -> dispatches study -> patrol completes!
        backend.current_score = (0.85, True)
        driver.complete_active('succeeded', _safe_snapshot(current_room='kitchen', pose_x=-2.80, pose_y=-2.20))
        self.assertEqual([r for _, r in driver.dispatched], ['kitchen', 'kitchen', 'study'])
        driver.complete_active('succeeded', _safe_snapshot(current_room='study', pose_x=1.95, pose_y=0.60))
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.reason, 'patrol_complete')
        self.assertEqual(guard.skipped_rooms, [])

    def test_immediate_planner_failure_retries_once_then_skips_if_still_blocked(self):
        """If pose is valid (e.g. door closed), immediate planner abort clears costmaps, retries once, then skips."""
        backend = MockScanMatchBackend(
            current_score=(0.82, True),
            room_match=ScanMatchResult(x=1.75, y=0.74, yaw=3.10, score=0.83, margin=0.15, on_free_cell=True, scope='room_scoped'),
            full_match=ScanMatchResult(x=1.75, y=0.74, yaw=3.10, score=0.83, margin=0.15, on_free_cell=True, scope='full_house'),
        )
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            patrol_dwell_sec=0.0,
            pose_verifier=lambda snap, center, force: verify_or_relocalize_pose(
                backend,
                current_x=snap.pose_x,
                current_y=snap.pose_y,
                current_yaw=snap.pose_yaw,
                pose_known=snap.pose_known,
                pose_uncertainty=snap.pose_uncertainty,
                room_center_xy=center,
                force_relocalize=force,
            ),
            clock=self.clock,
            mono_clock=self.clock,
        )
        driver = PoseDriftDriver(guard, self.clock)
        safe = _safe_snapshot()

        driver.send_patrol('kitchen,study', safe)
        # First immediate abort -> keeps valid pose (no weak override), clears costmaps, retries kitchen ONCE
        driver.complete_active('aborted', safe)
        self.assertEqual([r for _, r in driver.dispatched], ['kitchen', 'kitchen'])
        self.assertEqual(driver.relocalized_poses, [])  # valid pose kept, not overwritten!
        self.assertEqual(driver.costmap_clears, 1)

        # Second abort on kitchen -> skips kitchen, dispatches study!
        driver.complete_active('aborted', safe)
        self.assertEqual(guard.skipped_rooms, ['kitchen'])
        self.assertEqual([r for _, r in driver.dispatched], ['kitchen', 'kitchen', 'study'])

        driver.complete_active('succeeded', safe)
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.reason, 'patrol_complete_with_skips')

    def test_preflight_on_retry_wait_refuses_pose_unverified_with_zero_motion(self):
        """Mid-leg stall enters 30s retry_wait; if pose becomes unverified before retry, refuse zero motion."""
        backend = MockScanMatchBackend(current_score=(0.82, True))
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            patrol_retry_wait_sec=30.0,
            pose_verifier=lambda snap, center, force: verify_or_relocalize_pose(
                backend,
                current_x=snap.pose_x,
                current_y=snap.pose_y,
                current_yaw=snap.pose_yaw,
                pose_known=snap.pose_known,
                pose_uncertainty=snap.pose_uncertainty,
                room_center_xy=center,
                force_relocalize=force,
            ),
            clock=self.clock,
            mono_clock=self.clock,
        )
        driver = PoseDriftDriver(guard, self.clock)
        safe = _safe_snapshot()

        dec = driver.send_patrol('kitchen,study', safe)
        # Make real progress first, then abort mid-way -> enters 30s retry_wait
        guard.on_feedback(dec.seq, 4.5, pose_xy=(1.75, 0.74))
        guard.on_feedback(dec.seq, 3.8, pose_xy=(1.20, 0.50))
        driver.complete_active('aborted', safe)
        self.assertIn('patrol_retry_wait', guard.reason)

        # Pose degrades and scan-match fails before retry fires -> must refuse pose_unverified, zero dispatch!
        backend.current_score = (0.15, False)
        backend.room_match = None
        backend.full_match = None
        driver.tick_for(30.0, _safe_snapshot(pose_x=1.20, pose_y=0.50))
        self.assertEqual([r for _, r in driver.dispatched], ['kitchen'])  # no retry dispatched!
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.state, 'failed')
        self.assertEqual(guard.reason, 'pose_unverified')
        self.assertGreaterEqual(driver.zero_publishes, 1)

    def test_map_scan_matcher_loads_real_house_map_and_checks_free_space(self):
        matcher = MapScanMatcher(MAP_YAML)
        if not matcher.ready:
            self.skipTest('numpy not available in local Python environment')
        self.assertGreater(matcher.width, 50)
        self.assertGreater(matcher.height, 50)
        # Known clear Study waypoint (2.00, 0.60) is free; far out-of-bounds (-50, -50) is not free
        self.assertTrue(matcher.is_free_world(2.00, 0.60))
        self.assertFalse(matcher.is_free_world(-50.0, -50.0))

    def test_initialpose_publishers_use_zero_timestamp(self):
        """Regression (20 Dec): /initialpose must use zero timestamp so AMCL never drops on TF skew."""
        for fname in ('rumi_room_nav_guard.py', 'trackmate_api.py'):
            fpath = os.path.join(SLAM_DIR, fname)
            with open(fpath, 'r', encoding='utf-8') as f:
                src = f.read()
            start = src.index('def _publish_initial_pose(')
            snippet = src[start:start + 500]
            self.assertIn('msg.header.stamp.sec = 0', snippet, fname)
            self.assertIn('msg.header.stamp.nanosec = 0', snippet, fname)
            self.assertNotIn('self.get_clock().now().to_msg()', snippet, fname)

    def test_nav2_doorway_inflation_and_dwb_tuning_invariants(self):
        """Verify safe doorway inflation tuning preserves physical robot_radius."""
        import yaml

        cfg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'config'))
        with open(os.path.join(cfg_dir, 'explore_nav2_params.yaml'), 'r', encoding='utf-8') as f:
            nav2 = yaml.safe_load(f)
        for cm_name in ('local_costmap', 'global_costmap'):
            params = nav2[cm_name][cm_name]['ros__parameters']
            self.assertAlmostEqual(params['robot_radius'], 0.155, places=3)
            infl = params['inflation_layer']
            self.assertAlmostEqual(infl['inflation_radius'], 0.35, places=3)
            self.assertGreater(infl['inflation_radius'], params['robot_radius'])
            self.assertAlmostEqual(infl['cost_scaling_factor'], 4.0, places=3)
        self.assertAlmostEqual(
            nav2['local_costmap']['local_costmap']['ros__parameters']['update_frequency'],
            10.0,
            places=3,
        )
        self.assertEqual(
            nav2['velocity_smoother']['ros__parameters']['max_velocity'],
            [0.45, 0.0, 0.95],
        )

        with open(os.path.join(cfg_dir, 'explore_dwb_params.yaml'), 'r', encoding='utf-8') as f:
            ctrl = yaml.safe_load(f)
        cs = ctrl['controller_server']['ros__parameters']
        self.assertAlmostEqual(cs['controller_frequency'], 10.0, places=3)
        fp = cs['FollowPath']
        self.assertEqual(fp['plugin'], 'dwb_core::DWBLocalPlanner')
        self.assertAlmostEqual(fp['min_vel_x'], 0.0, places=3)
        self.assertAlmostEqual(fp['max_vel_x'], 0.45, places=3)
        self.assertAlmostEqual(fp['min_speed_xy'], 0.16, places=3)
        self.assertAlmostEqual(fp['min_speed_theta'], 0.55, places=3)
        self.assertAlmostEqual(fp['max_vel_theta'], 0.95, places=3)
        self.assertAlmostEqual(fp['BaseObstacle.scale'], 0.15, places=3)
        self.assertAlmostEqual(fp['PathAlign.scale'], 32.0, places=3)
        gc = cs['general_goal_checker']
        self.assertAlmostEqual(gc['xy_goal_tolerance'], 0.28, places=3)
        self.assertAlmostEqual(gc['yaw_goal_tolerance'], 0.50, places=3)

        self.assertAlmostEqual(self.rooms['bedroom'].x, 0.1, places=3)
        self.assertAlmostEqual(self.rooms['bedroom'].y, 3.5, places=3)
        matcher = MapScanMatcher(MAP_YAML)
        if matcher.ready:
            self.assertTrue(matcher.is_free_world(self.rooms['bedroom'].x, self.rooms['bedroom'].y))

    def test_study_door_straight_crossing_waypoints_exit_enter_and_same_side(self):
        """Straight doorway transit: align perpendicular before crossing Study strip, direct when same side."""
        import math

        doorways = load_doorways_config(ROOMS_YAML)
        self.assertEqual(len(doorways), 1)
        dw = doorways[0]
        self.assertEqual(dw.name, 'study_door')
        self.assertEqual(dw.room, 'study')
        self.assertAlmostEqual(dw.inside_y, dw.outside_y, places=3)
        self.assertAlmostEqual(abs(dw.exit_yaw), math.pi, places=3)
        self.assertAlmostEqual(dw.enter_yaw, 0.0, places=3)

        matcher = MapScanMatcher(MAP_YAML)
        if matcher.ready:
            self.assertTrue(matcher.is_free_world(dw.inside_x, dw.inside_y))
            self.assertTrue(matcher.is_free_world(dw.outside_x, dw.outside_y))

        # Same-side outside (kitchen -> hall): direct, no doorway waypoints
        wps_same_out = plan_room_transit_waypoints(
            self.rooms['hall'],
            _safe_snapshot(current_room='kitchen', pose_x=-2.80, pose_y=-2.20),
            doorways,
        )
        self.assertEqual(len(wps_same_out), 1)
        self.assertIsNone(wps_same_out[0].transit_label)

        # Same-side inside (study -> study): direct, no doorway waypoints
        wps_same_in = plan_room_transit_waypoints(
            self.rooms['study'],
            _safe_snapshot(current_room='study', pose_x=1.75, pose_y=0.70),
            doorways,
        )
        self.assertEqual(len(wps_same_in), 1)

        # Patrol Study -> Kitchen -> Study exercises BOTH exit and enter straight crossings
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            doorways=doorways,
            patrol_dwell_sec=0.0,
            clock=self.clock,
            mono_clock=self.clock,
        )
        dispatched_targets = []
        snap_in_study = _safe_snapshot(current_room='study', pose_x=1.78, pose_y=0.68)
        dec = guard.request_patrol('kitchen,study', snap_in_study)
        self.assertTrue(dec.accepted)
        dispatched_targets.append((dec.target.x, dec.target.y, dec.target.transit_label))
        seq = dec.seq

        # 1. Reach Study-side approach -> automatically dispatches straight cross to Hallway side
        act1 = guard.on_result(seq, 'succeeded', snap_in_study)
        self.assertEqual(act1.action, 'dispatch')
        self.assertEqual(guard.state, 'navigating')
        dispatched_targets.append((act1.target.x, act1.target.y, act1.target.transit_label))
        seq = act1.seq

        # 2. Cross doorway -> automatically dispatches final kitchen pose
        act2 = guard.on_result(seq, 'succeeded', _safe_snapshot(current_room='hallway', pose_x=-0.35, pose_y=-0.10))
        self.assertEqual(act2.action, 'dispatch')
        self.assertEqual(guard.state, 'navigating')
        dispatched_targets.append((act2.target.x, act2.target.y, act2.target.transit_label))
        seq = act2.seq

        # 3. Arrive at kitchen -> immediately starts Study return with Hallway-side approach!
        snap_in_kitchen = _safe_snapshot(current_room='kitchen', pose_x=-2.80, pose_y=-2.20)
        act3 = guard.on_result(seq, 'succeeded', snap_in_kitchen)
        self.assertEqual(act3.action, 'dispatch')
        dispatched_targets.append((act3.target.x, act3.target.y, act3.target.transit_label))
        seq = act3.seq

        # 4. Hallway-side approach -> straight cross into Study -> Study final center
        act4 = guard.on_result(seq, 'succeeded', _safe_snapshot(current_room='hallway', pose_x=-0.35, pose_y=-0.10))
        dispatched_targets.append((act4.target.x, act4.target.y, act4.target.transit_label))
        seq = act4.seq

        act5 = guard.on_result(seq, 'succeeded', _safe_snapshot(current_room='study', pose_x=0.75, pose_y=-0.10))
        dispatched_targets.append((act5.target.x, act5.target.y, act5.target.transit_label))
        seq = act5.seq

        act6 = guard.on_result(seq, 'succeeded', _safe_snapshot(current_room='study', pose_x=2.00, pose_y=0.60))
        self.assertEqual(act6.action, 'none')
        self.assertFalse(guard.patrol_active)
        self.assertEqual(guard.state, 'arrived')
        self.assertEqual(guard.reason, 'patrol_complete')

        self.assertEqual(
            dispatched_targets,
            [
                (0.75, -0.10, 'doorway_approach:study_door'),
                (-0.35, -0.10, 'doorway_cross:study_door'),
                (-2.80, -2.20, None),
                (-0.35, -0.10, 'doorway_approach:study_door'),
                (0.75, -0.10, 'doorway_cross:study_door'),
                (2.00, 0.60, None),
            ],
        )

    def test_single_go_room_also_uses_straight_doorway_crossing_and_stop_clears_queue(self):
        doorways = load_doorways_config(ROOMS_YAML)
        guard = RumiRoomNavGuardState(
            rooms=self.rooms,
            aliases=self.aliases,
            doorways=doorways,
            clock=self.clock,
            mono_clock=self.clock,
        )
        snap_in_study = _safe_snapshot(current_room='study', pose_x=1.80, pose_y=0.60)
        dec = guard.request_room('hallway', snap_in_study)
        self.assertTrue(dec.accepted)
        self.assertEqual(dec.target.transit_label, 'doorway_approach:study_door')

        act1 = guard.on_result(dec.seq, 'succeeded', snap_in_study)
        self.assertEqual(act1.action, 'dispatch')
        self.assertEqual(act1.target.transit_label, 'doorway_cross:study_door')

        # /rumi/stop mid-crossing clears pending waypoints immediately
        stop = guard.request_stop()
        self.assertTrue(stop.had_active_goal)
        self.assertEqual(guard.state, 'cancelled')
        self.assertEqual(guard._pending_waypoints, [])

    def test_saved_pose_symmetry_tie_break(self):
        """Verified saved pose breaks low-margin symmetry ties when score >= min_score."""
        sym_cand = ScanMatchResult(
            x=2.84,
            y=1.22,
            yaw=-3.11,
            score=0.784,
            margin=0.007,
            on_free_cell=True,
            scope='room_scoped',
        )
        saved = (2.8629, 1.1544, 3.2812)  # ~0.07m & ~0.11rad wrap-around difference

        # Accepted when saved pose is verified and agrees closely
        ok, reason = evaluate_auto_localize_override(
            candidate=sym_cand,
            min_score=0.70,
            min_margin=0.06,
            saved_pose=saved,
            saved_score=0.767,
            saved_on_free_cell=True,
        )
        self.assertTrue(ok)
        self.assertEqual(reason, 'symmetry_tie_broken_by_saved_pose')

        # Rejected if saved pose is > 0.60m away
        ok_far, reason_far = evaluate_auto_localize_override(
            candidate=sym_cand,
            min_score=0.70,
            min_margin=0.06,
            saved_pose=(1.80, 1.15, 3.28),
            saved_score=0.767,
            saved_on_free_cell=True,
        )
        self.assertFalse(ok_far)
        self.assertEqual(reason_far, 'scan_match_below_gate')

        # Rejected if saved pose yaw differs by > 0.55 rad
        ok_yaw, reason_yaw = evaluate_auto_localize_override(
            candidate=sym_cand,
            min_score=0.70,
            min_margin=0.06,
            saved_pose=(2.86, 1.15, 2.00),
            saved_score=0.767,
            saved_on_free_cell=True,
        )
        self.assertFalse(ok_yaw)
        self.assertEqual(reason_yaw, 'scan_match_below_gate')

        # Rejected if saved pose score < 0.65
        ok_low_saved, reason_low_saved = evaluate_auto_localize_override(
            candidate=sym_cand,
            min_score=0.70,
            min_margin=0.06,
            saved_pose=saved,
            saved_score=0.58,
            saved_on_free_cell=True,
        )
        self.assertFalse(ok_low_saved)
        self.assertEqual(reason_low_saved, 'scan_match_below_gate')

        # Rejected if saved pose is not on a free cell
        ok_blocked, reason_blocked = evaluate_auto_localize_override(
            candidate=sym_cand,
            min_score=0.70,
            min_margin=0.06,
            saved_pose=saved,
            saved_score=0.767,
            saved_on_free_cell=False,
        )
        self.assertFalse(ok_blocked)
        self.assertEqual(reason_blocked, 'scan_match_below_gate')

        # Rejected if candidate.score < min_score (even when saved pose matches!)
        weak_cand = ScanMatchResult(
            x=2.84,
            y=1.22,
            yaw=-3.11,
            score=0.665,
            margin=0.007,
            on_free_cell=True,
            scope='room_scoped',
        )
        ok_weak, reason_weak = evaluate_auto_localize_override(
            candidate=weak_cand,
            min_score=0.70,
            min_margin=0.06,
            saved_pose=saved,
            saved_score=0.767,
            saved_on_free_cell=True,
        )
        self.assertFalse(ok_weak)
        self.assertEqual(reason_weak, 'scan_match_below_gate')


if __name__ == '__main__':
    unittest.main()
