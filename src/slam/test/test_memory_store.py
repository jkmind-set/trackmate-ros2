"""Unit tests for TrackMate SQLite event memory, failure logger, auth, and seeded regressions."""

from __future__ import annotations

import math
from pathlib import Path

import yaml

from slam.api_auth import ApiAuthPolicy
from slam.memory_store import (
    TrackMateMemoryStore,
    compute_params_hash,
    compute_sector_mins,
)
from slam.rumi_room_nav_guard import (
    RoomTarget,
    SafetySnapshot,
    load_doorways_config,
    plan_room_transit_waypoints,
)


def test_event_memory_schema_crud_and_retention_pruning(tmp_path):
    db_file = tmp_path / 'trackmate_memory.db'
    store = TrackMateMemoryStore(str(db_file), max_events=5)
    try:
        for i in range(8):
            store.log_event(
                'room_arrival',
                room='study' if i % 2 == 0 else 'hall',
                x=float(i),
                y=-0.1,
                yaw=0.0,
                battery_mv=7800 + i * 10,
                detail={'idx': i},
                ts=1700000000.0 + i,
            )

        assert store.count() == 5
        recent = store.get_recent(limit=10)
        assert len(recent) == 5
        # Newest first; oldest 3 (idx 0,1,2) pruned
        assert [ev['detail']['idx'] for ev in recent] == [7, 6, 5, 4, 3]
        assert recent[0]['type'] == 'room_arrival'
        assert recent[0]['room'] == 'hall'
        assert recent[0]['battery_mv'] == 7870
    finally:
        store.close()


def test_failure_logger_records_all_required_fields_and_sector_mins(tmp_path):
    db_file = tmp_path / 'trackmate_memory.db'
    store = TrackMateMemoryStore(str(db_file))
    try:
        # Build synthetic 360-deg scan: 360 beams, 1 deg apart, -pi..+pi
        ranges = [3.0] * 360
        ranges[180] = 0.24  # front (0 deg)
        ranges[270] = 0.55  # left (+90 deg)
        ranges[90] = 0.72   # right (-90 deg)
        ranges[0] = 0.41    # rear (-180 deg)
        sectors = compute_sector_mins(
            ranges,
            angle_min=-math.pi,
            angle_increment=math.radians(1.0),
            range_min=0.05,
            range_max=10.0,
        )
        assert sectors['scan_min'] == 0.24
        assert sectors['front'] == 0.24
        assert sectors['left'] == 0.55
        assert sectors['right'] == 0.72
        assert sectors['rear'] == 0.41

        slam_root = Path(__file__).resolve().parents[1]
        phash = compute_params_hash([
            str(slam_root / 'config' / 'explore_dwb_params.yaml'),
            str(slam_root / 'maps' / 'house_rooms.yaml'),
        ])
        assert len(phash) == 12
        assert phash != 'unknown'

        store.log_failure(
            reason='obstacle_halt',
            goal_room='study',
            pose={'x': -0.07, 'y': -0.37, 'yaw': -1.96},
            uncertainty=0.13,
            scan_min=sectors['scan_min'],
            sector_mins={k: sectors[k] for k in ('front', 'left', 'right', 'rear')},
            battery_mv=7900,
            params_hash=phash,
            outcome='stopped',
            detail={'blocked_reason': 'obstacle_ahead'},
        )
        # Non-failure event should not appear in get_failures
        store.log_event('note', detail={'text': 'John checked doorway'})

        failures = store.get_failures(limit=20)
        assert len(failures) == 1
        f = failures[0]
        assert f['reason'] == 'obstacle_halt'
        assert f['goal_room'] == 'study'
        assert f['pose'] == {'x': -0.07, 'y': -0.37, 'yaw': -1.96}
        assert f['uncertainty'] == 0.13
        assert f['scan_min'] == 0.24
        assert f['sector_mins']['front'] == 0.24
        assert f['battery_mv'] == 7900
        assert f['params_hash'] == phash
        assert f['outcome'] == 'stopped'
    finally:
        store.close()


def test_memory_endpoints_require_master_token_fail_closed():
    unconfigured = ApiAuthPolicy(master_token='', guest_token='')
    assert unconfigured.authorize_master('').status_code == 403
    assert unconfigured.authorize_post('/api/memory/note', '').status_code == 403

    policy = ApiAuthPolicy(master_token='master-secret', guest_token='guest-secret')
    # Missing / wrong token -> 401
    assert policy.authorize_master('').status_code == 401
    assert policy.authorize_master('wrong').status_code == 401
    # Guest token -> 403 on both GET memory and POST note
    assert policy.authorize_master('guest-secret').status_code == 403
    assert policy.authorize_post('/api/memory/note', 'guest-secret').status_code == 403
    # Master token -> 200
    assert policy.authorize_master('master-secret').allowed is True
    assert policy.authorize_post('/api/memory/note', 'master-secret').allowed is True


def test_seeded_regression_doorway_pinch_and_amcl_uncertainty(tmp_path):
    """Regression suite covering Hall oscillation, doorway pinch wedge, and AMCL uncertainty abort."""
    slam_root = Path(__file__).resolve().parents[1]

    # Case 1 & 2: DWB min_vel_x=0, min_speed_theta>=0.50, and movement_time_allowance=10.0
    ctrl = yaml.safe_load((slam_root / 'config' / 'explore_dwb_params.yaml').read_text(encoding='utf-8'))
    fp = ctrl['controller_server']['ros__parameters']['FollowPath']
    assert fp['plugin'] == 'dwb_core::DWBLocalPlanner'
    assert fp['min_vel_x'] == 0.0
    assert fp['min_speed_theta'] >= 0.50
    assert ctrl['controller_server']['ros__parameters']['progress_checker']['movement_time_allowance'] == 10.0

    # Case 2: Doorway pinch skips outside waypoint 1
    doorways = load_doorways_config(str(slam_root / 'maps' / 'house_rooms.yaml'))
    study = RoomTarget(name='study', x=2.0, y=0.6, yaw=0.0, frame_id='map')
    wps = plan_room_transit_waypoints(
        study,
        SafetySnapshot(pose_x=-0.07, pose_y=-0.37, current_room='hallway'),
        doorways,
    )
    assert len(wps) == 2
    assert wps[0].x == 0.75

    # Case 3: AMCL high-uncertainty plan failure captured cleanly
    store = TrackMateMemoryStore(str(tmp_path / 'mem.db'))
    try:
        store.log_failure(
            reason='plan_failure',
            goal_room='study',
            pose={'x': 0.055, 'y': -0.392, 'yaw': -1.414},
            uncertainty=1.689,
            scan_min=0.31,
            sector_mins={'front': 0.31, 'left': 0.60, 'right': 0.45, 'rear': 0.80},
            battery_mv=7763,
            params_hash='test12345678',
            outcome='stopped',
        )
        fails = store.get_failures(limit=5)
        assert len(fails) == 1
        assert fails[0]['uncertainty'] == 1.689
        assert fails[0]['reason'] == 'plan_failure'
        assert fails[0]['outcome'] == 'stopped'
    finally:
        store.close()
