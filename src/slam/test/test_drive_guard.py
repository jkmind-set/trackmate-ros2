"""Unit tests for manual joystick drive guard & auth integration."""

from pathlib import Path
import math
import yaml

from slam.api_auth import ApiAuthPolicy
from slam.drive_guard import (
    DEADMAN_TIMEOUT_SEC,
    MAX_ANGULAR_Z,
    MAX_LINEAR_X,
    MIN_CLEARANCE_HIGH_M,
    MIN_CLEARANCE_LOW_M,
    MIN_CLEARANCE_M,
    ManualDriveGuard,
    compute_sector_clearances,
    required_clearance_m,
)
from slam.rumi_room_nav_guard import (
    RoomTarget,
    SafetySnapshot,
    load_doorways_config,
    plan_room_transit_waypoints,
)


def test_velocity_caps_clamped_server_side_and_nan_rejected():
    assert MAX_LINEAR_X == 0.30
    assert MAX_ANGULAR_Z == 0.80
    guard = ManualDriveGuard()
    dec = guard.evaluate_command(9.9, -9.9, now=10.0, front_clearance_m=1.5, rear_clearance_m=1.5)
    assert dec.allowed
    assert dec.status_code == 200
    assert dec.linear_x == 0.30
    assert dec.angular_z == -0.80
    assert dec.payload['clamped'] is True

    dec_neg = guard.evaluate_command(-5.0, 5.0, now=10.1, front_clearance_m=1.5, rear_clearance_m=1.5)
    assert dec_neg.allowed
    assert dec_neg.linear_x == -MAX_LINEAR_X
    assert dec_neg.angular_z == MAX_ANGULAR_Z

    dec_nan = guard.evaluate_command(float('nan'), 0.0, now=10.2)
    assert not dec_nan.allowed
    assert dec_nan.status_code == 400


def test_drive_endpoints_require_master_token_only():
    policy = ApiAuthPolicy(master_token='master-key', guest_token='guest-key')
    for path in ('/api/drive', '/api/drive/stop'):
        assert policy.authorize_post(path, 'master-key').allowed
        guest = policy.authorize_post(path, 'guest-key')
        assert not guest.allowed and guest.status_code == 403
        wrong = policy.authorize_post(path, 'bad-key')
        assert not wrong.allowed and wrong.status_code == 401

    empty = ApiAuthPolicy(master_token='', guest_token='')
    for path in ('/api/drive', '/api/drive/stop'):
        fail_closed = empty.authorize_post(path, 'anything')
        assert not fail_closed.allowed and fail_closed.status_code == 403


def test_charging_and_float_rail_block_drive():
    guard = ManualDriveGuard()
    float_block = (
        409,
        {
            'ok': False,
            'blocked_reason': 'charging',
            'charging_source': 'float_rail',
            'can_confirm_unplugged': True,
            'error': 'Battery at 8.28V float rail',
        },
    )
    dec = guard.evaluate_command(0.10, 0.0, now=20.0, charger_block=float_block)
    assert not dec.allowed
    assert dec.status_code == 409
    assert dec.linear_x == 0.0 and dec.angular_z == 0.0
    assert dec.payload['can_confirm_unplugged'] is True
    assert not guard.active


def test_nav2_busy_blocks_drive():
    guard = ManualDriveGuard()
    dec = guard.evaluate_command(0.10, 0.0, now=20.0, nav_busy=True, nav_state='navigating')
    assert not dec.allowed
    assert dec.status_code == 409
    assert dec.payload['blocked_reason'] == 'nav_busy'
    assert dec.linear_x == 0.0 and dec.angular_z == 0.0


def test_lidar_clearance_halts_blocked_direction_but_allows_turn_in_place():
    guard = ManualDriveGuard()
    # Obstacle 0.16 m ahead (< 0.20 m) -> forward halted
    fwd = guard.evaluate_command(0.10, 0.0, now=30.0, front_clearance_m=0.16, rear_clearance_m=1.2)
    assert not fwd.allowed
    assert fwd.status_code == 409
    assert fwd.payload['blocked_reason'] == 'obstacle_front'
    assert fwd.payload['obstacle_halted'] is True
    assert fwd.should_zero is True

    # Reverse still allowed when rear is clear
    rev = guard.evaluate_command(-0.08, 0.0, now=30.1, front_clearance_m=0.16, rear_clearance_m=1.2)
    assert rev.allowed
    assert rev.linear_x == -0.08

    # Obstacle 0.16 m behind (< 0.20 m) -> reverse halted
    rev_blk = guard.evaluate_command(-0.08, 0.0, now=30.2, front_clearance_m=1.2, rear_clearance_m=0.16)
    assert not rev_blk.allowed
    assert rev_blk.status_code == 409
    assert rev_blk.payload['blocked_reason'] == 'obstacle_rear'

    # Turning in place allowed even with close front/rear obstacles
    turn = guard.evaluate_command(0.0, 0.25, now=30.3, front_clearance_m=0.16, rear_clearance_m=0.16)
    assert turn.allowed
    assert turn.angular_z == 0.25

    # Sector math check
    ranges = [float('inf')] * 360
    ranges[0] = 0.16    # 0 deg (front)
    ranges[180] = 0.95  # 180 deg (rear)
    front_m, rear_m = compute_sector_clearances(ranges, 0.0, math.radians(1.0), 0.05, 8.0)
    assert abs(front_m - 0.16) < 1e-6
    assert abs(rear_m - 0.95) < 1e-6
    assert front_m < MIN_CLEARANCE_M


def test_deadman_expiry_and_explicit_stop():
    guard = ManualDriveGuard()
    dec = guard.evaluate_command(0.08, 0.10, now=100.0, front_clearance_m=2.0, rear_clearance_m=2.0)
    assert dec.allowed and guard.active
    assert not guard.check_deadman(100.2)
    assert not guard.check_deadman(100.49)
    assert guard.check_deadman(100.0 + DEADMAN_TIMEOUT_SEC)
    assert not guard.active
    # Second check after expiry is a no-op
    assert not guard.check_deadman(101.0)

    # Explicit stop zeroes immediately
    guard.evaluate_command(0.08, 0.0, now=102.0, front_clearance_m=2.0, rear_clearance_m=2.0)
    assert guard.active
    stop_dec = guard.stop()
    assert stop_dec.allowed and stop_dec.should_zero
    assert stop_dec.linear_x == 0.0 and stop_dec.angular_z == 0.0
    assert not guard.active


def test_speed_scaled_lidar_halt_thresholds():
    assert required_clearance_m(0.05) == MIN_CLEARANCE_LOW_M == 0.20
    assert required_clearance_m(0.15) == 0.20
    assert abs(required_clearance_m(0.225) - 0.25) < 1e-4
    assert required_clearance_m(0.30) == MIN_CLEARANCE_HIGH_M == 0.30

    guard = ManualDriveGuard()
    # At 0.15 m/s, 0.24 m clearance is ALLOWED (>= 0.20 m)
    slow_ok = guard.evaluate_command(0.15, 0.0, now=50.0, front_clearance_m=0.24, rear_clearance_m=1.5)
    assert slow_ok.allowed

    # At 0.30 m/s, 0.24 m clearance is HALTED (< 0.30 m)
    fast_halt = guard.evaluate_command(0.30, 0.0, now=50.1, front_clearance_m=0.24, rear_clearance_m=1.5)
    assert not fast_halt.allowed
    assert fast_halt.status_code == 409
    assert fast_halt.payload['blocked_reason'] == 'obstacle_front'
    assert fast_halt.payload['required_clearance_m'] == 0.30
    assert fast_halt.should_zero is True

    # At 0.30 m/s, 0.35 m clearance is ALLOWED (>= 0.30 m)
    fast_ok = guard.evaluate_command(0.30, 0.0, now=50.2, front_clearance_m=0.35, rear_clearance_m=1.5)
    assert fast_ok.allowed


def test_dwb_min_vel_x_zero_backup_intact_and_study_door_waypoints():
    slam_root = Path(__file__).resolve().parents[1]
    ctrl = yaml.safe_load((slam_root / 'config' / 'explore_dwb_params.yaml').read_text(encoding='utf-8'))
    fp = ctrl['controller_server']['ros__parameters']['FollowPath']
    assert fp['plugin'] == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    assert fp['allow_reversing'] is False
    assert fp['use_rotate_to_heading'] is True
    assert fp['rotate_to_heading_angular_vel'] >= 0.45
    assert fp['desired_linear_vel'] == 0.45
    assert ctrl['controller_server']['ros__parameters']['progress_checker']['movement_time_allowance'] == 10.0

    nav2 = yaml.safe_load((slam_root / 'config' / 'explore_nav2_params.yaml').read_text(encoding='utf-8'))
    assert 'backup' in nav2['behavior_server']['ros__parameters']['behavior_plugins']

    doorways = load_doorways_config(str(slam_root / 'maps' / 'house_rooms.yaml'))
    assert len(doorways) >= 1
    study = RoomTarget(name='study', x=2.0, y=0.6, yaw=0.0, frame_id='map')

    # From open Hall (far from doorway centerline): full 3-waypoint straight crossing
    wps = plan_room_transit_waypoints(
        study,
        SafetySnapshot(pose_x=0.29, pose_y=-1.58, current_room='hall'),
        doorways,
    )
    assert len(wps) == 3
    assert wps[0].transit_label == 'doorway_approach:study_door'
    assert wps[1].transit_label == 'doorway_cross:study_door'
    assert wps[-1].name == 'study'

    # Already in doorway pinch (-0.07, -0.37) entering Study: skip outside approach, go straight inside
    wps_pinch_in = plan_room_transit_waypoints(
        study,
        SafetySnapshot(pose_x=-0.07, pose_y=-0.37, current_room='hallway'),
        doorways,
    )
    assert len(wps_pinch_in) == 2
    assert wps_pinch_in[0].transit_label == 'doorway_cross:study_door'
    assert wps_pinch_in[0].x == 0.75
    assert wps_pinch_in[-1].name == 'study'

    # Already in doorway pinch (0.62, -0.15) exiting Study: skip inside approach, go straight outside
    hall = RoomTarget(name='hall', x=0.4, y=-2.1, yaw=0.0, frame_id='map')
    wps_pinch_out = plan_room_transit_waypoints(
        hall,
        SafetySnapshot(pose_x=0.62, pose_y=-0.15, current_room='study'),
        doorways,
    )
    assert len(wps_pinch_out) == 2
    assert wps_pinch_out[0].transit_label == 'doorway_cross:study_door'
    assert wps_pinch_out[0].x == -0.35
    assert wps_pinch_out[-1].name == 'hall'
