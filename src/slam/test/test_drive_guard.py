"""Unit tests for manual joystick drive guard & auth integration."""

import math

from slam.api_auth import ApiAuthPolicy
from slam.drive_guard import (
    DEADMAN_TIMEOUT_SEC,
    MAX_ANGULAR_Z,
    MAX_LINEAR_X,
    MIN_CLEARANCE_M,
    ManualDriveGuard,
    compute_sector_clearances,
)


def test_velocity_caps_clamped_server_side_and_nan_rejected():
    guard = ManualDriveGuard()
    dec = guard.evaluate_command(9.9, -9.9, now=10.0, front_clearance_m=1.5, rear_clearance_m=1.5)
    assert dec.allowed
    assert dec.status_code == 200
    assert dec.linear_x == MAX_LINEAR_X
    assert dec.angular_z == -MAX_ANGULAR_Z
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
    # Obstacle 0.20 m ahead -> forward halted
    fwd = guard.evaluate_command(0.10, 0.0, now=30.0, front_clearance_m=0.20, rear_clearance_m=1.2)
    assert not fwd.allowed
    assert fwd.status_code == 409
    assert fwd.payload['blocked_reason'] == 'obstacle_front'
    assert fwd.payload['obstacle_halted'] is True
    assert fwd.should_zero is True

    # Reverse still allowed when rear is clear
    rev = guard.evaluate_command(-0.08, 0.0, now=30.1, front_clearance_m=0.20, rear_clearance_m=1.2)
    assert rev.allowed
    assert rev.linear_x == -0.08

    # Obstacle 0.18 m behind -> reverse halted
    rev_blk = guard.evaluate_command(-0.08, 0.0, now=30.2, front_clearance_m=1.2, rear_clearance_m=0.18)
    assert not rev_blk.allowed
    assert rev_blk.status_code == 409
    assert rev_blk.payload['blocked_reason'] == 'obstacle_rear'

    # Turning in place allowed even with close front/rear obstacles
    turn = guard.evaluate_command(0.0, 0.25, now=30.3, front_clearance_m=0.18, rear_clearance_m=0.18)
    assert turn.allowed
    assert turn.angular_z == 0.25

    # Sector math check
    ranges = [float('inf')] * 360
    ranges[0] = 0.22    # 0 deg (front)
    ranges[180] = 0.95  # 180 deg (rear)
    front_m, rear_m = compute_sector_clearances(ranges, 0.0, math.radians(1.0), 0.05, 8.0)
    assert abs(front_m - 0.22) < 1e-6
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
