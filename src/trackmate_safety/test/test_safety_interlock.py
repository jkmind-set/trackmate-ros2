"""Comprehensive pytest suite for TrackMate Safety Veto & Arm Interlock v2.3.

Proves every v2.2 + v2.3 safety, auth-boundary, anti-replay, NTP-jump immunity,
Unix socket permissions/recovery, audit JSONL persistence, and launch-gate invariant.
"""

from __future__ import annotations

import json
import os
import socket
import stat
import tempfile
import time
from pathlib import Path

import pytest

from slam.api_auth import ApiAuthPolicy
from trackmate_safety.safety_core import (
    FAULT_GRIPPER_OVERLOAD,
    FAULT_NONE,
    FAULT_OVER_CURRENT,
    FAULT_THERMAL,
    MODE_DRIVE,
    MODE_ESTOP,
    MODE_IDLE,
    MODE_MANIPULATE,
    OVERRIDE_BENCH_ARM_ON_CHARGER,
    OVERRIDE_DRIVE_WITH_UNKNOWN_ARM,
    OVERRIDE_ESTOP_TORQUE_OFF,
    STATE_HOLD,
    STATE_MOVING,
    STATE_STOWED,
    STATE_TORQUE_OFF,
    STATE_UNKNOWN,
    MockArmCore,
    OverrideSocketServer,
    SafetySupervisorCore,
    check_state_dir_persistence,
    send_unix_override,
)


class FakeMonoClock:
    def __init__(self, start: float = 100.0) -> None:
        self.t = start

    def __call__(self) -> float:
        return self.t

    def advance(self, sec: float) -> float:
        self.t += sec
        return self.t


def _make_sup(tmp_path: Path, clock: FakeMonoClock | None = None) -> tuple[SafetySupervisorCore, Path]:
    clk = clock or FakeMonoClock()
    audit_path = tmp_path / 'state' / 'safety_audit.jsonl'
    sup = SafetySupervisorCore(audit_log_path=str(audit_path), mono_clock=clk)
    return sup, audit_path


def _read_audit(audit_path: Path) -> list[dict]:
    if not audit_path.is_file():
        return []
    return [json.loads(line) for line in audit_path.read_text(encoding='utf-8').splitlines() if line.strip()]


def test_plain_ros_request_mode_always_rejects_overrides_and_torque_off(tmp_path):
    clk = FakeMonoClock()
    sup, audit_path = _make_sup(tmp_path, clk)
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)
    sup.update_battery(battery_mv=7600, charging=False)

    # Every override_type is unconditionally rejected on plain ROS service
    for ov in (OVERRIDE_DRIVE_WITH_UNKNOWN_ARM, OVERRIDE_BENCH_ARM_ON_CHARGER, OVERRIDE_ESTOP_TORQUE_OFF, 'anything'):
        dec = sup.handle_ros_request_mode(MODE_DRIVE, override_type=ov, override_reason='local caller')
        assert dec.accepted is False
        assert dec.active_mode == MODE_IDLE
        assert 'forbidden' in dec.reason.lower()

    # torque_off=True is unconditionally rejected even on ESTOP via plain ROS service
    dec_toff = sup.handle_ros_request_mode(MODE_ESTOP, torque_off=True)
    assert dec_toff.accepted is False
    assert dec_toff.active_mode == MODE_IDLE
    assert sup.estop_torque_off is False

    entries = _read_audit(audit_path)
    assert len(entries) == 5
    assert all(e['event'] == 'ros_override_rejected' and e['accepted'] is False for e in entries)


def test_authenticated_override_bearer_auth_and_unix_socket_roundtrip(tmp_path):
    clk = FakeMonoClock()
    sup, audit_path = _make_sup(tmp_path, clk)
    clk.advance(0.6)
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)
    sup.update_battery(battery_mv=8300, charging=True)

    policy = ApiAuthPolicy(master_token='master-secret', guest_token='guest-secret')

    # Use short /tmp dir to stay well under Linux AF_UNIX 108-byte limit
    with tempfile.TemporaryDirectory(prefix='tm_auth_') as td:
        sock_dir = os.path.join(td, 'state')
        sock_path = os.path.join(sock_dir, 'safety_override.sock')

        def _handler(req: dict) -> dict:
            dec = sup.handle_authenticated_override(
                requested_mode=int(req.get('requested_mode', 0)),
                override_type=str(req.get('override_type') or ''),
                override_reason=str(req.get('override_reason') or ''),
                torque_off=bool(req.get('torque_off', False)),
                caller=str(req.get('caller') or 'trackmate_api'),
            )
            out = dec.to_dict()
            out['status_code'] = dec.status_code
            return out

        srv = OverrideSocketServer(sock_path, _handler)
        try:
            # Verify v2.3 permissions: dir 0700, socket 0600
            assert stat.S_IMODE(os.stat(sock_dir).st_mode) == 0o700
            assert stat.S_IMODE(os.stat(sock_path).st_mode) == 0o600

            # Missing / wrong token -> 401, ZERO state change, ZERO audit entry
            assert policy.authorize_post('/api/safety/override', '').status_code == 401
            assert policy.authorize_post('/api/safety/override', 'bad-token').status_code == 401
            # Guest token -> 403, ZERO state change
            assert policy.authorize_post('/api/safety/override', 'guest-secret').status_code == 403
            assert sup.mode == MODE_IDLE
            assert _read_audit(audit_path) == []

            # Valid master token -> forwards via chmod 0600 Unix socket -> accepted + audited
            auth = policy.authorize_post('/api/safety/override', 'master-secret')
            assert auth.allowed is True and auth.role == 'master'

            resp = send_unix_override(sock_path, {
                'requested_mode': MODE_MANIPULATE,
                'override_type': OVERRIDE_BENCH_ARM_ON_CHARGER,
                'override_reason': 'bench test',
                'torque_off': False,
                'caller': 'trackmate_api:master',
            })
            assert resp['accepted'] is True
            assert resp['active_mode'] == MODE_MANIPULATE
            assert sup.mode == MODE_MANIPULATE

            entries = _read_audit(audit_path)
            assert len(entries) == 1
            assert entries[0]['override_type'] == OVERRIDE_BENCH_ARM_ON_CHARGER
            assert entries[0]['accepted'] is True
            assert entries[0]['source'] == 'trackmate_api:master'
        finally:
            srv.close()
        # Clean shutdown unlinks socket file
        assert not os.path.lexists(sock_path)


def test_ntp_wall_clock_jump_immunity_and_boot_id_seq_anti_replay(monkeypatch):
    clk = FakeMonoClock(start=50.0)
    arm = MockArmCore(lease_ttl_ms=300, mono_clock=clk)
    arm.set_joints([0.2, 0.0, 0.0, 0.0, 0.0, 0.0], gripper_empty=True, moving=True)

    # First valid lease from boot A, seq=10
    ok, _ = arm.on_lease(
        boot_id='boot-A',
        seq=10,
        mono_ns=123456,
        mode=MODE_MANIPULATE,
        arm_permitted=True,
        estop_active=False,
        estop_torque_off=False,
    )
    assert ok is True
    assert arm.arm_state == STATE_MOVING

    # Simulate huge NTP wall-clock jump (+10 hours then -10 hours) while local mono advances only 150 ms
    monkeypatch.setattr(time, 'time', lambda: 1700000000.0 + 36000.0)
    clk.advance(0.15)
    arm.tick()
    assert arm.arm_state == STATE_MOVING

    monkeypatch.setattr(time, 'time', lambda: 1700000000.0 - 36000.0)
    # Replay (same boot_id, seq=10 and seq=9) MUST be rejected and MUST NOT refresh timeout
    ok_r1, reason_r1 = arm.on_lease(
        boot_id='boot-A',
        seq=10,
        mono_ns=999999,
        mode=MODE_MANIPULATE,
        arm_permitted=True,
        estop_active=False,
        estop_torque_off=False,
    )
    assert ok_r1 is False and 'replay' in reason_r1
    ok_r2, _ = arm.on_lease(
        boot_id='boot-A',
        seq=9,
        mono_ns=999999,
        mode=MODE_MANIPULATE,
        arm_permitted=True,
        estop_active=False,
        estop_torque_off=False,
    )
    assert ok_r2 is False

    # Advance another 160 ms (total 310 ms > 300 ms TTL) -> HOLD (not TORQUE_OFF)
    clk.advance(0.16)
    arm.tick()
    assert arm.arm_state == STATE_HOLD

    # New boot_id with seq=1 is accepted cleanly (supervisor restart)
    ok_new, _ = arm.on_lease(
        boot_id='boot-B',
        seq=1,
        mono_ns=500,
        mode=MODE_MANIPULATE,
        arm_permitted=True,
        estop_active=False,
        estop_torque_off=False,
    )
    assert ok_new is True
    assert arm.active_boot_id == 'boot-B'
    assert arm.last_seq == 1


def test_stow_and_gripper_empty_guard(tmp_path):
    clk = FakeMonoClock()
    sup, _ = _make_sup(tmp_path, clk)
    sup.update_battery(battery_mv=7600, charging=False)

    # Joint 0 outside 0.08 rad tolerance -> rejected
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.12, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert sup.handle_ros_request_mode(MODE_DRIVE).accepted is False

    # All joints within 0.08 rad, but gripper NOT empty -> rejected
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=False, joint_positions=[0.05, -0.04, 0.0, 0.0, 0.0, 0.0])
    assert sup.handle_ros_request_mode(MODE_DRIVE).accepted is False

    # All 6 joints within 0.08 rad AND gripper_empty=True -> accepted
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.05, -0.04, 0.07, 0.0, -0.07, 0.02])
    dec = sup.handle_ros_request_mode(MODE_DRIVE)
    assert dec.accepted is True and dec.active_mode == MODE_DRIVE


def test_velocity_zero_for_500ms_guard(tmp_path):
    clk = FakeMonoClock()
    sup, _ = _make_sup(tmp_path, clk)
    sup.update_battery(battery_mv=7600, charging=False)
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)

    sup.update_velocity(0.10, 0.0)
    assert sup.handle_ros_request_mode(MODE_MANIPULATE).accepted is False

    sup.update_velocity(0.0, 0.0)
    clk.advance(0.49)
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)
    assert sup.handle_ros_request_mode(MODE_MANIPULATE).accepted is False

    clk.advance(0.02)  # total 510 ms >= 500 ms
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)
    dec = sup.handle_ros_request_mode(MODE_MANIPULATE)
    assert dec.accepted is True and dec.active_mode == MODE_MANIPULATE


def test_jetson_loss_drive_rule_stowed_vs_moving(tmp_path):
    clk = FakeMonoClock()
    sup, _ = _make_sup(tmp_path, clk)
    sup.update_battery(battery_mv=7600, charging=False)

    # Last known STOWED -> timeout (>500 ms) -> UNKNOWN
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)
    clk.advance(0.6)
    assert sup.effective_arm_state() == STATE_UNKNOWN
    # Plain DRIVE blocked
    assert sup.handle_ros_request_mode(MODE_DRIVE).accepted is False
    # Authenticated override allowed when last_known == STOWED
    ok_stowed = sup.handle_authenticated_override(
        MODE_DRIVE,
        override_type=OVERRIDE_DRIVE_WITH_UNKNOWN_ARM,
        override_reason='jetson unplugged',
    )
    assert ok_stowed.accepted is True and ok_stowed.active_mode == MODE_DRIVE

    # Now arm was last seen MOVING -> timeout -> UNKNOWN -> STILL blocked even with auth override!
    sup.handle_ros_request_mode(MODE_IDLE)
    sup.update_arm_status(arm_state=STATE_MOVING, gripper_empty=True, joint_positions=[0.4, 0.2, 0.0, 0.0, 0.0, 0.0])
    clk.advance(0.6)
    assert sup.effective_arm_state() == STATE_UNKNOWN
    denied = sup.handle_authenticated_override(
        MODE_DRIVE,
        override_type=OVERRIDE_DRIVE_WITH_UNKNOWN_ARM,
        override_reason='try override while moving',
    )
    assert denied.accepted is False and denied.active_mode == MODE_IDLE


def test_estop_hold_default_vs_severe_fault_and_authenticated_torque_off(tmp_path):
    clk = FakeMonoClock()
    sup, _ = _make_sup(tmp_path, clk)
    arm = MockArmCore(mono_clock=clk)
    arm.set_joints([0.3, 0.0, 0.0, 0.0, 0.0, 0.0], gripper_empty=True, moving=True)

    # Standard ESTOP defaults to HOLD
    dec_hold = sup.handle_ros_request_mode(MODE_ESTOP)
    assert dec_hold.accepted is True and dec_hold.estop_torque_off is False
    arm.on_lease(**sup.build_lease())
    assert arm.arm_state == STATE_HOLD

    # Authenticated estop_torque_off sets TORQUE_OFF
    dec_off = sup.handle_authenticated_override(
        MODE_ESTOP,
        override_type=OVERRIDE_ESTOP_TORQUE_OFF,
        override_reason='emergency drop',
        torque_off=True,
    )
    assert dec_off.accepted is True and dec_off.estop_torque_off is True
    arm.on_lease(**sup.build_lease())
    assert arm.arm_state == STATE_TORQUE_OFF

    # Severe faults ALWAYS force TORQUE_OFF on arm & supervisor
    for fault in (FAULT_OVER_CURRENT, FAULT_THERMAL, FAULT_GRIPPER_OVERLOAD):
        sup2, _ = _make_sup(tmp_path, clk)
        sup2.update_arm_status(
            arm_state=STATE_HOLD,
            gripper_empty=True,
            joint_positions=[0.0] * 6,
            fault_code=fault,
            fault_reason='simulated fault',
        )
        assert sup2.mode == MODE_ESTOP and sup2.estop_torque_off is True

        arm2 = MockArmCore(mono_clock=clk)
        arm2.inject_fault(fault, 'simulated')
        assert arm2.arm_state == STATE_TORQUE_OFF

    # Non-severe FAULT_NONE keeps normal behavior
    arm3 = MockArmCore(mono_clock=clk)
    arm3.inject_fault(FAULT_NONE)
    assert arm3.arm_state == STATE_STOWED


def test_charging_guard_drive_always_blocked_manipulate_override_allowed(tmp_path):
    clk = FakeMonoClock()
    sup, _ = _make_sup(tmp_path, clk)
    clk.advance(0.6)
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)

    # 8250 mV float rail without unplug override -> charging blocked
    sup.update_battery(battery_mv=8250, charging=False, unplug_override_active=False)
    assert sup.handle_ros_request_mode(MODE_DRIVE).accepted is False
    assert sup.handle_authenticated_override(MODE_DRIVE, override_type=OVERRIDE_DRIVE_WITH_UNKNOWN_ARM).accepted is False
    assert sup.handle_ros_request_mode(MODE_MANIPULATE).accepted is False

    # Authenticated bench_arm_on_charger allows MANIPULATE
    ok = sup.handle_authenticated_override(
        MODE_MANIPULATE,
        override_type=OVERRIDE_BENCH_ARM_ON_CHARGER,
        override_reason='tethered bench calibration',
    )
    assert ok.accepted is True and ok.active_mode == MODE_MANIPULATE


def test_trackmate_show_lights_only_vs_chassis_motion_guard(tmp_path):
    clk = FakeMonoClock()
    sup, _ = _make_sup(tmp_path, clk)
    clk.advance(0.6)
    sup.update_battery(battery_mv=7600, charging=False)
    sup.update_arm_status(arm_state=STATE_STOWED, gripper_empty=True, joint_positions=[0.0] * 6)

    # IDLE: lights_only allowed, chassis_motion blocked
    assert sup.evaluate_show_request('lights_only')[0] is True
    assert sup.evaluate_show_request('chassis_motion')[0] is False

    # MANIPULATE: lights_only allowed, chassis_motion blocked
    assert sup.handle_ros_request_mode(MODE_MANIPULATE).accepted is True
    assert sup.evaluate_show_request('lights_only')[0] is True
    assert sup.evaluate_show_request('chassis_motion')[0] is False

    # DRIVE with arm STOWED + gripper_empty: chassis_motion allowed
    assert sup.handle_ros_request_mode(MODE_DRIVE).accepted is True
    assert sup.evaluate_show_request('chassis_motion')[0] is True

    # ESTOP: both blocked
    sup.handle_ros_request_mode(MODE_ESTOP)
    assert sup.evaluate_show_request('lights_only')[0] is False
    assert sup.evaluate_show_request('chassis_motion')[0] is False


def test_audit_persistence_check_and_jsonl_format(tmp_path):
    persistent_dir = tmp_path / 'persist'
    persistent_dir.mkdir(mode=0o700)
    mounts_ok = tmp_path / 'mounts_ok'
    mounts_ok.write_text(f'/dev/nvme0n1p2 {persistent_dir} ext4 rw 0 0\n', encoding='utf-8')
    res_ok = check_state_dir_persistence(str(persistent_dir / 'safety_audit.jsonl'), proc_mounts_path=str(mounts_ok))
    assert res_ok.ok is True and res_ok.persistent is True and res_ok.writable is True

    mounts_ov = tmp_path / 'mounts_ov'
    mounts_ov.write_text(f'overlay {persistent_dir} overlay rw 0 0\n', encoding='utf-8')
    res_ov = check_state_dir_persistence(str(persistent_dir / 'safety_audit.jsonl'), proc_mounts_path=str(mounts_ov))
    assert res_ov.ok is False and res_ov.persistent is False and 'non-persistent' in res_ov.warning

    res_missing = check_state_dir_persistence(str(tmp_path / 'does_not_exist' / 'safety_audit.jsonl'), proc_mounts_path=str(mounts_ok))
    assert res_missing.ok is False and res_missing.exists is False


def test_stale_socket_recovery_and_live_collision_rejection():
    with tempfile.TemporaryDirectory(prefix='tm_stale_') as td:
        sock_path = os.path.join(td, 'safety_override.sock')

        # 1. Simulate crashed supervisor leaving a dead socket file on disk
        dead = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        dead.bind(sock_path)
        dead.close()
        assert os.path.lexists(sock_path)

        # New supervisor detects ECONNREFUSED, unlinks stale file, rebinds, and sets 0600
        srv1 = OverrideSocketServer(sock_path, lambda req: {'accepted': True, 'echo': req})
        try:
            assert stat.S_IMODE(os.stat(sock_path).st_mode) == 0o600
            r = send_unix_override(sock_path, {'ping': 1})
            assert r['accepted'] is True and r['echo'] == {'ping': 1}

            # 2. Second supervisor MUST detect live listener and refuse to overwrite it
            with pytest.raises(RuntimeError, match='Live safety supervisor'):
                OverrideSocketServer(sock_path, lambda req: {'accepted': False})

            # Original supervisor must still be alive and responding
            r2 = send_unix_override(sock_path, {'ping': 2})
            assert r2['accepted'] is True and r2['echo'] == {'ping': 2}
        finally:
            srv1.close()
        assert not os.path.lexists(sock_path)


def test_house_nav_launch_safety_supervisor_defaults_false():
    launch_file = Path(__file__).resolve().parents[2] / 'slam' / 'launch' / 'house_nav.launch.py'
    text = launch_file.read_text(encoding='utf-8')
    assert "DeclareLaunchArgument('enable_safety_supervisor', default_value='false')" in text
    assert "DeclareLaunchArgument('enable_rumi_driving', default_value='false')" in text
