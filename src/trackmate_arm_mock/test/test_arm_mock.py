"""Pytest suite for TrackMate DOFBOT SE description, optional MoveIt config,
safety-lease-gated mock executor, and parameterized chess reach checker.
"""

from __future__ import annotations

import math
import re
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from trackmate_arm_mock.chess_reach_checker import (
    STATUS_COLLISION,
    STATUS_ORIENTATION_FAIL,
    STATUS_OUT_OF_REACH,
    STATUS_REACHABLE,
    ArmGeometryConfig,
    ChessBoardConfig,
    check_square_reach,
    evaluate_chessboard,
    render_ascii_map,
)
from trackmate_arm_mock.gated_arm_core import (
    MODE_DRIVE,
    MODE_ESTOP,
    MODE_IDLE,
    MODE_MANIPULATE,
    STATE_FAULT,
    STATE_HOLD,
    STATE_MOVING,
    STATE_STOWED,
    STATE_TORQUE_OFF,
    STATE_UNKNOWN,
    GatedArmExecutorCore,
    TrajectoryPoint,
)
from trackmate_safety.safety_core import (
    DEFAULT_STOW_TARGETS,
    DEFAULT_STOW_TOL_RAD,
    FAULT_OVER_CURRENT,
)

WS_SRC = Path(__file__).resolve().parents[2]


class FakeMonoClock:
    def __init__(self, start: float = 10.0) -> None:
        self.t = start

    def __call__(self) -> float:
        return self.t

    def advance(self, sec: float) -> float:
        self.t += sec
        return self.t


def test_urdf_xacro_low_tandem_layout_todo_markers_and_srdf_stow():
    xacro_path = WS_SRC / 'trackmate_arm_description' / 'urdf' / 'trackmate_dofbot_se.urdf.xacro'
    raw = xacro_path.read_text(encoding='utf-8')
    assert 'TODO/APPROX' in raw

    root = ET.fromstring(raw)
    links = {el.attrib['name'] for el in root.findall('link')}
    joints = {el.attrib['name'] for el in root.findall('joint')}
    for expected_link in (
        'chassis_link',
        'left_track_link',
        'right_track_link',
        'lidar_tower_link',
        'low_tandem_plate_link',
        'pi5_stm32_envelope_link',
        'jetson_orin_envelope_link',
        'arm_mount_plate_link',
        'arm_base_link',
        'gripper_base_link',
        'gripper_tcp_link',
        'aurora_eye_in_hand_link',
    ):
        assert expected_link in links, f'Missing link: {expected_link}'

    for i in range(1, 7):
        assert f'arm_joint{i}' in joints
    assert 'gripper_joint' in joints
    assert 'aurora_eye_in_hand_joint' in joints

    # Low tandem check: BOTH Pi5/STM32 and Jetson mount directly on low_tandem_plate_link
    parent_by_child = {
        el.find('child').attrib['link']: el.find('parent').attrib['link']  # type: ignore[union-attr]
        for el in root.findall('joint')
    }
    assert parent_by_child['pi5_stm32_envelope_link'] == 'low_tandem_plate_link'
    assert parent_by_child['jetson_orin_envelope_link'] == 'low_tandem_plate_link'
    assert parent_by_child['arm_mount_plate_link'] == 'low_tandem_plate_link'
    assert parent_by_child['arm_base_link'] == 'arm_mount_plate_link'
    assert parent_by_child['aurora_eye_in_hand_link'] == 'gripper_base_link'

    # SRDF stow matches Safety Veto v2.3 stow_pose within 0.08 rad
    srdf_path = WS_SRC / 'trackmate_arm_moveit_config' / 'config' / 'trackmate_dofbot_se.srdf'
    srdf = ET.fromstring(srdf_path.read_text(encoding='utf-8'))
    groups = {el.attrib['name'] for el in srdf.findall('group')}
    assert {'arm', 'gripper'} <= groups

    states = {el.attrib['name']: el for el in srdf.findall('group_state')}
    assert {'stow', 'home', 'ready_chess'} <= set(states)
    stow_vals = {
        j.attrib['name']: float(j.attrib['value'])
        for j in states['stow'].findall('joint')
    }
    for i, target in enumerate(DEFAULT_STOW_TARGETS, start=1):
        assert abs(stow_vals[f'arm_joint{i}'] - target) <= DEFAULT_STOW_TOL_RAD

    # All YAML configs parse cleanly
    for yaml_path in (
        WS_SRC / 'trackmate_arm_description' / 'config' / 'arm_limits.yaml',
        WS_SRC / 'trackmate_arm_moveit_config' / 'config' / 'kinematics.yaml',
        WS_SRC / 'trackmate_arm_moveit_config' / 'config' / 'joint_limits.yaml',
        WS_SRC / 'trackmate_arm_moveit_config' / 'config' / 'moveit_controllers.yaml',
        WS_SRC / 'trackmate_arm_moveit_config' / 'config' / 'ompl_planning.yaml',
    ):
        data = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
        assert isinstance(data, dict) and data


def test_exact_arm_state_enum_codes_match_arm_status_msg():
    assert (STATE_UNKNOWN, STATE_STOWED, STATE_HOLD, STATE_MOVING, STATE_TORQUE_OFF, STATE_FAULT) == (0, 1, 2, 3, 4, 5)
    msg_text = (WS_SRC / 'trackmate_safety_msgs' / 'msg' / 'ArmStatus.msg').read_text(encoding='utf-8')
    constants = {
        m.group(1): int(m.group(2))
        for m in re.finditer(r'uint8\s+(STATE_[A-Z_]+)\s*=\s*(\d+)', msg_text)
    }
    assert constants == {
        'STATE_UNKNOWN': 0,
        'STATE_STOWED': 1,
        'STATE_HOLD': 2,
        'STATE_MOVING': 3,
        'STATE_TORQUE_OFF': 4,
        'STATE_FAULT': 5,
    }


def test_gated_arm_rejects_invalid_modes_and_cancels_mid_trajectory(monkeypatch):
    clk = FakeMonoClock()
    arm = GatedArmExecutorCore(lease_ttl_ms=300, mono_clock=clk)
    traj = [
        TrajectoryPoint((0.0, 0.30, -0.50, -0.20, 0.0, 0.0), 1.0),
    ]

    # 1. No lease -> rejected
    assert arm.submit_trajectory(traj).accepted is False

    # 2. IDLE, DRIVE, ESTOP -> rejected
    seq = 1
    for mode, perm, estop in (
        (MODE_IDLE, False, False),
        (MODE_DRIVE, False, False),
        (MODE_ESTOP, False, True),
    ):
        arm.on_lease(
            boot_id='b1', seq=seq, mode=mode, arm_permitted=perm,
            estop_active=estop, estop_torque_off=False,
        )
        seq += 1
        assert arm.submit_trajectory(traj).accepted is False

    # 3. MANIPULATE with fresh lease -> accepted -> MOVING (3)
    arm.on_lease(
        boot_id='b1', seq=seq, mode=MODE_MANIPULATE, arm_permitted=True,
        estop_active=False, estop_torque_off=False,
    )
    seq += 1
    dec = arm.submit_trajectory(traj)
    assert dec.accepted is True and dec.arm_state == STATE_MOVING

    # Advance 200 ms with NTP wall-clock jump -> still MOVING and interpolating
    monkeypatch.setattr(time, 'time', lambda: 1700000000.0 + 99999.0)
    clk.advance(0.20)
    snap = arm.step()
    assert snap['arm_state'] == STATE_MOVING
    assert snap['joint_positions'][1] > 0.01

    # Replay lease (seq <= last_seq) rejected and does NOT refresh TTL
    ok_rep, _ = arm.on_lease(
        boot_id='b1', seq=seq - 1, mode=MODE_MANIPULATE, arm_permitted=True,
        estop_active=False, estop_torque_off=False,
    )
    assert ok_rep is False

    # Advance 120 ms (total 320 ms > 300 ms TTL) -> cancels mid-trajectory to HOLD (2)
    clk.advance(0.12)
    snap_timeout = arm.step()
    assert snap_timeout['arm_state'] == STATE_HOLD
    assert snap_timeout['active_trajectory'] is False
    assert 'lease_timeout' in snap_timeout['last_cancel_reason']

    # Rejects new goal while lease expired
    assert arm.submit_trajectory(traj).accepted is False

    # Fresh MANIPULATE -> start -> ESTOP torque_off=False -> HOLD (2)
    arm.on_lease(
        boot_id='b1', seq=seq, mode=MODE_MANIPULATE, arm_permitted=True,
        estop_active=False, estop_torque_off=False,
    )
    seq += 1
    assert arm.submit_trajectory(traj).accepted is True
    arm.on_lease(
        boot_id='b1', seq=seq, mode=MODE_ESTOP, arm_permitted=False,
        estop_active=True, estop_torque_off=False,
    )
    seq += 1
    assert arm.step()['arm_state'] == STATE_HOLD

    # Fresh MANIPULATE -> start -> ESTOP torque_off=True -> TORQUE_OFF (4)
    arm.on_lease(
        boot_id='b1', seq=seq, mode=MODE_MANIPULATE, arm_permitted=True,
        estop_active=False, estop_torque_off=False,
    )
    seq += 1
    assert arm.submit_trajectory(traj).accepted is True
    arm.on_lease(
        boot_id='b1', seq=seq, mode=MODE_ESTOP, arm_permitted=False,
        estop_active=True, estop_torque_off=True,
    )
    assert arm.step()['arm_state'] == STATE_TORQUE_OFF

    # Severe fault latches TORQUE_OFF (4)
    arm2 = GatedArmExecutorCore(mono_clock=clk)
    arm2.inject_fault(FAULT_OVER_CURRENT, 'stall')
    assert arm2.step()['arm_state'] == STATE_TORQUE_OFF

    # Stow completion requires gripper_empty=True
    arm3 = GatedArmExecutorCore(mono_clock=clk)
    arm3.on_lease(
        boot_id='b2', seq=1, mode=MODE_MANIPULATE, arm_permitted=True,
        estop_active=False, estop_torque_off=False,
    )
    arm3.set_gripper_empty(False)
    assert arm3.submit_trajectory([TrajectoryPoint((0.0,) * 6, 0.2)]).accepted is True
    clk.advance(0.25)
    assert arm3.step()['arm_state'] == STATE_HOLD
    arm3.set_gripper_empty(True)
    assert arm3.step()['arm_state'] == STATE_STOWED


def test_chess_reach_checker_params_orientation_collision_and_reposition():
    # Default board: near ranks reachable, far ranks out of reach with non-zero (dx, dy)
    default_cfg = ChessBoardConfig(
        board_size_m=0.32,
        board_height_z_m=0.22,
        base_offset_xy_m=(0.30, 0.0),
        approach_pitch_rad=-math.pi / 2.0,
    )
    report = evaluate_chessboard(default_cfg)
    assert len(report.results) == 64
    counts = report.counts()
    assert counts[STATUS_REACHABLE] > 0
    assert counts[STATUS_OUT_OF_REACH] > 0

    far = report.results['d8']
    assert far.status == STATUS_OUT_OF_REACH
    assert far.reposition_dx_dy_m is not None
    assert far.reposition_dx_dy_m[0] > 0.0

    # Shifted / enlarged board reduces reachable far squares cleanly
    bigger_far = evaluate_chessboard(
        ChessBoardConfig(board_size_m=0.40, board_height_z_m=0.22, base_offset_xy_m=(0.45, 0.0))
    )
    assert bigger_far.counts()[STATUS_OUT_OF_REACH] > counts[STATUS_OUT_OF_REACH]

    # Low/close board inside chassis keepout triggers COLLISION with non-zero reposition
    coll_res = check_square_reach(
        'd1',
        ChessBoardConfig(board_size_m=0.32, board_height_z_m=0.10, base_offset_xy_m=(0.20, 0.0)),
    )
    assert coll_res.status == STATUS_COLLISION
    assert coll_res.reposition_dx_dy_m is not None
    assert coll_res.reposition_dx_dy_m != (0.0, 0.0)

    # Extreme approach pitch violating wrist limits triggers ORIENTATION_FAIL
    ori_arm = ArmGeometryConfig(q4_limits=(-0.3, 0.3))
    ori_res = check_square_reach(
        'd2',
        ChessBoardConfig(
            board_size_m=0.32,
            board_height_z_m=0.22,
            base_offset_xy_m=(0.30, 0.0),
            approach_pitch_rad=-math.pi / 2.0,
        ),
        ori_arm,
    )
    assert ori_res.status == STATUS_ORIENTATION_FAIL

    # ASCII 8x8 map renders cleanly
    ascii_map = render_ascii_map(report)
    assert 'a b c d e f g h' in ascii_map
    assert '8 |' in ascii_map and '1 |' in ascii_map
    assert 'R' in ascii_map and '.' in ascii_map
