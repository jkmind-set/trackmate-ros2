#!/usr/bin/env python3
"""Parameterized chess board reachability, gripper orientation, and self-collision checker.

Pure Python + numpy (zero RViz/MoveIt dependencies). Models the TrackMate low tandem
compute layout (Pi 5/STM32 + Jetson on same low plate, DOFBOT SE arm plate low above).
All dimensions are marked TODO/APPROX for on-arrival calibration.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np
import yaml

STATUS_REACHABLE = 'REACHABLE'
STATUS_COLLISION = 'COLLISION'
STATUS_ORIENTATION_FAIL = 'ORIENTATION_FAIL'
STATUS_OUT_OF_REACH = 'OUT_OF_REACH'

_STATUS_CHAR = {
    STATUS_REACHABLE: 'R',
    STATUS_COLLISION: 'C',
    STATUS_ORIENTATION_FAIL: 'O',
    STATUS_OUT_OF_REACH: '.',
}

FILES = 'abcdefgh'


@dataclass(frozen=True)
class AxisAlignedBox:
    name: str
    min_xyz: tuple[float, float, float]
    max_xyz: tuple[float, float, float]

    def contains(self, p: np.ndarray, margin: float = 0.0) -> bool:
        return bool(
            (self.min_xyz[0] - margin) <= p[0] <= (self.max_xyz[0] + margin)
            and (self.min_xyz[1] - margin) <= p[1] <= (self.max_xyz[1] + margin)
            and (self.min_xyz[2] - margin) <= p[2] <= (self.max_xyz[2] + margin)
        )


@dataclass(frozen=True)
class VerticalCylinder:
    name: str
    cx: float
    cy: float
    radius: float
    z_min: float
    z_max: float

    def contains(self, p: np.ndarray, margin: float = 0.0) -> bool:
        if p[2] < (self.z_min - margin) or p[2] > (self.z_max + margin):
            return False
        dist = math.hypot(float(p[0]) - self.cx, float(p[1]) - self.cy)
        return dist <= (self.radius + margin)


def default_keepout_boxes() -> tuple[AxisAlignedBox, ...]:
    # TODO/APPROX: verify low tandem plate & arm plate heights on physical build
    return (
        AxisAlignedBox('chassis', (-0.145, -0.105, 0.000), (0.145, 0.105, 0.185)),
        AxisAlignedBox('low_tandem_plate', (-0.118, -0.078, 0.220), (0.118, 0.078, 0.268)),
        AxisAlignedBox('arm_mount_plate', (-0.118, -0.078, 0.278), (0.118, 0.078, 0.290)),
    )


def default_keepout_cylinders() -> tuple[VerticalCylinder, ...]:
    # TODO/APPROX: verify LiDAR tower XY & height relative to low tandem layout
    return (
        VerticalCylinder('lidar_tower', cx=-0.060, cy=0.000, radius=0.055, z_min=0.182, z_max=0.255),
    )


@dataclass(frozen=True)
class ArmGeometryConfig:
    """TrackMate-mounted DOFBOT SE approximate kinematics & keepouts (TODO/APPROX)."""

    # TODO/APPROX: base_footprint -> arm_base_link (deck 0.182 + low 0.045 + arm 0.055 + plates 0.006)
    arm_base_xyz_m: tuple[float, float, float] = (0.040, 0.000, 0.288)
    shoulder_z_offset_m: float = 0.065
    l1_m: float = 0.083
    l2_m: float = 0.083
    l3_tcp_m: float = 0.115
    eye_in_hand_z_m: float = 0.045
    grasp_radius_max_m: float = 0.30
    sweet_spot_r_m: float = 0.145  # TODO/APPROX: inside top-down wrist reach l1+l2=0.166m and clear of chassis
    link_clearance_m: float = 0.012
    q1_limits: tuple[float, float] = (-2.60, 2.60)
    q2_limits: tuple[float, float] = (-1.57, 1.57)
    q3_limits: tuple[float, float] = (-2.20, 2.20)
    q4_limits: tuple[float, float] = (-1.80, 1.80)
    keepout_boxes: tuple[AxisAlignedBox, ...] = field(default_factory=default_keepout_boxes)
    keepout_cylinders: tuple[VerticalCylinder, ...] = field(default_factory=default_keepout_cylinders)


@dataclass(frozen=True)
class ChessBoardConfig:
    """Configurable chess board placement & gripper orientation constraint."""

    board_size_m: float = 0.32
    board_height_z_m: float = 0.22
    base_offset_xy_m: tuple[float, float] = (0.34, 0.0)
    approach_pitch_rad: float = -math.pi / 2.0  # top-down vertical grasp
    pitch_tol_rad: float = 0.20
    piece_grasp_z_offset_m: float = 0.03


@dataclass(frozen=True)
class SquareReachResult:
    square: str
    status: str
    target_xyz_m: tuple[float, float, float]
    horiz_dist_m: float
    reposition_dx_dy_m: Optional[tuple[float, float]]
    reason: str
    joint_angles_rad: Optional[tuple[float, float, float, float]] = None


@dataclass(frozen=True)
class ChessReachReport:
    board: ChessBoardConfig
    arm: ArmGeometryConfig
    results: dict[str, SquareReachResult]

    def counts(self) -> dict[str, int]:
        out = {
            STATUS_REACHABLE: 0,
            STATUS_COLLISION: 0,
            STATUS_ORIENTATION_FAIL: 0,
            STATUS_OUT_OF_REACH: 0,
        }
        for res in self.results.values():
            out[res.status] = out.get(res.status, 0) + 1
        return out


def square_center_xyz(square: str, board: ChessBoardConfig) -> tuple[float, float, float]:
    sq = square.strip().lower()
    if len(sq) != 2 or sq[0] not in FILES or sq[1] not in '12345678':
        raise ValueError(f'Invalid chess square: {square}')
    file_idx = FILES.index(sq[0])  # 0 (a) .. 7 (h)
    rank_idx = int(sq[1]) - 1      # 0 (1, nearest) .. 7 (8, farthest)
    sq_size = board.board_size_m / 8.0
    bx, by = board.base_offset_xy_m
    x = bx + (rank_idx - 3.5) * sq_size
    y = by + (3.5 - file_idx) * sq_size
    z = board.board_height_z_m + board.piece_grasp_z_offset_m
    return (round(x, 4), round(y, 4), round(z, 4))


@dataclass(frozen=True)
class ChessSlotsConfig:
    """Off-board graveyard & promotion spare bank coordinates in board-frame meters."""

    graveyard_slots: dict[str, tuple[float, float, float]]
    promotion_spare_bank: dict[str, tuple[float, float, float]]


def default_chess_slots_path() -> Path:
    return Path(__file__).resolve().parent.parent / 'config' / 'chess_slots.yaml'


def load_chess_slots(path: Optional[str | Path] = None) -> ChessSlotsConfig:
    """Load graveyard_slots and promotion_spare_bank from YAML."""
    cfg_path = Path(path) if path is not None else default_chess_slots_path()
    with open(cfg_path, 'r', encoding='utf-8') as f:
        raw = yaml.safe_load(f) or {}

    def _parse_map(section: str) -> dict[str, tuple[float, float, float]]:
        data = raw.get(section) or {}
        out: dict[str, tuple[float, float, float]] = {}
        for k, vals in data.items():
            if not isinstance(vals, (list, tuple)) or len(vals) != 3:
                raise ValueError(f'Invalid coordinate for {section}.{k}: {vals}')
            out[str(k)] = (float(vals[0]), float(vals[1]), float(vals[2]))
        return out

    return ChessSlotsConfig(
        graveyard_slots=_parse_map('graveyard_slots'),
        promotion_spare_bank=_parse_map('promotion_spare_bank'),
    )


def slot_world_xyz(
    slot_id: str,
    board: ChessBoardConfig,
    slots: Optional[ChessSlotsConfig] = None,
) -> tuple[float, float, float]:
    """Resolve `'a1'..'h8'`, `'graveyard:g0'..'graveyard:g15'`, or `'promo:Q/R/B/N'` to robot-base XYZ."""
    sid = slot_id.strip()
    if sid.startswith('graveyard:'):
        key = sid.split(':', 1)[1]
        cfg = slots if slots is not None else load_chess_slots()
        if key not in cfg.graveyard_slots:
            raise KeyError(f'Unknown graveyard slot: {key}')
        ox, oy, oz = cfg.graveyard_slots[key]
        bx, by = board.base_offset_xy_m
        return (
            round(bx + ox, 4),
            round(by + oy, 4),
            round(board.board_height_z_m + oz + board.piece_grasp_z_offset_m, 4),
        )
    if sid.startswith('promo:'):
        key = sid.split(':', 1)[1].upper()
        cfg = slots if slots is not None else load_chess_slots()
        if key not in cfg.promotion_spare_bank:
            raise KeyError(f'Unknown promotion spare piece: {key}')
        ox, oy, oz = cfg.promotion_spare_bank[key]
        bx, by = board.base_offset_xy_m
        return (
            round(bx + ox, 4),
            round(by + oy, 4),
            round(board.board_height_z_m + oz + board.piece_grasp_z_offset_m, 4),
        )
    return square_center_xyz(sid, board)


def _segment_collides(
    p0: np.ndarray,
    p1: np.ndarray,
    arm: ArmGeometryConfig,
    samples: int = 8,
) -> Optional[str]:
    for alpha in np.linspace(0.0, 1.0, samples):
        pt = p0 + alpha * (p1 - p0)
        for box in arm.keepout_boxes:
            if box.contains(pt, margin=arm.link_clearance_m):
                return box.name
        for cyl in arm.keepout_cylinders:
            if cyl.contains(pt, margin=arm.link_clearance_m):
                return cyl.name
    return None


def _compute_reposition(tx: float, ty: float, arm: ArmGeometryConfig) -> tuple[float, float]:
    """Recommended (dx, dy) base shift so target square lands at arm's sweet spot."""
    ax, ay, _ = arm.arm_base_xyz_m
    dx = (tx - ax) - arm.sweet_spot_r_m
    dy = ty - ay
    return (round(dx, 3), round(dy, 3))


def check_point_reach(
    label: str,
    target_xyz_m: tuple[float, float, float],
    board: ChessBoardConfig = ChessBoardConfig(),
    arm: ArmGeometryConfig = ArmGeometryConfig(),
) -> SquareReachResult:
    """Check reachability, gripper orientation, and self-collision for an arbitrary robot-base XYZ point."""
    tx, ty, tz = target_xyz_m
    ax, ay, az = arm.arm_base_xyz_m
    dx_b = tx - ax
    dy_b = ty - ay
    r_horiz = math.hypot(dx_b, dy_b)
    q1 = math.atan2(dy_b, dx_b)

    # First check direct keepout collision at the grasp TCP point itself
    tcp_pt = np.array([tx, ty, tz], dtype=float)
    tcp_hit = _segment_collides(tcp_pt, tcp_pt, arm, samples=1)
    if tcp_hit is not None:
        return SquareReachResult(
            square=label,
            status=STATUS_COLLISION,
            target_xyz_m=(tx, ty, tz),
            horiz_dist_m=round(r_horiz, 3),
            reposition_dx_dy_m=_compute_reposition(tx, ty, arm),
            reason=f'TCP inside {tcp_hit} keepout',
        )

    # Check base grasp radius cap
    if r_horiz > arm.grasp_radius_max_m:
        return SquareReachResult(
            square=label,
            status=STATUS_OUT_OF_REACH,
            target_xyz_m=(tx, ty, tz),
            horiz_dist_m=round(r_horiz, 3),
            reposition_dx_dy_m=_compute_reposition(tx, ty, arm),
            reason=f'r={r_horiz:.3f}m > grasp_radius_max={arm.grasp_radius_max_m:.3f}m',
        )

    # Solve 2-link planar IK for wrist center given required gripper approach_pitch_rad
    sh_z = az + arm.shoulder_z_offset_m
    pitch = board.approach_pitch_rad
    wr_r = r_horiz - arm.l3_tcp_m * math.cos(pitch)
    wr_z = (tz - sh_z) - arm.l3_tcp_m * math.sin(pitch)
    d_wrist = math.hypot(wr_r, wr_z)

    l1, l2 = arm.l1_m, arm.l2_m
    if d_wrist > (l1 + l2) + 1e-6 or d_wrist < abs(l1 - l2) - 1e-6:
        return SquareReachResult(
            square=label,
            status=STATUS_OUT_OF_REACH,
            target_xyz_m=(tx, ty, tz),
            horiz_dist_m=round(r_horiz, 3),
            reposition_dx_dy_m=_compute_reposition(tx, ty, arm),
            reason=f'wrist distance {d_wrist:.3f}m outside [{abs(l1 - l2):.3f}, {l1 + l2:.3f}]m',
        )

    # Clamp numerical rounding
    cos_q3 = max(-1.0, min(1.0, (d_wrist * d_wrist - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
    base_ang = math.atan2(wr_z, wr_r)

    valid_orientation_solutions: list[tuple[float, float, float, float]] = []
    for sign in (1.0, -1.0):
        q3 = sign * math.acos(cos_q3)
        q2 = base_ang - math.atan2(l2 * math.sin(q3), l1 + l2 * math.cos(q3))
        q4 = pitch - (q2 + q3)
        # Verify achieved pitch within pitch_tol_rad and all joint limits
        if not (arm.q1_limits[0] <= q1 <= arm.q1_limits[1]):
            continue
        if not (arm.q2_limits[0] <= q2 <= arm.q2_limits[1]):
            continue
        if not (arm.q3_limits[0] <= q3 <= arm.q3_limits[1]):
            continue
        if not (arm.q4_limits[0] <= q4 <= arm.q4_limits[1]):
            continue
        achieved_pitch = q2 + q3 + q4
        if abs(achieved_pitch - pitch) <= board.pitch_tol_rad:
            valid_orientation_solutions.append((q1, q2, q3, q4))

    if not valid_orientation_solutions:
        return SquareReachResult(
            square=label,
            status=STATUS_ORIENTATION_FAIL,
            target_xyz_m=(tx, ty, tz),
            horiz_dist_m=round(r_horiz, 3),
            reposition_dx_dy_m=_compute_reposition(tx, ty, arm),
            reason=f'no IK branch meets approach_pitch={math.degrees(pitch):.1f}deg within joint limits',
        )

    # Self-collision check for each valid IK branch (shoulder->elbow->wrist->TCP + eye-in-hand)
    last_hit = ''
    cos_q1, sin_q1 = math.cos(q1), math.sin(q1)
    for sol in valid_orientation_solutions:
        _q1, q2, q3, q4 = sol
        el_r = l1 * math.cos(q2)
        el_z = sh_z + l1 * math.sin(q2)
        wr_r_fk = el_r + l2 * math.cos(q2 + q3)
        wr_z_fk = el_z + l2 * math.sin(q2 + q3)
        tcp_r_fk = wr_r_fk + arm.l3_tcp_m * math.cos(q2 + q3 + q4)
        tcp_z_fk = wr_z_fk + arm.l3_tcp_m * math.sin(q2 + q3 + q4)

        el_pt = np.array([ax + el_r * cos_q1, ay + el_r * sin_q1, el_z], dtype=float)
        wr_pt = np.array([ax + wr_r_fk * cos_q1, ay + wr_r_fk * sin_q1, wr_z_fk], dtype=float)
        tc_pt = np.array([ax + tcp_r_fk * cos_q1, ay + tcp_r_fk * sin_q1, tcp_z_fk], dtype=float)
        cam_pt = wr_pt + np.array([0.0, 0.0, arm.eye_in_hand_z_m], dtype=float)

        hit = (
            _segment_collides(el_pt, wr_pt, arm)
            or _segment_collides(wr_pt, tc_pt, arm)
            or _segment_collides(wr_pt, cam_pt, arm, samples=3)
        )
        if hit is None:
            return SquareReachResult(
                square=label,
                status=STATUS_REACHABLE,
                target_xyz_m=(tx, ty, tz),
                horiz_dist_m=round(r_horiz, 3),
                reposition_dx_dy_m=None,
                reason='ok',
                joint_angles_rad=tuple(round(v, 4) for v in sol),  # type: ignore[arg-type]
            )
        last_hit = hit

    return SquareReachResult(
        square=label,
        status=STATUS_COLLISION,
        target_xyz_m=(tx, ty, tz),
        horiz_dist_m=round(r_horiz, 3),
        reposition_dx_dy_m=_compute_reposition(tx, ty, arm),
        reason=f'arm/gripper collides with {last_hit}',
    )


def check_square_reach(
    square: str,
    board: ChessBoardConfig = ChessBoardConfig(),
    arm: ArmGeometryConfig = ArmGeometryConfig(),
) -> SquareReachResult:
    tx, ty, tz = square_center_xyz(square, board)
    return check_point_reach(square.lower(), (tx, ty, tz), board, arm)


def evaluate_chessboard(
    board: ChessBoardConfig = ChessBoardConfig(),
    arm: ArmGeometryConfig = ArmGeometryConfig(),
) -> ChessReachReport:
    results: dict[str, SquareReachResult] = {}
    for rank in range(1, 9):
        for f in FILES:
            sq = f'{f}{rank}'
            results[sq] = check_square_reach(sq, board, arm)
    return ChessReachReport(board=board, arm=arm, results=results)


def render_ascii_map(report: ChessReachReport) -> str:
    counts = report.counts()
    lines = [
        f'Board: size={report.board.board_size_m:.2f}m, z={report.board.board_height_z_m:.2f}m, '
        f'offset={report.board.base_offset_xy_m}, pitch={math.degrees(report.board.approach_pitch_rad):.1f}deg',
        '  +-----------------+',
    ]
    for rank in range(8, 0, -1):
        row_chars = ' '.join(_STATUS_CHAR[report.results[f'{f}{rank}'].status] for f in FILES)
        lines.append(f'{rank} | {row_chars} |')
    lines.append('  +-----------------+')
    lines.append('    a b c d e f g h')
    lines.append(
        f'Summary: R={counts[STATUS_REACHABLE]} C={counts[STATUS_COLLISION]} '
        f'O={counts[STATUS_ORIENTATION_FAIL]} .=OUT_OF_REACH({counts[STATUS_OUT_OF_REACH]})'
    )
    sample = next((r for r in report.results.values() if r.reposition_dx_dy_m is not None), None)
    if sample is not None:
        lines.append(
            f'Sample reposition ({sample.square}, {sample.status}): dx={sample.reposition_dx_dy_m[0]:+.3f}m, '
            f'dy={sample.reposition_dx_dy_m[1]:+.3f}m'
        )
    return '\n'.join(lines)


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description='TrackMate DOFBOT SE chess reach/orientation/collision checker')
    parser.add_argument('--board-size', type=float, default=0.32)
    parser.add_argument('--board-height', type=float, default=0.22)
    parser.add_argument('--base-offset-x', type=float, default=0.34)
    parser.add_argument('--base-offset-y', type=float, default=0.0)
    parser.add_argument('--approach-pitch', type=float, default=-math.pi / 2.0)
    args = parser.parse_args(argv)

    board = ChessBoardConfig(
        board_size_m=args.board_size,
        board_height_z_m=args.board_height,
        base_offset_xy_m=(args.base_offset_x, args.base_offset_y),
        approach_pitch_rad=args.approach_pitch,
    )
    print(render_ascii_map(evaluate_chessboard(board)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
