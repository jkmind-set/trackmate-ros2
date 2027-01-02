"""Shared LiDAR scan-match & pose-drift verification guard for TrackMate.

Prevents two live-observed failure modes:
  1. 19 Dec 2026: Weak full-house `auto_localize` match (`score=0.665, margin=0.051`)
     overwriting a valid Study pose.
  2. 20 Dec 2026: AMCL pose drifting ~1.1 m south (`(1.74, 0.76) -> (1.60, -0.37)`),
     causing `GridBased` planner aborts even with the Study door open.

Pure-Python policy/verification logic (numpy optional for live map scoring) so both
`trackmate_api.py` and `rumi_room_nav_guard.py` share one strict, unit-tested gate.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from typing import Any, Protocol

import yaml

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

# Strict scan-match gates (rejects weak/ambiguous matches like 19 Dec 0.665 / 0.051).
DEFAULT_VERIFY_MIN_SCORE = 0.65
DEFAULT_ROOM_SCOPED_MIN_SCORE = 0.70
DEFAULT_ROOM_SCOPED_MIN_MARGIN = 0.06
DEFAULT_FULL_HOUSE_MIN_SCORE = 0.72
DEFAULT_FULL_HOUSE_MIN_MARGIN = 0.08
DEFAULT_OVERRIDE_MIN_IMPROVEMENT = 0.08
DEFAULT_ROOM_SCOPE_RADIUS_M = 2.0
DEFAULT_MAX_POSE_UNCERTAINTY_M = 0.75
DEFAULT_SAVED_POSE_TIEBREAK_POS_M = 0.60
DEFAULT_SAVED_POSE_TIEBREAK_YAW_RAD = 0.55


def _angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


@dataclass(frozen=True)
class ScanMatchResult:
    """Single LiDAR scan-match candidate against the frozen house map."""

    x: float
    y: float
    yaw: float
    score: float
    margin: float
    on_free_cell: bool = True
    scope: str = 'full_house'  # 'current_pose' | 'room_scoped' | 'full_house'


@dataclass(frozen=True)
class PoseVerificationResult:
    """Result of pre-flight or post-abort stationary pose verification."""

    verified: bool
    action: str  # 'keep_current' | 'relocalized' | 'refused'
    reason: str
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    score: float | None = None
    margin: float | None = None
    attempts: int = 0
    should_publish_initial_pose: bool = False


class ScanMatchBackend(Protocol):
    """Minimal backend interface for live MapScanMatcher or deterministic test doubles."""

    def score_current_pose(self, x: float, y: float, yaw: float) -> tuple[float, bool] | None:
        ...

    def match_room_scoped(self, center_x: float, center_y: float, radius_m: float) -> ScanMatchResult | None:
        ...

    def match_full_house(self) -> ScanMatchResult | None:
        ...


def evaluate_auto_localize_override(
    *,
    candidate: ScanMatchResult | None,
    current_score: float | None = None,
    current_on_free_cell: bool = False,
    min_score: float = DEFAULT_FULL_HOUSE_MIN_SCORE,
    min_margin: float = DEFAULT_FULL_HOUSE_MIN_MARGIN,
    verify_min_score: float = DEFAULT_VERIFY_MIN_SCORE,
    min_improvement: float = DEFAULT_OVERRIDE_MIN_IMPROVEMENT,
    saved_pose: tuple[float, float, float] | None = None,
    saved_score: float | None = None,
    saved_on_free_cell: bool = False,
    saved_pos_tol_m: float = DEFAULT_SAVED_POSE_TIEBREAK_POS_M,
    saved_yaw_tol_rad: float = DEFAULT_SAVED_POSE_TIEBREAK_YAW_RAD,
) -> tuple[bool, str]:
    """Decide whether a scan-match candidate may override the current/saved AMCL pose.

    Strict invariants:
      - Candidate MUST be on a free cell and meet strict `score >= min_score` AND `margin >= min_margin`.
      - When `candidate.score >= min_score` but `candidate.margin < min_margin` (e.g. rectangular room
        symmetry), a verified saved pose agreeing within `saved_pos_tol_m` & `saved_yaw_tol_rad` breaks
        the tie.
      - A weak match (e.g. 0.665 / 0.051) NEVER overrides any pose.
      - If the current pose already verifies (`current_on_free_cell` and `current_score >= verify_min_score`),
        an override is only allowed if the candidate beats `current_score` by at least `min_improvement`.
    """
    current_valid = bool(
        current_on_free_cell
        and current_score is not None
        and math.isfinite(current_score)
        and current_score >= verify_min_score
    )

    if candidate is None:
        return False, 'no_scan_match_kept_valid_pose' if current_valid else 'no_scan_match'

    if not candidate.on_free_cell:
        return False, 'candidate_not_free_kept_valid_pose' if current_valid else 'candidate_not_free'

    if not math.isfinite(candidate.score) or not math.isfinite(candidate.margin):
        return False, 'candidate_non_finite'

    if candidate.score < min_score:
        return (
            False,
            'weak_match_kept_valid_pose' if current_valid else 'scan_match_below_gate',
        )

    tie_broken = False
    if candidate.margin < min_margin:
        saved_valid = bool(
            saved_pose is not None
            and len(saved_pose) == 3
            and all(math.isfinite(v) for v in saved_pose)
            and saved_on_free_cell
            and saved_score is not None
            and math.isfinite(saved_score)
            and saved_score >= verify_min_score
        )
        if saved_valid and saved_pose is not None:
            pos_err = math.hypot(candidate.x - saved_pose[0], candidate.y - saved_pose[1])
            yaw_err = abs(_angle_diff(candidate.yaw, saved_pose[2]))
            if pos_err <= saved_pos_tol_m and yaw_err <= saved_yaw_tol_rad:
                tie_broken = True
        if not tie_broken:
            return (
                False,
                'weak_match_kept_valid_pose' if current_valid else 'scan_match_below_gate',
            )

    if current_valid and current_score is not None:
        if candidate.score < (current_score + min_improvement):
            return False, 'current_pose_already_valid'

    return True, 'symmetry_tie_broken_by_saved_pose' if tie_broken else 'override_accepted'


def verify_or_relocalize_pose(
    backend: ScanMatchBackend,
    *,
    current_x: float | None = None,
    current_y: float | None = None,
    current_yaw: float | None = None,
    pose_known: bool = False,
    pose_uncertainty: float | None = None,
    room_center_xy: tuple[float, float] | None = None,
    force_relocalize: bool = False,
    verify_min_score: float = DEFAULT_VERIFY_MIN_SCORE,
    room_min_score: float = DEFAULT_ROOM_SCOPED_MIN_SCORE,
    room_min_margin: float = DEFAULT_ROOM_SCOPED_MIN_MARGIN,
    full_min_score: float = DEFAULT_FULL_HOUSE_MIN_SCORE,
    full_min_margin: float = DEFAULT_FULL_HOUSE_MIN_MARGIN,
    override_min_improvement: float = DEFAULT_OVERRIDE_MIN_IMPROVEMENT,
    room_radius_m: float = DEFAULT_ROOM_SCOPE_RADIUS_M,
    max_uncertainty_m: float = DEFAULT_MAX_POSE_UNCERTAINTY_M,
) -> PoseVerificationResult:
    """Stationary pre-flight / post-abort pose verification and re-localization.

    Flow (ZERO wheel movement):
      1. Score current AMCL pose against live LiDAR scan (if coordinates & pose_known).
         If on a free cell, uncertainty <= max_uncertainty_m, and score >= verify_min_score:
         keep the valid current pose immediately (unless `force_relocalize` asks to check
         for a strictly stronger room/full match, still NEVER overriding with a weak match!).
      2. Stationary room-scoped scan-match (strict score + margin) around `room_center_xy`
         or current `(x, y)`.
      3. Stationary full-house scan-match (strict score + margin).
      4. If current pose was valid and no strictly better strong match was found, keep
         current valid pose. Otherwise fail-closed with `verified=False, reason='pose_unverified'`.
    """
    attempts = 0
    best_score: float | None = None
    best_margin: float | None = None

    def _record_best(sc: float | None, mg: float | None) -> None:
        nonlocal best_score, best_margin
        if sc is None or not math.isfinite(sc):
            return
        if best_score is None or sc > best_score:
            best_score = round(float(sc), 3)
            best_margin = round(float(mg), 3) if (mg is not None and math.isfinite(mg)) else None

    cur_score: float | None = None
    cur_free: bool = False
    has_cur_coords = (
        current_x is not None
        and current_y is not None
        and current_yaw is not None
        and math.isfinite(current_x)
        and math.isfinite(current_y)
        and math.isfinite(current_yaw)
    )
    uncertainty_ok = pose_uncertainty is None or (
        math.isfinite(pose_uncertainty) and pose_uncertainty <= max_uncertainty_m
    )

    # Attempt 1: verify current AMCL pose against live LiDAR scan
    if pose_known and has_cur_coords:
        attempts += 1
        scored = backend.score_current_pose(float(current_x), float(current_y), float(current_yaw))
        if scored is not None:
            cur_score, cur_free = float(scored[0]), bool(scored[1])
            _record_best(cur_score, None)

    current_valid = bool(
        pose_known
        and has_cur_coords
        and uncertainty_ok
        and cur_free
        and cur_score is not None
        and cur_score >= verify_min_score
    )

    if current_valid and not force_relocalize:
        return PoseVerificationResult(
            verified=True,
            action='keep_current',
            reason='current_pose_verified',
            x=float(current_x),
            y=float(current_y),
            yaw=float(current_yaw),
            score=round(float(cur_score), 3) if cur_score is not None else None,
            margin=None,
            attempts=attempts,
            should_publish_initial_pose=False,
        )

    # Attempt 2: stationary room-scoped scan-match
    scope_center = room_center_xy
    if scope_center is None and has_cur_coords:
        scope_center = (float(current_x), float(current_y))

    if scope_center is not None:
        attempts += 1
        room_match = backend.match_room_scoped(
            float(scope_center[0]),
            float(scope_center[1]),
            float(room_radius_m),
        )
        if room_match is not None:
            _record_best(room_match.score, room_match.margin)
            ok, _ = evaluate_auto_localize_override(
                candidate=room_match,
                current_score=cur_score if current_valid else None,
                current_on_free_cell=current_valid,
                min_score=room_min_score,
                min_margin=room_min_margin,
                verify_min_score=verify_min_score,
                min_improvement=override_min_improvement,
            )
            if ok:
                return PoseVerificationResult(
                    verified=True,
                    action='relocalized',
                    reason='relocalized_room_scoped',
                    x=room_match.x,
                    y=room_match.y,
                    yaw=room_match.yaw,
                    score=round(float(room_match.score), 3),
                    margin=round(float(room_match.margin), 3),
                    attempts=attempts,
                    should_publish_initial_pose=True,
                )

    # Attempt 3: stationary full-house scan-match with strict score + margin
    attempts += 1
    full_match = backend.match_full_house()
    if full_match is not None:
        _record_best(full_match.score, full_match.margin)
        ok, _ = evaluate_auto_localize_override(
            candidate=full_match,
            current_score=cur_score if current_valid else None,
            current_on_free_cell=current_valid,
            min_score=full_min_score,
            min_margin=full_min_margin,
            verify_min_score=verify_min_score,
            min_improvement=override_min_improvement,
        )
        if ok:
            return PoseVerificationResult(
                verified=True,
                action='relocalized',
                reason='relocalized_full_house',
                x=full_match.x,
                y=full_match.y,
                yaw=full_match.yaw,
                score=round(float(full_match.score), 3),
                margin=round(float(full_match.margin), 3),
                attempts=attempts,
                should_publish_initial_pose=True,
            )

    # Weak match must NEVER override an already valid current pose!
    if current_valid:
        return PoseVerificationResult(
            verified=True,
            action='keep_current',
            reason='weak_match_kept_valid_pose',
            x=float(current_x),
            y=float(current_y),
            yaw=float(current_yaw),
            score=round(float(cur_score), 3) if cur_score is not None else None,
            margin=best_margin,
            attempts=attempts,
            should_publish_initial_pose=False,
        )

    return PoseVerificationResult(
        verified=False,
        action='refused',
        reason='pose_unverified',
        x=None,
        y=None,
        yaw=None,
        score=best_score,
        margin=best_margin,
        attempts=attempts,
        should_publish_initial_pose=False,
    )


def read_pgm(path: str) -> tuple[int, int, bytes]:
    """Read binary (P5) or ASCII (P2) PGM map using Python stdlib only."""
    with open(path, 'rb') as f:
        data = f.read()

    idx = 0
    n = len(data)
    tokens: list[bytes] = []
    while len(tokens) < 4 and idx < n:
        ch = data[idx:idx + 1]
        if ch in b' \t\r\n':
            idx += 1
            continue
        if ch == b'#':
            while idx < n and data[idx:idx + 1] != b'\n':
                idx += 1
            continue
        start = idx
        while idx < n and data[idx:idx + 1] not in b' \t\r\n#':
            idx += 1
        tokens.append(data[start:idx])

    if len(tokens) < 4:
        raise ValueError(f'Invalid PGM header in {path}')

    magic = tokens[0]
    width = int(tokens[1])
    height = int(tokens[2])
    maxval = int(tokens[3])
    if maxval <= 0 or maxval > 255:
        raise ValueError(f'Unsupported PGM maxval {maxval}')

    if magic == b'P5':
        if idx < n and data[idx:idx + 1] in b' \t\r\n':
            idx += 1
        pixels = data[idx:idx + width * height]
        if len(pixels) < width * height:
            raise ValueError('Truncated P5 PGM payload')
        return width, height, pixels

    if magic == b'P2':
        vals = [int(tok) for tok in data[idx:].split()[:width * height]]
        return width, height, bytes(vals)

    raise ValueError(f'Unsupported PGM magic: {magic!r}')


class MapScanMatcher:
    """Fast 2D Gaussian-field LiDAR correlative scan-matcher against `house.yaml` / `house.pgm`."""

    def __init__(self, map_yaml: str) -> None:
        self.map_yaml = map_yaml
        self.ready: bool = False
        self.width: int = 0
        self.height: int = 0
        self.resolution: float = 0.05
        self.origin_x: float = 0.0
        self.origin_y: float = 0.0
        self._walls: Any = None
        self._free: Any = None
        self._field: Any = None
        self._load(map_yaml)

    def _load(self, map_yaml: str) -> None:
        if np is None or not map_yaml or not os.path.isfile(map_yaml):
            return
        with open(map_yaml, 'r', encoding='utf-8') as f:
            ydata = yaml.safe_load(f) or {}
        image_rel = ydata.get('image', '')
        pgm_path = image_rel if os.path.isabs(image_rel) else os.path.join(os.path.dirname(map_yaml), image_rel)
        if not os.path.isfile(pgm_path):
            return
        w, h, pix = read_pgm(pgm_path)
        origin = ydata.get('origin', [0.0, 0.0, 0.0])
        self.width = int(w)
        self.height = int(h)
        self.resolution = float(ydata.get('resolution', 0.05))
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])

        grid = np.frombuffer(pix, dtype=np.uint8).reshape((h, w))
        walls = (grid <= 60)
        self._walls = walls
        self._free = (grid >= 230)

        sigma = 1.6  # pixels (~8 cm)
        field = np.zeros((h, w), dtype=np.float32)
        wy, wx = np.where(walls)
        for dr in range(-5, 6):
            for dc in range(-5, 6):
                val = math.exp(-0.5 * (dr * dr + dc * dc) / (sigma * sigma))
                if val < 0.02:
                    continue
                rr = wy + dr
                cc = wx + dc
                ok = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
                field[rr[ok], cc[ok]] = np.maximum(field[rr[ok], cc[ok]], val)
        self._field = field
        self.ready = True

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        c = int(round((float(x) - self.origin_x) / self.resolution))
        r = int(round((self.height - 1) - (float(y) - self.origin_y) / self.resolution))
        return c, r

    def is_free_world(self, x: float, y: float) -> bool:
        if not self.ready or self._free is None:
            return False
        c, r = self.world_to_cell(x, y)
        if c < 0 or c >= self.width or r < 0 or r >= self.height:
            return False
        return bool(self._free[r, c])

    def _prepare_scan(self, angle_min: float, angle_increment: float, raw_ranges: Any) -> tuple[Any, Any, Any] | None:
        if not self.ready or np is None:
            return None
        ranges = np.asarray(raw_ranges, dtype=np.float32)
        if ranges.size == 0:
            return None
        angles = float(angle_min) + np.arange(ranges.size, dtype=np.float32) * float(angle_increment)
        valid = np.isfinite(ranges) & (ranges > 0.15) & (ranges < 8.0)
        n_valid = int(valid.sum())
        if n_valid < 30:
            return None
        stride = max(1, n_valid // 90)
        angles = angles[valid][::stride]
        ranges = ranges[valid][::stride]
        long_ray = ranges[None, :] > 0.6
        return angles, ranges, long_ray

    def _score_batch(
        self,
        angles: Any,
        ranges: Any,
        long_ray: Any,
        cand_c_arr: Any,
        cand_r_arr: Any,
        yaw_rad: float,
    ) -> Any:
        w, h, res = self.width, self.height, self.resolution
        a = angles + yaw_rad
        dc = np.round((ranges * np.cos(a)) / res).astype(np.int32)
        dr = np.round(-(ranges * np.sin(a)) / res).astype(np.int32)
        cc = cand_c_arr[:, None] + dc[None, :]
        rr = cand_r_arr[:, None] + dr[None, :]
        inb = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
        ep = self._field[np.clip(rr, 0, h - 1), np.clip(cc, 0, w - 1)] * inb

        c1 = np.clip(cand_c_arr[:, None] + (dc // 3)[None, :], 0, w - 1)
        r1 = np.clip(cand_r_arr[:, None] + (dr // 3)[None, :], 0, h - 1)
        c2 = np.clip(cand_c_arr[:, None] + ((dc * 2) // 3)[None, :], 0, w - 1)
        r2 = np.clip(cand_r_arr[:, None] + ((dr * 2) // 3)[None, :], 0, h - 1)
        blocked = (self._walls[r1, c1] | self._walls[r2, c2]) & long_ray
        return (ep - 0.6 * blocked).mean(axis=1)

    def score_pose_from_scan(
        self,
        angle_min: float,
        angle_increment: float,
        raw_ranges: Any,
        x: float,
        y: float,
        yaw: float,
    ) -> tuple[float, bool] | None:
        """Score a candidate AMCL pose (allowing tiny +-10 cm / +-4 deg AMCL jitter)."""
        prep = self._prepare_scan(angle_min, angle_increment, raw_ranges)
        if prep is None or np is None:
            return None
        angles, ranges, long_ray = prep
        on_free = self.is_free_world(x, y)
        c0, r0 = self.world_to_cell(x, y)
        if c0 < 0 or c0 >= self.width or r0 < 0 or r0 >= self.height:
            return -1.0, False

        fc_list = np.arange(max(0, c0 - 2), min(self.width, c0 + 3))
        fr_list = np.arange(max(0, r0 - 2), min(self.height, r0 + 3))
        fc, fr = np.meshgrid(fc_list, fr_list)
        fc, fr = fc.ravel(), fr.ravel()
        if fc.size == 0:
            return -1.0, on_free

        best = -1.0
        for ddeg in (-4, -2, 0, 2, 4):
            scores = self._score_batch(angles, ranges, long_ray, fc, fr, float(yaw) + math.radians(ddeg))
            sc = float(np.max(scores))
            if sc > best:
                best = sc
        return best, on_free

    def match_scan(
        self,
        angle_min: float,
        angle_increment: float,
        raw_ranges: Any,
        *,
        center: tuple[float, float] | None = None,
        radius_m: float | None = None,
    ) -> ScanMatchResult | None:
        """Coarse-to-fine 2D correlative scan-match against the frozen house map."""
        prep = self._prepare_scan(angle_min, angle_increment, raw_ranges)
        if prep is None or np is None:
            return None
        angles, ranges, long_ray = prep
        w, h, res = self.width, self.height, self.resolution
        ox, oy = self.origin_x, self.origin_y
        free = self._free

        is_scoped = center is not None and radius_m is not None
        step = 3 if is_scoped else 5
        ys, xs = np.where(free[::step, ::step])
        if len(xs) == 0:
            return None
        cand_c = xs * step
        cand_r = ys * step
        if is_scoped and center is not None and radius_m is not None:
            sc = (center[0] - ox) / res
            sr = (h - 1) - (center[1] - oy) / res
            near = np.hypot(cand_c - sc, cand_r - sr) <= (radius_m / res)
            if not near.any():
                return None
            cand_c = cand_c[near]
            cand_r = cand_r[near]

        cell_best = np.full(len(cand_c), -1.0, dtype=np.float32)
        cell_deg = np.zeros(len(cand_c), dtype=np.int32)
        for deg in range(0, 360, 5):
            scores = self._score_batch(angles, ranges, long_ray, cand_c, cand_r, math.radians(deg))
            better = scores > cell_best
            cell_best[better] = scores[better]
            cell_deg[better] = deg

        sep_px = max(1.0, 1.0 / res)
        order = np.argsort(cell_best)[::-1]
        peaks: list[tuple[int, int, int]] = []
        for idx in order:
            c0, r0, d0 = int(cand_c[idx]), int(cand_r[idx]), int(cell_deg[idx])
            if all(math.hypot(c0 - pc, r0 - pr) >= sep_px for pc, pr, _ in peaks):
                peaks.append((c0, r0, d0))
                if len(peaks) >= 3:
                    break
        if not peaks:
            return None

        refined: list[tuple[float, int, int, int]] = []
        for bc, br, bdeg in peaks:
            fc_list = np.arange(max(0, bc - 5), min(w, bc + 6))
            fr_list = np.arange(max(0, br - 5), min(h, br + 6))
            fc, fr = np.meshgrid(fc_list, fr_list)
            fc, fr = fc.ravel(), fr.ravel()
            keep = free[fr, fc]
            if keep.any():
                fc, fr = fc[keep], fr[keep]

            peak_score = -1.0
            peak_pose = (bc, br, bdeg)
            for deg in range(bdeg - 6, bdeg + 7, 1):
                scores = self._score_batch(angles, ranges, long_ray, fc, fr, math.radians(deg))
                idx = int(np.argmax(scores))
                sc = float(scores[idx])
                if sc > peak_score:
                    peak_score = sc
                    peak_pose = (int(fc[idx]), int(fr[idx]), deg)
            refined.append((peak_score, peak_pose[0], peak_pose[1], peak_pose[2]))

        refined.sort(key=lambda item: item[0], reverse=True)
        best_score, c, r, deg = refined[0]
        second_score = refined[1][0] if len(refined) > 1 else 0.0
        wx = ox + c * res
        wy = oy + (h - 1 - r) * res
        wyaw = math.atan2(math.sin(math.radians(deg)), math.cos(math.radians(deg)))
        return ScanMatchResult(
            x=wx,
            y=wy,
            yaw=wyaw,
            score=float(best_score),
            margin=float(best_score - second_score),
            on_free_cell=bool(free[r, c]),
            scope='room_scoped' if is_scoped else 'full_house',
        )


class LiveScanMatchBackend:
    """Thread-safe ScanMatchBackend wrapping a MapScanMatcher and a live LaserScan getter."""

    def __init__(self, matcher: MapScanMatcher, get_scan: Any) -> None:
        self._matcher = matcher
        self._get_scan = get_scan

    def _scan(self) -> Any:
        try:
            return self._get_scan()
        except Exception:
            return None

    def score_current_pose(self, x: float, y: float, yaw: float) -> tuple[float, bool] | None:
        msg = self._scan()
        if msg is None or not self._matcher.ready:
            return None
        return self._matcher.score_pose_from_scan(msg.angle_min, msg.angle_increment, msg.ranges, x, y, yaw)

    def match_room_scoped(self, center_x: float, center_y: float, radius_m: float) -> ScanMatchResult | None:
        msg = self._scan()
        if msg is None or not self._matcher.ready:
            return None
        return self._matcher.match_scan(
            msg.angle_min,
            msg.angle_increment,
            msg.ranges,
            center=(center_x, center_y),
            radius_m=radius_m,
        )

    def match_full_house(self) -> ScanMatchResult | None:
        msg = self._scan()
        if msg is None or not self._matcher.ready:
            return None
        return self._matcher.match_scan(msg.angle_min, msg.angle_increment, msg.ranges)
