"""Safety-guarded manual joystick drive controller for trackmate_api.

Enforces server-side caps, charging/float-rail lock, Nav2 busy interlock,
LiDAR front/rear clearance halt, and a 0.5 s dead-man timeout — independent
of ROS runtime so unit tests run cleanly in CI.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Optional

MAX_LINEAR_X = 0.30        # m/s (Normal 100% cap; Slow 50% = 0.15 m/s)
MAX_ANGULAR_Z = 0.80       # rad/s (Normal 100% cap; Slow 50% = 0.40 rad/s)
DEADMAN_TIMEOUT_SEC = 0.5  # zero velocity if no fresh POST arrives within 0.5 s
MIN_CLEARANCE_LOW_M = 0.20   # halt clearance at <= 0.15 m/s (~6 cm physical bumper gap)
MIN_CLEARANCE_HIGH_M = 0.30  # halt clearance scaled up to 0.30 m at 0.30 m/s
CLEARANCE_LOW_SPEED = 0.15   # m/s where scaling begins
MIN_CLEARANCE_M = MIN_CLEARANCE_LOW_M  # backwards-compatible alias
SCAN_STALE_SEC = 2.0       # fail-closed for linear motion if LiDAR scan is stale
SECTOR_HALF_ANGLE_RAD = math.radians(25.0)
ZERO_EPS = 1e-4


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def required_clearance_m(
    abs_linear_x: float,
    *,
    low_m: float = MIN_CLEARANCE_LOW_M,
    high_m: float = MIN_CLEARANCE_HIGH_M,
    low_speed: float = CLEARANCE_LOW_SPEED,
    high_speed: float = MAX_LINEAR_X,
) -> float:
    """Speed-scaled LiDAR halt distance: 0.20 m at <=0.15 m/s, linearly up to 0.30 m at 0.30 m/s."""
    spd = abs(float(abs_linear_x))
    if spd <= low_speed or high_speed <= low_speed:
        return low_m
    frac = min(1.0, (spd - low_speed) / (high_speed - low_speed))
    return round(low_m + frac * (high_m - low_m), 4)


def compute_sector_clearances(
    ranges: Iterable[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
) -> tuple[Optional[float], Optional[float]]:
    """Return (front_min_m, rear_min_m) over ±25 deg front/rear LiDAR sectors."""
    front: list[float] = []
    rear: list[float] = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        ang = angle_min + i * angle_increment
        ang = math.atan2(math.sin(ang), math.cos(ang))
        if abs(ang) <= SECTOR_HALF_ANGLE_RAD:
            front.append(r)
        elif abs(ang) >= (math.pi - SECTOR_HALF_ANGLE_RAD):
            rear.append(r)
    return (min(front) if front else None, min(rear) if rear else None)


@dataclass(frozen=True)
class DriveDecision:
    allowed: bool
    status_code: int
    linear_x: float
    angular_z: float
    payload: dict[str, Any]
    should_zero: bool = False


class ManualDriveGuard:
    """Stateful guard for POST /api/drive and POST /api/drive/stop."""

    def __init__(
        self,
        *,
        max_linear_x: float = MAX_LINEAR_X,
        max_angular_z: float = MAX_ANGULAR_Z,
        deadman_timeout_sec: float = DEADMAN_TIMEOUT_SEC,
        min_clearance_m: float = MIN_CLEARANCE_M,
    ) -> None:
        self.max_linear_x = float(max_linear_x)
        self.max_angular_z = float(max_angular_z)
        self.deadman_timeout_sec = float(deadman_timeout_sec)
        self.min_clearance_m = float(min_clearance_m)
        self.active = False
        self.last_cmd_at: float = 0.0

    def evaluate_command(
        self,
        raw_linear: Any,
        raw_angular: Any,
        *,
        now: float,
        nav_busy: bool = False,
        nav_state: str = 'idle',
        charger_block: Optional[tuple[int, dict[str, Any]]] = None,
        front_clearance_m: Optional[float] = None,
        rear_clearance_m: Optional[float] = None,
        scan_fresh: bool = True,
    ) -> DriveDecision:
        # 1. Validate numeric finite inputs
        try:
            lin_in = float(raw_linear)
            ang_in = float(raw_angular)
        except (TypeError, ValueError):
            return DriveDecision(
                allowed=False,
                status_code=400,
                linear_x=0.0,
                angular_z=0.0,
                payload={'ok': False, 'error': 'Invalid linear/angular velocity values'},
                should_zero=self.active,
            )
        if not (math.isfinite(lin_in) and math.isfinite(ang_in)):
            return DriveDecision(
                allowed=False,
                status_code=400,
                linear_x=0.0,
                angular_z=0.0,
                payload={'ok': False, 'error': 'Non-finite velocity rejected'},
                should_zero=self.active,
            )

        # 2. Server-side velocity clamping (regardless of client values)
        lin = clamp(lin_in, self.max_linear_x)
        ang = clamp(ang_in, self.max_angular_z)
        is_zero = abs(lin) < ZERO_EPS and abs(ang) < ZERO_EPS

        if is_zero:
            was_active = self.active
            self.active = False
            self.last_cmd_at = 0.0
            return DriveDecision(
                allowed=True,
                status_code=200,
                linear_x=0.0,
                angular_z=0.0,
                payload={'ok': True, 'linear': 0.0, 'angular': 0.0, 'stopped': True},
                should_zero=was_active,
            )

        # 3. Nav2 busy interlock — joystick must never fight autonomous navigation
        if nav_busy:
            was_active = self.active
            self.active = False
            self.last_cmd_at = 0.0
            return DriveDecision(
                allowed=False,
                status_code=409,
                linear_x=0.0,
                angular_z=0.0,
                payload={
                    'ok': False,
                    'blocked_reason': 'nav_busy',
                    'error': f'Navigation is active ({nav_state}) — tap STOP before using manual drive.',
                },
                should_zero=was_active,
            )

        # 4. Charging / >=8200 mV float-rail lock
        if charger_block is not None:
            code, body = charger_block
            was_active = self.active
            self.active = False
            self.last_cmd_at = 0.0
            return DriveDecision(
                allowed=False,
                status_code=code,
                linear_x=0.0,
                angular_z=0.0,
                payload=dict(body),
                should_zero=was_active,
            )

        # 5. Speed-scaled LiDAR obstacle clearance guard (linear motion only; turning in place allowed)
        req_clear = required_clearance_m(
            abs(lin),
            low_m=self.min_clearance_m,
            high_m=max(self.min_clearance_m, MIN_CLEARANCE_HIGH_M),
            high_speed=self.max_linear_x,
        )
        if lin > ZERO_EPS:
            if not scan_fresh:
                self.active = False
                self.last_cmd_at = 0.0
                return DriveDecision(
                    allowed=False,
                    status_code=409,
                    linear_x=0.0,
                    angular_z=0.0,
                    payload={
                        'ok': False,
                        'blocked_reason': 'lidar_stale',
                        'obstacle_halted': True,
                        'error': 'LiDAR scan stale — forward drive halted for safety.',
                    },
                    should_zero=True,
                )
            if front_clearance_m is not None and front_clearance_m < req_clear:
                self.active = False
                self.last_cmd_at = 0.0
                return DriveDecision(
                    allowed=False,
                    status_code=409,
                    linear_x=0.0,
                    angular_z=0.0,
                    payload={
                        'ok': False,
                        'blocked_reason': 'obstacle_front',
                        'obstacle_halted': True,
                        'clearance_m': round(front_clearance_m, 3),
                        'required_clearance_m': round(req_clear, 3),
                        'error': f'Obstacle ahead ({front_clearance_m:.2f} m < {req_clear:.2f} m) — halted.',
                    },
                    should_zero=True,
                )
        elif lin < -ZERO_EPS:
            if not scan_fresh:
                self.active = False
                self.last_cmd_at = 0.0
                return DriveDecision(
                    allowed=False,
                    status_code=409,
                    linear_x=0.0,
                    angular_z=0.0,
                    payload={
                        'ok': False,
                        'blocked_reason': 'lidar_stale',
                        'obstacle_halted': True,
                        'error': 'LiDAR scan stale — reverse drive halted for safety.',
                    },
                    should_zero=True,
                )
            if rear_clearance_m is not None and rear_clearance_m < req_clear:
                self.active = False
                self.last_cmd_at = 0.0
                return DriveDecision(
                    allowed=False,
                    status_code=409,
                    linear_x=0.0,
                    angular_z=0.0,
                    payload={
                        'ok': False,
                        'blocked_reason': 'obstacle_rear',
                        'obstacle_halted': True,
                        'clearance_m': round(rear_clearance_m, 3),
                        'required_clearance_m': round(req_clear, 3),
                        'error': f'Obstacle behind ({rear_clearance_m:.2f} m < {req_clear:.2f} m) — halted.',
                    },
                    should_zero=True,
                )

        # 6. Approved — refresh dead-man timestamp
        self.active = True
        self.last_cmd_at = now
        return DriveDecision(
            allowed=True,
            status_code=200,
            linear_x=round(lin, 4),
            angular_z=round(ang, 4),
            payload={
                'ok': True,
                'linear': round(lin, 4),
                'angular': round(ang, 4),
                'clamped': (abs(lin_in) > self.max_linear_x or abs(ang_in) > self.max_angular_z),
            },
            should_zero=False,
        )

    def check_deadman(self, now: float) -> bool:
        """Return True once when active manual drive expires past deadman_timeout_sec."""
        if not self.active:
            return False
        if (now - self.last_cmd_at) >= self.deadman_timeout_sec:
            self.active = False
            self.last_cmd_at = 0.0
            return True
        return False

    def stop(self) -> DriveDecision:
        self.active = False
        self.last_cmd_at = 0.0
        return DriveDecision(
            allowed=True,
            status_code=200,
            linear_x=0.0,
            angular_z=0.0,
            payload={'ok': True, 'linear': 0.0, 'angular': 0.0, 'message': 'Drive stopped'},
            should_zero=True,
        )
