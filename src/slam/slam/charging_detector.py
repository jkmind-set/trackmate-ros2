"""Voltage-based charger connection detector with fail-closed float rail & unplug confirmation.

The MentorPi STM32 board has no dedicated charger-present GPIO pin; it only
publishes 2S Li-ion pack voltage in mV on `/ros_robot_controller/battery`.

Detection signals:
  1. `fast_jump`  : >= +120 mV jump over 15-35 s (plug-in event)
  2. `cc_climb`   : >= +40 mV sustained rise over >= 60 s after 90 s post-drive settle
  3. `float_rail` : >= 8200 mV sustained (>= 5 samples) — catches topped-off / trickle
                    float on the charger where voltage stops climbing (~8.25-8.35 V).

Because a freshly-unplugged 100% 2S pack can also briefly sit around 8.20-8.30 V,
callers can explicitly confirm physical unplugging (`confirm_unplugged()`), which
clears *only* a `float_rail` lock for a bounded window (default 10 min) and
automatically re-arms immediately if a new `fast_jump` or `cc_climb` is detected.
"""

from __future__ import annotations

import collections

CHARGING_FLOAT_RAIL_MV = 8200.0
CHARGING_STALL_CLEAR_MV = 8180.0
CHARGING_FAST_JUMP_MV = 120.0
CHARGING_CC_CLIMB_MV = 40.0
CHARGING_UNPLUG_DROP_MV = 70.0
CHARGING_UNPLUG_OVERRIDE_SEC = 600.0


class ChargingDetector:
    """Stateful, deterministic charger detector (pure Python, rclpy-free)."""

    def __init__(
        self,
        *,
        float_rail_mv: float = CHARGING_FLOAT_RAIL_MV,
        stall_clear_mv: float = CHARGING_STALL_CLEAR_MV,
        unplug_override_sec: float = CHARGING_UNPLUG_OVERRIDE_SEC,
    ) -> None:
        self.float_rail_mv = float(float_rail_mv)
        self.stall_clear_mv = float(stall_clear_mv)
        self.default_override_sec = float(unplug_override_sec)

        self.charging: bool = False
        self.charging_source: str | None = None
        self.peak_mv: float = 0.0
        self.last_moving_at: float = 0.0
        self.unplug_override_until: float = 0.0
        self.history: collections.deque[tuple[float, int]] = collections.deque(maxlen=150)

    def unplug_override_active(self, now: float) -> bool:
        return self.unplug_override_until > now

    def confirm_unplugged(
        self,
        now: float,
        duration_sec: float | None = None,
    ) -> tuple[bool, str]:
        """Allow clearing a `float_rail` lock when the user confirms cable removal.

        Refuses if active charging (`fast_jump` or `cc_climb`) was detected.
        """
        if self.charging and self.charging_source in ('fast_jump', 'cc_climb'):
            return False, f'active_charging:{self.charging_source}'

        dur = self.default_override_sec if duration_sec is None else max(30.0, float(duration_sec))
        self.unplug_override_until = now + dur
        self.charging = False
        self.charging_source = None
        self.peak_mv = 0.0
        return True, 'ok'

    def update(self, now: float, mv: int, *, moving: bool) -> tuple[str | None, float, float]:
        """Process one battery mV reading.

        Returns `(event, recent_avg, span)` where `event` is `'detected'`,
        `'disconnected'`, or `None`.
        """
        if moving:
            self.last_moving_at = now
            was_charging = self.charging
            self.charging = False
            self.charging_source = None
            self.peak_mv = 0.0
            self.history.clear()
            return ('disconnected' if was_charging else None), float(mv), 0.0

        # Ignore the first 15 s after motors stop so load-release bounce doesn't trip fast_jump.
        if self.last_moving_at > 0.0 and (now - self.last_moving_at) < 15.0:
            self.history.clear()
            return None, float(mv), 0.0

        # Record at ~1 Hz and retain last 120 s
        if not self.history or (now - self.history[-1][0]) >= 0.9:
            self.history.append((now, int(mv)))
        while self.history and (now - self.history[0][0]) > 120.0:
            self.history.popleft()

        recent = [v for t, v in self.history if (now - t) <= 8.0]
        if len(recent) < 3:
            return None, float(mv), 0.0
        recent_avg = sum(recent) / len(recent)
        span = self.history[-1][0] - self.history[0][0]

        # 1. Fast plug-in jump: >= +120 mV compared to 15-35 s ago
        mid_old = [v for t, v in self.history if 15.0 <= (now - t) <= 35.0]
        fast_jump = bool(mid_old) and (recent_avg - (sum(mid_old) / len(mid_old))) >= CHARGING_FAST_JUMP_MV

        # 2. Sustained CC climb: >= +40 mV over >= 60 s, after 90 s post-drive rebound settles
        rebound_settled = (self.last_moving_at == 0.0) or ((now - self.last_moving_at) >= 90.0)
        oldest_window = [v for t, v in self.history if (t - self.history[0][0]) <= 10.0]
        oldest_avg = (sum(oldest_window) / len(oldest_window)) if oldest_window else recent_avg
        cc_climb = rebound_settled and span >= 60.0 and (recent_avg - oldest_avg) >= CHARGING_CC_CLIMB_MV

        # 3. CV / float rail: sustained >= 8200 mV under active Pi 5 + LiDAR load
        float_rail = len(recent) >= 5 and recent_avg >= self.float_rail_mv

        # Real active plug-in signals always cancel any prior unplug override immediately.
        if fast_jump or cc_climb:
            self.unplug_override_until = 0.0

        override_active = self.unplug_override_active(now)

        if not self.charging:
            source: str | None = None
            if fast_jump:
                source = 'fast_jump'
            elif cc_climb:
                source = 'cc_climb'
            elif float_rail and not override_active:
                source = 'float_rail'

            if source is not None:
                self.charging = True
                self.charging_source = source
                self.peak_mv = recent_avg
                return 'detected', recent_avg, span
            return None, recent_avg, span

        # Already charging: upgrade source if active jump/climb occurs while on float_rail
        if fast_jump:
            self.charging_source = 'fast_jump'
        elif cc_climb and self.charging_source == 'float_rail':
            self.charging_source = 'cc_climb'

        self.peak_mv = max(self.peak_mv, recent_avg)
        unplug_drop = recent_avg <= (self.peak_mv - CHARGING_UNPLUG_DROP_MV)
        discharging = span >= 50.0 and recent_avg < self.stall_clear_mv and (recent_avg - oldest_avg) <= -15.0
        stalled_below_rail = span >= 90.0 and recent_avg < self.stall_clear_mv and (recent_avg - oldest_avg) <= 5.0
        if unplug_drop or discharging or stalled_below_rail:
            self.charging = False
            self.charging_source = None
            self.peak_mv = 0.0
            return 'disconnected', recent_avg, span

        return None, recent_avg, span
