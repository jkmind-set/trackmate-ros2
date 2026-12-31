"""Voltage-based charger connection detector with CV taper, restart persistence, and unplug override.

The MentorPi STM32 board has no dedicated charger-present GPIO pin; it only
publishes 2S Li-ion pack voltage in mV on `/ros_robot_controller/battery`.

Detection signals:
  1. `fast_jump`  : >= +120 mV jump over 15-35 s (plug-in event)
  2. `cc_climb`   : >= +40 mV sustained rise over >= 60 s after 90 s post-drive settle
  3. `cv_taper`   : >= +18 mV rise over >= 120 s when >= 7800 mV (slow upper-CC/CV taper)
  4. `float_rail` : >= 8200 mV sustained (>= 5 samples) — catches topped-off / trickle
                    float on the charger where voltage stops climbing (~8.25-8.35 V).
  5. `persisted`  : restored charger-locked state across service restarts (<= 30 min old).

Because a freshly-unplugged 100% 2S pack can also briefly sit around 8.20-8.30 V,
or a restarted daemon may restore a `persisted` lock after the cable was removed,
callers can explicitly confirm physical unplugging (`confirm_unplugged()`), which
clears *only* `float_rail` or `persisted` locks for a bounded window (default 10 min)
and automatically re-arms immediately if any active charging signal (`fast_jump`,
`cc_climb`, `cv_taper`) is detected.

Active charging is NEVER cleared merely because voltage flattens below 8.18 V;
it clears only on a genuine voltage drop (`unplug_drop` >= 70 mV below peak or
sustained `discharging` <= -15 mV over >= 50 s), motion, or explicit unplug
confirmation for confirmable sources.
"""

from __future__ import annotations

import collections
import json
import os
import time
from typing import Callable

DEFAULT_CHARGING_STATE_PATH = '/home/ubuntu/.trackmate_state/charging_state.json'

CHARGING_FLOAT_RAIL_MV = 8200.0
CHARGING_STALL_CLEAR_MV = 8180.0
CHARGING_FAST_JUMP_MV = 120.0
CHARGING_CC_CLIMB_MV = 40.0
CHARGING_CV_TAPER_MIN_MV = 7800.0
CHARGING_CV_TAPER_CLIMB_MV = 18.0
CHARGING_CV_TAPER_MIN_SPAN_SEC = 120.0
CHARGING_HISTORY_WINDOW_SEC = 300.0
CHARGING_UNPLUG_DROP_MV = 70.0
CHARGING_UNPLUG_OVERRIDE_SEC = 600.0
CHARGING_PERSIST_MAX_AGE_SEC = 1800.0

ACTIVE_CHARGING_SOURCES = ('fast_jump', 'cc_climb', 'cv_taper')
CONFIRMABLE_CHARGING_SOURCES = ('float_rail', 'persisted')


class ChargingDetector:
    """Stateful, deterministic charger detector (pure Python, rclpy-free)."""

    def __init__(
        self,
        *,
        float_rail_mv: float = CHARGING_FLOAT_RAIL_MV,
        stall_clear_mv: float = CHARGING_STALL_CLEAR_MV,
        unplug_override_sec: float = CHARGING_UNPLUG_OVERRIDE_SEC,
        state_path: str | None = None,
        persist_max_age_sec: float = CHARGING_PERSIST_MAX_AGE_SEC,
        wall_clock: Callable[[], float] = time.time,
    ) -> None:
        self.float_rail_mv = float(float_rail_mv)
        self.stall_clear_mv = float(stall_clear_mv)
        self.default_override_sec = float(unplug_override_sec)
        self.state_path = str(state_path).strip() if state_path else None
        self.persist_max_age_sec = max(0.0, float(persist_max_age_sec))
        self._wall_clock = wall_clock

        self.charging: bool = False
        self.charging_source: str | None = None
        self.peak_mv: float = 0.0
        self.last_moving_at: float = 0.0
        self.unplug_override_until: float = 0.0
        self._last_persisted_peak_mv: float = 0.0
        self._last_persist_wall: float = 0.0
        self.history: collections.deque[tuple[float, int]] = collections.deque(maxlen=360)

        self._load_persisted_state()

    def _load_persisted_state(self) -> None:
        if not self.state_path or not os.path.isfile(self.state_path):
            return
        try:
            with open(self.state_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if not isinstance(data, dict) or data.get('charging') is not True:
                return
            updated_at = float(data.get('updated_at', 0.0))
            age = self._wall_clock() - updated_at
            if age < 0.0 or age > self.persist_max_age_sec:
                return
            self.charging = True
            self.charging_source = 'persisted'
            self.peak_mv = max(0.0, float(data.get('peak_mv', 0.0)))
            self._last_persisted_peak_mv = self.peak_mv
            self._last_persist_wall = updated_at
        except Exception:
            # Missing, unreadable, or corrupt state file must never break startup.
            return

    def _persist_state(self) -> None:
        if not self.state_path:
            return
        wall_now = self._wall_clock()
        payload = {
            'charging': bool(self.charging),
            'charging_source': self.charging_source,
            'peak_mv': round(float(self.peak_mv), 1),
            'updated_at': wall_now,
        }
        try:
            parent = os.path.dirname(os.path.abspath(self.state_path))
            if parent:
                os.makedirs(parent, mode=0o700, exist_ok=True)
            tmp_path = f'{self.state_path}.tmp'
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(payload, f)
            try:
                os.chmod(tmp_path, 0o600)
            except OSError:
                pass
            os.replace(tmp_path, self.state_path)
            self._last_persisted_peak_mv = float(self.peak_mv)
            self._last_persist_wall = wall_now
        except OSError:
            return

    def unplug_override_active(self, now: float) -> bool:
        return self.unplug_override_until > now

    def confirm_unplugged(
        self,
        now: float,
        duration_sec: float | None = None,
    ) -> tuple[bool, str]:
        """Allow clearing a confirmable (`float_rail` or `persisted`) lock on cable removal.

        Refuses if active charging (`fast_jump`, `cc_climb`, or `cv_taper`) was detected.
        """
        if self.charging and self.charging_source in ACTIVE_CHARGING_SOURCES:
            return False, f'active_charging:{self.charging_source}'

        dur = self.default_override_sec if duration_sec is None else max(30.0, float(duration_sec))
        self.unplug_override_until = now + dur
        self.charging = False
        self.charging_source = None
        self.peak_mv = 0.0
        self._persist_state()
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
            if was_charging:
                self._persist_state()
            return ('disconnected' if was_charging else None), float(mv), 0.0

        # Ignore the first 15 s after motors stop so load-release bounce doesn't trip fast_jump.
        if self.last_moving_at > 0.0 and (now - self.last_moving_at) < 15.0:
            self.history.clear()
            return None, float(mv), 0.0

        # Record at ~1 Hz and retain last 300 s (catches slow upper-CC / CV taper)
        if not self.history or (now - self.history[-1][0]) >= 0.9:
            self.history.append((now, int(mv)))
        while self.history and (now - self.history[0][0]) > CHARGING_HISTORY_WINDOW_SEC:
            self.history.popleft()

        recent = [v for t, v in self.history if (now - t) <= 8.0]
        if len(recent) < 3:
            return None, float(mv), 0.0
        recent_avg = sum(recent) / len(recent)
        span = self.history[-1][0] - self.history[0][0]

        recent_120 = [(t, v) for t, v in self.history if (now - t) <= 120.0]
        span_120 = (recent_120[-1][0] - recent_120[0][0]) if len(recent_120) >= 2 else 0.0
        oldest_120_window = [v for t, v in recent_120 if (t - recent_120[0][0]) <= 10.0]
        oldest_120_avg = (sum(oldest_120_window) / len(oldest_120_window)) if oldest_120_window else recent_avg

        recent_65 = [(t, v) for t, v in self.history if (now - t) <= 65.0]
        span_65 = (recent_65[-1][0] - recent_65[0][0]) if len(recent_65) >= 2 else 0.0
        oldest_65_window = [v for t, v in recent_65 if (t - recent_65[0][0]) <= 10.0]
        oldest_65_avg = (sum(oldest_65_window) / len(oldest_65_window)) if oldest_65_window else recent_avg

        oldest_full_window = [v for t, v in self.history if (t - self.history[0][0]) <= 10.0]
        oldest_full_avg = (sum(oldest_full_window) / len(oldest_full_window)) if oldest_full_window else recent_avg

        # 1. Fast plug-in jump: >= +120 mV compared to 15-35 s ago
        mid_old = [v for t, v in self.history if 15.0 <= (now - t) <= 35.0]
        fast_jump = bool(mid_old) and (recent_avg - (sum(mid_old) / len(mid_old))) >= CHARGING_FAST_JUMP_MV

        # 2. Sustained CC climb: >= +40 mV over >= 60 s (120 s or full 300 s window), after 90 s post-drive settle
        rebound_settled = (self.last_moving_at == 0.0) or ((now - self.last_moving_at) >= 90.0)
        cc_climb = rebound_settled and (
            (span_120 >= 60.0 and (recent_avg - oldest_120_avg) >= CHARGING_CC_CLIMB_MV)
            or (span >= 60.0 and (recent_avg - oldest_full_avg) >= CHARGING_CC_CLIMB_MV)
        )

        # 3. Slow upper-CC / CV taper: >= +18 mV over >= 120 s when >= 7800 mV
        cv_taper = (
            rebound_settled
            and span >= CHARGING_CV_TAPER_MIN_SPAN_SEC
            and recent_avg >= CHARGING_CV_TAPER_MIN_MV
            and (recent_avg - oldest_full_avg) >= CHARGING_CV_TAPER_CLIMB_MV
        )

        # 4. CV / float rail: sustained >= 8200 mV under active Pi 5 + LiDAR load
        float_rail = len(recent) >= 5 and recent_avg >= self.float_rail_mv

        # Real active plug-in signals always cancel any prior unplug override immediately.
        if fast_jump or cc_climb or cv_taper:
            self.unplug_override_until = 0.0

        override_active = self.unplug_override_active(now)

        if not self.charging:
            source: str | None = None
            if fast_jump:
                source = 'fast_jump'
            elif cc_climb:
                source = 'cc_climb'
            elif cv_taper:
                source = 'cv_taper'
            elif float_rail and not override_active:
                source = 'float_rail'

            if source is not None:
                self.charging = True
                self.charging_source = source
                self.peak_mv = recent_avg
                self._persist_state()
                return 'detected', recent_avg, span
            return None, recent_avg, span

        # Already charging: upgrade source if active climb occurs while on float_rail/persisted
        prev_source = self.charging_source
        if fast_jump:
            self.charging_source = 'fast_jump'
        elif cc_climb and self.charging_source in CONFIRMABLE_CHARGING_SOURCES:
            self.charging_source = 'cc_climb'
        elif cv_taper and self.charging_source in CONFIRMABLE_CHARGING_SOURCES:
            self.charging_source = 'cv_taper'

        self.peak_mv = max(self.peak_mv, recent_avg)
        unplug_drop = self.peak_mv > 0.0 and recent_avg <= (self.peak_mv - CHARGING_UNPLUG_DROP_MV)
        discharging = (
            span_65 >= 50.0
            and recent_avg < self.stall_clear_mv
            and (recent_avg - oldest_65_avg) <= -15.0
        )
        if unplug_drop or discharging:
            self.charging = False
            self.charging_source = None
            self.peak_mv = 0.0
            self.history.clear()
            self._persist_state()
            return 'disconnected', recent_avg, span

        wall_now = self._wall_clock()
        if (
            self.charging_source != prev_source
            or (self.peak_mv - self._last_persisted_peak_mv) >= 10.0
            or (wall_now - self._last_persist_wall) >= 30.0
        ):
            self._persist_state()

        return None, recent_avg, span
