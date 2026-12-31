"""Safe light-show, public-domain tune, quiet-hours, and patrol-lights logic for TrackMate.

Stdlib-only and ROS-free so it can be thoroughly unit-tested in CI without hardware.
"""

from __future__ import annotations

import colorsys
from dataclasses import dataclass
from datetime import datetime, timezone, timedelta
from typing import Any, Callable, Optional

SGT_TZ = timezone(timedelta(hours=8))

DANCE_MIN_CLEARANCE_M = 0.30
DANCE_MIN_BATTERY_PCT = 20
QUIET_HOURS_START_HOUR = 22  # 22:00 SGT
QUIET_HOURS_END_HOUR = 7     # 07:00 SGT


# --- Public-Domain Monophonic Buzzer Melodies ---------------------------------
# Each note is (freq_hz, on_sec, gap_sec). freq_hz == 0 is a rest.
# Strictly public-domain compositions only.

PUBLIC_DOMAIN_TUNES: dict[str, tuple[tuple[int, float, float], ...]] = {
    # Jingle Bells — full chorus (James Lord Pierpont, 1857 — Public Domain)
    'jingle_bells': (
        (659, 0.18, 0.04), (659, 0.18, 0.04), (659, 0.36, 0.06),
        (659, 0.18, 0.04), (659, 0.18, 0.04), (659, 0.36, 0.06),
        (659, 0.18, 0.04), (784, 0.18, 0.04), (523, 0.24, 0.04),
        (587, 0.14, 0.04), (659, 0.52, 0.08),
        (698, 0.18, 0.04), (698, 0.18, 0.04), (698, 0.24, 0.04), (698, 0.14, 0.04),
        (698, 0.18, 0.04), (659, 0.18, 0.04), (659, 0.18, 0.04), (659, 0.14, 0.04),
        (659, 0.18, 0.04), (587, 0.18, 0.04), (587, 0.18, 0.04), (659, 0.18, 0.04),
        (587, 0.36, 0.06), (784, 0.44, 0.08),
    ),
    # Happy Birthday to You — full verse (Public Domain)
    'happy_birthday': (
        (523, 0.18, 0.04), (523, 0.12, 0.04), (587, 0.30, 0.05),
        (523, 0.30, 0.05), (698, 0.30, 0.05), (659, 0.52, 0.08),
        (523, 0.18, 0.04), (523, 0.12, 0.04), (587, 0.30, 0.05),
        (523, 0.30, 0.05), (784, 0.30, 0.05), (698, 0.52, 0.08),
        (523, 0.18, 0.04), (523, 0.12, 0.04), (1047, 0.30, 0.05),
        (880, 0.30, 0.05), (698, 0.30, 0.05), (659, 0.30, 0.05), (587, 0.48, 0.08),
        (932, 0.18, 0.04), (932, 0.12, 0.04), (880, 0.30, 0.05),
        (698, 0.30, 0.05), (784, 0.30, 0.05), (698, 0.58, 0.08),
    ),
    # Twinkle, Twinkle, Little Star (1761 French melody — Public Domain)
    'twinkle_twinkle': (
        (523, 0.22, 0.04), (523, 0.22, 0.04), (784, 0.22, 0.04), (784, 0.22, 0.04),
        (880, 0.22, 0.04), (880, 0.22, 0.04), (784, 0.44, 0.06),
        (698, 0.22, 0.04), (698, 0.22, 0.04), (659, 0.22, 0.04), (659, 0.22, 0.04),
        (587, 0.22, 0.04), (587, 0.22, 0.04), (523, 0.44, 0.08),
    ),
    # Ode to Joy — Beethoven Symphony No. 9 full A1+A2 (1824 — Public Domain)
    'ode_to_joy': (
        (659, 0.20, 0.04), (659, 0.20, 0.04), (698, 0.20, 0.04), (784, 0.20, 0.04),
        (784, 0.20, 0.04), (698, 0.20, 0.04), (659, 0.20, 0.04), (587, 0.20, 0.04),
        (523, 0.20, 0.04), (523, 0.20, 0.04), (587, 0.20, 0.04), (659, 0.20, 0.04),
        (659, 0.28, 0.04), (587, 0.14, 0.04), (587, 0.42, 0.06),
        (659, 0.20, 0.04), (659, 0.20, 0.04), (698, 0.20, 0.04), (784, 0.20, 0.04),
        (784, 0.20, 0.04), (698, 0.20, 0.04), (659, 0.20, 0.04), (587, 0.20, 0.04),
        (523, 0.20, 0.04), (523, 0.20, 0.04), (587, 0.20, 0.04), (659, 0.20, 0.04),
        (587, 0.28, 0.04), (523, 0.14, 0.04), (523, 0.48, 0.08),
    ),
    # Für Elise opening — Beethoven WoO 59 (1810 — Public Domain)
    'fur_elise': (
        (659, 0.16, 0.03), (622, 0.16, 0.03), (659, 0.16, 0.03), (622, 0.16, 0.03),
        (659, 0.16, 0.03), (494, 0.16, 0.03), (587, 0.16, 0.03), (523, 0.16, 0.03),
        (440, 0.42, 0.08),
    ),
}

TUNE_TITLES: dict[str, str] = {
    'jingle_bells': 'Jingle Bells',
    'happy_birthday': 'Happy Birthday',
    'twinkle_twinkle': 'Twinkle Twinkle',
    'ode_to_joy': 'Ode to Joy',
    'fur_elise': 'Für Elise',
}


@dataclass(frozen=True)
class BridgeShowSpec:
    name: str
    title: str
    summary: str
    supports_dance: bool
    default_tune: Optional[str] = None
    duration_sec: float = 12.0


BRIDGE_SHOW_CATALOG: tuple[BridgeShowSpec, ...] = (
    BridgeShowSpec(
        name='christmas',
        title='Christmas',
        summary='Red/green/gold festive lights + Jingle Bells',
        supports_dance=True,
        default_tune='jingle_bells',
        duration_sec=10.0,
    ),
    BridgeShowSpec(
        name='birthday',
        title='Birthday',
        summary='Rainbow candle sparkle + Happy Birthday melody',
        supports_dance=True,
        default_tune='happy_birthday',
        duration_sec=10.0,
    ),
    BridgeShowSpec(
        name='police',
        title='Police Strobe',
        summary='Alternating red/blue emergency double-flash',
        supports_dance=False,
        default_tune=None,
        duration_sec=15.0,
    ),
    BridgeShowSpec(
        name='radar',
        title='LiDAR Radar',
        summary='Live proximity force-field glow from LiDAR',
        supports_dance=False,
        default_tune=None,
        duration_sec=25.0,
    ),
    BridgeShowSpec(
        name='fireworks',
        title='Fireworks',
        summary='Rising launch glow + bright neon bursts',
        supports_dance=True,
        default_tune=None,
        duration_sec=12.0,
    ),
    BridgeShowSpec(
        name='redlight',
        title='Red Light Green Light',
        summary='Green → yellow → red freeze game lights',
        supports_dance=False,
        default_tune=None,
        duration_sec=30.0,
    ),
    BridgeShowSpec(
        name='rainbow',
        title='Rainbow Wave',
        summary='Smooth phase-shifted HSV rainbow + Twinkle Twinkle',
        supports_dance=True,
        default_tune='twinkle_twinkle',
        duration_sec=14.0,
    ),
    BridgeShowSpec(
        name='disco',
        title='Disco Party',
        summary='Neon party flashes + Ode to Joy (toggleable)',
        supports_dance=True,
        default_tune='ode_to_joy',
        duration_sec=12.0,
    ),
    BridgeShowSpec(
        name='breathing',
        title='Calm Breathing',
        summary='Gentle blue/teal ambient sine-wave glow',
        supports_dance=False,
        default_tune=None,
        duration_sec=20.0,
    ),
    BridgeShowSpec(
        name='morse',
        title='Morse Blinker',
        summary='Flashes SOS in bright cyan/amber pulses',
        supports_dance=False,
        default_tune=None,
        duration_sec=10.0,
    ),
)

BRIDGE_SHOW_BY_NAME: dict[str, BridgeShowSpec] = {s.name: s for s in BRIDGE_SHOW_CATALOG}


def is_quiet_hours(now_dt: Optional[datetime] = None) -> bool:
    """Return True during quiet hours (22:00-07:00 Asia/Singapore)."""
    dt = now_dt.astimezone(SGT_TZ) if now_dt is not None else datetime.now(SGT_TZ)
    return dt.hour >= QUIET_HOURS_START_HOUR or dt.hour < QUIET_HOURS_END_HOUR


@dataclass(frozen=True)
class ShowStartDecision:
    allowed: bool
    status_code: int
    show: Optional[BridgeShowSpec] = None
    dance: bool = False
    tune_enabled: bool = False
    tune_name: Optional[str] = None
    tune_blocked_reason: Optional[str] = None
    quiet_hours_overridden: bool = False
    payload: dict[str, Any] = None  # type: ignore[assignment]


def evaluate_show_start(
    show_name: str,
    *,
    role: str,
    dance: bool = False,
    tune: Optional[bool] = None,
    tune_name: Optional[str] = None,
    quiet_override: bool = False,
    source: str = 'api',
    nav_busy: bool = False,
    joystick_active: bool = False,
    charger_block: Optional[tuple[int, dict[str, Any]]] = None,
    battery_pct: Optional[int] = None,
    sector_mins: Optional[dict[str, Optional[float]]] = None,
    scan_fresh: bool = True,
    now_dt: Optional[datetime] = None,
) -> ShowStartDecision:
    """Evaluate all safety, role, clearance, battery, and quiet-hours rules for starting a show."""
    key = (show_name or '').strip().lower()
    spec = BRIDGE_SHOW_BY_NAME.get(key)
    if spec is None:
        return ShowStartDecision(
            allowed=False,
            status_code=400,
            payload={
                'ok': False,
                'error': f'Unsupported show: {show_name}',
                'shows': [s.name for s in BRIDGE_SHOW_CATALOG],
            },
        )

    want_dance = bool(dance)

    # Guest token: lights-only allowed, dance strictly 403 Forbidden
    if want_dance and role != 'master':
        return ShowStartDecision(
            allowed=False,
            status_code=403,
            show=spec,
            payload={
                'ok': False,
                'blocked_reason': 'guest_dance_forbidden',
                'error': 'Forbidden: master token required for dance shows (guest is lights-only)',
            },
        )

    # Dance safety guards (stationary, unplugged, battery >=20%, >=0.5m all sectors)
    if want_dance:
        if not spec.supports_dance:
            want_dance = False
        else:
            if nav_busy:
                return ShowStartDecision(
                    allowed=False,
                    status_code=409,
                    show=spec,
                    payload={
                        'ok': False,
                        'blocked_reason': 'nav_busy',
                        'error': 'Cannot start dance while navigation is active (lights-only is allowed).',
                    },
                )
            if joystick_active:
                return ShowStartDecision(
                    allowed=False,
                    status_code=409,
                    show=spec,
                    payload={
                        'ok': False,
                        'blocked_reason': 'joystick_active',
                        'error': 'Cannot start dance while manual joystick drive is active.',
                    },
                )
            if charger_block is not None:
                c_code, c_payload = charger_block
                return ShowStartDecision(
                    allowed=False,
                    status_code=c_code,
                    show=spec,
                    payload=dict(c_payload),
                )
            if battery_pct is None or int(battery_pct) < DANCE_MIN_BATTERY_PCT:
                return ShowStartDecision(
                    allowed=False,
                    status_code=409,
                    show=spec,
                    payload={
                        'ok': False,
                        'blocked_reason': 'low_battery',
                        'battery_pct': battery_pct,
                        'error': f'Battery too low for dance ({battery_pct}% < {DANCE_MIN_BATTERY_PCT}%).',
                    },
                )
            if not scan_fresh or not isinstance(sector_mins, dict):
                return ShowStartDecision(
                    allowed=False,
                    status_code=409,
                    show=spec,
                    payload={
                        'ok': False,
                        'blocked_reason': 'scan_stale',
                        'obstacle_halted': True,
                        'error': 'LiDAR scan unavailable — refusing dance for safety.',
                    },
                )
            for sector_key in ('front', 'left', 'right', 'rear'):
                val = sector_mins.get(sector_key)
                if val is not None and val < DANCE_MIN_CLEARANCE_M:
                    return ShowStartDecision(
                        allowed=False,
                        status_code=409,
                        show=spec,
                        payload={
                            'ok': False,
                            'blocked_reason': 'obstacle_clearance',
                            'obstacle_halted': True,
                            'sector': sector_key,
                            'clearance_m': round(float(val), 3),
                            'min_clearance_m': DANCE_MIN_CLEARANCE_M,
                            'error': (
                                f'Obstacle too close on {sector_key} ({val:.2f} m < '
                                f'{DANCE_MIN_CLEARANCE_M:.2f} m) — dance blocked.'
                            ),
                        },
                    )

    # Resolve tune selection & quiet hours
    resolved_tune_name = (tune_name or '').strip().lower() or spec.default_tune
    if resolved_tune_name and resolved_tune_name not in PUBLIC_DOMAIN_TUNES:
        resolved_tune_name = spec.default_tune

    want_tune = (spec.default_tune is not None) if tune is None else bool(tune)
    effective_tune = want_tune and (resolved_tune_name is not None)
    tune_blocked_reason: Optional[str] = None
    in_quiet = is_quiet_hours(now_dt)
    quiet_hours_overridden = False
    norm_source = (source or 'api').strip().lower()

    if effective_tune and in_quiet:
        if role == 'master' and bool(quiet_override) and norm_source not in ('patrol', 'auto'):
            quiet_hours_overridden = True
        else:
            effective_tune = False
            tune_blocked_reason = 'quiet_hours'

    tune_label = TUNE_TITLES.get(resolved_tune_name, resolved_tune_name) if resolved_tune_name else ''
    msg = f'Started {spec.title}'
    if quiet_hours_overridden:
        if want_dance and resolved_tune_name:
            msg += f' (dance + {tune_label} — playing despite quiet hours 22:00–07:00 SGT)'
        else:
            msg += f' ({tune_label} — playing despite quiet hours 22:00–07:00 SGT)'
    elif want_dance:
        msg += ' (dance)'
    elif effective_tune and resolved_tune_name:
        msg += f' ({tune_label})'
    elif tune_blocked_reason == 'quiet_hours':
        msg += ' (lights only — quiet hours 22:00–07:00 SGT)'
    else:
        msg += ' (lights only)'

    return ShowStartDecision(
        allowed=True,
        status_code=200,
        show=spec,
        dance=want_dance,
        tune_enabled=effective_tune,
        tune_name=resolved_tune_name if effective_tune else None,
        tune_blocked_reason=tune_blocked_reason,
        quiet_hours_overridden=quiet_hours_overridden,
        payload={
            'ok': True,
            'show': spec.name,
            'title': spec.title,
            'dance': want_dance,
            'lights_only': not want_dance,
            'tune': effective_tune,
            'tune_name': resolved_tune_name if effective_tune else None,
            'tune_blocked_reason': tune_blocked_reason,
            'quiet_hours': in_quiet,
            'quiet_hours_overridden': quiet_hours_overridden,
            'role': role,
            'message': msg,
        },
    )


def should_run_patrol_lights(
    *,
    patrol_lights_enabled: bool,
    nav_state: str,
    exploring: bool = False,
    charging: bool = False,
    battery_pct: Optional[int] = None,
) -> bool:
    """Patrol personality: gentle lights-only glow during active nav/roam, off on arrival/dock/low battery."""
    if not patrol_lights_enabled:
        return False
    if charging:
        return False
    if battery_pct is not None and int(battery_pct) < DANCE_MIN_BATTERY_PCT:
        return False
    return nav_state in ('navigating', 'recovering') or bool(exploring)


def play_melody_sequence(
    tune_name: str,
    *,
    beep_fn: Callable[[int, float], None],
    silence_fn: Callable[[], None],
    wait_fn: Callable[[float], bool],
    on_note_fn: Optional[Callable[[int, int], None]] = None,
) -> bool:
    """Play a public-domain melody; returns True if completed, False if stopped early.

    `wait_fn(seconds)` should return True if a stop was requested (e.g. `stop_event.wait`).
    Immediately calls `silence_fn()` when stopped early so the buzzer cuts off at once.
    """
    notes = PUBLIC_DOMAIN_TUNES.get(tune_name)
    if not notes:
        return True
    for idx, (freq, on_sec, gap_sec) in enumerate(notes):
        if on_note_fn is not None:
            on_note_fn(idx, freq)
        if freq > 0:
            beep_fn(int(freq), float(on_sec))
        if wait_fn(float(on_sec) + float(gap_sec)):
            silence_fn()
            return False
    return True


def hsv_rgb(hue: float, sat: float = 1.0, val: float = 1.0) -> tuple[int, int, int]:
    r, g, b = colorsys.hsv_to_rgb(hue % 1.0, sat, val)
    return (int(r * 255), int(g * 255), int(b * 255))


def catalog_payload(*, active_show: Optional[dict[str, Any]] = None, now_dt: Optional[datetime] = None) -> dict[str, Any]:
    return {
        'ok': True,
        'shows': [
            {
                'name': s.name,
                'title': s.title,
                'summary': s.summary,
                'supports_dance': s.supports_dance,
                'default_tune': s.default_tune,
                'default_tune_title': TUNE_TITLES.get(s.default_tune) if s.default_tune else None,
                'duration_sec': s.duration_sec,
            }
            for s in BRIDGE_SHOW_CATALOG
        ],
        'tunes': [
            {'id': k, 'title': TUNE_TITLES.get(k, k), 'notes': len(v)}
            for k, v in PUBLIC_DOMAIN_TUNES.items()
        ],
        'quiet_hours': is_quiet_hours(now_dt),
        'active_show': active_show,
    }
