"""Unit tests for TrackMate show guard, public-domain tunes, quiet hours, and patrol lights."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone

from slam.api_auth import ApiAuthPolicy
from slam.show_guard import (
    BRIDGE_SHOW_CATALOG,
    PUBLIC_DOMAIN_TUNES,
    SGT_TZ,
    catalog_payload,
    evaluate_show_start,
    is_quiet_hours,
    play_melody_sequence,
    should_run_patrol_lights,
)


def _daytime_sgt() -> datetime:
    return datetime(2026, 12, 27, 15, 0, 0, tzinfo=SGT_TZ)


def _nighttime_sgt() -> datetime:
    return datetime(2026, 12, 27, 23, 30, 0, tzinfo=SGT_TZ)


def _clear_sectors() -> dict[str, float]:
    return {'front': 1.2, 'left': 0.9, 'right': 0.85, 'rear': 1.1}


def test_guest_lights_allowed_and_guest_dance_rejected_403():
    policy = ApiAuthPolicy(master_token='master-tok', guest_token='guest-tok')
    assert policy.authorize_post('/api/show/start', 'guest-tok').role == 'guest'
    assert policy.authorize_post('/api/show/stop', 'guest-tok').role == 'guest'

    # Guest lights-only -> 200 OK
    ok = evaluate_show_start(
        'christmas',
        role='guest',
        dance=False,
        tune=True,
        now_dt=_daytime_sgt(),
    )
    assert ok.allowed is True
    assert ok.status_code == 200
    assert ok.dance is False
    assert ok.tune_enabled is True
    assert ok.tune_name == 'jingle_bells'

    # Guest dance -> 403 Forbidden
    denied = evaluate_show_start(
        'christmas',
        role='guest',
        dance=True,
        now_dt=_daytime_sgt(),
    )
    assert denied.allowed is False
    assert denied.status_code == 403
    assert denied.payload['blocked_reason'] == 'guest_dance_forbidden'


def test_dance_guards_nav_busy_charging_battery_and_obstacle_clearance():
    # Nav2 busy -> 409
    d_nav = evaluate_show_start(
        'birthday',
        role='master',
        dance=True,
        nav_busy=True,
        battery_pct=80,
        sector_mins=_clear_sectors(),
        now_dt=_daytime_sgt(),
    )
    assert d_nav.allowed is False and d_nav.status_code == 409
    assert d_nav.payload['blocked_reason'] == 'nav_busy'

    # Lights-only while Nav2 busy -> 200 ALLOWED
    l_nav = evaluate_show_start(
        'rainbow',
        role='master',
        dance=False,
        nav_busy=True,
        now_dt=_daytime_sgt(),
    )
    assert l_nav.allowed is True and l_nav.status_code == 200

    # Charging / float-rail -> 409 with can_confirm_unplugged preserved
    charger_blk = (409, {'ok': False, 'blocked_reason': 'charging', 'can_confirm_unplugged': True, 'error': 'charging'})
    d_chg = evaluate_show_start(
        'disco',
        role='master',
        dance=True,
        charger_block=charger_blk,
        battery_pct=95,
        sector_mins=_clear_sectors(),
        now_dt=_daytime_sgt(),
    )
    assert d_chg.allowed is False and d_chg.status_code == 409
    assert d_chg.payload['can_confirm_unplugged'] is True

    # Low battery (<20%) -> 409
    d_low = evaluate_show_start(
        'disco',
        role='master',
        dance=True,
        battery_pct=18,
        sector_mins=_clear_sectors(),
        now_dt=_daytime_sgt(),
    )
    assert d_low.allowed is False and d_low.status_code == 409
    assert d_low.payload['blocked_reason'] == 'low_battery'

    # Obstacle < 0.30m in any sector -> 409
    tight = {'front': 1.0, 'left': 0.25, 'right': 0.9, 'rear': 0.8}
    d_obs = evaluate_show_start(
        'christmas',
        role='master',
        dance=True,
        battery_pct=80,
        sector_mins=tight,
        now_dt=_daytime_sgt(),
    )
    assert d_obs.allowed is False and d_obs.status_code == 409
    assert d_obs.payload['blocked_reason'] == 'obstacle_clearance'
    assert d_obs.payload['sector'] == 'left'

    # 0.35m all-sector clearance (>= 0.30m) -> 200 ALLOWED
    modest = {'front': 0.35, 'left': 0.35, 'right': 0.35, 'rear': 0.35}
    d_modest = evaluate_show_start(
        'christmas',
        role='master',
        dance=True,
        battery_pct=80,
        sector_mins=modest,
        now_dt=_daytime_sgt(),
    )
    assert d_modest.allowed is True and d_modest.dance is True

    # All clear -> 200 ALLOWED
    d_ok = evaluate_show_start(
        'birthday',
        role='master',
        dance=True,
        battery_pct=80,
        sector_mins=_clear_sectors(),
        now_dt=_daytime_sgt(),
    )
    assert d_ok.allowed is True and d_ok.dance is True and d_ok.tune_name == 'happy_birthday'


def test_public_domain_tunes_timing_instant_stop_and_quiet_hours():
    # All 5 public-domain tunes present
    for key in ('jingle_bells', 'happy_birthday', 'twinkle_twinkle', 'ode_to_joy', 'fur_elise'):
        assert key in PUBLIC_DOMAIN_TUNES
        assert len(PUBLIC_DOMAIN_TUNES[key]) >= 8

    # Play full sequence records expected note timings
    beeps: list[tuple[int, float]] = []
    silenced = []
    waits: list[float] = []
    completed = play_melody_sequence(
        'fur_elise',
        beep_fn=lambda f, d: beeps.append((f, d)),
        silence_fn=lambda: silenced.append(True),
        wait_fn=lambda sec: (waits.append(sec) or False),
    )
    assert completed is True
    assert len(beeps) == len(PUBLIC_DOMAIN_TUNES['fur_elise'])
    assert silenced == []
    assert sum(waits) > 1.5

    # Stop cuts sound immediately after note 2
    beeps2: list[tuple[int, float]] = []
    silenced2 = []
    calls = 0

    def stop_on_second(_sec: float) -> bool:
        nonlocal calls
        calls += 1
        return calls >= 2

    completed2 = play_melody_sequence(
        'happy_birthday',
        beep_fn=lambda f, d: beeps2.append((f, d)),
        silence_fn=lambda: silenced2.append(True),
        wait_fn=stop_on_second,
    )
    assert completed2 is False
    assert len(beeps2) == 2
    assert silenced2 == [True]

    # Quiet hours 22:00-07:00 SGT blocks tune for guest, auto/patrol, and default master;
    # deliberate master override plays with explicit quiet-hours notice.
    assert is_quiet_hours(_nighttime_sgt()) is True
    assert is_quiet_hours(datetime(2026, 12, 27, 6, 59, tzinfo=SGT_TZ)) is True
    assert is_quiet_hours(datetime(2026, 12, 27, 7, 0, tzinfo=SGT_TZ)) is False
    assert is_quiet_hours(_daytime_sgt()) is False

    # Guest muted even if quiet_override=True is sent
    q_guest = evaluate_show_start(
        'christmas', role='guest', tune=True, quiet_override=True, source='app', now_dt=_nighttime_sgt()
    )
    assert q_guest.allowed is True
    assert q_guest.tune_enabled is False
    assert q_guest.tune_blocked_reason == 'quiet_hours'
    assert q_guest.quiet_hours_overridden is False
    assert q_guest.payload['quiet_hours'] is True
    assert q_guest.payload['quiet_hours_overridden'] is False

    # Voice / default master without explicit override remains muted
    q_default = evaluate_show_start(
        'christmas', role='master', tune=True, quiet_override=False, source='voice', now_dt=_nighttime_sgt()
    )
    assert q_default.allowed is True
    assert q_default.tune_enabled is False
    assert q_default.tune_blocked_reason == 'quiet_hours'
    assert q_default.quiet_hours_overridden is False

    # Auto / patrol sources remain muted even with master + quiet_override=True
    for src in ('auto', 'patrol'):
        q_auto = evaluate_show_start(
            'christmas', role='master', tune=True, quiet_override=True, source=src, now_dt=_nighttime_sgt()
        )
        assert q_auto.allowed is True
        assert q_auto.tune_enabled is False
        assert q_auto.tune_blocked_reason == 'quiet_hours'
        assert q_auto.quiet_hours_overridden is False

    # Deliberate master app override plays tune with clear notice
    q_override = evaluate_show_start(
        'christmas', role='master', tune=True, quiet_override=True, source='app', now_dt=_nighttime_sgt()
    )
    assert q_override.allowed is True
    assert q_override.tune_enabled is True
    assert q_override.tune_name == 'jingle_bells'
    assert q_override.quiet_hours_overridden is True
    assert q_override.payload['quiet_hours'] is True
    assert q_override.payload['quiet_hours_overridden'] is True
    assert 'despite quiet hours' in q_override.payload['message']

    # Daytime behavior unchanged
    d_day = evaluate_show_start(
        'christmas', role='master', tune=True, quiet_override=True, source='app', now_dt=_daytime_sgt()
    )
    assert d_day.allowed is True
    assert d_day.tune_enabled is True
    assert d_day.quiet_hours_overridden is False
    assert d_day.payload['quiet_hours'] is False
    assert d_day.payload['quiet_hours_overridden'] is False
    assert 'quiet hours' not in d_day.payload['message'].lower()


def test_patrol_lights_and_catalog_payload():
    assert should_run_patrol_lights(patrol_lights_enabled=False, nav_state='navigating') is False
    assert should_run_patrol_lights(patrol_lights_enabled=True, nav_state='navigating', battery_pct=70) is True
    assert should_run_patrol_lights(patrol_lights_enabled=True, nav_state='arrived', battery_pct=70) is False
    assert should_run_patrol_lights(patrol_lights_enabled=True, nav_state='navigating', charging=True) is False
    assert should_run_patrol_lights(patrol_lights_enabled=True, nav_state='navigating', battery_pct=15) is False

    cat = catalog_payload(now_dt=_daytime_sgt())
    names = {s['name'] for s in cat['shows']}
    assert len(BRIDGE_SHOW_CATALOG) == 10
    assert {'christmas', 'birthday', 'police', 'radar', 'fireworks', 'redlight', 'rainbow', 'disco', 'breathing', 'morse'} == names
