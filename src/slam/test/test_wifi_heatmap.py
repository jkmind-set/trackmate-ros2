"""Unit tests for Wi-Fi heatmap logger, plotter, privacy rules, and API auth."""

from __future__ import annotations

import json
import os
import stat
from pathlib import Path

import numpy as np
import pytest

from slam.api_auth import ApiAuthPolicy
from slam.wifi_heatmap_logger import (
    PoseSample,
    WifiRfSample,
    WifiSurveyLogger,
    compute_tf_age_ms,
    freq_to_band_and_channel,
    parse_iw_info,
    parse_iw_link,
    parse_iw_station_dump,
    parse_proc_net_wireless,
)
from slam.wifi_heatmap_plot import (
    _load_map_grid,
    compute_heatmap_rgba,
    decode_rgba_png,
    load_wifi_csv_samples,
    render_wifi_heatmap_overlay_png,
    render_wifi_heatmap_standalone_png,
    rssi_to_rgb,
)

# Synthetic locally-administered placeholder BSSID (never a real hardware MAC)
SYNTH_BSSID = '02:00:00:00:00:01'
HOUSE_YAML = str(Path(__file__).resolve().parents[1] / 'maps' / 'house.yaml')


def test_iw_parsers_and_proc_wireless_fallback():
    link_txt = f"""Connected to {SYNTH_BSSID} (on wlan0)
    SSID: HomeTest
    freq: 5220
    RX: 123456 bytes (900 packets)
    TX: 65432 bytes (500 packets)
    signal: -52 dBm
    rx bitrate: 433.3 MBit/s VHT-MCS 9
    tx bitrate: 390.0 MBit/s VHT-MCS 8
"""
    link = parse_iw_link(link_txt)
    assert link['connected'] is True
    assert link['bssid'] == SYNTH_BSSID
    assert link['band'] == '5GHz'
    assert link['channel'] == 44
    assert link['rssi'] == pytest.approx(-52.0)
    assert link['tx_bitrate_mbps'] == pytest.approx(390.0)
    assert link['rx_bitrate_mbps'] == pytest.approx(433.3)

    assert parse_iw_link('Not connected.')['connected'] is False

    info = parse_iw_info('Interface wlan0\n\tchannel 44 (5220 MHz), width: 80 MHz\n')
    assert info['channel'] == 44 and info['band'] == '5GHz'

    sta = parse_iw_station_dump(
        f'Station {SYNTH_BSSID} (on wlan0)\n\tsignal:\t-53 dBm\n\tnoise:\t-92 dBm\n\ttx bitrate:\t300.0 MBit/s\n'
    )
    assert sta['bssid'] == SYNTH_BSSID
    assert sta['rssi'] == pytest.approx(-53.0)
    assert sta['noise_dbm'] == pytest.approx(-92.0)

    pw_txt = (
        'Inter-| sta-|   Quality        |   Discarded packets\n'
        ' face | tus | link level noise |  nwid  crypt\n'
        ' wlan0: 0000   56.  -54.  -256        0      0\n'
    )
    pw = parse_proc_net_wireless(pw_txt, 'wlan0')
    assert pw is not None
    assert pw.rssi == pytest.approx(-54.0)
    assert pw.bssid == ''
    assert pw.source == 'proc_net_wireless'
    assert parse_proc_net_wireless(pw_txt, 'wlan9') is None
    assert freq_to_band_and_channel(2437) == ('2.4GHz', 6)


def test_quality_gates_drop_counts_and_waypoint_averaging(tmp_path: Path):
    csv_path = tmp_path / 'state' / 'wifi_survey.csv'
    logger = WifiSurveyLogger(str(csv_path))

    good_pose = PoseSample(x=0.1, y=-0.2, cov_x=0.02, cov_y=0.03, cov_yaw=0.04, pose_age_ms=120.0)
    good_rf = WifiRfSample(rssi=-55.0, band='5GHz', bssid=SYNTH_BSSID, channel=44, freq_mhz=5220.0)

    # Stale pose (> 500 ms) dropped
    r1 = logger.record_sample(
        PoseSample(0.0, 0.0, 0.01, 0.01, 0.01, pose_age_ms=650.0),
        good_rf,
    )
    assert r1.accepted is False and r1.drop_reason == 'stale_pose'

    # High covariance (xy > 0.09 or yaw > 0.12) dropped
    r2 = logger.record_sample(
        PoseSample(0.0, 0.0, 0.12, 0.02, 0.02, pose_age_ms=50.0),
        good_rf,
    )
    assert r2.accepted is False and r2.drop_reason == 'high_cov'

    r3 = logger.record_sample(
        PoseSample(0.0, 0.0, 0.02, 0.02, 0.15, pose_age_ms=50.0),
        good_rf,
    )
    assert r3.accepted is False and r3.drop_reason == 'high_cov'

    # RF unavailable dropped
    r4 = logger.record_sample(good_pose, None)
    assert r4.accepted is False and r4.drop_reason == 'rf_unavailable'

    # Good continuous sample accepted
    r5 = logger.record_sample(good_pose, good_rf, mode='continuous')
    assert r5.accepted is True

    # Waypoint averaging (4 valid readings -> 1 averaged row)
    readings = iter([-50.0, -54.0, -52.0, -56.0])
    wp = logger.record_waypoint_average(
        lambda: good_pose,
        lambda: WifiRfSample(rssi=next(readings), band='5GHz', bssid=SYNTH_BSSID, channel=44, freq_mhz=5220.0),
        samples=4,
        interval_sec=0.0,
    )
    assert wp.accepted is True
    assert wp.row is not None
    assert float(wp.row['rssi']) == pytest.approx(-53.0, abs=0.1)
    assert wp.row['mode'] == 'waypoint'

    # Status summary MUST contain counts, drops, min/max/avg, band, channel — and ZERO BSSID/MAC
    st = logger.get_status()
    assert st['sample_count'] == 2
    assert st['drops'] == {'stale_pose': 1, 'high_cov': 2, 'rf_unavailable': 1}
    assert st['rssi_min'] == pytest.approx(-55.0)
    assert st['rssi_max'] == pytest.approx(-53.0)
    assert st['rssi_avg'] == pytest.approx(-54.0)
    assert st['band'] == '5GHz'
    assert st['channel'] == 44
    assert st['has_heatmap'] is True
    st_json = json.dumps(st).lower()
    assert 'bssid' not in st_json
    assert SYNTH_BSSID not in st_json


def test_csv_chmod_600_and_rotation_keeps_at_most_3(tmp_path: Path):
    csv_path = tmp_path / 'wifi_survey.csv'
    logger = WifiSurveyLogger(str(csv_path), max_bytes=1024 * 1024, max_rows=3, keep_rotated=3)
    pose = PoseSample(0.0, 0.0, 0.01, 0.01, 0.01, pose_age_ms=20.0)
    rf = WifiRfSample(rssi=-48.0, band='5GHz', bssid=SYNTH_BSSID, channel=36, freq_mhz=5180.0)

    for _ in range(15):
        assert logger.record_sample(pose, rf).accepted is True

    assert stat.S_IMODE(os.stat(csv_path).st_mode) == 0o600
    for idx in (1, 2, 3):
        rot = Path(f'{csv_path}.{idx}')
        assert rot.exists()
        assert stat.S_IMODE(os.stat(rot).st_mode) == 0o600
    assert not Path(f'{csv_path}.4').exists()


def test_heatmap_plot_free_space_mask_radius_colors_and_no_bssid(tmp_path: Path):
    width, height, origin_x, origin_y, res, pgm = _load_map_grid(HOUSE_YAML)
    free_rows, free_cols = np.nonzero(pgm >= 230)
    wall_rows, wall_cols = np.nonzero(pgm <= 60)
    unk_rows, unk_cols = np.nonzero((pgm > 60) & (pgm < 230))
    assert free_rows.size > 0 and wall_rows.size > 0 and unk_rows.size > 0

    # Pick two free-space sample points far apart in the real house map
    idx_a = int(free_rows.size * 0.25)
    idx_b = int(free_rows.size * 0.75)
    ax = origin_x + float(free_cols[idx_a]) * res
    ay = origin_y + float(height - 1 - free_rows[idx_a]) * res
    bx = origin_x + float(free_cols[idx_b]) * res
    by = origin_y + float(height - 1 - free_rows[idx_b]) * res

    csv_path = tmp_path / 'wifi.csv'
    logger = WifiSurveyLogger(str(csv_path))
    assert logger.record_sample(
        PoseSample(ax, ay, 0.01, 0.01, 0.01, 50.0),
        WifiRfSample(rssi=-40.0, band='5GHz', bssid=SYNTH_BSSID, channel=44, freq_mhz=5220.0),
    ).accepted
    assert logger.record_sample(
        PoseSample(bx, by, 0.01, 0.01, 0.01, 50.0),
        WifiRfSample(rssi=-75.0, band='2.4GHz', bssid=SYNTH_BSSID, channel=6, freq_mhz=2437.0),
    ).accepted

    all_samples = load_wifi_csv_samples(str(csv_path))
    assert len(all_samples) == 2
    assert len(load_wifi_csv_samples(str(csv_path), band_filter='5GHz')) == 1

    rgba, stats = compute_heatmap_rgba(HOUSE_YAML, all_samples, radius_m=1.5)
    assert rgba is not None
    assert rgba.shape == (height, width, 4)
    assert stats['colored_pixels'] > 0

    # Walls and unknown MUST remain strictly transparent (alpha == 0)
    assert np.all(rgba[wall_rows, wall_cols, 3] == 0)
    assert np.all(rgba[unk_rows, unk_cols, 3] == 0)

    # Free-space pixels > 1.5 m from every sample MUST remain strictly transparent
    fx = origin_x + free_cols.astype(np.float64) * res
    fy = origin_y + (height - 1 - free_rows).astype(np.float64) * res
    dist_a = np.hypot(fx - ax, fy - ay)
    dist_b = np.hypot(fx - bx, fy - by)
    far = (dist_a > 1.51) & (dist_b > 1.51)
    assert np.any(far)
    assert np.all(rgba[free_rows[far], free_cols[far], 3] == 0)

    # Color ramp: -75 dBm is red-dominant, -40 dBm is green-dominant
    r_lo, g_lo, _b_lo = rssi_to_rgb(-75.0)
    r_hi, g_hi, _b_hi = rssi_to_rgb(-40.0)
    assert r_lo > g_lo and g_hi > r_hi

    # Overlay PNG dimensions match /api/map.png exactly, and zero BSSID bytes appear
    overlay_png, _ = render_wifi_heatmap_overlay_png(HOUSE_YAML, all_samples, radius_m=1.5)
    assert overlay_png is not None
    decoded = decode_rgba_png(overlay_png)
    assert decoded.shape == (height, width, 4)
    assert SYNTH_BSSID.encode('ascii') not in overlay_png.lower()

    # Standalone PNG adds bottom legend bar
    standalone_png, _ = render_wifi_heatmap_standalone_png(HOUSE_YAML, all_samples, radius_m=1.5)
    assert standalone_png is not None
    assert decode_rgba_png(standalone_png).shape == (height + 18, width, 4)
    assert SYNTH_BSSID.encode('ascii') not in standalone_png.lower()


def test_api_auth_policy_for_wifi_endpoints():
    policy = ApiAuthPolicy(master_token='master-tok', guest_token='guest-tok')

    # Master-only GET checks (used by /api/wifi_heatmap.png and /api/wifi_survey/status)
    assert policy.authorize_master('').status_code == 401
    assert policy.authorize_master('bad').status_code == 401
    assert policy.authorize_master('guest-tok').status_code == 403
    assert policy.authorize_master('master-tok').allowed is True

    # Master-only POST checks (/api/wifi_survey/start and /api/wifi_survey/stop)
    for ep in ('/api/wifi_survey/start', '/api/wifi_survey/stop'):
        assert policy.authorize_post(ep, '').status_code == 401
        assert policy.authorize_post(ep, 'guest-tok').status_code == 403
        assert policy.authorize_post(ep, 'master-tok').allowed is True

    # Fail-closed when unconfigured
    empty = ApiAuthPolicy()
    assert empty.authorize_master('anything').status_code == 403
    assert empty.authorize_post('/api/wifi_survey/start', 'anything').status_code == 403


def test_compute_tf_age_ms_gate_behavior(tmp_path: Path):
    fresh_ms = compute_tf_age_ms(100, 200_000_000, 100, 280_000_000)
    stale_ms = compute_tf_age_ms(100, 0, 100, 650_000_000)
    zero_ms = compute_tf_age_ms(0, 0, 100, 0)
    assert fresh_ms == pytest.approx(80.0)
    assert stale_ms == pytest.approx(650.0)
    assert zero_ms == float('inf')

    logger = WifiSurveyLogger(str(tmp_path / 'tf_gate.csv'))
    rf = WifiRfSample(rssi=-50.0, band='5GHz', bssid=SYNTH_BSSID, channel=36, freq_mhz=5180.0)
    assert logger.record_sample(PoseSample(1.0, 2.0, 0.01, 0.01, 0.02, fresh_ms), rf).accepted is True
    drop_stale = logger.record_sample(PoseSample(1.0, 2.0, 0.01, 0.01, 0.02, stale_ms), rf)
    assert drop_stale.accepted is False and drop_stale.drop_reason == 'stale_pose'
    drop_zero = logger.record_sample(PoseSample(1.0, 2.0, 0.01, 0.01, 0.02, zero_ms), rf)
    assert drop_zero.accepted is False and drop_zero.drop_reason == 'stale_pose'
