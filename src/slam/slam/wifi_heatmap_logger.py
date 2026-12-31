#!/usr/bin/env python3
"""Manual Wi-Fi signal survey logger for TrackMate (v2.1).

Collects /amcl_pose + RF readings from `iw dev <iface> link/info/station dump`
with fallback to `/proc/net/wireless`. Applies strict quality gates, writes a
chmod-0600 rotating CSV, and exposes BSSID-free status summaries for the API.

BSSID privacy rule:
  BSSID is stored ONLY in the local chmod-0600 CSV file. It is NEVER included
  in status dicts, PNGs, API responses, stdout/stderr logs, or commits.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import shutil
import subprocess
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Callable, Optional

DEFAULT_CSV_PATH = '/home/ubuntu/.trackmate_state/wifi_survey.csv'
DEFAULT_WIFI_IFACE = 'wlan0'

MAX_POSE_AGE_MS = 500.0
MAX_COV_XY = 0.09
MAX_COV_YAW = 0.12
MAX_CSV_BYTES = 5 * 1024 * 1024
MAX_CSV_ROWS = 50_000
MAX_ROTATED_FILES = 3

CSV_COLUMNS: tuple[str, ...] = (
    'timestamp',
    'x',
    'y',
    'rssi',
    'band',
    'bssid',
    'channel',
    'freq_mhz',
    'noise_dbm',
    'tx_bitrate_mbps',
    'rx_bitrate_mbps',
    'cov_x',
    'cov_y',
    'cov_yaw',
    'pose_age_ms',
    'mode',
)

_MAC_RE = re.compile(r'([0-9a-fA-F]{2}(?::[0-9a-fA-F]{2}){5})')
_FREQ_RE = re.compile(r'freq:\s*([0-9]+(?:\.[0-9]+)?)', re.IGNORECASE)
_SIGNAL_RE = re.compile(r'signal(?:\s+avg)?:\s*(-?[0-9]+(?:\.[0-9]+)?)\s*dBm', re.IGNORECASE)
_TX_RATE_RE = re.compile(r'tx bitrate:\s*([0-9]+(?:\.[0-9]+)?)\s*MBit/s', re.IGNORECASE)
_RX_RATE_RE = re.compile(r'rx bitrate:\s*([0-9]+(?:\.[0-9]+)?)\s*MBit/s', re.IGNORECASE)
_CHAN_INFO_RE = re.compile(r'channel\s+([0-9]+)\s*\(([0-9]+)\s*MHz', re.IGNORECASE)
_NOISE_RE = re.compile(r'noise:\s*(-?[0-9]+(?:\.[0-9]+)?)\s*dBm', re.IGNORECASE)


@dataclass(frozen=True)
class PoseSample:
    x: float
    y: float
    cov_x: float
    cov_y: float
    cov_yaw: float
    pose_age_ms: float


@dataclass(frozen=True)
class WifiRfSample:
    rssi: Optional[float]
    band: str = ''
    bssid: str = ''
    channel: Optional[int] = None
    freq_mhz: Optional[float] = None
    noise_dbm: Optional[float] = None
    tx_bitrate_mbps: Optional[float] = None
    rx_bitrate_mbps: Optional[float] = None
    source: str = 'iw'


def compute_tf_age_ms(
    stamp_sec: int,
    stamp_nanosec: int,
    now_sec: int,
    now_nanosec: int,
) -> float:
    """Compute non-negative age in ms between a ROS header stamp and current ROS clock."""
    if int(stamp_sec) == 0 and int(stamp_nanosec) == 0:
        return float('inf')
    stamp_ns = int(stamp_sec) * 1_000_000_000 + int(stamp_nanosec)
    now_ns = int(now_sec) * 1_000_000_000 + int(now_nanosec)
    return max(0.0, (now_ns - stamp_ns) / 1_000_000.0)


def freq_to_band_and_channel(freq_mhz: Optional[float]) -> tuple[str, Optional[int]]:
    """Map center frequency (MHz) to ('2.4GHz'|'5GHz'|'6GHz'|'', channel)."""
    if freq_mhz is None or not math.isfinite(freq_mhz) or freq_mhz <= 0:
        return ('', None)
    f = int(round(freq_mhz))
    if 2412 <= f <= 2472:
        return ('2.4GHz', (f - 2407) // 5)
    if f == 2484:
        return ('2.4GHz', 14)
    if 5160 <= f <= 5895:
        return ('5GHz', (f - 5000) // 5)
    if 5955 <= f <= 7115:
        return ('6GHz', (f - 5950) // 5)
    return ('', None)


def parse_iw_link(text: str) -> dict[str, Any]:
    """Parse `iw dev <iface> link` output."""
    if not text or 'Not connected.' in text:
        return {'connected': False}
    out: dict[str, Any] = {'connected': True}
    m_bssid = re.search(r'Connected to\s+' + _MAC_RE.pattern, text, re.IGNORECASE)
    if m_bssid:
        out['bssid'] = m_bssid.group(1).lower()
    m_freq = _FREQ_RE.search(text)
    if m_freq:
        freq = float(m_freq.group(1))
        out['freq_mhz'] = freq
        band, chan = freq_to_band_and_channel(freq)
        if band:
            out['band'] = band
        if chan is not None:
            out['channel'] = chan
    m_sig = _SIGNAL_RE.search(text)
    if m_sig:
        out['rssi'] = float(m_sig.group(1))
    m_tx = _TX_RATE_RE.search(text)
    if m_tx:
        out['tx_bitrate_mbps'] = float(m_tx.group(1))
    m_rx = _RX_RATE_RE.search(text)
    if m_rx:
        out['rx_bitrate_mbps'] = float(m_rx.group(1))
    return out


def parse_iw_info(text: str) -> dict[str, Any]:
    """Parse `iw dev <iface> info` output for channel/frequency."""
    out: dict[str, Any] = {}
    if not text:
        return out
    m_ch = _CHAN_INFO_RE.search(text)
    if m_ch:
        out['channel'] = int(m_ch.group(1))
        freq = float(m_ch.group(2))
        out['freq_mhz'] = freq
        band, _ = freq_to_band_and_channel(freq)
        if band:
            out['band'] = band
    return out


def parse_iw_station_dump(text: str) -> dict[str, Any]:
    """Parse `iw dev <iface> station dump` output."""
    out: dict[str, Any] = {}
    if not text:
        return out
    m_bssid = re.search(r'Station\s+' + _MAC_RE.pattern, text, re.IGNORECASE)
    if m_bssid:
        out['bssid'] = m_bssid.group(1).lower()
    m_sig = re.search(r'^\s*signal:\s*(-?[0-9]+(?:\.[0-9]+)?)\s*dBm', text, re.IGNORECASE | re.MULTILINE)
    if m_sig:
        out['rssi'] = float(m_sig.group(1))
    m_tx = _TX_RATE_RE.search(text)
    if m_tx:
        out['tx_bitrate_mbps'] = float(m_tx.group(1))
    m_rx = _RX_RATE_RE.search(text)
    if m_rx:
        out['rx_bitrate_mbps'] = float(m_rx.group(1))
    m_noise = _NOISE_RE.search(text)
    if m_noise:
        out['noise_dbm'] = float(m_noise.group(1))
    return out


def parse_proc_net_wireless(text: str, iface: str = DEFAULT_WIFI_IFACE) -> Optional[WifiRfSample]:
    """Parse `/proc/net/wireless` fallback for `iface`."""
    if not text:
        return None
    target = iface.strip().rstrip(':')
    for line in text.splitlines():
        if ':' not in line:
            continue
        left, rest = line.split(':', 1)
        if left.strip() != target:
            continue
        parts = rest.split()
        # status quality level noise ...
        if len(parts) < 4:
            continue
        try:
            level = float(parts[2].rstrip('.'))
            noise = float(parts[3].rstrip('.'))
        except ValueError:
            return None
        noise_val: Optional[float] = noise if noise > -200.0 and noise < 0.0 else None
        if not math.isfinite(level) or level == 0.0:
            return None
        return WifiRfSample(
            rssi=level,
            band='',
            bssid='',
            channel=None,
            freq_mhz=None,
            noise_dbm=noise_val,
            source='proc_net_wireless',
        )
    return None


def _find_iw_binary() -> Optional[str]:
    found = shutil.which('iw')
    if found:
        return found
    for candidate in ('/usr/sbin/iw', '/sbin/iw'):
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return None


def _run_cmd_text(cmd: list[str], timeout_sec: float = 1.5) -> str:
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout_sec,
            check=False,
        )
        if proc.returncode == 0:
            return proc.stdout
    except (OSError, subprocess.SubprocessError):
        pass
    return ''


def collect_wifi_sample(
    iface: str = DEFAULT_WIFI_IFACE,
    *,
    iw_bin: Optional[str] = None,
    proc_wireless_path: str = '/proc/net/wireless',
) -> Optional[WifiRfSample]:
    """Collect a live RF sample using `iw`, falling back to `/proc/net/wireless`."""
    exe = iw_bin if iw_bin is not None else _find_iw_binary()
    if exe:
        link_txt = _run_cmd_text([exe, 'dev', iface, 'link'])
        if link_txt:
            link = parse_iw_link(link_txt)
            if not link.get('connected'):
                return None
            info = parse_iw_info(_run_cmd_text([exe, 'dev', iface, 'info']))
            sta = parse_iw_station_dump(_run_cmd_text([exe, 'dev', iface, 'station', 'dump']))
            rssi = link.get('rssi') if link.get('rssi') is not None else sta.get('rssi')
            freq = link.get('freq_mhz') if link.get('freq_mhz') is not None else info.get('freq_mhz')
            band = link.get('band') or info.get('band') or freq_to_band_and_channel(freq)[0]
            channel = link.get('channel') if link.get('channel') is not None else info.get('channel')
            bssid = link.get('bssid') or sta.get('bssid') or ''
            if rssi is not None and math.isfinite(float(rssi)):
                # Fill noise from /proc/net/wireless if iw didn't report it
                noise_dbm = sta.get('noise_dbm')
                if noise_dbm is None and os.path.isfile(proc_wireless_path):
                    try:
                        with open(proc_wireless_path, 'r', encoding='utf-8') as f:
                            pw = parse_proc_net_wireless(f.read(), iface=iface)
                        if pw is not None:
                            noise_dbm = pw.noise_dbm
                    except OSError:
                        pass
                return WifiRfSample(
                    rssi=float(rssi),
                    band=str(band),
                    bssid=str(bssid),
                    channel=int(channel) if channel is not None else None,
                    freq_mhz=float(freq) if freq is not None else None,
                    noise_dbm=float(noise_dbm) if noise_dbm is not None else None,
                    tx_bitrate_mbps=(
                        float(link['tx_bitrate_mbps'])
                        if link.get('tx_bitrate_mbps') is not None
                        else (float(sta['tx_bitrate_mbps']) if sta.get('tx_bitrate_mbps') is not None else None)
                    ),
                    rx_bitrate_mbps=(
                        float(link['rx_bitrate_mbps'])
                        if link.get('rx_bitrate_mbps') is not None
                        else (float(sta['rx_bitrate_mbps']) if sta.get('rx_bitrate_mbps') is not None else None)
                    ),
                    source='iw',
                )

    if os.path.isfile(proc_wireless_path):
        try:
            with open(proc_wireless_path, 'r', encoding='utf-8') as f:
                return parse_proc_net_wireless(f.read(), iface=iface)
        except OSError:
            return None
    return None


def _fmt_opt(val: Optional[float], digits: int = 2) -> str:
    if val is None or not math.isfinite(float(val)):
        return ''
    return f'{float(val):.{digits}f}'


def _parse_float(raw: str) -> Optional[float]:
    s = (raw or '').strip()
    if not s:
        return None
    try:
        v = float(s)
        return v if math.isfinite(v) else None
    except ValueError:
        return None


def _parse_int(raw: str) -> Optional[int]:
    s = (raw or '').strip()
    if not s:
        return None
    try:
        return int(float(s))
    except ValueError:
        return None


def read_csv_summary(csv_path: str) -> dict[str, Any]:
    """Compute a strictly BSSID-free summary from the survey CSV."""
    summary: dict[str, Any] = {
        'csv_samples': 0,
        'rssi_min': None,
        'rssi_max': None,
        'rssi_avg': None,
        'band': None,
        'bands': {},
        'channel': None,
        'last_timestamp': None,
        'last_rssi': None,
        'has_heatmap': False,
    }
    if not csv_path or not os.path.isfile(csv_path):
        return summary

    rssis: list[float] = []
    bands: dict[str, int] = {}
    last_row: Optional[dict[str, str]] = None

    try:
        with open(csv_path, 'r', encoding='utf-8', newline='') as f:
            reader = csv.DictReader(f)
            for row in reader:
                rssi = _parse_float(row.get('rssi', ''))
                if rssi is None:
                    continue
                rssis.append(rssi)
                b = (row.get('band') or '').strip()
                if b:
                    bands[b] = bands.get(b, 0) + 1
                last_row = row
    except OSError:
        return summary

    if not rssis or last_row is None:
        return summary

    summary['csv_samples'] = len(rssis)
    summary['rssi_min'] = round(min(rssis), 1)
    summary['rssi_max'] = round(max(rssis), 1)
    summary['rssi_avg'] = round(sum(rssis) / len(rssis), 1)
    summary['bands'] = bands
    summary['band'] = (last_row.get('band') or '').strip() or (max(bands, key=bands.get) if bands else None)
    summary['channel'] = _parse_int(last_row.get('channel', ''))
    summary['last_timestamp'] = (last_row.get('timestamp') or '').strip() or None
    summary['last_rssi'] = round(rssis[-1], 1)
    summary['has_heatmap'] = True
    return summary


@dataclass
class SampleGateResult:
    accepted: bool
    drop_reason: Optional[str] = None
    row: Optional[dict[str, Any]] = None


class WifiSurveyLogger:
    """Thread-safe gated CSV logger with chmod 0600 and 5 MB / 50k-row rotation."""

    def __init__(
        self,
        csv_path: str = DEFAULT_CSV_PATH,
        *,
        max_pose_age_ms: float = MAX_POSE_AGE_MS,
        max_cov_xy: float = MAX_COV_XY,
        max_cov_yaw: float = MAX_COV_YAW,
        max_bytes: int = MAX_CSV_BYTES,
        max_rows: int = MAX_CSV_ROWS,
        keep_rotated: int = MAX_ROTATED_FILES,
    ) -> None:
        self.csv_path = csv_path
        self.max_pose_age_ms = float(max_pose_age_ms)
        self.max_cov_xy = float(max_cov_xy)
        self.max_cov_yaw = float(max_cov_yaw)
        self.max_bytes = int(max_bytes)
        self.max_rows = int(max_rows)
        self.keep_rotated = max(1, int(keep_rotated))

        self._lock = threading.RLock()
        self.active: bool = False
        self.mode: str = 'idle'
        self.session_samples: int = 0
        self.drops: dict[str, int] = {
            'stale_pose': 0,
            'high_cov': 0,
            'rf_unavailable': 0,
        }
        self._row_count: Optional[int] = None
        self._last_info: dict[str, Any] = {}

    def _ensure_parent_dir(self) -> None:
        parent = os.path.dirname(os.path.abspath(self.csv_path))
        if not parent:
            return
        os.makedirs(parent, mode=0o700, exist_ok=True)
        try:
            os.chmod(parent, 0o700)
        except OSError:
            pass

    def _count_existing_rows_locked(self) -> int:
        if not os.path.isfile(self.csv_path):
            return 0
        try:
            with open(self.csv_path, 'r', encoding='utf-8') as f:
                lines = sum(1 for _ in f)
            return max(0, lines - 1)
        except OSError:
            return 0

    def _rotate_if_needed_locked(self) -> None:
        if not os.path.isfile(self.csv_path):
            self._row_count = 0
            return
        if self._row_count is None:
            self._row_count = self._count_existing_rows_locked()
        try:
            size = os.path.getsize(self.csv_path)
        except OSError:
            size = 0
        if size < self.max_bytes and self._row_count < self.max_rows:
            return

        # Delete oldest beyond keep_rotated, shift .(N-1) -> .N, move current -> .1
        oldest = f'{self.csv_path}.{self.keep_rotated}'
        if os.path.exists(oldest):
            os.unlink(oldest)
        for idx in range(self.keep_rotated - 1, 0, -1):
            src = f'{self.csv_path}.{idx}'
            dst = f'{self.csv_path}.{idx + 1}'
            if os.path.exists(src):
                os.replace(src, dst)
                try:
                    os.chmod(dst, 0o600)
                except OSError:
                    pass
        first_rot = f'{self.csv_path}.1'
        os.replace(self.csv_path, first_rot)
        try:
            os.chmod(first_rot, 0o600)
        except OSError:
            pass
        self._row_count = 0

    def _ensure_header_locked(self) -> bool:
        self._ensure_parent_dir()
        self._rotate_if_needed_locked()
        need_header = (not os.path.isfile(self.csv_path)) or os.path.getsize(self.csv_path) == 0
        return need_header

    def _append_row_locked(self, row: dict[str, Any]) -> None:
        need_header = self._ensure_header_locked()
        fd = os.open(self.csv_path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
        try:
            os.fchmod(fd, 0o600)
        except OSError:
            pass
        with os.fdopen(fd, 'w', encoding='utf-8', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
            if need_header:
                writer.writeheader()
            writer.writerow({k: row.get(k, '') for k in CSV_COLUMNS})
            f.flush()
            os.fsync(f.fileno())
        self._row_count = (self._row_count or 0) + 1
        self.session_samples += 1

    def check_gates(self, pose: Optional[PoseSample], rf: Optional[WifiRfSample]) -> Optional[str]:
        if pose is None or not math.isfinite(pose.pose_age_ms) or pose.pose_age_ms > self.max_pose_age_ms:
            return 'stale_pose'
        if not (math.isfinite(pose.x) and math.isfinite(pose.y)):
            return 'stale_pose'
        if (
            not math.isfinite(pose.cov_x)
            or not math.isfinite(pose.cov_y)
            or not math.isfinite(pose.cov_yaw)
            or pose.cov_x > self.max_cov_xy
            or pose.cov_y > self.max_cov_xy
            or pose.cov_yaw > self.max_cov_yaw
        ):
            return 'high_cov'
        if rf is None or rf.rssi is None or not math.isfinite(rf.rssi):
            return 'rf_unavailable'
        return None

    def _build_row(
        self,
        pose: PoseSample,
        rf: WifiRfSample,
        *,
        mode: str,
        timestamp: Optional[str] = None,
    ) -> dict[str, Any]:
        ts = timestamp or datetime.now(timezone.utc).isoformat()
        return {
            'timestamp': ts,
            'x': f'{pose.x:.4f}',
            'y': f'{pose.y:.4f}',
            'rssi': f'{rf.rssi:.1f}' if rf.rssi is not None else '',
            'band': rf.band,
            'bssid': rf.bssid,  # Local chmod-0600 CSV only; never exposed outside CSV
            'channel': '' if rf.channel is None else str(int(rf.channel)),
            'freq_mhz': _fmt_opt(rf.freq_mhz, 0),
            'noise_dbm': _fmt_opt(rf.noise_dbm, 1),
            'tx_bitrate_mbps': _fmt_opt(rf.tx_bitrate_mbps, 1),
            'rx_bitrate_mbps': _fmt_opt(rf.rx_bitrate_mbps, 1),
            'cov_x': f'{pose.cov_x:.5f}',
            'cov_y': f'{pose.cov_y:.5f}',
            'cov_yaw': f'{pose.cov_yaw:.5f}',
            'pose_age_ms': f'{pose.pose_age_ms:.1f}',
            'mode': mode,
        }

    def record_sample(
        self,
        pose: Optional[PoseSample],
        rf: Optional[WifiRfSample],
        *,
        mode: str = 'continuous',
        timestamp: Optional[str] = None,
    ) -> SampleGateResult:
        with self._lock:
            drop_reason = self.check_gates(pose, rf)
            if drop_reason is not None:
                self.drops[drop_reason] = self.drops.get(drop_reason, 0) + 1
                return SampleGateResult(accepted=False, drop_reason=drop_reason)
            assert pose is not None and rf is not None
            row = self._build_row(pose, rf, mode=mode, timestamp=timestamp)
            self._append_row_locked(row)
            self._last_info = {
                'last_timestamp': row['timestamp'],
                'last_rssi': round(float(rf.rssi), 1),  # type: ignore[arg-type]
                'band': rf.band or None,
                'channel': rf.channel,
            }
            return SampleGateResult(accepted=True, row=row)

    def record_waypoint_average(
        self,
        pose_fn: Callable[[], Optional[PoseSample]],
        rf_fn: Callable[[], Optional[WifiRfSample]],
        *,
        samples: int = 5,
        interval_sec: float = 0.2,
    ) -> SampleGateResult:
        """Collect 3–5 stationary gated readings and write one averaged waypoint row."""
        target = max(3, min(5, int(samples)))
        accepted_pairs: list[tuple[PoseSample, WifiRfSample]] = []
        last_drop = 'rf_unavailable'
        for i in range(target):
            pose = pose_fn()
            rf = rf_fn()
            with self._lock:
                drop_reason = self.check_gates(pose, rf)
                if drop_reason is not None:
                    self.drops[drop_reason] = self.drops.get(drop_reason, 0) + 1
                    last_drop = drop_reason
                else:
                    assert pose is not None and rf is not None
                    accepted_pairs.append((pose, rf))
            if interval_sec > 0.0 and i < target - 1:
                time.sleep(interval_sec)

        if len(accepted_pairs) < 3:
            return SampleGateResult(accepted=False, drop_reason=last_drop)

        n = float(len(accepted_pairs))
        poses = [p for p, _ in accepted_pairs]
        rfs = [r for _, r in accepted_pairs]

        def _avg_opt(vals: list[Optional[float]]) -> Optional[float]:
            clean = [v for v in vals if v is not None and math.isfinite(v)]
            return (sum(clean) / len(clean)) if clean else None

        avg_pose = PoseSample(
            x=sum(p.x for p in poses) / n,
            y=sum(p.y for p in poses) / n,
            cov_x=max(p.cov_x for p in poses),
            cov_y=max(p.cov_y for p in poses),
            cov_yaw=max(p.cov_yaw for p in poses),
            pose_age_ms=max(p.pose_age_ms for p in poses),
        )
        # Mode for band/channel/bssid from accepted readings (most recent non-empty)
        last_rf = rfs[-1]
        avg_rf = WifiRfSample(
            rssi=sum(float(r.rssi) for r in rfs if r.rssi is not None) / n,
            band=next((r.band for r in reversed(rfs) if r.band), ''),
            bssid=next((r.bssid for r in reversed(rfs) if r.bssid), ''),
            channel=next((r.channel for r in reversed(rfs) if r.channel is not None), None),
            freq_mhz=_avg_opt([r.freq_mhz for r in rfs]),
            noise_dbm=_avg_opt([r.noise_dbm for r in rfs]),
            tx_bitrate_mbps=_avg_opt([r.tx_bitrate_mbps for r in rfs]),
            rx_bitrate_mbps=_avg_opt([r.rx_bitrate_mbps for r in rfs]),
            source=last_rf.source,
        )
        with self._lock:
            row = self._build_row(avg_pose, avg_rf, mode='waypoint')
            self._append_row_locked(row)
            self._last_info = {
                'last_timestamp': row['timestamp'],
                'last_rssi': round(float(avg_rf.rssi), 1),  # type: ignore[arg-type]
                'band': avg_rf.band or None,
                'channel': avg_rf.channel,
            }
            return SampleGateResult(accepted=True, row=row)

    def start(self, mode: str = 'continuous') -> None:
        norm = (mode or 'continuous').strip().lower()
        if norm not in ('continuous', 'waypoint'):
            norm = 'continuous'
        with self._lock:
            self.active = True
            self.mode = norm

    def stop(self) -> None:
        with self._lock:
            self.active = False
            self.mode = 'idle'

    def get_status(self) -> dict[str, Any]:
        """Return BSSID-free status dict suitable for API JSON responses."""
        with self._lock:
            active = self.active
            mode = self.mode
            session_samples = self.session_samples
            drops = dict(self.drops)
            last_info = dict(self._last_info)
        csv_sum = read_csv_summary(self.csv_path)
        return {
            'active': active,
            'mode': mode,
            'sample_count': csv_sum['csv_samples'],
            'session_samples': session_samples,
            'drops': drops,
            'rssi_min': csv_sum['rssi_min'],
            'rssi_max': csv_sum['rssi_max'],
            'rssi_avg': csv_sum['rssi_avg'],
            'band': last_info.get('band') or csv_sum['band'],
            'bands': csv_sum['bands'],
            'channel': last_info.get('channel') if last_info.get('channel') is not None else csv_sum['channel'],
            'last_timestamp': last_info.get('last_timestamp') or csv_sum['last_timestamp'],
            'last_rssi': last_info.get('last_rssi') if last_info.get('last_rssi') is not None else csv_sum['last_rssi'],
            'has_heatmap': csv_sum['has_heatmap'],
        }


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description='TrackMate manual Wi-Fi signal survey logger')
    parser.add_argument('--csv', default=DEFAULT_CSV_PATH, help='Output CSV path (chmod 0600)')
    parser.add_argument('--iface', default=DEFAULT_WIFI_IFACE, help='Wireless interface')
    parser.add_argument('--waypoint', type=int, default=0, help='Record one averaged waypoint (3-5 samples)')
    parser.add_argument('--interval', type=float, default=1.0, help='Sampling interval seconds')
    args = parser.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node

    class _SurveyNode(Node):
        def __init__(self) -> None:
            super().__init__('wifi_heatmap_logger')
            self.logger = WifiSurveyLogger(csv_path=args.csv)
            self._latest_pose: Optional[PoseSample] = None
            self._latest_mono: float = 0.0
            self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._pose_cb, 10)

        def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
            cov = msg.pose.covariance
            self._latest_pose = PoseSample(
                x=float(msg.pose.pose.position.x),
                y=float(msg.pose.pose.position.y),
                cov_x=float(cov[0]) if len(cov) > 0 else 0.0,
                cov_y=float(cov[7]) if len(cov) > 7 else 0.0,
                cov_yaw=float(cov[35]) if len(cov) > 35 else 0.0,
                pose_age_ms=0.0,
            )
            self._latest_mono = time.monotonic()

        def current_pose(self) -> Optional[PoseSample]:
            if self._latest_pose is None:
                return None
            age_ms = (time.monotonic() - self._latest_mono) * 1000.0
            return PoseSample(
                x=self._latest_pose.x,
                y=self._latest_pose.y,
                cov_x=self._latest_pose.cov_x,
                cov_y=self._latest_pose.cov_y,
                cov_yaw=self._latest_pose.cov_yaw,
                pose_age_ms=age_ms,
            )

    rclpy.init()
    node = _SurveyNode()
    try:
        if args.waypoint > 0:
            # Wait briefly for an /amcl_pose message before averaging
            deadline = time.monotonic() + 3.0
            while node.current_pose() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            res = node.logger.record_waypoint_average(
                lambda: (rclpy.spin_once(node, timeout_sec=0.05) or node.current_pose()),
                lambda: collect_wifi_sample(iface=args.iface),
                samples=args.waypoint,
                interval_sec=max(0.1, float(args.interval)),
            )
            print(f'Waypoint accepted={res.accepted} drop={res.drop_reason} status={node.logger.get_status()}')
            return 0 if res.accepted else 1

        node.logger.start('continuous')
        print(f'Continuous manual Wi-Fi survey started (iface={args.iface}, csv={args.csv}); Ctrl+C to stop.')
        last_tick = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if now - last_tick >= max(0.2, float(args.interval)):
                last_tick = now
                node.logger.record_sample(
                    node.current_pose(),
                    collect_wifi_sample(iface=args.iface),
                    mode='continuous',
                )
    except KeyboardInterrupt:
        pass
    finally:
        node.logger.stop()
        print(f'Survey stopped: {node.logger.get_status()}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
