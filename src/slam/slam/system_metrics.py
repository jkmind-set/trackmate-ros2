"""Read-only Linux host system resource metrics (pure Python stdlib).

Designed to be safely called from TrackMate's HTTP bridge (`trackmate_api.py`).
Every metric degrades gracefully to `None` if a procfs/sysfs file is missing
or unreadable — never raises.
"""
from __future__ import annotations

import math
import os
import shutil
from typing import Any, Callable

DEFAULT_THERMAL_PATH = '/sys/class/thermal/thermal_zone0/temp'
DEFAULT_MEMINFO_PATH = '/proc/meminfo'
DEFAULT_UPTIME_PATH = '/proc/uptime'
DEFAULT_DISK_PATH = '/'


def parse_cpu_temp_c(raw: str) -> float | None:
    """Parse Linux thermal_zone temp (millidegrees or degrees C) into °C."""
    try:
        val = float((raw or '').strip())
    except (ValueError, TypeError):
        return None
    if not math.isfinite(val) or val < -50.0:
        return None
    if val > 200.0:
        val /= 1000.0
    return round(val, 1)


def parse_meminfo_mb(raw: str) -> tuple[int | None, int | None]:
    """Parse /proc/meminfo text into (mem_used_mb, mem_total_mb)."""
    if not raw:
        return None, None
    values_kb: dict[str, int] = {}
    for line in raw.splitlines():
        if ':' not in line:
            continue
        key, rest = line.split(':', 1)
        parts = rest.strip().split()
        if not parts:
            continue
        try:
            values_kb[key.strip()] = int(parts[0])
        except ValueError:
            continue

    total_kb = values_kb.get('MemTotal')
    if total_kb is None or total_kb <= 0:
        return None, None

    avail_kb = values_kb.get('MemAvailable')
    if avail_kb is None:
        if 'MemFree' not in values_kb:
            return None, int(round(total_kb / 1024.0))
        avail_kb = (
            values_kb.get('MemFree', 0)
            + values_kb.get('Buffers', 0)
            + values_kb.get('Cached', 0)
        )

    used_kb = max(0, total_kb - max(0, avail_kb))
    return int(round(used_kb / 1024.0)), int(round(total_kb / 1024.0))


def parse_uptime_sec(raw: str) -> int | None:
    """Parse /proc/uptime text into whole uptime seconds."""
    parts = (raw or '').strip().split()
    if not parts:
        return None
    try:
        val = float(parts[0])
    except ValueError:
        return None
    if not math.isfinite(val) or val < 0.0:
        return None
    return int(val)


def _read_text_file(path: str) -> str | None:
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return f.read()
    except OSError:
        return None


def read_system_metrics(
    thermal_path: str = DEFAULT_THERMAL_PATH,
    meminfo_path: str = DEFAULT_MEMINFO_PATH,
    uptime_path: str = DEFAULT_UPTIME_PATH,
    disk_path: str = DEFAULT_DISK_PATH,
    loadavg_fn: Callable[[], tuple[float, float, float]] = os.getloadavg,
    disk_usage_fn: Callable[[str], Any] = shutil.disk_usage,
) -> dict[str, Any]:
    """Collect CPU temp/load, memory, disk usage %, and uptime safely."""
    cpu_temp_c: float | None = None
    raw_temp = _read_text_file(thermal_path)
    if raw_temp is not None:
        cpu_temp_c = parse_cpu_temp_c(raw_temp)

    cpu_load_1m: float | None = None
    try:
        load1 = float(loadavg_fn()[0])
        if math.isfinite(load1) and load1 >= 0.0:
            cpu_load_1m = round(load1, 2)
    except Exception:
        cpu_load_1m = None

    mem_used_mb: int | None = None
    mem_total_mb: int | None = None
    raw_mem = _read_text_file(meminfo_path)
    if raw_mem is not None:
        mem_used_mb, mem_total_mb = parse_meminfo_mb(raw_mem)

    disk_used_pct: float | None = None
    try:
        usage = disk_usage_fn(disk_path)
        if usage.total > 0:
            disk_used_pct = round((100.0 * usage.used) / float(usage.total), 1)
    except Exception:
        disk_used_pct = None

    uptime_sec: int | None = None
    raw_uptime = _read_text_file(uptime_path)
    if raw_uptime is not None:
        uptime_sec = parse_uptime_sec(raw_uptime)

    return {
        'cpu_temp_c': cpu_temp_c,
        'cpu_load_1m': cpu_load_1m,
        'mem_used_mb': mem_used_mb,
        'mem_total_mb': mem_total_mb,
        'disk_used_pct': disk_used_pct,
        'uptime_sec': uptime_sec,
    }
