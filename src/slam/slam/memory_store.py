"""Persistent SQLite event memory and navigation failure logger for TrackMate.

Stdlib-only (sqlite3 + hashlib + json). Designed for safe concurrent access from
ROS 2 callbacks and the HTTP API thread on Raspberry Pi 5.

Schema:
  events(id, ts, type, room, x, y, yaw, battery_mv, detail_json)

Retention:
  Automatically caps the table at `max_events` (default 10,000), pruning the
  oldest rows when exceeded.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import sqlite3
import threading
import time
from typing import Any, Iterable, Optional, Sequence

DEFAULT_MEMORY_DB_PATH = '/home/ubuntu/trackmate_memory.db'
DEFAULT_MAX_EVENTS = 10000

VALID_NOTE_TYPES = frozenset({
    'note',
    'voice_command',
    'chess_result',
})

FAILURE_EVENT_TYPE = 'nav_failure'

FAILURE_REASONS = frozenset({
    'failed_to_make_progress',
    'plan_failure',
    'obstacle_halt',
    'recovery_triggered',
    'estop_during_nav',
    'nav_aborted',
})

FAILURE_OUTCOMES = frozenset({
    'recovered',
    'stopped',
    'manual',
})


def compute_sector_mins(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float = 0.05,
    range_max: float = 12.0,
) -> dict[str, Optional[float]]:
    """Return global scan_min and 4-sector mins (front/left/right/rear) in metres.

    Angles are normalized to [-pi, +pi]:
      front: |angle| <= 45 deg
      left:  +45 deg < angle < +135 deg
      right: -135 deg < angle < -45 deg
      rear:  |angle| >= 135 deg
    """
    overall: Optional[float] = None
    front: Optional[float] = None
    left: Optional[float] = None
    right: Optional[float] = None
    rear: Optional[float] = None

    q1 = math.radians(45.0)
    q3 = math.radians(135.0)

    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        rv = float(r)
        if overall is None or rv < overall:
            overall = rv
        raw = angle_min + i * angle_increment
        ang = math.atan2(math.sin(raw), math.cos(raw))
        abs_ang = abs(ang)
        if abs_ang <= q1:
            if front is None or rv < front:
                front = rv
        elif abs_ang >= q3:
            if rear is None or rv < rear:
                rear = rv
        elif ang > 0.0:
            if left is None or rv < left:
                left = rv
        else:
            if right is None or rv < right:
                right = rv

    def _rnd(v: Optional[float]) -> Optional[float]:
        return round(v, 3) if v is not None else None

    return {
        'scan_min': _rnd(overall),
        'front': _rnd(front),
        'left': _rnd(left),
        'right': _rnd(right),
        'rear': _rnd(rear),
    }


def compute_params_hash(paths: Iterable[str]) -> str:
    """Compute a short 12-char SHA-256 fingerprint of active nav/DWB/rooms YAML files."""
    h = hashlib.sha256()
    found = 0
    for p in sorted(set(str(x) for x in paths if x)):
        if os.path.isfile(p):
            try:
                with open(p, 'rb') as f:
                    h.update(os.path.basename(p).encode('utf-8'))
                    h.update(b'\0')
                    h.update(f.read())
                    h.update(b'\0')
                found += 1
            except OSError:
                continue
    if found == 0:
        return 'unknown'
    return h.hexdigest()[:12]


class TrackMateMemoryStore:
    """Thread-safe SQLite event & failure memory store with bounded retention."""

    def __init__(
        self,
        db_path: str = DEFAULT_MEMORY_DB_PATH,
        *,
        max_events: int = DEFAULT_MAX_EVENTS,
    ) -> None:
        self.db_path = db_path
        self.max_events = max(1, int(max_events))
        self._lock = threading.RLock()

        if db_path != ':memory:':
            parent = os.path.dirname(os.path.abspath(db_path))
            if parent:
                os.makedirs(parent, exist_ok=True)

        self._conn = sqlite3.connect(self.db_path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        with self._lock:
            self._conn.execute('PRAGMA journal_mode=WAL')
            self._conn.execute('PRAGMA synchronous=NORMAL')
            self._conn.execute(
                """
                CREATE TABLE IF NOT EXISTS events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    ts REAL NOT NULL,
                    type TEXT NOT NULL,
                    room TEXT,
                    x REAL,
                    y REAL,
                    yaw REAL,
                    battery_mv INTEGER,
                    detail_json TEXT
                )
                """
            )
            self._conn.execute('CREATE INDEX IF NOT EXISTS idx_events_ts ON events(ts)')
            self._conn.execute('CREATE INDEX IF NOT EXISTS idx_events_type ON events(type)')
            self._conn.commit()

    def close(self) -> None:
        with self._lock:
            try:
                self._conn.close()
            except Exception:
                pass

    def _prune_locked(self) -> None:
        row = self._conn.execute('SELECT COUNT(*) AS c FROM events').fetchone()
        total = int(row['c']) if row else 0
        excess = total - self.max_events
        if excess > 0:
            self._conn.execute(
                'DELETE FROM events WHERE id IN (SELECT id FROM events ORDER BY id ASC LIMIT ?)',
                (excess,),
            )

    def count(self) -> int:
        with self._lock:
            row = self._conn.execute('SELECT COUNT(*) AS c FROM events').fetchone()
            return int(row['c']) if row else 0

    def log_event(
        self,
        event_type: str,
        *,
        room: Optional[str] = None,
        x: Optional[float] = None,
        y: Optional[float] = None,
        yaw: Optional[float] = None,
        battery_mv: Optional[int] = None,
        detail: Optional[dict[str, Any]] = None,
        ts: Optional[float] = None,
    ) -> int:
        ev_type = str(event_type or '').strip()
        if not ev_type:
            raise ValueError('event_type is required')
        stamp = float(ts) if ts is not None else time.time()
        detail_str = json.dumps(detail, separators=(',', ':'), sort_keys=True) if detail is not None else None
        rx = round(float(x), 3) if x is not None and math.isfinite(x) else None
        ry = round(float(y), 3) if y is not None and math.isfinite(y) else None
        ryaw = round(float(yaw), 3) if yaw is not None and math.isfinite(yaw) else None
        bmv = int(battery_mv) if battery_mv is not None else None
        rm = str(room).strip().lower() if room else None

        with self._lock:
            cur = self._conn.execute(
                """
                INSERT INTO events (ts, type, room, x, y, yaw, battery_mv, detail_json)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (stamp, ev_type, rm, rx, ry, ryaw, bmv, detail_str),
            )
            row_id = int(cur.lastrowid)
            self._prune_locked()
            self._conn.commit()
            return row_id

    def log_failure(
        self,
        *,
        reason: str,
        goal_room: Optional[str] = None,
        pose: Optional[dict[str, Optional[float]]] = None,
        uncertainty: Optional[float] = None,
        scan_min: Optional[float] = None,
        sector_mins: Optional[dict[str, Optional[float]]] = None,
        battery_mv: Optional[int] = None,
        params_hash: Optional[str] = None,
        outcome: str = 'stopped',
        detail: Optional[dict[str, Any]] = None,
        ts: Optional[float] = None,
    ) -> int:
        clean_reason = str(reason or 'nav_aborted').strip().lower()
        clean_outcome = str(outcome or 'stopped').strip().lower()
        if clean_outcome not in FAILURE_OUTCOMES:
            clean_outcome = 'stopped'

        px = pose.get('x') if isinstance(pose, dict) else None
        py = pose.get('y') if isinstance(pose, dict) else None
        pyaw = pose.get('yaw') if isinstance(pose, dict) else None

        payload: dict[str, Any] = {
            'reason': clean_reason,
            'goal_room': str(goal_room).strip().lower() if goal_room else None,
            'uncertainty': round(float(uncertainty), 3) if uncertainty is not None and math.isfinite(uncertainty) else None,
            'scan_min': round(float(scan_min), 3) if scan_min is not None and math.isfinite(scan_min) else None,
            'sector_mins': dict(sector_mins) if isinstance(sector_mins, dict) else None,
            'params_hash': str(params_hash or 'unknown'),
            'outcome': clean_outcome,
        }
        if isinstance(detail, dict) and detail:
            payload['extra'] = detail

        return self.log_event(
            FAILURE_EVENT_TYPE,
            room=goal_room,
            x=px,
            y=py,
            yaw=pyaw,
            battery_mv=battery_mv,
            detail=payload,
            ts=ts,
        )

    @staticmethod
    def _row_to_event(row: sqlite3.Row) -> dict[str, Any]:
        detail_raw = row['detail_json']
        detail_obj: Any = None
        if detail_raw:
            try:
                detail_obj = json.loads(detail_raw)
            except Exception:
                detail_obj = {'raw': detail_raw}
        return {
            'id': int(row['id']),
            'ts': float(row['ts']),
            'type': str(row['type']),
            'room': row['room'],
            'x': row['x'],
            'y': row['y'],
            'yaw': row['yaw'],
            'battery_mv': row['battery_mv'],
            'detail': detail_obj,
        }

    def get_recent(
        self,
        *,
        limit: int = 50,
        event_type: Optional[str] = None,
    ) -> list[dict[str, Any]]:
        lim = max(1, min(500, int(limit)))
        with self._lock:
            if event_type:
                rows = self._conn.execute(
                    'SELECT id, ts, type, room, x, y, yaw, battery_mv, detail_json '
                    'FROM events WHERE type = ? ORDER BY id DESC LIMIT ?',
                    (str(event_type).strip(), lim),
                ).fetchall()
            else:
                rows = self._conn.execute(
                    'SELECT id, ts, type, room, x, y, yaw, battery_mv, detail_json '
                    'FROM events ORDER BY id DESC LIMIT ?',
                    (lim,),
                ).fetchall()
        return [self._row_to_event(r) for r in rows]

    def get_failures(self, *, limit: int = 20) -> list[dict[str, Any]]:
        lim = max(1, min(200, int(limit)))
        events = self.get_recent(limit=lim, event_type=FAILURE_EVENT_TYPE)
        out: list[dict[str, Any]] = []
        for ev in events:
            d = ev.get('detail') if isinstance(ev.get('detail'), dict) else {}
            out.append({
                'id': ev['id'],
                'ts': ev['ts'],
                'reason': d.get('reason'),
                'pose': {
                    'x': ev['x'],
                    'y': ev['y'],
                    'yaw': ev['yaw'],
                },
                'uncertainty': d.get('uncertainty'),
                'goal_room': d.get('goal_room') or ev['room'],
                'scan_min': d.get('scan_min'),
                'sector_mins': d.get('sector_mins'),
                'battery_mv': ev['battery_mv'],
                'params_hash': d.get('params_hash'),
                'outcome': d.get('outcome'),
                'extra': d.get('extra'),
            })
        return out
