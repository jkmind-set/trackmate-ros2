"""Stdlib-only HTTP server reliability helpers for TrackMate's companion API.

Provides:
  - TrackMateThreadingHTTPServer: daemon threads, address reuse, listen(64) backlog
    so concurrent status/camera/joystick/command bursts never hit SYN drops.
  - IdempotencyCache: bounded thread-safe TTL cache for safe 2xx POST deduplication
    (e.g. retrying POST /api/go/<room> after a transient pre-header connection drop).
  - write_http_response: always sets Content-Length + Connection: close, flushes,
    and swallows client disconnects cleanly without propagating broken-pipe tracebacks.
"""
from __future__ import annotations

import copy
import threading
import time
from http.server import ThreadingHTTPServer
from typing import Any, Callable

DEFAULT_REQUEST_QUEUE_SIZE = 64
DEFAULT_IDEMPOTENCY_TTL_SEC = 30.0
DEFAULT_IDEMPOTENCY_MAX_ENTRIES = 256
MAX_IDEMPOTENCY_KEY_LEN = 128

_CLIENT_DISCONNECT_ERRORS = (
    BrokenPipeError,
    ConnectionResetError,
    ConnectionAbortedError,
    TimeoutError,
    OSError,
)


class TrackMateThreadingHTTPServer(ThreadingHTTPServer):
    """Hardened ThreadingHTTPServer avoiding listen(5) drops and hung shutdowns."""

    allow_reuse_address = True
    daemon_threads = True
    request_queue_size = DEFAULT_REQUEST_QUEUE_SIZE


class IdempotencyCache:
    """Thread-safe TTL cache deduplicating retried 2xx POST requests."""

    def __init__(
        self,
        *,
        ttl_sec: float = DEFAULT_IDEMPOTENCY_TTL_SEC,
        max_entries: int = DEFAULT_IDEMPOTENCY_MAX_ENTRIES,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._ttl_sec = max(0.0, float(ttl_sec))
        self._max_entries = max(1, int(max_entries))
        self._clock = clock
        self._lock = threading.Lock()
        self._entries: dict[tuple[str, str], tuple[float, int, dict[str, Any]]] = {}

    @staticmethod
    def _clean_key(key: str | None) -> str | None:
        if key is None:
            return None
        cleaned = str(key).strip()
        if not cleaned or len(cleaned) > MAX_IDEMPOTENCY_KEY_LEN:
            return None
        return cleaned

    def _prune_locked(self, now: float) -> None:
        if self._ttl_sec <= 0.0:
            self._entries.clear()
            return
        expired = [k for k, (ts, _code, _payload) in self._entries.items() if (now - ts) > self._ttl_sec]
        for k in expired:
            self._entries.pop(k, None)
        while len(self._entries) > self._max_entries:
            oldest_key = min(self._entries.items(), key=lambda item: item[1][0])[0]
            self._entries.pop(oldest_key, None)

    def get(self, scope: str, key: str | None) -> tuple[int, dict[str, Any]] | None:
        cleaned = self._clean_key(key)
        if cleaned is None:
            return None
        now = self._clock()
        with self._lock:
            self._prune_locked(now)
            item = self._entries.get((scope, cleaned))
            if item is None:
                return None
            _ts, status_code, payload = item
            out = copy.deepcopy(payload)
            out['deduplicated'] = True
            return status_code, out

    def put(self, scope: str, key: str | None, status_code: int, payload: dict[str, Any]) -> None:
        if not (200 <= int(status_code) < 300):
            return
        cleaned = self._clean_key(key)
        if cleaned is None:
            return
        now = self._clock()
        with self._lock:
            self._prune_locked(now)
            self._entries[(scope, cleaned)] = (now, int(status_code), copy.deepcopy(payload))
            self._prune_locked(now)


def write_http_response(
    handler: Any,
    code: int,
    content_type: str,
    body: bytes,
    *,
    cache_control: str = 'no-store',
) -> bool:
    """Write a complete HTTP response with Content-Length, Connection: close, and flush.

    Returns True if written cleanly, False if the client disconnected early.
    """
    try:
        handler.send_response(code)
        handler.send_header('Content-Type', content_type)
        handler.send_header('Content-Length', str(len(body)))
        handler.send_header('Connection', 'close')
        handler.send_header('Access-Control-Allow-Origin', '*')
        handler.send_header('Cache-Control', cache_control)
        handler.end_headers()
        if body:
            handler.wfile.write(body)
        handler.wfile.flush()
        return True
    except _CLIENT_DISCONNECT_ERRORS:
        return False
