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
import http.client
import json
import mimetypes
import os
import re
import socket
import threading
import time
import urllib.parse
from http.server import ThreadingHTTPServer
from typing import Any, Callable

DEFAULT_REQUEST_QUEUE_SIZE = 64
DEFAULT_IDEMPOTENCY_TTL_SEC = 30.0
DEFAULT_IDEMPOTENCY_MAX_ENTRIES = 256
MAX_IDEMPOTENCY_KEY_LEN = 128
DEFAULT_CAMERA_TOPIC = '/ascamera/camera_publisher/rgb0/image'
DEFAULT_CAMERA_UPSTREAM_HOST = '127.0.0.1'
DEFAULT_CAMERA_UPSTREAM_PORT = 8080
MAX_CONCURRENT_CAMERA_STREAMS = 4
DEFAULT_WEB_APP_DIR = '/home/ubuntu/.trackmate_webapp'
_CAMERA_TOPIC_RE = re.compile(r'^/[A-Za-z0-9_/-]+$')
_NO_CACHE_WEB_FILES = frozenset({
    'index.html',
    'flutter_bootstrap.js',
    'flutter_service_worker.js',
    'version.json',
})
_EXTRA_MIME_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.js': 'application/javascript',
    '.mjs': 'application/javascript',
    '.json': 'application/json',
    '.css': 'text/css; charset=utf-8',
    '.png': 'image/png',
    '.jpg': 'image/jpeg',
    '.jpeg': 'image/jpeg',
    '.svg': 'image/svg+xml',
    '.ico': 'image/x-icon',
    '.wasm': 'application/wasm',
    '.otf': 'font/otf',
    '.ttf': 'font/ttf',
    '.woff': 'font/woff',
    '.woff2': 'font/woff2',
}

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


def sanitize_camera_topic(raw: str | None) -> str | None:
    """Validate a ROS image topic name for local web_video_server proxying."""
    if raw is None:
        return DEFAULT_CAMERA_TOPIC
    topic = str(raw).strip()
    if not topic:
        return DEFAULT_CAMERA_TOPIC
    if len(topic) > 160 or '..' in topic or not _CAMERA_TOPIC_RE.match(topic):
        return None
    return topic


def parse_camera_quality(raw: str | None, default: int = 70) -> int:
    """Parse MJPEG quality clamped to [10, 95]."""
    if raw is None:
        return default
    try:
        val = int(str(raw).strip())
    except ValueError:
        return default
    return max(10, min(95, val))


def _write_json_error(handler: Any, code: int, message: str) -> int:
    body = json.dumps({'ok': False, 'error': message}).encode('utf-8')
    write_http_response(handler, code, 'application/json', body, cache_control='no-store')
    return code


def proxy_camera_snapshot(
    handler: Any,
    *,
    topic: str,
    upstream_host: str = DEFAULT_CAMERA_UPSTREAM_HOST,
    upstream_port: int = DEFAULT_CAMERA_UPSTREAM_PORT,
    timeout: float = 4.0,
) -> int:
    """Proxy a single JPEG snapshot from loopback web_video_server to an authenticated caller."""
    conn: http.client.HTTPConnection | None = None
    try:
        conn = http.client.HTTPConnection(upstream_host, upstream_port, timeout=timeout)
        conn.request('GET', f'/snapshot?topic={topic}')
        resp = conn.getresponse()
        body = resp.read()
        if resp.status != 200 or not body:
            return _write_json_error(handler, 502, f'Camera upstream HTTP {resp.status}')
        content_type = resp.getheader('Content-Type') or 'image/jpeg'
        write_http_response(handler, 200, content_type, body, cache_control='no-store')
        return 200
    except (TimeoutError, socket.timeout):
        return _write_json_error(handler, 504, 'Camera snapshot timed out')
    except (OSError, http.client.HTTPException):
        return _write_json_error(handler, 502, 'Camera upstream unavailable')
    finally:
        if conn is not None:
            try:
                conn.close()
            except OSError:
                pass


def proxy_camera_stream(
    handler: Any,
    *,
    topic: str,
    quality: int = 70,
    upstream_host: str = DEFAULT_CAMERA_UPSTREAM_HOST,
    upstream_port: int = DEFAULT_CAMERA_UPSTREAM_PORT,
    timeout: float = 5.0,
    stream_semaphore: threading.Semaphore | None = None,
    chunk_size: int = 16384,
) -> int:
    """Proxy an MJPEG stream from loopback web_video_server with immediate chunk flushing."""
    acquired = False
    if stream_semaphore is not None:
        acquired = stream_semaphore.acquire(blocking=False)
        if not acquired:
            return _write_json_error(handler, 503, 'Too many concurrent camera streams')

    conn: http.client.HTTPConnection | None = None
    headers_sent = False
    try:
        conn = http.client.HTTPConnection(upstream_host, upstream_port, timeout=timeout)
        conn.request('GET', f'/stream?topic={topic}&type=mjpeg&quality={quality}')
        resp = conn.getresponse()
        if resp.status != 200:
            return _write_json_error(handler, 502, f'Camera upstream HTTP {resp.status}')

        content_type = (
            resp.getheader('Content-Type')
            or 'multipart/x-mixed-replace;boundary=boundarydonotcross'
        )
        handler.close_connection = True
        handler.send_response(200)
        handler.send_header('Content-Type', content_type)
        handler.send_header('Connection', 'close')
        handler.send_header('Access-Control-Allow-Origin', '*')
        handler.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
        handler.send_header('X-Accel-Buffering', 'no')
        handler.end_headers()
        handler.wfile.flush()
        headers_sent = True

        while True:
            chunk = resp.read1(chunk_size) if hasattr(resp, 'read1') else resp.read(chunk_size)
            if not chunk:
                break
            handler.wfile.write(chunk)
            handler.wfile.flush()
        return 200
    except _CLIENT_DISCONNECT_ERRORS:
        if not headers_sent:
            return _write_json_error(handler, 502, 'Camera upstream unavailable')
        return 200
    except http.client.HTTPException:
        if not headers_sent:
            return _write_json_error(handler, 502, 'Camera upstream unavailable')
        return 200
    finally:
        if conn is not None:
            try:
                conn.close()
            except OSError:
                pass
        if acquired and stream_semaphore is not None:
            stream_semaphore.release()


def serve_static_webapp(handler: Any, web_root: str, request_path: str) -> bool:
    """Serve a traversal-safe static file from `web_root` for non-`/api/*` GET requests."""
    if not web_root or not os.path.isdir(web_root):
        return False
    decoded = urllib.parse.unquote(request_path or '/')
    if '\x00' in decoded or decoded == '/api' or decoded.startswith('/api/'):
        return False
    rel = decoded.lstrip('/')
    if not rel:
        rel = 'index.html'
    parts = [p for p in rel.split('/') if p]
    if any(p == '..' for p in parts):
        return False
    if parts and parts[0] == 'api':
        return False

    real_root = os.path.realpath(web_root)
    target = os.path.realpath(os.path.join(real_root, *parts))
    if target != real_root and not target.startswith(real_root + os.sep):
        return False
    if os.path.isdir(target):
        target = os.path.realpath(os.path.join(target, 'index.html'))
        if target != real_root and not target.startswith(real_root + os.sep):
            return False
    if not os.path.isfile(target):
        return False

    try:
        with open(target, 'rb') as fh:
            data = fh.read()
    except OSError:
        return False

    ext = os.path.splitext(target)[1].lower()
    mime = _EXTRA_MIME_TYPES.get(ext)
    if mime is None:
        guessed, _ = mimetypes.guess_type(target)
        mime = guessed or 'application/octet-stream'
    cache_control = (
        'no-cache'
        if os.path.basename(target) in _NO_CACHE_WEB_FILES
        else 'public, max-age=3600'
    )
    handler._headers_sent = True
    write_http_response(handler, 200, mime, data, cache_control=cache_control)
    return True
