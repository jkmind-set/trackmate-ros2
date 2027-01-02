"""Regression tests for TrackMate HTTP bridge concurrency, error framing, and idempotency."""
from __future__ import annotations

import ast
import concurrent.futures
import http.client
import json
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler
from pathlib import Path

from slam.api_auth import ApiAuthPolicy, extract_token_from_headers
from slam.http_server_utils import (
    DEFAULT_CAMERA_TOPIC,
    DEFAULT_REQUEST_QUEUE_SIZE,
    IdempotencyCache,
    TrackMateThreadingHTTPServer,
    parse_camera_quality,
    proxy_camera_snapshot,
    proxy_camera_stream,
    sanitize_camera_topic,
    serve_static_webapp,
    write_http_response,
)


def _start_test_server(handler_cls: type[BaseHTTPRequestHandler]):
    server = TrackMateThreadingHTTPServer(('127.0.0.1', 0), handler_cls)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, port


def test_server_class_hardened_settings():
    assert TrackMateThreadingHTTPServer.allow_reuse_address is True
    assert TrackMateThreadingHTTPServer.daemon_threads is True
    assert TrackMateThreadingHTTPServer.request_queue_size == DEFAULT_REQUEST_QUEUE_SIZE == 64


def test_concurrent_burst_http11_connection_close_zero_errors():
    class H(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 10.0

        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            body = json.dumps({'online': True, 'path': self.path}).encode('utf-8')
            write_http_response(self, 200, 'application/json', body)

    server, port = _start_test_server(H)
    try:
        def one(i: int):
            t0 = time.monotonic()
            c = http.client.HTTPConnection('127.0.0.1', port, timeout=3.0)
            try:
                c.request('GET', f'/api/status?i={i}')
                r = c.getresponse()
                data = r.read()
                return r.version, r.status, r.getheader('Connection'), len(data), (time.monotonic() - t0) * 1000.0
            finally:
                c.close()

        with concurrent.futures.ThreadPoolExecutor(max_workers=24) as ex:
            results = list(ex.map(one, range(72)))

        assert len(results) == 72
        assert all(ver == 11 for ver, *_ in results)
        assert all(code == 200 for _, code, *_ in results)
        assert all((conn or '').lower() == 'close' for _, _, conn, *_ in results)
        lats = sorted(dt for *_, dt in results)
        p95 = lats[int(len(lats) * 0.95)]
        assert p95 < 250.0, f'Expected p95 < 250 ms, got {p95:.1f} ms'
    finally:
        server.shutdown()
        server.server_close()


def test_slow_handler_does_not_block_status_or_stop():
    slow_entered = threading.Event()
    release_slow = threading.Event()

    class H(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 10.0

        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            if self.path == '/api/slow':
                slow_entered.set()
                release_slow.wait(timeout=1.0)
                write_http_response(self, 200, 'application/json', b'{"ok":true,"slow":true}')
            else:
                write_http_response(self, 200, 'application/json', b'{"online":true}')

        def do_POST(self):
            write_http_response(self, 200, 'application/json', b'{"ok":true,"stopped":true}')

    server, port = _start_test_server(H)
    try:
        def run_slow():
            c = http.client.HTTPConnection('127.0.0.1', port, timeout=3.0)
            c.request('GET', '/api/slow')
            r = c.getresponse()
            r.read()
            c.close()
            return r.status

        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as ex:
            slow_fut = ex.submit(run_slow)
            assert slow_entered.wait(timeout=1.0)

            t0 = time.monotonic()
            c1 = http.client.HTTPConnection('127.0.0.1', port, timeout=1.0)
            c1.request('GET', '/api/status')
            r1 = c1.getresponse()
            r1.read()
            c1.close()
            dt_status = (time.monotonic() - t0) * 1000.0

            t1 = time.monotonic()
            c2 = http.client.HTTPConnection('127.0.0.1', port, timeout=1.0)
            c2.request('POST', '/api/stop')
            r2 = c2.getresponse()
            r2.read()
            c2.close()
            dt_stop = (time.monotonic() - t1) * 1000.0

            release_slow.set()
            assert slow_fut.result(timeout=2.0) == 200
            assert r1.status == 200 and dt_status < 100.0
            assert r2.status == 200 and dt_stop < 100.0
    finally:
        release_slow.set()
        server.shutdown()
        server.server_close()


def test_unhandled_handler_exception_returns_clean_json_500_not_truncated_socket():
    class H(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 10.0

        def log_message(self, fmt, *args):
            return

        def do_POST(self):
            headers_sent = False
            try:
                raise AttributeError("simulated missing method")
            except Exception:
                if not headers_sent:
                    headers_sent = True
                    write_http_response(self, 500, 'application/json', b'{"ok":false,"error":"Internal server error"}')

    server, port = _start_test_server(H)
    try:
        c = http.client.HTTPConnection('127.0.0.1', port, timeout=2.0)
        c.request('POST', '/api/go/study')
        r = c.getresponse()
        body = json.loads(r.read().decode('utf-8'))
        c.close()
        assert r.status == 500
        assert (r.getheader('Connection') or '').lower() == 'close'
        assert body == {'ok': False, 'error': 'Internal server error'}
    finally:
        server.shutdown()
        server.server_close()


def test_idempotency_cache_deduplicates_go_202_and_never_caches_409_503():
    now = [100.0]
    cache = IdempotencyCache(ttl_sec=30.0, max_entries=8, clock=lambda: now[0])
    policy = ApiAuthPolicy(master_token='master-key', guest_token='guest-key')
    state = {'dispatches': 0, 'charging': False, 'nav_up': True}

    def handle_go(room: str, idem_key: str | None, role: str):
        scope = f'{role}:go:{room}'
        cached = cache.get(scope, idem_key)
        if cached is not None:
            return cached
        if state['charging']:
            resp = (409, {'ok': False, 'blocked_reason': 'charging'})
            cache.put(scope, idem_key, resp[0], resp[1])
            return resp
        if not state['nav_up']:
            resp = (503, {'ok': False, 'error': 'Nav2 down'})
            cache.put(scope, idem_key, resp[0], resp[1])
            return resp
        state['dispatches'] += 1
        resp = (202, {'ok': True, 'room': room, 'message': 'Heading to Study', 'seq': state['dispatches']})
        cache.put(scope, idem_key, resp[0], resp[1])
        return resp

    class H(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 10.0

        def log_message(self, fmt, *args):
            return

        def do_POST(self):
            path = urllib.parse.urlparse(self.path).path.rstrip('/')
            provided = extract_token_from_headers(
                authorization=self.headers.get('Authorization', ''),
                x_trackmate_token=self.headers.get('X-TrackMate-Token', ''),
            )
            dec = policy.authorize_post(path, provided)
            if not dec.allowed:
                write_http_response(
                    self, dec.status_code, 'application/json',
                    json.dumps({'ok': False, 'error': dec.error}).encode('utf-8'),
                )
                return
            room = path[len('/api/go/'):]
            idem = (self.headers.get('Idempotency-Key') or '').strip() or None
            code, payload = handle_go(room, idem, dec.role)
            write_http_response(self, code, 'application/json', json.dumps(payload).encode('utf-8'))

    server, port = _start_test_server(H)
    try:
        def post_go(token: str, idem: str | None = None):
            headers = {'Authorization': f'Bearer {token}'} if token else {}
            if idem is not None:
                headers['Idempotency-Key'] = idem
            c = http.client.HTTPConnection('127.0.0.1', port, timeout=2.0)
            c.request('POST', '/api/go/study', headers=headers)
            r = c.getresponse()
            data = json.loads(r.read().decode('utf-8'))
            c.close()
            return r.status, data

        # Auth still enforced before idempotency lookup
        c0, _ = post_go('', 'k1')
        assert c0 == 401
        cg, _ = post_go('guest-key', 'k1')
        assert cg == 403

        # Duplicate key returns cached 202 with zero extra dispatches
        c1, p1 = post_go('master-key', 'k1')
        assert c1 == 202 and p1['seq'] == 1 and state['dispatches'] == 1
        assert 'deduplicated' not in p1

        c2, p2 = post_go('master-key', 'k1')
        assert c2 == 202 and p2['seq'] == 1 and p2['deduplicated'] is True
        assert state['dispatches'] == 1

        # New key dispatches again
        c3, p3 = post_go('master-key', 'k2')
        assert c3 == 202 and p3['seq'] == 2 and state['dispatches'] == 2

        # TTL expiry allows re-dispatch on old key
        now[0] += 31.0
        c4, p4 = post_go('master-key', 'k1')
        assert c4 == 202 and p4['seq'] == 3 and state['dispatches'] == 3

        # 409 charging & 503 Nav2 are NEVER cached
        state['charging'] = True
        cc1, _ = post_go('master-key', 'k-chg')
        assert cc1 == 409
        state['charging'] = False
        cc2, pc2 = post_go('master-key', 'k-chg')
        assert cc2 == 202 and pc2['seq'] == 4 and 'deduplicated' not in pc2

        state['nav_up'] = False
        cs1, _ = post_go('master-key', 'k-503')
        assert cs1 == 503
        state['nav_up'] = True
        cs2, ps2 = post_go('master-key', 'k-503')
        assert cs2 == 202 and ps2['seq'] == 5 and 'deduplicated' not in ps2
    finally:
        server.shutdown()
        server.server_close()


def test_get_status_payload_reads_system_metrics_outside_lock():
    api_py = Path(__file__).resolve().parents[1] / 'slam' / 'trackmate_api.py'
    tree = ast.parse(api_py.read_text(encoding='utf-8'))

    fn = None
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == 'get_status_payload':
            fn = node
            break
    assert fn is not None

    def contains_read_system_metrics(stmt: ast.stmt) -> bool:
        for child in ast.walk(stmt):
            if isinstance(child, ast.Call) and isinstance(child.func, ast.Name) and child.func.id == 'read_system_metrics':
                return True
        return False

    called_in_fn = any(contains_read_system_metrics(s) for s in fn.body)
    assert called_in_fn is True
    for stmt in fn.body:
        if isinstance(stmt, ast.With):
            assert not any(contains_read_system_metrics(inner) for inner in stmt.body), (
                'read_system_metrics() must NOT be called inside with self._lock:'
            )


def test_sanitize_camera_topic_and_quality():
    assert sanitize_camera_topic(None) == DEFAULT_CAMERA_TOPIC
    assert sanitize_camera_topic('') == DEFAULT_CAMERA_TOPIC
    assert sanitize_camera_topic('/ascamera/camera_publisher/rgb0/image') == '/ascamera/camera_publisher/rgb0/image'
    assert sanitize_camera_topic('/a/../b') is None
    assert sanitize_camera_topic('/a?token=1') is None
    assert sanitize_camera_topic('/a&b=2') is None
    assert sanitize_camera_topic('no_leading_slash') is None
    assert sanitize_camera_topic('/bad space') is None
    assert parse_camera_quality(None) == 70
    assert parse_camera_quality('5') == 10
    assert parse_camera_quality('120') == 95
    assert parse_camera_quality('not-a-number', default=65) == 65


def test_camera_proxy_snapshot_and_stream_auth_and_limits():
    upstream_closed = threading.Event()
    jpeg_bytes = b'\xff\xd8\xff\xe0' + b'X' * 64 + b'\xff\xd9'

    class MockUpstream(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            if self.path.startswith('/snapshot?topic='):
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(jpeg_bytes)))
                self.send_header('Connection', 'close')
                self.end_headers()
                self.wfile.write(jpeg_bytes)
                self.wfile.flush()
            elif self.path.startswith('/stream?topic='):
                self.close_connection = True
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace;boundary=boundarydonotcross')
                self.send_header('Connection', 'close')
                self.end_headers()
                self.wfile.flush()
                frame = (
                    b'--boundarydonotcross\r\nContent-Type: image/jpeg\r\n'
                    b'Content-Length: ' + str(len(jpeg_bytes)).encode('ascii') + b'\r\n\r\n'
                    + jpeg_bytes + b'\r\n'
                )
                try:
                    for _ in range(5):
                        self.wfile.write(frame)
                        self.wfile.flush()
                        time.sleep(0.02)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    upstream_closed.set()

    upstream_srv, upstream_port = _start_test_server(MockUpstream)
    policy = ApiAuthPolicy(master_token='master-key', guest_token='guest-key')
    stream_sem = threading.BoundedSemaphore(1)

    class ProxyHandler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 5.0

        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            parsed = urllib.parse.urlparse(self.path)
            query = urllib.parse.parse_qs(parsed.query)
            token = extract_token_from_headers(
                authorization=self.headers.get('Authorization', ''),
                x_trackmate_token=self.headers.get('X-TrackMate-Token', ''),
            )
            dec = policy.authorize_master(token)
            if not dec.allowed:
                body = json.dumps({'ok': False, 'error': dec.error}).encode('utf-8')
                write_http_response(self, dec.status_code, 'application/json', body, cache_control='no-store')
                return
            topic = sanitize_camera_topic((query.get('topic') or [None])[0])
            if topic is None:
                write_http_response(self, 400, 'application/json', b'{"ok":false,"error":"Invalid camera topic"}')
                return
            if parsed.path == '/api/camera/snapshot':
                proxy_camera_snapshot(self, topic=topic, upstream_port=upstream_port)
            elif parsed.path == '/api/camera/stream':
                proxy_camera_stream(
                    self,
                    topic=topic,
                    quality=parse_camera_quality((query.get('quality') or [None])[0]),
                    upstream_port=upstream_port,
                    stream_semaphore=stream_sem,
                )

    proxy_srv, proxy_port = _start_test_server(ProxyHandler)
    try:
        def get_raw(path: str, token: str | None = None):
            c = http.client.HTTPConnection('127.0.0.1', proxy_port, timeout=3.0)
            hdrs = {'Authorization': f'Bearer {token}'} if token else {}
            c.request('GET', path, headers=hdrs)
            r = c.getresponse()
            data = r.read()
            headers = {k.lower(): v for k, v in r.getheaders()}
            c.close()
            return r.status, headers, data

        # Snapshot auth checks
        assert get_raw('/api/camera/snapshot')[0] == 401
        assert get_raw('/api/camera/snapshot', 'guest-key')[0] == 403
        st, hdrs, body = get_raw('/api/camera/snapshot', 'master-key')
        assert st == 200
        assert hdrs['content-type'] == 'image/jpeg'
        assert hdrs['access-control-allow-origin'] == '*'
        assert hdrs['cache-control'] == 'no-store'
        assert body == jpeg_bytes

        # Invalid topic rejected
        assert get_raw('/api/camera/snapshot?topic=/a/../b', 'master-key')[0] == 400

        # Stream works and closes upstream cleanly
        st_s, hdrs_s, body_s = get_raw('/api/camera/stream', 'master-key')
        assert st_s == 200
        assert 'multipart/x-mixed-replace' in hdrs_s['content-type']
        assert hdrs_s['access-control-allow-origin'] == '*'
        assert body_s.count(b'--boundarydonotcross') == 5
        assert upstream_closed.wait(timeout=1.0)

        # Semaphore exhausted -> 503
        assert stream_sem.acquire(blocking=False) is True
        try:
            assert get_raw('/api/camera/stream', 'master-key')[0] == 503
        finally:
            stream_sem.release()
    finally:
        proxy_srv.shutdown()
        proxy_srv.server_close()
        upstream_srv.shutdown()
        upstream_srv.server_close()


def test_serve_static_webapp_mime_cache_and_traversal(tmp_path: Path):
    web_root = tmp_path / 'webapp'
    web_root.mkdir()
    (web_root / 'index.html').write_text('<!doctype html><title>TrackMate</title>', encoding='utf-8')
    (web_root / 'main.dart.js').write_text('console.log("ok");', encoding='utf-8')
    outside_secret = tmp_path / 'secret.txt'
    outside_secret.write_text('DO_NOT_SERVE', encoding='utf-8')
    (web_root / 'escape.txt').symlink_to(outside_secret)

    class StaticHandler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path.rstrip('/')
            if (
                path != '/api'
                and not path.startswith('/api/')
                and serve_static_webapp(self, str(web_root), parsed.path)
            ):
                return
            write_http_response(
                self,
                404,
                'application/json',
                json.dumps({'ok': False, 'error': f'Not found: {path}'}).encode('utf-8'),
            )

    srv, port = _start_test_server(StaticHandler)
    try:
        def fetch(req_path: str):
            c = http.client.HTTPConnection('127.0.0.1', port, timeout=3.0)
            c.request('GET', req_path)
            r = c.getresponse()
            data = r.read()
            hdrs = {k.lower(): v for k, v in r.getheaders()}
            c.close()
            return r.status, hdrs, data

        st, hdrs, body = fetch('/')
        assert st == 200
        assert 'text/html' in hdrs['content-type']
        assert hdrs['cache-control'] == 'no-cache'
        assert b'<title>TrackMate</title>' in body

        st, hdrs, body = fetch('/main.dart.js')
        assert st == 200
        assert hdrs['content-type'] == 'application/javascript'
        assert hdrs['cache-control'] == 'public, max-age=3600'
        assert b'console.log' in body

        # Traversal & symlink escape MUST be rejected with 404 JSON
        for bad_path in ('/../secret.txt', '/%2e%2e/secret.txt', '/escape.txt', '/api/nope'):
            st, hdrs, body = fetch(bad_path)
            assert st == 404, f'Expected 404 for {bad_path}, got {st}'
            assert 'application/json' in hdrs['content-type']
            assert b'DO_NOT_SERVE' not in body
    finally:
        srv.shutdown()
        srv.server_close()
