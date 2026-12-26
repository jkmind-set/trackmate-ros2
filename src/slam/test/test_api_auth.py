"""Unit tests for fail-closed POST auth and master/guest token roles."""

import tempfile
from pathlib import Path

from slam.api_auth import (
    ApiAuthPolicy,
    extract_token_from_headers,
    is_guest_allowed_post,
    load_token_file,
)


def test_no_token_configured_fails_closed_403():
    policy = ApiAuthPolicy(master_token='', guest_token='')
    assert not policy.has_any_token
    for path in ('/api/go/kitchen', '/api/stop', '/api/unplug', '/api/localize', '/api/pose/study', '/api/show/rainbow'):
        dec = policy.authorize_post(path, '')
        assert not dec.allowed
        assert dec.status_code == 403
        dec_with_tok = policy.authorize_post(path, 'anything')
        assert not dec_with_tok.allowed
        assert dec_with_tok.status_code == 403


def test_master_token_authorizes_all_post_endpoints():
    policy = ApiAuthPolicy(master_token='master-secret', guest_token='guest-secret')
    for path in (
        '/api/go/kitchen',
        '/api/stop',
        '/api/unplug',
        '/api/localize',
        '/api/pose/study',
        '/api/explore/start',
        '/api/explore/stop',
        '/api/show/rainbow',
        '/api/show/stop',
    ):
        dec = policy.authorize_post(path, 'master-secret')
        assert dec.allowed
        assert dec.status_code == 200
        assert dec.role == 'master'


def test_wrong_or_missing_token_returns_401():
    policy = ApiAuthPolicy(master_token='master-secret', guest_token='guest-secret')
    for provided in ('', 'wrong-token', 'master-secret-extra'):
        dec = policy.authorize_post('/api/go/kitchen', provided)
        assert not dec.allowed
        assert dec.status_code == 401


def test_guest_token_allowed_only_on_safe_show_posts():
    policy = ApiAuthPolicy(master_token='master-secret', guest_token='guest-secret')
    for safe_path in ('/api/show/rainbow', '/api/show/police', '/api/show/stop'):
        dec = policy.authorize_post(safe_path, 'guest-secret')
        assert dec.allowed
        assert dec.status_code == 200
        assert dec.role == 'guest'

    for blocked_path in (
        '/api/go/kitchen',
        '/api/go/study',
        '/api/stop',
        '/api/unplug',
        '/api/localize',
        '/api/pose/study',
        '/api/explore/start',
        '/api/explore/stop',
    ):
        dec = policy.authorize_post(blocked_path, 'guest-secret')
        assert not dec.allowed
        assert dec.status_code == 403
        assert dec.role == 'guest'


def test_header_extraction_and_separate_token_files():
    assert extract_token_from_headers(authorization='Bearer abc123') == 'abc123'
    assert extract_token_from_headers(x_trackmate_token='xyz789') == 'xyz789'
    assert is_guest_allowed_post('/api/show/christmas')
    assert not is_guest_allowed_post('/api/show/')
    assert not is_guest_allowed_post('/api/go/kitchen')

    with tempfile.TemporaryDirectory() as td:
        master_file = Path(td) / 'master_token'
        guest_file = Path(td) / 'guest_token'
        master_file.write_text('m-tok\n', encoding='utf-8')
        guest_file.write_text('g-tok\n', encoding='utf-8')
        assert load_token_file(str(master_file)) == 'm-tok'
        assert load_token_file(str(guest_file)) == 'g-tok'
        assert load_token_file(str(Path(td) / 'nonexistent')) == ''
