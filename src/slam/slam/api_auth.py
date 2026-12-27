"""Fail-closed POST authentication and role-based access control for trackmate_api.

Roles:
  - master: authorized for all POST endpoints (navigation, E-STOP, unplug
    confirmation, localization, exploration, shows). Backward-compatible with
    the existing `/home/ubuntu/.trackmate_api_token` file and
    `TRACKMATE_API_TOKEN`.
  - guest: read-only GET (unauthenticated) + explicitly safe POST endpoints
    only (lights-only show triggers under `/api/show/`). Rejected with 403 on
    all navigation, driving, unplug-confirm, localization, and explore POSTs.
  - unconfigured (no master and no guest token): fail-closed — all POST
    endpoints return 403 Forbidden.
"""

from __future__ import annotations

import hmac
import os
from dataclasses import dataclass

DEFAULT_TOKEN_FILE = '/home/ubuntu/.trackmate_api_token'
DEFAULT_GUEST_TOKEN_FILE = '/home/ubuntu/.trackmate_guest_token'

GUEST_ALLOWED_POST_PREFIXES = (
    '/api/show/',
)

SAFE_GUEST_SHOWS = frozenset({
    'christmas',
    'birthday',
    'police',
    'radar',
    'fireworks',
    'redlight',
    'rainbow',
    'disco',
    'breathing',
    'morse',
    'off',
    'stop',
})


def load_token_file(path: str) -> str:
    """Read a trimmed token from `path`, returning '' if missing or unreadable."""
    cleaned = (path or '').strip()
    if not cleaned or not os.path.isfile(cleaned):
        return ''
    with open(cleaned, 'r', encoding='utf-8') as f:
        return f.read().strip()


def extract_token_from_headers(authorization: str = '', x_trackmate_token: str = '') -> str:
    """Extract token from Authorization: Bearer <tok> or X-TrackMate-Token."""
    auth = (authorization or '').strip()
    if auth.lower().startswith('bearer '):
        return auth[7:].strip()
    return (x_trackmate_token or '').strip()


def is_guest_allowed_post(path: str) -> bool:
    """Return True only for explicitly safe lights-only guest POST paths."""
    norm = (path or '').rstrip('/')
    for prefix in GUEST_ALLOWED_POST_PREFIXES:
        if norm.startswith(prefix) and len(norm) > len(prefix):
            return True
    return False


@dataclass(frozen=True)
class AuthDecision:
    allowed: bool
    status_code: int
    role: str
    error: str = ''


class ApiAuthPolicy:
    """Evaluates POST requests fail-closed with master/guest role separation."""

    def __init__(self, master_token: str = '', guest_token: str = '') -> None:
        self.master_token = (master_token or '').strip()
        self.guest_token = (guest_token or '').strip()

    @property
    def has_master(self) -> bool:
        return bool(self.master_token)

    @property
    def has_guest(self) -> bool:
        return bool(self.guest_token)

    @property
    def has_any_token(self) -> bool:
        return self.has_master or self.has_guest

    def authorize_post(self, path: str, provided_token: str) -> AuthDecision:
        if not self.has_any_token:
            return AuthDecision(
                allowed=False,
                status_code=403,
                role='',
                error='POST endpoints disabled: no API token configured',
            )

        token = (provided_token or '').strip()
        if not token:
            return AuthDecision(
                allowed=False,
                status_code=401,
                role='',
                error='Unauthorized',
            )

        if self.has_master and hmac.compare_digest(token, self.master_token):
            return AuthDecision(allowed=True, status_code=200, role='master')

        if self.has_guest and hmac.compare_digest(token, self.guest_token):
            if is_guest_allowed_post(path):
                return AuthDecision(allowed=True, status_code=200, role='guest')
            return AuthDecision(
                allowed=False,
                status_code=403,
                role='guest',
                error='Forbidden: master token required for this endpoint',
            )

        return AuthDecision(
            allowed=False,
            status_code=401,
            role='',
            error='Unauthorized',
        )

    def authorize_master(self, provided_token: str) -> AuthDecision:
        """Fail-closed master-only check (used for sensitive GET endpoints like /api/memory/*)."""
        if not self.has_master:
            return AuthDecision(
                allowed=False,
                status_code=403,
                role='',
                error='Endpoint disabled: no master API token configured',
            )
        token = (provided_token or '').strip()
        if not token:
            return AuthDecision(
                allowed=False,
                status_code=401,
                role='',
                error='Unauthorized',
            )
        if hmac.compare_digest(token, self.master_token):
            return AuthDecision(allowed=True, status_code=200, role='master')
        if self.has_guest and hmac.compare_digest(token, self.guest_token):
            return AuthDecision(
                allowed=False,
                status_code=403,
                role='guest',
                error='Forbidden: master token required for this endpoint',
            )
        return AuthDecision(
            allowed=False,
            status_code=401,
            role='',
            error='Unauthorized',
        )
