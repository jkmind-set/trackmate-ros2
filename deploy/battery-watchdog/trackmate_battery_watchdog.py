#!/usr/bin/env python3
"""Host-side low-battery auto-shutdown watchdog for TrackMate (Raspberry Pi 5).

Polls TrackMate's local bridge (`GET http://127.0.0.1:8090/api/status`) and
performs a safe, clean shutdown when the 2S Li-ion pack stays critically low
while unplugged:

  - Boot grace period (default 120 s): never shuts down immediately after boot
    so you can always power on briefly to recover logs or plug in the charger.
  - Warn threshold (default 20%): logs a clear low-battery warning once per drop.
  - Shutdown threshold (default <= 15% sustained for 60 s continuously):
      * Requires `charging == False`, `battery_stale == False`, and valid `battery_pct`.
      * Any reading above threshold, charging=True, stale, or unreachable bridge
        resets the low-battery timer (ignores transient motor-load voltage sag).
      * If TrackMate is moving / navigating, sends authenticated POST /api/stop
        first and waits for standstill (up to 10 s) before ROS teardown.
      * Runs self-safe ROS 2 teardown inside the MentorPi container, then calls
        `sudo -n /usr/sbin/shutdown -h now`.

Stdlib only (zero pip dependencies). Never logs auth tokens.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any, Callable

DEFAULT_BRIDGE_URL = 'http://127.0.0.1:8090'
DEFAULT_BRIDGE_TOKEN_FILE = '/etc/trackmate/bridge_token'
DEFAULT_CONTAINER = 'MentorPi'
DEFAULT_SHUTDOWN_CMD = ('sudo', '-n', '/usr/sbin/shutdown', '-h', 'now')
DEFAULT_ALSA_DEVICE = 'plughw:2,0'
DEFAULT_TTS_VOICE = 'en-gb'
DEFAULT_TTS_SPEED = 150
MAX_SPEAK_RETRIES = 6

# Self-safe ROS 2 teardown inside the MentorPi container (avoids Hiwonder's
# factory self-killing `.stop_ros.sh` one-liner).
SELF_SAFE_ROS_STOP_PY = (
    'import glob, os, signal, time\n'
    'me = {1, os.getpid(), os.getppid()}\n'
    'pids = []\n'
    'for p in os.listdir("/proc"):\n'
    '    if not p.isdigit() or int(p) in me:\n'
    '        continue\n'
    '    try:\n'
    '        c = open(f"/proc/{p}/cmdline", "rb").read().decode("utf-8", "ignore")\n'
    '    except OSError:\n'
    '        continue\n'
    '    if any(k in c for k in ("/opt/ros/", "/home/ubuntu/ros2_ws/", "/home/ubuntu/third_party_ros2/"))'
    ' and "ros2-daemon" not in c and "/ros_robot_controller/button" not in c:\n'
    '        pids.append(int(p))\n'
    'for sig, delay in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 0.5)):\n'
    '    alive = [p for p in pids if os.path.exists(f"/proc/{p}")]\n'
    '    for p in alive:\n'
    '        try:\n'
    '            os.kill(p, sig)\n'
    '        except OSError:\n'
    '            pass\n'
    '    if alive:\n'
    '        time.sleep(delay)\n'
    'for f in glob.glob("/dev/shm/fastrtps_*"):\n'
    '    try:\n'
    '        os.remove(f)\n'
    '    except OSError:\n'
    '        pass\n'
)

log = logging.getLogger('trackmate-battery-watchdog')
_DIRECT_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


@dataclass(frozen=True)
class WatchdogConfig:
    bridge_url: str = DEFAULT_BRIDGE_URL
    bridge_token_file: str = DEFAULT_BRIDGE_TOKEN_FILE
    container_name: str = DEFAULT_CONTAINER
    poll_interval_sec: float = 10.0
    warn_pct: int = 20
    warn2_pct: int = 17
    warn_reset_pct: int = 25
    shutdown_pct: int = 15
    sustain_sec: float = 60.0
    boot_grace_sec: float = 120.0
    standstill_timeout_sec: float = 10.0
    http_timeout_sec: float = 3.0
    speak_enabled: bool = True
    alsa_device: str = DEFAULT_ALSA_DEVICE
    tts_voice: str = DEFAULT_TTS_VOICE
    tts_speed: int = DEFAULT_TTS_SPEED
    dry_run: bool = False
    shutdown_cmd: tuple[str, ...] = DEFAULT_SHUTDOWN_CMD

    @classmethod
    def from_env(cls, dry_run: bool = False) -> 'WatchdogConfig':
        def _env_float(name: str, default: float) -> float:
            raw = os.environ.get(name, '').strip()
            return float(raw) if raw else default

        def _env_int(name: str, default: int) -> int:
            raw = os.environ.get(name, '').strip()
            return int(raw) if raw else default

        def _env_bool(name: str, default: bool) -> bool:
            raw = os.environ.get(name, '').strip().lower()
            if not raw:
                return default
            return raw in ('1', 'true', 'yes', 'on')

        return cls(
            bridge_url=os.environ.get('TRACKMATE_BRIDGE_URL', DEFAULT_BRIDGE_URL).strip().rstrip('/'),
            bridge_token_file=os.environ.get('TRACKMATE_BRIDGE_TOKEN_FILE', DEFAULT_BRIDGE_TOKEN_FILE).strip(),
            container_name=os.environ.get('TRACKMATE_CONTAINER', DEFAULT_CONTAINER).strip(),
            poll_interval_sec=max(1.0, _env_float('TRACKMATE_WATCHDOG_POLL_SEC', 10.0)),
            warn_pct=_env_int('TRACKMATE_WATCHDOG_WARN_PCT', 20),
            warn2_pct=_env_int('TRACKMATE_WATCHDOG_WARN2_PCT', 17),
            warn_reset_pct=_env_int('TRACKMATE_WATCHDOG_WARN_RESET_PCT', 25),
            shutdown_pct=_env_int('TRACKMATE_WATCHDOG_SHUTDOWN_PCT', 15),
            sustain_sec=max(5.0, _env_float('TRACKMATE_WATCHDOG_SUSTAIN_SEC', 60.0)),
            boot_grace_sec=max(0.0, _env_float('TRACKMATE_WATCHDOG_BOOT_GRACE_SEC', 120.0)),
            standstill_timeout_sec=max(1.0, _env_float('TRACKMATE_WATCHDOG_STANDSTILL_SEC', 10.0)),
            speak_enabled=_env_bool('TRACKMATE_WATCHDOG_SPEAK_ENABLED', True),
            alsa_device=os.environ.get('TRACKMATE_WATCHDOG_ALSA_DEVICE', DEFAULT_ALSA_DEVICE).strip() or DEFAULT_ALSA_DEVICE,
            tts_voice=os.environ.get('TRACKMATE_WATCHDOG_TTS_VOICE', DEFAULT_TTS_VOICE).strip() or DEFAULT_TTS_VOICE,
            tts_speed=max(90, min(260, _env_int('TRACKMATE_WATCHDOG_TTS_SPEED', DEFAULT_TTS_SPEED))),
            dry_run=dry_run or _env_bool('TRACKMATE_WATCHDOG_DRY_RUN', False),
        )


def load_token(token_file: str) -> str:
    """Read Bearer token from a 0600 file outside Git. Never log its value."""
    if token_file and os.path.isfile(token_file):
        try:
            with open(token_file, 'r', encoding='utf-8') as f:
                return f.read().strip()
        except OSError as exc:
            log.warning('Could not read bridge token file %s: %s', token_file, exc)
    return ''


def http_json(method: str, url: str, token: str = '', timeout: float = 3.0) -> tuple[int, dict[str, Any]]:
    headers = {'Accept': 'application/json'}
    data = None
    if method == 'POST':
        headers['Content-Type'] = 'application/json'
        data = b'{}'
        if token:
            headers['Authorization'] = f'Bearer {token}'
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with _DIRECT_OPENER.open(req, timeout=timeout) as resp:
            raw = resp.read().decode('utf-8', 'ignore')
            return resp.status, json.loads(raw) if raw else {}
    except urllib.error.HTTPError as exc:
        return exc.code, {}
    except Exception:
        return 0, {}


class BatteryWatchdog:
    """Deterministic low-battery monitor with boot grace, hysteresis, and safe shutdown."""

    def __init__(
        self,
        cfg: WatchdogConfig,
        *,
        clock: Callable[[], float] = time.monotonic,
        fetch_status: Callable[[], dict[str, Any] | None] | None = None,
        post_stop: Callable[[], bool] | None = None,
        run_cmd: Callable[[tuple[str, ...], float], tuple[int, str]] | None = None,
        speak_fn: Callable[[str], bool] | None = None,
    ) -> None:
        self.cfg = cfg
        self._clock = clock
        self._started_at = clock()
        self._low_since: float | None = None
        self._warned: bool = False
        self._warned_spoken: bool = False
        self._warned_retries: int = 0
        self._warn2_logged: bool = False
        self._warn2_spoken: bool = False
        self._warn2_retries: int = 0
        self._shutdown_triggered: bool = False
        self._fetch_status = fetch_status or self._default_fetch_status
        self._post_stop = post_stop or self._default_post_stop
        self._run_cmd = run_cmd or self._default_run_cmd
        self._speak_fn = speak_fn or self._default_speak

    def _default_speak(self, text: str) -> bool:
        """Synthesize offline speech via espeak-ng and play on TrackMate's speaker via aplay."""
        if not self.cfg.speak_enabled:
            return True
        if self.cfg.dry_run:
            log.info('[DRY-RUN] Would speak: %s', text)
            return True
        try:
            tts = subprocess.run(
                [
                    'espeak-ng',
                    '-v',
                    self.cfg.tts_voice,
                    '-s',
                    str(self.cfg.tts_speed),
                    '--stdout',
                    text,
                ],
                capture_output=True,
                timeout=8.0,
                check=False,
            )
            if tts.returncode != 0 or not tts.stdout:
                log.warning('espeak-ng failed (rc=%d)', tts.returncode)
                return False
            play = subprocess.run(
                ['aplay', '-q', '-D', self.cfg.alsa_device],
                input=tts.stdout,
                capture_output=True,
                timeout=10.0,
                check=False,
            )
            if play.returncode != 0:
                err = (play.stderr or b'').decode('utf-8', 'ignore').strip()
                log.warning('aplay busy/failed on %s (rc=%d%s)', self.cfg.alsa_device, play.returncode, f': {err}' if err else '')
                return False
            log.info('Spoke low-battery alert: "%s"', text)
            return True
        except FileNotFoundError as exc:
            log.warning('Offline TTS/audio binary unavailable: %s', exc)
            return False
        except Exception as exc:
            log.warning('Spoken alert failed: %s', exc)
            return False

    def _reset_warnings(self) -> None:
        self._warned = False
        self._warned_spoken = False
        self._warned_retries = 0
        self._warn2_logged = False
        self._warn2_spoken = False
        self._warn2_retries = 0

    @property
    def low_since(self) -> float | None:
        return self._low_since

    @property
    def shutdown_triggered(self) -> bool:
        return self._shutdown_triggered

    def _default_fetch_status(self) -> dict[str, Any] | None:
        code, data = http_json('GET', f'{self.cfg.bridge_url}/api/status', timeout=self.cfg.http_timeout_sec)
        return data if code == 200 and isinstance(data, dict) else None

    def _default_post_stop(self) -> bool:
        token = load_token(self.cfg.bridge_token_file)
        code, _ = http_json(
            'POST',
            f'{self.cfg.bridge_url}/api/stop',
            token=token,
            timeout=self.cfg.http_timeout_sec,
        )
        return 200 <= code < 300

    def _default_run_cmd(self, cmd: tuple[str, ...], timeout: float) -> tuple[int, str]:
        try:
            proc = subprocess.run(
                list(cmd),
                capture_output=True,
                text=True,
                timeout=timeout,
                check=False,
            )
            return proc.returncode, (proc.stderr or proc.stdout or '').strip()
        except Exception as exc:
            return -1, str(exc)

    def evaluate(self, status: dict[str, Any] | None) -> str:
        """Evaluate one /api/status sample and return action string:
        'skip_unreachable' | 'skip_stale' | 'skip_charging' | 'ok' |
        'warn' | 'counting' | 'boot_grace' | 'shutdown' | 'already_shutting_down'
        """
        if self._shutdown_triggered:
            return 'already_shutting_down'

        now = self._clock()
        if not status:
            if self._low_since is not None:
                log.info('Bridge unreachable — resetting low-battery shutdown timer')
            self._low_since = None
            return 'skip_unreachable'

        stale = bool(status.get('battery_stale', False))
        pct = status.get('battery_pct')
        mv = status.get('battery_mv')
        charging = bool(status.get('charging', False))

        if stale or pct is None or (mv is not None and mv <= 0):
            if self._low_since is not None:
                log.info('Battery reading stale/missing — resetting low-battery shutdown timer')
            self._low_since = None
            return 'skip_stale'

        pct_int = int(pct)
        if charging:
            if self._low_since is not None or self._warned or self._warn2_logged:
                log.info('Charger connected (%d%%, %smV) — resetting low-battery watchdog', pct_int, mv)
            self._low_since = None
            self._reset_warnings()
            return 'skip_charging'

        if pct_int >= self.cfg.warn_reset_pct:
            self._reset_warnings()

        if pct_int <= self.cfg.warn_pct:
            if not self._warned:
                self._warned = True
                log.warning(
                    'LOW BATTERY WARNING: %d%% (%s mV, unplugged). Auto-shutdown armed at <= %d%% sustained for %.0fs.',
                    pct_int,
                    mv,
                    self.cfg.shutdown_pct,
                    self.cfg.sustain_sec,
                )
            if not self._warned_spoken and self._warned_retries < MAX_SPEAK_RETRIES and pct_int > self.cfg.warn2_pct:
                if self._speak_fn(f'Battery low at {pct_int} percent. Please plug me in.'):
                    self._warned_spoken = True
                else:
                    self._warned_retries += 1

        if pct_int <= self.cfg.warn2_pct:
            if not self._warn2_logged:
                self._warn2_logged = True
                log.warning(
                    'LOW BATTERY REPEAT WARNING: %d%% (%s mV, unplugged). Plug in soon before <= %d%% auto-shutdown.',
                    pct_int,
                    mv,
                    self.cfg.shutdown_pct,
                )
            if not self._warn2_spoken and self._warn2_retries < MAX_SPEAK_RETRIES:
                if self._speak_fn(f'Battery very low at {pct_int} percent. Please plug me in soon.'):
                    self._warn2_spoken = True
                    self._warned_spoken = True
                else:
                    self._warn2_retries += 1

        if pct_int > self.cfg.shutdown_pct:
            if self._low_since is not None:
                log.info(
                    'Battery recovered above %d%% (%d%%, %s mV) — cancelling shutdown countdown',
                    self.cfg.shutdown_pct,
                    pct_int,
                    mv,
                )
            self._low_since = None
            return 'warn' if pct_int <= self.cfg.warn_pct else 'ok'

        # Battery is at or below shutdown_pct while unplugged and fresh.
        uptime_elapsed = now - self._started_at
        if uptime_elapsed < self.cfg.boot_grace_sec:
            remaining_grace = self.cfg.boot_grace_sec - uptime_elapsed
            log.warning(
                'Battery critically low (%d%%, %s mV) during boot grace (%.0fs remaining) — holding off auto-shutdown',
                pct_int,
                mv,
                remaining_grace,
            )
            self._low_since = None
            return 'boot_grace'

        if self._low_since is None:
            self._low_since = now
            log.warning(
                'Battery at %d%% (%s mV, unplugged) <= %d%% — starting %.0fs auto-shutdown countdown',
                pct_int,
                mv,
                self.cfg.shutdown_pct,
                self.cfg.sustain_sec,
            )
            return 'counting'

        held_sec = now - self._low_since
        if held_sec < self.cfg.sustain_sec:
            log.warning(
                'Battery still low (%d%%, %s mV) — %.0f/%.0fs toward graceful shutdown',
                pct_int,
                mv,
                held_sec,
                self.cfg.sustain_sec,
            )
            return 'counting'

        self._shutdown_triggered = True
        log.error(
            'CRITICAL BATTERY (%d%%, %s mV sustained %.0fs unplugged) — initiating graceful shutdown!',
            pct_int,
            mv,
            held_sec,
        )
        return 'shutdown'

    def execute_graceful_shutdown(self, last_status: dict[str, Any] | None = None) -> list[str]:
        """Announce shutdown, stop motors if moving, cleanly stop ROS 2 in MentorPi, then halt the Pi."""
        actions: list[str] = []

        if self.cfg.speak_enabled:
            spoke = self._speak_fn('Battery critical. Shutting down safely now.')
            actions.append(f'speak_shutdown:{spoke}')

        # 1. Never tear down while driving: send /api/stop and wait for standstill
        moving = bool((last_status or {}).get('moving', False))
        nav_state = str((last_status or {}).get('nav_state') or 'idle').lower()
        if moving or nav_state not in ('idle', 'stopped', ''):
            log.warning('TrackMate is active (moving=%s, nav_state=%s) — sending /api/stop first', moving, nav_state)
            ok = self._post_stop()
            actions.append(f'post_stop:{ok}')
            deadline = self._clock() + self.cfg.standstill_timeout_sec
            while self._clock() < deadline:
                st = self._fetch_status()
                if not st or not st.get('moving', False):
                    break
                time.sleep(0.5)
            actions.append('standstill_wait_done')

        # 2. Clean ROS 2 teardown inside MentorPi container
        ros_cmd = (
            'docker',
            'exec',
            '-u',
            'ubuntu',
            self.cfg.container_name,
            'python3',
            '-c',
            SELF_SAFE_ROS_STOP_PY,
        )
        if self.cfg.dry_run:
            log.warning('[DRY-RUN] Would run clean ROS teardown in container %s', self.cfg.container_name)
            actions.append('dry_run_ros_stop')
        else:
            rc, out = self._run_cmd(ros_cmd, 15.0)
            log.info('Container ROS teardown finished (rc=%d%s)', rc, f', msg={out}' if out else '')
            actions.append(f'ros_stop:rc={rc}')

        # 3. Host OS halt via scoped sudoers entry
        if self.cfg.dry_run:
            log.warning('[DRY-RUN] Would execute: %s', ' '.join(self.cfg.shutdown_cmd))
            actions.append('dry_run_shutdown')
        else:
            rc, out = self._run_cmd(self.cfg.shutdown_cmd, 15.0)
            log.info('Host shutdown command finished (rc=%d%s)', rc, f', msg={out}' if out else '')
            actions.append(f'shutdown:rc={rc}')
        return actions

    def step(self) -> str:
        status = self._fetch_status()
        action = self.evaluate(status)
        if action == 'shutdown':
            self.execute_graceful_shutdown(last_status=status)
        return action


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s %(levelname)s %(name)s: %(message)s',
    )
    parser = argparse.ArgumentParser(description='TrackMate Pi-side low-battery auto-shutdown watchdog')
    parser.add_argument('--dry-run', action='store_true', help='Log actions without stopping ROS or shutting down.')
    parser.add_argument('--once', action='store_true', help='Poll once and exit (useful for smoke tests).')
    args = parser.parse_args(argv)

    cfg = WatchdogConfig.from_env(dry_run=args.dry_run)
    wd = BatteryWatchdog(cfg)
    stopping = False

    def _handle_sig(_signum: int, _frame: Any) -> None:
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, _handle_sig)
    signal.signal(signal.SIGINT, _handle_sig)

    log.info(
        'TrackMate battery watchdog started (url=%s, warn<=%d%%/%d%%, shutdown<=%d%% for %.0fs, boot_grace=%.0fs, poll=%.0fs, speak=%s[%s], dry_run=%s)',
        cfg.bridge_url,
        cfg.warn_pct,
        cfg.warn2_pct,
        cfg.shutdown_pct,
        cfg.sustain_sec,
        cfg.boot_grace_sec,
        cfg.poll_interval_sec,
        cfg.speak_enabled,
        cfg.alsa_device,
        cfg.dry_run,
    )

    if args.once:
        action = wd.step()
        log.info('Single-shot check result: %s', action)
        return 0

    while not stopping:
        action = wd.step()
        if action == 'shutdown' and not cfg.dry_run:
            break
        # Sleep in short slices so SIGTERM stops promptly
        deadline = time.monotonic() + cfg.poll_interval_sec
        while not stopping and time.monotonic() < deadline:
            time.sleep(min(0.5, max(0.05, deadline - time.monotonic())))

    log.info('TrackMate battery watchdog exited cleanly.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
