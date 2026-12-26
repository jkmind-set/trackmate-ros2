#!/usr/bin/env python3
"""Host-side `trackmate-show` CLI for TrackMate's reusable light & dance shows.

Features:
  - Interactive menu (when invoked with no arguments on a TTY) or direct subcommand
  - Automatic fail-closed charger-lock & navigation safety via GET :8090/api/status
  - `--lights-only` flag to disable tracks on demand
  - `--quiet` flag to mute buzzer tones
  - Clean Ctrl+C / SIGTERM teardown so motors always stop and LEDs reset
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from show_runner import SHOW_CATALOG, SHOW_MAP, ShowSpec  # noqa: E402

DEFAULT_BRIDGE_URL = 'http://127.0.0.1:8090'
DEFAULT_CONTAINER = 'MentorPi'
MIN_MOTION_BATTERY_PCT = 16
# Hardware has no physical charger-present pin; a 2S Li-ion pack sitting at/above
# 8.20 V under Pi 5 + LiDAR load is very likely plugged into the charger (float/top-off).
HIGH_VOLTAGE_FLOAT_MV = 8200
_DIRECT_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


@dataclass(frozen=True)
class MotionSafetyDecision:
    allow_motion: bool
    reason: str
    battery_pct: int | None = None
    battery_mv: int | None = None
    charging: bool | None = None


def fetch_bridge_status(bridge_url: str = DEFAULT_BRIDGE_URL, timeout_sec: float = 2.5) -> dict[str, Any] | None:
    """Fetch live telemetry from TrackMate's local ROS 2 HTTP bridge."""
    url = f'{bridge_url.rstrip("/")}/api/status'
    req = urllib.request.Request(url, headers={'Accept': 'application/json'}, method='GET')
    try:
        with _DIRECT_OPENER.open(req, timeout=timeout_sec) as resp:
            if resp.status != 200:
                return None
            raw = resp.read().decode('utf-8', 'ignore')
            data = json.loads(raw) if raw else None
            return data if isinstance(data, dict) else None
    except Exception:
        return None


def evaluate_motion_safety(
    spec: ShowSpec,
    *,
    dance: bool = False,
    lights_only: bool = False,
    unplugged_confirmed: bool = False,
    status: dict[str, Any] | None,
) -> MotionSafetyDecision:
    """Fail-closed safety gate determining whether wheel motion is permitted.

    Shows default to lights-only (zero wheel motion). Motion requires explicit
    opt-in (`dance=True`) AND passing charger, voltage-float, battery, and Nav2 checks.
    """
    if not spec.uses_motion:
        return MotionSafetyDecision(
            allow_motion=False,
            reason=f'"{spec.name}" is a stationary show (lights/sensors only).',
        )

    if lights_only:
        return MotionSafetyDecision(
            allow_motion=False,
            reason='--lights-only requested — tracks disabled.',
        )

    if not dance:
        return MotionSafetyDecision(
            allow_motion=False,
            reason='Lights-only mode (safe default) — pass --dance when unplugged to enable track motion.',
        )

    if not status:
        return MotionSafetyDecision(
            allow_motion=False,
            reason='SAFETY LOCK: TrackMate bridge (:8090) unreachable; cannot verify charger state — running lights-only.',
        )

    charging = status.get('charging')
    charging_source = status.get('charging_source')
    battery_pct = status.get('battery_pct')
    battery_mv = status.get('battery_mv')
    battery_stale = bool(status.get('battery_stale', False))
    pct_int = int(battery_pct) if isinstance(battery_pct, (int, float)) else None
    mv_int = int(battery_mv) if isinstance(battery_mv, (int, float)) else None

    if charging is True:
        if charging_source == 'float_rail' and unplugged_confirmed:
            pass  # User explicitly confirmed cable is unplugged on a freshly full pack
        else:
            return MotionSafetyDecision(
                allow_motion=False,
                reason=(
                    f'CHARGER LOCK: TrackMate is on charger ({charging_source or "active"})'
                    + (f' at {mv_int} mV' if mv_int else '')
                    + (' — pass --dance --unplugged if cable is physically unplugged.' if charging_source == 'float_rail' else ' — running lights-only (tracks disabled).')
                ),
                battery_pct=pct_int,
                battery_mv=mv_int,
                charging=True,
            )

    if charging is not False:
        return MotionSafetyDecision(
            allow_motion=False,
            reason='SAFETY LOCK: Charger state unknown — running lights-only (tracks disabled).',
            battery_pct=pct_int,
            battery_mv=mv_int,
            charging=None,
        )

    if battery_stale or mv_int is None or mv_int <= 0:
        return MotionSafetyDecision(
            allow_motion=False,
            reason='SAFETY LOCK: Battery telemetry is stale/missing — running lights-only (tracks disabled).',
            battery_pct=pct_int,
            battery_mv=mv_int,
            charging=False,
        )

    if mv_int >= HIGH_VOLTAGE_FLOAT_MV and not unplugged_confirmed:
        return MotionSafetyDecision(
            allow_motion=False,
            reason=(
                f'CHARGER FLOAT LOCK: Battery is {mv_int} mV (>= {HIGH_VOLTAGE_FLOAT_MV} mV) — '
                'TrackMate may be full on the charger (no physical plug sensor). '
                'Running lights-only! Re-run with --dance --unplugged if the cable is unplugged.'
            ),
            battery_pct=pct_int,
            battery_mv=mv_int,
            charging=False,
        )

    if pct_int is not None and pct_int < MIN_MOTION_BATTERY_PCT:
        return MotionSafetyDecision(
            allow_motion=False,
            reason=f'BATTERY LOCK: Battery is low ({pct_int}%) — running lights-only (tracks disabled).',
            battery_pct=pct_int,
            battery_mv=mv_int,
            charging=False,
        )

    nav_state = str(status.get('nav_state') or 'idle').lower()
    if nav_state not in ('idle', 'stopped', ''):
        return MotionSafetyDecision(
            allow_motion=False,
            reason=f'NAV LOCK: TrackMate is currently "{nav_state}" — running lights-only.',
            battery_pct=pct_int,
            battery_mv=mv_int,
            charging=False,
        )

    if status.get('exploring') or status.get('localizing'):
        return MotionSafetyDecision(
            allow_motion=False,
            reason='NAV LOCK: TrackMate is busy exploring/localizing — running lights-only.',
            battery_pct=pct_int,
            battery_mv=mv_int,
            charging=False,
        )

    pct_text = f', battery={pct_int}% ({mv_int / 1000.0:.2f}V)' if pct_int is not None else f', {mv_int / 1000.0:.2f}V'
    return MotionSafetyDecision(
        allow_motion=True,
        reason=f'Safety OK (unplugged{pct_text}, nav=idle) — lights + LiDAR-guarded dance enabled.',
        battery_pct=pct_int,
        battery_mv=mv_int,
        charging=False,
    )


def format_menu() -> str:
    lines = ['TrackMate Light & Dance Shows (lights-only by default; add --dance when unplugged)', '=' * 82]
    for idx, spec in enumerate(SHOW_CATALOG, start=1):
        tag = 'lights+opt dance' if spec.uses_motion else ('utility' if spec.name == 'off' else 'lights/sensor')
        dur = f' [{int(spec.default_duration)}s]' if spec.default_duration else ''
        lines.append(f'  {idx:2d}. {spec.name:<10} ({tag}{dur}) — {spec.summary}')
    lines.append('')
    lines.append('Usage: trackmate-show <show> [--dance [--unplugged]] [--lights-only] [--quiet] [--duration SEC] [--message TEXT]')
    return '\n'.join(lines)


def pick_show_interactive(input_fn: Callable[[str], str] = input) -> str | None:
    print(format_menu())
    try:
        choice = input_fn('\nPick a show number or name (q to quit): ').strip().lower()
    except (EOFError, KeyboardInterrupt):
        print('')
        return None
    if not choice or choice in ('q', 'quit', 'exit'):
        return None
    if choice.isdigit():
        idx = int(choice)
        if 1 <= idx <= len(SHOW_CATALOG):
            return SHOW_CATALOG[idx - 1].name
        print(f'Invalid choice: {choice}', file=sys.stderr)
        return None
    if choice in SHOW_MAP:
        return choice
    print(f'Unknown show: "{choice}"', file=sys.stderr)
    return None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='trackmate-show',
        description='Reusable light, sound, and LiDAR-guarded dance shows for TrackMate.',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=format_menu(),
    )
    parser.add_argument(
        'show',
        nargs='?',
        choices=[s.name for s in SHOW_CATALOG],
        help='Show name to run (omit on a terminal to open the interactive menu).',
    )
    parser.add_argument(
        '--list',
        action='store_true',
        help='List all available shows and exit.',
    )
    parser.add_argument(
        '--dance',
        action='store_true',
        help='Opt in to LiDAR-guarded wheel/track dance moves (default is lights-only for charger safety).',
    )
    parser.add_argument(
        '--unplugged',
        action='store_true',
        help='Confirm the charging cable is physically unplugged (needed with --dance when battery >= 8.20V).',
    )
    parser.add_argument(
        '--lights-only',
        action='store_true',
        help='Explicitly disable all wheel/track motion (already the default).',
    )
    parser.add_argument(
        '--quiet',
        action='store_true',
        help='Mute buzzer tones (lights/motion only).',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=None,
        help='Duration in seconds for timed/interactive shows (police, radar, redlight, rainbow, disco, breathing).',
    )
    parser.add_argument(
        '--message',
        type=str,
        default='SOS',
        help='Custom text for the "morse" show (default: "SOS").',
    )
    parser.add_argument(
        '--bridge-url',
        type=str,
        default=os.environ.get('TRACKMATE_BRIDGE_URL', DEFAULT_BRIDGE_URL),
        help=f'TrackMate HTTP bridge URL for charger-lock checks (default: {DEFAULT_BRIDGE_URL}).',
    )
    parser.add_argument(
        '--container',
        type=str,
        default=os.environ.get('TRACKMATE_CONTAINER', DEFAULT_CONTAINER),
        help=f'MentorPi Docker container name (default: {DEFAULT_CONTAINER}).',
    )
    parser.add_argument(
        '--dry-run',
        action='store_true',
        help='Evaluate safety gates and print what would run without touching hardware.',
    )
    return parser


def _emergency_cleanup(container: str) -> None:
    """Best-effort container cleanup on Ctrl+C: stop runner, zero /cmd_vel, turn RGB off."""
    cleanup_code = (
        'import time, rclpy\n'
        'from rclpy.node import Node\n'
        'from geometry_msgs.msg import Twist\n'
        'from ros_robot_controller_msgs.msg import RGBState, RGBStates\n'
        'rclpy.init()\n'
        'n = Node("trackmate_show_cleanup")\n'
        'cp = n.create_publisher(Twist, "/cmd_vel", 10)\n'
        'rp = n.create_publisher(RGBStates, "/ros_robot_controller/set_rgb", 10)\n'
        'z = Twist()\n'
        'm = RGBStates(states=[RGBState(index=1,red=0,green=0,blue=0), RGBState(index=2,red=0,green=0,blue=0)])\n'
        'for _ in range(4):\n'
        '    cp.publish(z)\n'
        '    rp.publish(m)\n'
        '    time.sleep(0.03)\n'
        'n.destroy_node()\n'
        'rclpy.shutdown()\n'
    )
    subprocess.run(
        [
            'docker', 'exec', '-u', 'ubuntu', container,
            'bash', '-c',
            'if [ -f /tmp/trackmate_show_runner.pid ]; then kill -INT "$(cat /tmp/trackmate_show_runner.pid)" 2>/dev/null || true; fi',
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        timeout=3,
        check=False,
    )
    subprocess.run(
        [
            'docker', 'exec', '-i', '-u', 'ubuntu', container,
            'bash', '-lc', 'source /home/ubuntu/ros2_ws/.robotrc >/dev/null 2>&1 && python3 -',
        ],
        input=cleanup_code,
        text=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        timeout=6,
        check=False,
    )


def run_in_container(
    container: str,
    runner_script_path: Path,
    runner_args: Sequence[str],
) -> int:
    """Stream show_runner.py into MentorPi container and handle interrupts cleanly."""
    script_source = runner_script_path.read_text(encoding='utf-8')
    cmd = [
        'docker', 'exec', '-i', '-u', 'ubuntu', container,
        'bash', '-lc',
        'source /home/ubuntu/ros2_ws/.robotrc >/dev/null 2>&1 && exec python3 - "$@"',
        '_',
        *runner_args,
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    interrupted = False

    def _handle_sig(_signum: int, _frame: Any) -> None:
        nonlocal interrupted
        interrupted = True
        raise KeyboardInterrupt

    prev_sigterm = signal.signal(signal.SIGTERM, _handle_sig)
    try:
        assert proc.stdin is not None
        proc.stdin.write(script_source.encode('utf-8'))
        proc.stdin.close()
        return proc.wait()
    except KeyboardInterrupt:
        interrupted = True
        print('\nStopping show safely...', flush=True)
        try:
            proc.terminate()
            proc.wait(timeout=3)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        _emergency_cleanup(container)
        return 130
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        if not interrupted and proc.poll() is None:
            proc.kill()


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.list:
        print(format_menu())
        return 0

    show_name = args.show
    if not show_name:
        if sys.stdin.isatty():
            show_name = pick_show_interactive()
            if not show_name:
                return 0
        else:
            print(format_menu())
            return 0

    if args.duration is not None and args.duration <= 0:
        print('ERROR: --duration must be greater than 0.', file=sys.stderr)
        return 2

    spec = SHOW_MAP[show_name]
    want_motion = bool(args.dance and not args.lights_only and spec.uses_motion)
    status = fetch_bridge_status(args.bridge_url) if want_motion else None
    decision = evaluate_motion_safety(
        spec,
        dance=bool(args.dance),
        lights_only=bool(args.lights_only),
        unplugged_confirmed=bool(args.unplugged),
        status=status,
    )

    print(f'==> {spec.title} ({spec.name})')
    print(f'    {decision.reason}')
    if args.quiet:
        print('    Quiet mode enabled — buzzer muted.')

    runner_args = [spec.name]
    if decision.allow_motion:
        runner_args.append('--allow-motion')
    if args.quiet:
        runner_args.append('--quiet')
    if args.duration is not None:
        runner_args.extend(['--duration', str(args.duration)])
    if args.message:
        runner_args.extend(['--message', args.message])

    if args.dry_run:
        print(f'    [DRY-RUN] Container: {args.container} | Runner args: {" ".join(runner_args)}')
        return 0

    runner_path = SCRIPT_DIR / 'show_runner.py'
    return run_in_container(args.container, runner_path, runner_args)


if __name__ == '__main__':
    sys.exit(main())
