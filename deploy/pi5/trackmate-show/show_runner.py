#!/usr/bin/env python3
"""In-container ROS 2 light, sound, and dance show runner for TrackMate.

Executed inside the MentorPi container (with ROS 2 environment sourced) by the
host-side `trackmate-show` CLI. Controls:
  - /ros_robot_controller/set_rgb     (2 independently addressable RGB LEDs)
  - /ros_robot_controller/set_buzzer  (onboard tone buzzer)
  - /cmd_vel                          (tracked chassis, ONLY when --allow-motion)
  - /scan_raw                         (360-deg LiDAR for radar, redlight, & safety)
"""

from __future__ import annotations

import argparse
import colorsys
import math
import os
import random
import signal
import sys
import time
from dataclasses import dataclass
from typing import Any, Callable, Sequence

PID_FILE = '/tmp/trackmate_show_runner.pid'

# --- Constants & Safety Bounds ------------------------------------------------

MAX_LINEAR_MPS = 0.12
MAX_ANGULAR_RPS = 0.90
MIN_CLEARANCE_M = 0.28
RESTING_GLOW = ((0, 90, 60), (0, 90, 60))
OFF_RGB = ((0, 0, 0), (0, 0, 0))

MORSE_CODE: dict[str, str] = {
    'A': '.-', 'B': '-...', 'C': '-.-.', 'D': '-..', 'E': '.', 'F': '..-.',
    'G': '--.', 'H': '....', 'I': '..', 'J': '.---', 'K': '-.-', 'L': '.-..',
    'M': '--', 'N': '-.', 'O': '---', 'P': '.--.', 'Q': '--.-', 'R': '.-.',
    'S': '...', 'T': '-', 'U': '..-', 'V': '...-', 'W': '.--', 'X': '-..-',
    'Y': '-.--', 'Z': '--..',
    '0': '-----', '1': '.----', '2': '..---', '3': '...--', '4': '....-',
    '5': '.....', '6': '-....', '7': '--...', '8': '---..', '9': '----.',
}


@dataclass(frozen=True)
class ShowSpec:
    name: str
    title: str
    summary: str
    uses_motion: bool
    default_duration: float | None = None


SHOW_CATALOG: tuple[ShowSpec, ...] = (
    ShowSpec(
        name='christmas',
        title='Christmas Show',
        summary='Jingle Bells melody, alternating red/green/gold lights, wiggle, rainbow 360° spin & bow',
        uses_motion=True,
    ),
    ShowSpec(
        name='police',
        title='Police Strobe',
        summary='Rapid red/blue alternating double-flashes with two-tone buzzer siren',
        uses_motion=False,
        default_duration=15.0,
    ),
    ShowSpec(
        name='radar',
        title='LiDAR Kids Radar',
        summary='Interactive force-field & left/right proximity detector using live 360° LiDAR',
        uses_motion=False,
        default_duration=30.0,
    ),
    ShowSpec(
        name='fireworks',
        title='Fireworks Finale',
        summary='Rising launch glow, white burst flashes, crackling neon pops & grand finale',
        uses_motion=True,
    ),
    ShowSpec(
        name='redlight',
        title='Red Light, Green Light',
        summary='Interactive freeze game — watches front LiDAR on Red and sounds alarm on movement',
        uses_motion=False,
        default_duration=45.0,
    ),
    ShowSpec(
        name='rainbow',
        title='Rainbow Wave',
        summary='Smooth phase-shifted HSV rainbow color chase (plus optional 360° spin)',
        uses_motion=True,
        default_duration=14.0,
    ),
    ShowSpec(
        name='disco',
        title='Disco Party',
        summary='Fast random neon strobes synced to upbeat arcade notes & playful dance shimmy',
        uses_motion=True,
        default_duration=12.0,
    ),
    ShowSpec(
        name='breathing',
        title='Calm Breathing Glow',
        summary='Slow sine-wave ambient glow across ocean blue, teal & lavender (quiet by default)',
        uses_motion=False,
        default_duration=20.0,
    ),
    ShowSpec(
        name='morse',
        title='Secret Morse Blinker',
        summary='Flashes a custom word (default "SOS", pass --message "HI") in lights + beeps',
        uses_motion=False,
    ),
    ShowSpec(
        name='off',
        title='Lights Off & Stop',
        summary='Turns both RGB LEDs off and stops motors immediately',
        uses_motion=False,
    ),
)

SHOW_MAP: dict[str, ShowSpec] = {s.name: s for s in SHOW_CATALOG}


# --- Pure Helper Functions (Unit-Testable Without ROS) ------------------------

def hsv_to_rgb255(h: float, s: float = 1.0, v: float = 1.0) -> tuple[int, int, int]:
    """Convert HSV (h in [0, 1) wrapped, s/v in [0, 1]) to 0..255 RGB tuple."""
    r, g, b = colorsys.hsv_to_rgb(h % 1.0, max(0.0, min(1.0, s)), max(0.0, min(1.0, v)))
    return (int(round(r * 255)), int(round(g * 255)), int(round(b * 255)))


def scale_rgb(color: tuple[int, int, int], factor: float) -> tuple[int, int, int]:
    """Scale an RGB color tuple by factor in [0, 1]."""
    f = max(0.0, min(1.0, factor))
    return (
        int(round(color[0] * f)),
        int(round(color[1] * f)),
        int(round(color[2] * f)),
    )


def encode_morse(message: str) -> list[str]:
    """Convert text into Morse tokens ('.', '-', ' ' letter gap, '/' word gap)."""
    cleaned = ' '.join(message.upper().strip().split())
    if not cleaned:
        cleaned = 'SOS'
    tokens: list[str] = []
    words = cleaned.split(' ')
    for w_idx, word in enumerate(words):
        if w_idx > 0:
            tokens.append('/')
        valid_letters = [ch for ch in word if ch in MORSE_CODE]
        for l_idx, ch in enumerate(valid_letters):
            if l_idx > 0:
                tokens.append(' ')
            tokens.extend(list(MORSE_CODE[ch]))
    return tokens or list(MORSE_CODE['S']) + [' '] + list(MORSE_CODE['O']) + [' '] + list(MORSE_CODE['S'])


def summarize_lidar_sectors(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
) -> dict[str, float]:
    """Compute minimum valid distances (m) in front, back, left, and right sectors."""
    sectors: dict[str, list[float]] = {'front': [], 'back': [], 'left': [], 'right': []}
    deg25 = math.radians(25.0)
    deg95 = math.radians(95.0)
    deg155 = math.radians(155.0)

    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        raw_ang = angle_min + i * angle_increment
        ang = math.atan2(math.sin(raw_ang), math.cos(raw_ang))
        if abs(ang) <= deg25:
            sectors['front'].append(r)
        elif abs(ang) >= deg155:
            sectors['back'].append(r)
        elif deg25 < ang <= deg95:
            sectors['left'].append(r)
        elif -deg95 <= ang < -deg25:
            sectors['right'].append(r)

    return {
        name: (min(vals) if vals else float('inf'))
        for name, vals in sectors.items()
    }


def detect_front_motion(
    baseline_m: float,
    current_m: float,
    threshold_m: float = 0.10,
    max_watch_m: float = 2.2,
) -> bool:
    """Return True if a player in front moved noticeably during Red Light."""
    if not math.isfinite(current_m) and not math.isfinite(baseline_m):
        return False
    # Someone stepped into the watched zone from outside
    if (not math.isfinite(baseline_m) or baseline_m > max_watch_m) and current_m <= max_watch_m:
        return True
    if math.isfinite(baseline_m) and baseline_m <= max_watch_m:
        if not math.isfinite(current_m) or current_m > max_watch_m:
            return True
        if abs(current_m - baseline_m) >= threshold_m:
            return True
    return False


# --- ROS 2 Controller Wrapper -------------------------------------------------

class TrackMateShowController:
    """Thin ROS 2 driver for RGB, buzzer, LiDAR, and optional guarded motion."""

    def __init__(self, *, allow_motion: bool, quiet: bool) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from ros_robot_controller_msgs.msg import BuzzerState, RGBState, RGBStates
        from sensor_msgs.msg import LaserScan

        self._rclpy = rclpy
        self._Twist = Twist
        self._BuzzerState = BuzzerState
        self._RGBState = RGBState
        self._RGBStates = RGBStates

        self.allow_motion = allow_motion
        self.quiet = quiet
        self.stop_requested = False

        self.sectors: dict[str, float] = {
            'front': float('inf'),
            'back': float('inf'),
            'left': float('inf'),
            'right': float('inf'),
        }
        self.scan_seen = False

        rclpy.init()
        self.node = Node('trackmate_show_runner')
        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.rgb_pub = self.node.create_publisher(RGBStates, '/ros_robot_controller/set_rgb', 10)
        self.buz_pub = self.node.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 10)
        self.node.create_subscription(LaserScan, '/scan_raw', self._scan_cb, qos_profile_sensor_data)

    def _scan_cb(self, msg: Any) -> None:
        self.sectors = summarize_lidar_sectors(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
        )
        self.scan_seen = True

    def spin_brief(self, timeout_sec: float = 0.02) -> None:
        self._rclpy.spin_once(self.node, timeout_sec=timeout_sec)

    def warmup(self, steps: int = 10) -> None:
        for _ in range(steps):
            if self.stop_requested:
                break
            self.spin_brief(0.04)

    def sleep(self, duration: float, step: float = 0.04) -> bool:
        """Interruptible sleep that keeps LiDAR callbacks fresh. Returns False if stopped."""
        deadline = time.monotonic() + max(0.0, duration)
        while time.monotonic() < deadline:
            if self.stop_requested:
                return False
            remaining = deadline - time.monotonic()
            self.spin_brief(min(step, max(0.005, remaining)))
        return not self.stop_requested

    def set_rgb(self, c1: tuple[int, int, int], c2: tuple[int, int, int]) -> None:
        msg = self._RGBStates()
        msg.states = [
            self._RGBState(index=1, red=int(c1[0]), green=int(c1[1]), blue=int(c1[2])),
            self._RGBState(index=2, red=int(c2[0]), green=int(c2[1]), blue=int(c2[2])),
        ]
        self.rgb_pub.publish(msg)

    def beep(self, freq: int, on_time: float, off_time: float = 0.02, repeat: int = 1) -> None:
        if self.quiet or self.stop_requested:
            return
        msg = self._BuzzerState()
        msg.freq = int(max(100, min(5000, freq)))
        msg.on_time = float(max(0.02, on_time))
        msg.off_time = float(max(0.01, off_time))
        msg.repeat = int(max(1, repeat))
        self.buz_pub.publish(msg)

    def stop_motors(self) -> None:
        if not self.allow_motion:
            return
        zero = self._Twist()
        for _ in range(5):
            self.cmd_pub.publish(zero)
            time.sleep(0.03)

    def force_stop_motors(self) -> None:
        zero = self._Twist()
        for _ in range(4):
            self.cmd_pub.publish(zero)
            time.sleep(0.02)

    def drive_for(
        self,
        lin: float,
        ang: float,
        dur: float,
        rgb_fn: Callable[[float, int], tuple[tuple[int, int, int], tuple[int, int, int]]] | None = None,
    ) -> None:
        """Drive with speed clamps and LiDAR clearance guard; lights still run in lights-only mode."""
        clamped_lin = max(-MAX_LINEAR_MPS, min(MAX_LINEAR_MPS, float(lin)))
        clamped_ang = max(-MAX_ANGULAR_RPS, min(MAX_ANGULAR_RPS, float(ang)))

        t0 = time.monotonic()
        step = 0
        while time.monotonic() - t0 < dur and not self.stop_requested:
            elapsed = time.monotonic() - t0
            self.spin_brief(0.025)
            if rgb_fn is not None:
                c1, c2 = rgb_fn(elapsed, step)
                self.set_rgb(c1, c2)
            step += 1

            if self.allow_motion:
                blocked = (
                    (clamped_lin > 0.0 and self.sectors['front'] < MIN_CLEARANCE_M)
                    or (clamped_lin < 0.0 and self.sectors['back'] < MIN_CLEARANCE_M)
                )
                if blocked:
                    self.stop_motors()
                    if rgb_fn is None:
                        break
                else:
                    twist = self._Twist()
                    twist.linear.x = clamped_lin
                    twist.angular.z = clamped_ang
                    self.cmd_pub.publish(twist)

            time.sleep(0.045)

        self.stop_motors()

    def close(self, *, turn_off: bool = False) -> None:
        try:
            if self.allow_motion:
                self.stop_motors()
            if turn_off:
                self.set_rgb(*OFF_RGB)
            else:
                self.set_rgb(*RESTING_GLOW)
            time.sleep(0.05)
        finally:
            try:
                self.node.destroy_node()
            except Exception:
                pass
            try:
                if self._rclpy.ok():
                    self._rclpy.shutdown()
            except Exception:
                pass


# --- Show Implementations -----------------------------------------------------

def run_christmas(ctl: TrackMateShowController, _args: argparse.Namespace) -> None:
    red, green, gold = (255, 0, 0), (0, 255, 0), (255, 180, 0)
    jingle = [
        (659, 0.18, 0.22, red, green, +0.55),
        (659, 0.18, 0.22, green, red, -0.55),
        (659, 0.36, 0.42, gold, gold, +0.55),
        (659, 0.18, 0.22, red, green, -0.55),
        (659, 0.18, 0.22, green, red, +0.55),
        (659, 0.36, 0.42, gold, gold, -0.55),
        (659, 0.18, 0.22, red, gold, +0.50),
        (784, 0.18, 0.22, green, gold, -0.50),
        (523, 0.22, 0.26, red, green, +0.50),
        (587, 0.16, 0.20, green, red, -0.50),
        (659, 0.50, 0.55, gold, gold, 0.0),
    ]
    print('ACT 1: Jingle Bells + festive lights' + (' + wiggle' if ctl.allow_motion else ''), flush=True)
    for freq, on_t, wait_t, c1, c2, wz in jingle:
        if ctl.stop_requested:
            return
        ctl.set_rgb(c1, c2)
        ctl.beep(freq, on_t)
        ctl.drive_for(0.0, wz, wait_t)
    if not ctl.sleep(0.25):
        return

    print('ACT 2: Rainbow color chase' + (' + 360° spin' if ctl.allow_motion else ''), flush=True)
    def rainbow_fn(elapsed: float, _step: int):
        h = (elapsed * 0.45) % 1.0
        return hsv_to_rgb255(h), hsv_to_rgb255(h + 0.5)

    ctl.drive_for(0.0, 0.90, 6.0 if ctl.allow_motion else 4.5, rgb_fn=rainbow_fn)
    if not ctl.sleep(0.25):
        return

    print('ACT 3: Victory fanfare' + (' + LiDAR-guarded robot bow' if ctl.allow_motion else ''), flush=True)
    ctl.set_rgb((0, 255, 180), (0, 255, 180))
    if ctl.allow_motion:
        ctl.drive_for(0.11, 0.0, 0.90)
        if not ctl.sleep(0.20):
            return
        ctl.drive_for(-0.11, 0.0, 0.90)
    else:
        if not ctl.sleep(0.4):
            return

    for freq, dur, c in [
        (523, 0.12, (255, 0, 0)),
        (659, 0.12, (0, 255, 0)),
        (784, 0.12, (0, 180, 255)),
        (1047, 0.35, (255, 215, 0)),
    ]:
        if ctl.stop_requested:
            return
        ctl.set_rgb(c, c)
        ctl.beep(freq, dur)
        ctl.sleep(dur + 0.06)


def run_police(ctl: TrackMateShowController, args: argparse.Namespace) -> None:
    duration = float(args.duration or SHOW_MAP['police'].default_duration or 15.0)
    print(f'Police strobe active for {duration:.0f}s (Ctrl+C to stop)...', flush=True)
    red = (255, 0, 0)
    blue = (0, 30, 255)
    off = (0, 0, 0)
    t0 = time.monotonic()
    cycle = 0
    while time.monotonic() - t0 < duration and not ctl.stop_requested:
        # Double-flash left red, then double-flash right blue
        if cycle % 2 == 0:
            ctl.beep(780, 0.24)
            pattern = [(red, off), (off, off), (red, off), (off, off)]
        else:
            ctl.beep(1040, 0.24)
            pattern = [(off, blue), (off, off), (off, blue), (off, off)]
        for c1, c2 in pattern:
            if ctl.stop_requested or time.monotonic() - t0 >= duration:
                break
            ctl.set_rgb(c1, c2)
            ctl.sleep(0.085)
        cycle += 1


def run_radar(ctl: TrackMateShowController, args: argparse.Namespace) -> None:
    duration = float(args.duration or SHOW_MAP['radar'].default_duration or 30.0)
    print(f'LiDAR Kids Radar active for {duration:.0f}s — walk near front/left/right! (Ctrl+C to stop)', flush=True)
    t0 = time.monotonic()
    last_beep = 0.0
    while time.monotonic() - t0 < duration and not ctl.stop_requested:
        ctl.spin_brief(0.05)
        now = time.monotonic()
        elapsed = now - t0
        front = ctl.sectors['front']
        left = ctl.sectors['left']
        right = ctl.sectors['right']
        nearest = min(front, left, right)

        if nearest < 0.35:
            # Red alert strobe + rapid ping
            flash_on = int(elapsed * 10) % 2 == 0
            c = (255, 0, 0) if flash_on else (255, 80, 0)
            ctl.set_rgb(c, c if flash_on else (0, 0, 0))
            if now - last_beep >= 0.22:
                ctl.beep(1400, 0.06)
                last_beep = now
        elif nearest < 0.65:
            # Directional amber/gold warning
            c1 = (255, 160, 0) if (front < 0.65 or left < 0.65) else (20, 40, 20)
            c2 = (255, 160, 0) if (front < 0.65 or right < 0.65) else (20, 40, 20)
            ctl.set_rgb(c1, c2)
            if now - last_beep >= 0.55:
                ctl.beep(950, 0.07)
                last_beep = now
        elif nearest < 1.05:
            # Directional cyan tracking
            c1 = (0, 220, 255) if (front < 1.05 or left < 1.05) else (0, 70, 40)
            c2 = (0, 220, 255) if (front < 1.05 or right < 1.05) else (0, 70, 40)
            ctl.set_rgb(c1, c2)
        else:
            # Calm breathing green
            v = 0.25 + 0.35 * (0.5 + 0.5 * math.sin(elapsed * 2.2))
            g = scale_rgb((0, 255, 120), v)
            ctl.set_rgb(g, g)
        time.sleep(0.05)


def run_fireworks(ctl: TrackMateShowController, _args: argparse.Namespace) -> None:
    print('Fireworks Finale starting!', flush=True)
    palettes = [
        ((255, 40, 40), (255, 180, 0)),
        ((0, 220, 255), (160, 40, 255)),
        ((0, 255, 100), (255, 255, 40)),
        ((255, 40, 180), (40, 160, 255)),
    ]
    for idx, (p1, p2) in enumerate(palettes, start=1):
        if ctl.stop_requested:
            return
        print(f'  Launch {idx}/{len(palettes)}...', flush=True)
        # Rising amber launch streak
        for step in range(8):
            if ctl.stop_requested:
                return
            lvl = (step + 1) / 8.0
            c = scale_rgb((255, 140, 20), lvl)
            ctl.set_rgb(c, scale_rgb((255, 100, 10), lvl * 0.7))
            ctl.beep(350 + step * 90, 0.04)
            ctl.sleep(0.07)

        # Bright white bang
        ctl.set_rgb((255, 255, 255), (255, 255, 255))
        ctl.beep(1300, 0.08)
        if not ctl.sleep(0.11):
            return

        # Crackling colored sparks
        for _ in range(12):
            if ctl.stop_requested:
                return
            c1 = scale_rgb(random.choice([p1, p2, (255, 255, 255)]), random.uniform(0.35, 1.0))
            c2 = scale_rgb(random.choice([p1, p2, (255, 255, 255)]), random.uniform(0.35, 1.0))
            ctl.set_rgb(c1, c2)
            if random.random() < 0.45:
                ctl.beep(random.randint(900, 1800), 0.03)
            ctl.sleep(0.07)

        ctl.set_rgb(*OFF_RGB)
        if not ctl.sleep(0.25):
            return

    # Grand finale sparkle (+ celebratory spin if motion enabled)
    print('  Grand Finale!', flush=True)
    def finale_rgb(_elapsed: float, _step: int):
        return (
            hsv_to_rgb255(random.random(), 1.0, random.uniform(0.6, 1.0)),
            hsv_to_rgb255(random.random(), 1.0, random.uniform(0.6, 1.0)),
        )

    ctl.beep(1047, 0.25)
    ctl.drive_for(0.0, 0.85, 3.0, rgb_fn=finale_rgb)
    ctl.beep(1318, 0.35)
    ctl.set_rgb((255, 215, 0), (255, 215, 0))
    ctl.sleep(0.45)


def run_redlight(ctl: TrackMateShowController, args: argparse.Namespace) -> None:
    duration = float(args.duration or SHOW_MAP['redlight'].default_duration or 45.0)
    print(f'Red Light, Green Light game ({duration:.0f}s) — stand in front of TrackMate!', flush=True)
    t0 = time.monotonic()
    round_num = 0
    while time.monotonic() - t0 < duration and not ctl.stop_requested:
        round_num += 1
        # GREEN phase
        green_dur = random.uniform(3.0, 5.2)
        print(f'  Round {round_num}: GREEN LIGHT! (Go!)', flush=True)
        ctl.set_rgb((0, 255, 40), (0, 255, 40))
        ctl.beep(880, 0.14)
        if not ctl.sleep(min(green_dur, max(0.2, duration - (time.monotonic() - t0)))):
            break
        if time.monotonic() - t0 >= duration:
            break

        # YELLOW warning
        print(f'  Round {round_num}: YELLOW... get ready to freeze!', flush=True)
        for _ in range(2):
            if ctl.stop_requested:
                break
            ctl.set_rgb((255, 190, 0), (255, 190, 0))
            ctl.beep(660, 0.08)
            ctl.sleep(0.35)
            ctl.set_rgb((100, 70, 0), (100, 70, 0))
            ctl.sleep(0.20)
        if ctl.stop_requested or time.monotonic() - t0 >= duration:
            break

        # RED phase — capture LiDAR baseline and watch for movement
        print(f'  Round {round_num}: RED LIGHT! FREEZE!', flush=True)
        ctl.set_rgb((255, 0, 0), (255, 0, 0))
        ctl.beep(420, 0.25)
        ctl.sleep(0.35)  # brief human reaction grace

        ctl.spin_brief(0.05)
        baseline = ctl.sectors['front']
        red_end = min(time.monotonic() + random.uniform(2.8, 4.2), t0 + duration)
        caught = False
        while time.monotonic() < red_end and not ctl.stop_requested:
            ctl.spin_brief(0.05)
            cur = ctl.sectors['front']
            if ctl.scan_seen and detect_front_motion(baseline, cur):
                caught = True
                print(f'  CAUGHT MOVING! (front distance changed {baseline:.2f}m -> {cur:.2f}m)', flush=True)
                for _ in range(6):
                    if ctl.stop_requested:
                        break
                    ctl.set_rgb((255, 0, 0), (255, 255, 255))
                    ctl.beep(1500, 0.08)
                    ctl.sleep(0.11)
                    ctl.set_rgb((255, 255, 255), (255, 0, 0))
                    ctl.beep(1100, 0.08)
                    ctl.sleep(0.11)
                break
            time.sleep(0.05)
        if not caught and not ctl.stop_requested:
            print('  Nice freeze!', flush=True)


def run_rainbow(ctl: TrackMateShowController, args: argparse.Namespace) -> None:
    duration = float(args.duration or SHOW_MAP['rainbow'].default_duration or 14.0)
    print(f'Rainbow Wave ({duration:.0f}s)' + (' + slow 360° spin' if ctl.allow_motion else ''), flush=True)

    def wave_rgb(elapsed: float, _step: int):
        h = (elapsed * 0.28) % 1.0
        return hsv_to_rgb255(h), hsv_to_rgb255(h + 0.35)

    if ctl.allow_motion:
        spin_dur = min(6.2, duration)
        ctl.drive_for(0.0, 0.85, spin_dur, rgb_fn=wave_rgb)
        rem = duration - spin_dur
        if rem > 0.2 and not ctl.stop_requested:
            ctl.drive_for(0.0, 0.0, rem, rgb_fn=wave_rgb)
    else:
        t0 = time.monotonic()
        step = 0
        while time.monotonic() - t0 < duration and not ctl.stop_requested:
            c1, c2 = wave_rgb(time.monotonic() - t0, step)
            ctl.set_rgb(c1, c2)
            step += 1
            ctl.sleep(0.05)


def run_disco(ctl: TrackMateShowController, args: argparse.Namespace) -> None:
    duration = float(args.duration or SHOW_MAP['disco'].default_duration or 12.0)
    print(f'Disco Party ({duration:.0f}s)' + (' + dance shimmy' if ctl.allow_motion else ''), flush=True)
    notes = [523, 659, 784, 988, 784, 659, 587, 880]
    t0 = time.monotonic()
    beat = 0
    while time.monotonic() - t0 < duration and not ctl.stop_requested:
        c1 = hsv_to_rgb255(random.random(), 1.0, 1.0)
        c2 = hsv_to_rgb255(random.random(), 1.0, 1.0)
        ctl.set_rgb(c1, c2)
        ctl.beep(notes[beat % len(notes)], 0.10)
        wz = 0.65 if (beat % 2 == 0) else -0.65
        ctl.drive_for(0.0, wz, 0.26)
        beat += 1


def run_breathing(ctl: TrackMateShowController, args: argparse.Namespace) -> None:
    duration = float(args.duration or SHOW_MAP['breathing'].default_duration or 20.0)
    print(f'Calm Breathing Glow ({duration:.0f}s, Ctrl+C to stop)...', flush=True)
    palette = [(0, 190, 255), (0, 255, 160), (120, 80, 255)]
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration and not ctl.stop_requested:
        elapsed = time.monotonic() - t0
        cycle = int(elapsed // 5.0)
        base = palette[cycle % len(palette)]
        phase = (elapsed % 5.0) / 5.0
        level = 0.08 + 0.92 * (0.5 - 0.5 * math.cos(2.0 * math.pi * phase))
        c = scale_rgb(base, level)
        ctl.set_rgb(c, c)
        ctl.sleep(0.05)


def run_morse(ctl: TrackMateShowController, args: argparse.Namespace) -> None:
    message = (args.message or 'SOS').strip() or 'SOS'
    tokens = encode_morse(message)
    print(f'Morse Blinker: "{message.upper()}" -> {"".join(tokens)}', flush=True)
    dot_s = 0.14
    dash_s = 0.40
    gap_s = 0.12
    for tok in tokens:
        if ctl.stop_requested:
            return
        if tok == '.':
            ctl.set_rgb((0, 220, 255), (0, 220, 255))
            ctl.beep(900, dot_s)
            ctl.sleep(dot_s)
            ctl.set_rgb(*OFF_RGB)
            ctl.sleep(gap_s)
        elif tok == '-':
            ctl.set_rgb((255, 190, 0), (255, 190, 0))
            ctl.beep(760, dash_s)
            ctl.sleep(dash_s)
            ctl.set_rgb(*OFF_RGB)
            ctl.sleep(gap_s)
        elif tok == ' ':
            ctl.sleep(0.32)
        elif tok == '/':
            ctl.sleep(0.70)


def run_off(ctl: TrackMateShowController, _args: argparse.Namespace) -> None:
    print('Turning RGB LEDs off and stopping motors...', flush=True)
    ctl.force_stop_motors()
    ctl.set_rgb(*OFF_RGB)
    time.sleep(0.08)


SHOW_HANDLERS: dict[str, Callable[[TrackMateShowController, argparse.Namespace], None]] = {
    'christmas': run_christmas,
    'police': run_police,
    'radar': run_radar,
    'fireworks': run_fireworks,
    'redlight': run_redlight,
    'rainbow': run_rainbow,
    'disco': run_disco,
    'breathing': run_breathing,
    'morse': run_morse,
    'off': run_off,
}


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='show_runner')
    p.add_argument('show', choices=list(SHOW_HANDLERS.keys()))
    p.add_argument('--allow-motion', action='store_true', default=False)
    p.add_argument('--quiet', action='store_true', default=False)
    p.add_argument('--duration', type=float, default=None)
    p.add_argument('--message', type=str, default='SOS')
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    spec = SHOW_MAP[args.show]
    allow_motion = bool(args.allow_motion and spec.uses_motion)
    ctl = TrackMateShowController(allow_motion=allow_motion, quiet=bool(args.quiet))

    def _on_signal(_signum: int, _frame: Any) -> None:
        ctl.stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        try:
            with open(PID_FILE, 'w', encoding='utf-8') as f:
                f.write(str(os.getpid()))
        except OSError:
            pass
        ctl.warmup(steps=6 if args.show == 'off' else 10)
        SHOW_HANDLERS[args.show](ctl, args)
        if not ctl.stop_requested and args.show != 'off':
            print('SHOW_COMPLETE', flush=True)
        return 0
    finally:
        try:
            if os.path.exists(PID_FILE):
                os.remove(PID_FILE)
        except OSError:
            pass
        ctl.close(turn_off=(args.show == 'off' or ctl.stop_requested))


if __name__ == '__main__':
    sys.exit(main())
