#!/usr/bin/env python3
"""Waveshare UPS Module C (3x21700) I2C fuel-gauge monitor for trackmate-jetson.

Pre-hardware draft — do NOT enable until physical board arrival and I2C bench
verification (see README.md in this directory).

Fail-safe invariant:
  - If the I2C bus, smbus2 library, or fuel-gauge address is absent (board not
    installed yet), exit gracefully with status 0 and NEVER trigger shutdown.
  - Low-battery shutdown requires sustained low voltage/percentage below
    threshold for `hold_sec` consecutive seconds while NOT charging, with
    recovery hysteresis so brief motor/GPU current spikes never cause false
    shutdowns.
"""

from __future__ import annotations

import argparse
import logging
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Callable, Optional

log = logging.getLogger('trackmate-jetson-ups')

# Default INA219 registers (standard on Waveshare UPS Module C — verify on arrival)
REG_CONFIG = 0x00
REG_SHUNT_VOLTAGE = 0x01
REG_BUS_VOLTAGE = 0x02

# Default 3S 21700 Li-ion thresholds (3.0 V/cell empty .. 4.2 V/cell full)
DEFAULT_I2C_BUS = int(os.environ.get('UPS_I2C_BUS', '7'))
DEFAULT_I2C_ADDR = int(os.environ.get('UPS_I2C_ADDR', '0x41'), 0)
DEFAULT_SHUNT_OHMS = float(os.environ.get('UPS_SHUNT_OHMS', '0.01'))
DEFAULT_EMPTY_V = float(os.environ.get('UPS_EMPTY_V', '9.3'))
DEFAULT_FULL_V = float(os.environ.get('UPS_FULL_V', '12.6'))
DEFAULT_WARN_V = float(os.environ.get('UPS_WARN_V', '10.2'))
DEFAULT_WARN_PCT = float(os.environ.get('UPS_WARN_PCT', '20.0'))
DEFAULT_SHUTDOWN_V = float(os.environ.get('UPS_SHUTDOWN_V', '9.6'))
DEFAULT_RECOVER_V = float(os.environ.get('UPS_RECOVER_V', '9.9'))
DEFAULT_SHUTDOWN_PCT = float(os.environ.get('UPS_SHUTDOWN_PCT', '10.0'))
DEFAULT_RECOVER_PCT = float(os.environ.get('UPS_RECOVER_PCT', '14.0'))
DEFAULT_HOLD_SEC = float(os.environ.get('UPS_SHUTDOWN_HOLD_SEC', '60.0'))
DEFAULT_POLL_SEC = float(os.environ.get('UPS_POLL_SEC', '5.0'))
DEFAULT_CHARGE_CURRENT_MA = float(os.environ.get('UPS_CHARGE_CURRENT_MA', '80.0'))


@dataclass
class UpsReading:
    bus_voltage_v: float
    current_ma: float
    power_w: float
    battery_pct: float
    charging: bool


@dataclass
class ShutdownConfig:
    warn_v: float = DEFAULT_WARN_V
    warn_pct: float = DEFAULT_WARN_PCT
    shutdown_v: float = DEFAULT_SHUTDOWN_V
    recover_v: float = DEFAULT_RECOVER_V
    shutdown_pct: float = DEFAULT_SHUTDOWN_PCT
    recover_pct: float = DEFAULT_RECOVER_PCT
    hold_sec: float = DEFAULT_HOLD_SEC
    dry_run: bool = False


def voltage_to_pct(voltage_v: float, empty_v: float = DEFAULT_EMPTY_V, full_v: float = DEFAULT_FULL_V) -> float:
    if full_v <= empty_v:
        return 0.0
    pct = ((voltage_v - empty_v) / (full_v - empty_v)) * 100.0
    return round(max(0.0, min(100.0, pct)), 1)


def _swap16(val: int) -> int:
    return ((val & 0xFF) << 8) | ((val >> 8) & 0xFF)


def _signed16(val: int) -> int:
    return val - 0x10000 if val & 0x8000 else val


class Ina219Reader:
    """Minimal INA219 I2C reader using smbus2 (no external vendor SDK required)."""

    def __init__(
        self,
        bus_num: int = DEFAULT_I2C_BUS,
        address: int = DEFAULT_I2C_ADDR,
        shunt_ohms: float = DEFAULT_SHUNT_OHMS,
        empty_v: float = DEFAULT_EMPTY_V,
        full_v: float = DEFAULT_FULL_V,
        charge_current_ma: float = DEFAULT_CHARGE_CURRENT_MA,
    ) -> None:
        self.bus_num = bus_num
        self.address = address
        self.shunt_ohms = shunt_ohms
        self.empty_v = empty_v
        self.full_v = full_v
        self.charge_current_ma = charge_current_ma
        self._bus = None

    def open(self) -> bool:
        dev_path = f'/dev/i2c-{self.bus_num}'
        if not os.path.exists(dev_path):
            log.warning('I2C bus %s not found — UPS Module C not installed; exiting gracefully.', dev_path)
            return False
        try:
            import smbus2  # type: ignore[import-not-found]
        except ImportError:
            log.warning('smbus2 not installed — cannot poll UPS Module C; exiting gracefully.')
            return False
        try:
            self._bus = smbus2.SMBus(self.bus_num)
            # Probe bus voltage register to confirm device is present at address
            self._bus.read_word_data(self.address, REG_BUS_VOLTAGE)
            return True
        except OSError as exc:
            log.warning(
                'UPS fuel gauge not detected at /dev/i2c-%d addr 0x%02x (%s) — exiting gracefully.',
                self.bus_num,
                self.address,
                exc,
            )
            self.close()
            return False

    def read(self) -> UpsReading:
        if self._bus is None:
            raise RuntimeError('I2C bus is not open')
        raw_bus = _swap16(self._bus.read_word_data(self.address, REG_BUS_VOLTAGE))
        raw_shunt = _signed16(_swap16(self._bus.read_word_data(self.address, REG_SHUNT_VOLTAGE)))

        # INA219: Bus voltage is bits [15:3], LSB = 4 mV; shunt LSB = 10 uV
        bus_v = ((raw_bus >> 3) * 4.0) / 1000.0
        shunt_v = raw_shunt * 1e-5
        current_a = shunt_v / self.shunt_ohms if self.shunt_ohms > 0 else 0.0
        current_ma = current_a * 1000.0
        power_w = bus_v * abs(current_a)
        pct = voltage_to_pct(bus_v, self.empty_v, self.full_v)
        # Positive shunt current convention (verify sign on physical board!)
        charging = current_ma >= self.charge_current_ma
        return UpsReading(
            bus_voltage_v=round(bus_v, 3),
            current_ma=round(current_ma, 1),
            power_w=round(power_w, 2),
            battery_pct=pct,
            charging=charging,
        )

    def close(self) -> None:
        if self._bus is not None:
            try:
                self._bus.close()
            except Exception:
                pass
            self._bus = None


class LowBatteryStateMachine:
    """Tracks warning & low-battery shutdown hold timer with hysteresis."""

    def __init__(self, cfg: ShutdownConfig) -> None:
        self.cfg = cfg
        self.warned = False
        self.low_since: Optional[float] = None
        self.shutdown_triggered = False

    def evaluate(self, reading: UpsReading, now: float) -> str:
        """Return one of: 'ok', 'warn', 'low_hold', 'shutdown'."""
        if self.shutdown_triggered:
            return 'shutdown'

        if reading.charging:
            self.low_since = None
            if reading.bus_voltage_v >= self.cfg.recover_v:
                self.warned = False
            return 'ok'

        is_low = (
            reading.bus_voltage_v <= self.cfg.shutdown_v
            or reading.battery_pct <= self.cfg.shutdown_pct
        )
        is_recovered = (
            reading.bus_voltage_v >= self.cfg.recover_v
            and reading.battery_pct >= self.cfg.recover_pct
        )

        if is_low:
            if self.low_since is None:
                self.low_since = now
            held = now - self.low_since
            if held >= self.cfg.hold_sec:
                self.shutdown_triggered = True
                return 'shutdown'
            return 'low_hold'

        if is_recovered:
            self.low_since = None

        is_warn = (
            reading.bus_voltage_v <= self.cfg.warn_v
            or reading.battery_pct <= self.cfg.warn_pct
        )
        if is_warn:
            self.warned = True
            return 'warn'
        if reading.bus_voltage_v >= self.cfg.warn_v + 0.3 and reading.battery_pct >= self.cfg.warn_pct + 3.0:
            self.warned = False
        return 'ok'


def trigger_clean_shutdown(dry_run: bool) -> None:
    if dry_run:
        log.warning('[DRY-RUN] Low-battery threshold sustained — would execute: sudo /usr/sbin/shutdown -h now')
        return
    log.critical('Low-battery threshold sustained — initiating clean Jetson shutdown now!')
    subprocess.run(['/usr/sbin/shutdown', '-h', 'now'], check=False)


def run_monitor(
    reader: Ina219Reader,
    cfg: ShutdownConfig,
    *,
    poll_sec: float = DEFAULT_POLL_SEC,
    once: bool = False,
    shutdown_fn: Callable[[bool], None] = trigger_clean_shutdown,
    max_consecutive_errors: int = 5,
) -> int:
    if not reader.open():
        return 0

    stop = False

    def _handle_sig(_signum: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    sm = LowBatteryStateMachine(cfg)
    errors = 0
    try:
        while not stop:
            try:
                reading = reader.read()
                errors = 0
            except OSError as exc:
                errors += 1
                log.warning('I2C read error (%d/%d): %s', errors, max_consecutive_errors, exc)
                if once or errors >= max_consecutive_errors:
                    log.warning('I2C device unavailable — exiting gracefully without shutdown.')
                    return 0
                time.sleep(poll_sec)
                continue

            state = sm.evaluate(reading, time.monotonic())
            log.info(
                'UPS voltage=%.3fV pct=%.1f%% current=%.1fmA power=%.2fW charging=%s state=%s',
                reading.bus_voltage_v,
                reading.battery_pct,
                reading.current_ma,
                reading.power_w,
                reading.charging,
                state,
            )
            if state == 'shutdown':
                shutdown_fn(cfg.dry_run)
                return 0
            if once:
                return 0
            time.sleep(poll_sec)
    finally:
        reader.close()
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description='Waveshare UPS Module C monitor for Jetson Orin Nano')
    p.add_argument('--bus', type=int, default=DEFAULT_I2C_BUS, help='I2C bus number (default: 7)')
    p.add_argument('--addr', type=lambda s: int(s, 0), default=DEFAULT_I2C_ADDR, help='I2C address (default: 0x41)')
    p.add_argument('--shunt-ohms', type=float, default=DEFAULT_SHUNT_OHMS, help='Shunt resistor in Ohms')
    p.add_argument('--poll-sec', type=float, default=DEFAULT_POLL_SEC, help='Polling interval in seconds')
    p.add_argument('--hold-sec', type=float, default=DEFAULT_HOLD_SEC, help='Sustained low-battery hold before shutdown')
    p.add_argument('--dry-run', action='store_true', help='Log shutdown decision without powering off')
    p.add_argument('--once', action='store_true', help='Read one sample and exit')
    return p


def main(argv: Optional[list[str]] = None) -> int:
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s')
    args = build_parser().parse_args(argv)
    reader = Ina219Reader(bus_num=args.bus, address=args.addr, shunt_ohms=args.shunt_ohms)
    cfg = ShutdownConfig(hold_sec=args.hold_sec, dry_run=bool(args.dry_run))
    return run_monitor(reader, cfg, poll_sec=args.poll_sec, once=bool(args.once))


if __name__ == '__main__':
    sys.exit(main())
