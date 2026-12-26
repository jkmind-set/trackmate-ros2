# Waveshare UPS Module C (Jetson Orin) — Pre-Hardware Prep

> **Status:** Draft scaffolding only — **not deployed or enabled on `trackmate-jetson` yet.**
> The Waveshare UPS Module C (3×21700, I2C fuel gauge) has not arrived/been installed yet.

---

## Files
- [`jetson_ups_monitor.py`](jetson_ups_monitor.py): Polls the I2C fuel gauge, logs voltage / % / current / power / charging state, and performs a clean shutdown after a sustained low-battery hold (`60 s` default) with hysteresis. **Fail-safe:** if the I2C bus or device address is absent, it logs a warning and exits cleanly (`0`) without shutting down.
- [`trackmate-jetson-ups.service`](trackmate-jetson-ups.service): Draft systemd unit (defaults to `--dry-run` until hardware calibration is confirmed).
- [`tests/test_jetson_ups_monitor.py`](tests/test_jetson_ups_monitor.py): Unit tests for missing-I2C fail-safe, hysteresis, charging suppression, and sustained low-battery shutdown.

---

## Assumptions to Verify on Board Arrival (Before Enabling)

| # | Assumption in Draft | How to Verify on Arrival |
| --- | --- | --- |
| 1 | **I2C Bus (`7`)**: Jetson Orin Nano 40-pin header pins 3 (`SDA`) / 5 (`SCL`) map to `/dev/i2c-7` (pins 27/28 map to `/dev/i2c-1`) | Run `sudo i2cdetect -y -r 7` and `sudo i2cdetect -y -r 1` on `trackmate-jetson` |
| 2 | **Fuel Gauge IC & Address (`INA219` at `0x41` or `0x42`)** | Confirm the detected hex address from `i2cdetect` and Waveshare wiki schematic; set `UPS_I2C_ADDR` if different |
| 3 | **Shunt Resistor Value (`0.01 Ω`) & Current Sign (`+` = charging)** | Compare `--once` output against a multimeter + Waveshare's reference script while plugged in vs. discharging; adjust `UPS_SHUNT_OHMS` or invert sign if needed |
| 4 | **3×21700 Pack Voltage Curve (`9.3 V` empty – `12.6 V` full, warn `10.2 V` / `20%`, shutdown `9.6 V` / `10%`, recover `9.9 V` / `14%`, hold `60 s`)** | Confirm cell polarity and full/cutoff voltages for the installed 21700 cells before removing `--dry-run` |

---

## Bench Bringup Steps (When Hardware Arrives)

1. Verify `smbus2` and I2C tools on `trackmate-jetson`:
   ```bash
   sudo apt-get install -y i2c-tools python3-smbus2
   sudo i2cdetect -y -r 7
   ```
2. Run a single-shot probe without modifying systemd:
   ```bash
   python3 jetson_ups_monitor.py --bus 7 --addr 0x41 --once --dry-run
   ```
3. Verify `--dry-run` readings match multimeter voltage and flip `charging=True/False` accurately when plugging/unplugging power.
4. Only after bench validation passes, install to `/usr/local/bin/jetson_ups_monitor.py`, create `/etc/trackmate/jetson-ups.env` with verified `UPS_I2C_BUS`/`UPS_I2C_ADDR`/`UPS_SHUNT_OHMS`, remove `--dry-run` from `trackmate-jetson-ups.service`, and enable the service.
