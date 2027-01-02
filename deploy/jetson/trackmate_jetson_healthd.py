#!/usr/bin/env python3
"""Lightweight read-only Jetson Orin Nano health collector bound ONLY to Ethernet.

Serves:
  GET /health        -> thermals, power mode, RAM/disk, Aurora USB/service, FastDDS checks
  GET /net_counters  -> /proc/net/dev TX byte counters for Pi 5's 2s anti-flood probe

Binds strictly to `enP8p1s0`'s runtime IPv4 address (never 0.0.0.0, Wi-Fi, or Tailscale).
No hardcoded private IPs, zero MACs/BSSIDs/SSIDs.
"""

from __future__ import annotations

import argparse
import fcntl
import glob
import ipaddress
import json
import os
import re
import shutil
import socket
import struct
import subprocess
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Optional

SIOCGIFADDR = 0x8915
DEFAULT_ETH_IFACE = "enP8p1s0"
DEFAULT_WIFI_IFACE = "wlP1p1s0"
DEFAULT_TS_IFACE = "tailscale0"
DEFAULT_PORT = 8091
DEFAULT_XML_PATH = "/home/johnk/aurora_ws/.trackmate_fastdds_jetson.xml"
AURORA_VENDOR = "3251"
AURORA_PRODUCT = "1930"
MIN_UDP_BUFFER_BYTES = 16777216
_DDS_NS = {"f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}


def get_interface_ipv4(iface: str) -> Optional[str]:
    if not iface:
        return None
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        ifreq = struct.pack("256s", iface.encode("utf-8")[:15])
        res = fcntl.ioctl(sock.fileno(), SIOCGIFADDR, ifreq)
        return socket.inet_ntoa(res[20:24])
    except OSError:
        return None
    finally:
        sock.close()


def read_net_dev(path: str = "/proc/net/dev") -> dict[str, tuple[int, int]]:
    out: dict[str, tuple[int, int]] = {}
    try:
        with open(path, "r", encoding="utf-8") as fh:
            for line in fh:
                if ":" not in line:
                    continue
                iface, rest = line.split(":", 1)
                cols = rest.split()
                if len(cols) >= 9:
                    out[iface.strip()] = (int(cols[0]), int(cols[8]))
    except OSError:
        pass
    return out


def read_net_counters(
    eth_iface: str = DEFAULT_ETH_IFACE,
    wifi_iface: str = DEFAULT_WIFI_IFACE,
    ts_iface: str = DEFAULT_TS_IFACE,
    path: str = "/proc/net/dev",
) -> dict[str, Any]:
    devs = read_net_dev(path)
    return {
        "ok": True,
        "eth_tx_bytes": devs.get(eth_iface, (0, 0))[1],
        "wifi_tx_bytes": devs.get(wifi_iface, (0, 0))[1],
        "tailscale_tx_bytes": devs.get(ts_iface, (0, 0))[1],
        "timestamp": time.time(),
    }


def _hex_le_to_ipv4(hex_ip: str) -> str:
    val = int(hex_ip, 16)
    return ".".join(str((val >> (8 * shift)) & 0xFF) for shift in range(4))


def inspect_dds_udp(port: int = 7400, eth_ip: Optional[str] = None, path: str = "/proc/net/udp") -> dict[str, Any]:
    wildcard_count = 0
    eth_bound = False
    try:
        with open(path, "r", encoding="utf-8") as fh:
            lines = fh.readlines()
    except OSError:
        return {"wildcard_count": 0, "eth_bound": False}
    for line in lines[1:]:
        cols = line.split()
        if len(cols) < 2 or ":" not in cols[1]:
            continue
        hex_ip, hex_port = cols[1].split(":", 1)
        try:
            if int(hex_port, 16) != port:
                continue
            ip_str = _hex_le_to_ipv4(hex_ip)
        except ValueError:
            continue
        if ip_str == "0.0.0.0":
            wildcard_count += 1
        elif eth_ip and ip_str == eth_ip:
            eth_bound = True
    return {"wildcard_count": wildcard_count, "eth_bound": eth_bound}


def inspect_fastdds_xml(
    xml_path: str,
    eth_ip: Optional[str],
    wifi_ip: Optional[str],
    ts_ip: Optional[str],
) -> dict[str, Any]:
    if not os.path.isfile(xml_path):
        return {"ok": False, "reason": f"Missing {xml_path}"}
    try:
        with open(xml_path, "r", encoding="utf-8") as fh:
            root = ET.fromstring(fh.read())
    except (OSError, ET.ParseError) as exc:
        return {"ok": False, "reason": f"Invalid XML: {exc}"}
    part = root.find("./f:participant", _DDS_NS)
    if part is None:
        return {"ok": False, "reason": "Missing <participant>"}
    use_builtin = (
        part.findtext("./f:rtps/f:useBuiltinTransports", default="", namespaces=_DDS_NS).strip().lower()
    )
    if use_builtin != "false":
        return {"ok": False, "reason": "useBuiltinTransports != false"}
    wl: list[str] = []
    for td in root.findall("./f:transport_descriptors/f:transport_descriptor", _DDS_NS):
        if td.findtext("f:type", default="", namespaces=_DDS_NS).strip() == "UDPv4":
            wl.extend(
                el.text.strip()
                for el in td.findall("./f:interfaceWhiteList/f:address", _DDS_NS)
                if el.text and el.text.strip()
            )
    issues = []
    if "127.0.0.1" not in wl:
        issues.append("missing 127.0.0.1")
    if eth_ip and eth_ip not in wl:
        issues.append("missing Ethernet IP")
    if wifi_ip and wifi_ip in wl:
        issues.append("Wi-Fi IP leaked")
    if ts_ip and ts_ip in wl:
        issues.append("Tailscale IP leaked")
    if issues:
        return {"ok": False, "reason": "; ".join(issues)}
    return {"ok": True, "reason": "Ethernet-only whitelist verified"}


def read_thermals(thermal_glob: str = "/sys/devices/virtual/thermal/thermal_zone*") -> dict[str, Any]:
    temps: dict[str, float] = {}
    for z in glob.glob(thermal_glob):
        try:
            with open(os.path.join(z, "type"), "r", encoding="utf-8") as fh:
                tname = fh.read().strip()
            if not (tname in ("cpu-thermal", "gpu-thermal", "tj-thermal") or tname.startswith("soc")):
                continue
            with open(os.path.join(z, "temp"), "r", encoding="utf-8") as fh:
                raw = float(fh.read().strip())
            temps[tname] = round(raw / 1000.0 if raw > 200.0 else raw, 1)
        except (OSError, ValueError):
            continue
    peak = max(temps.values()) if temps else None
    return {"zones": temps, "peak_c": peak}


def aurora_usb_present(usb_glob: str = "/sys/bus/usb/devices/*") -> bool:
    for dev in glob.glob(usb_glob):
        try:
            with open(os.path.join(dev, "idVendor"), "r", encoding="utf-8") as fv:
                vid = fv.read().strip().lower()
            with open(os.path.join(dev, "idProduct"), "r", encoding="utf-8") as fp:
                pid = fp.read().strip().lower()
            if vid == AURORA_VENDOR and pid == AURORA_PRODUCT:
                return True
        except OSError:
            continue
    return False


def _read_int(path: str) -> Optional[int]:
    try:
        with open(path, "r", encoding="utf-8") as fh:
            return int(fh.read().strip())
    except (OSError, ValueError):
        return None


def _cmd_out(args: list[str], timeout: float = 2.0) -> str:
    try:
        p = subprocess.run(args, capture_output=True, text=True, timeout=timeout, check=False)
        return (p.stdout or "").strip()
    except Exception:
        return ""


def _read_meminfo_mb() -> tuple[Optional[int], Optional[int], Optional[int], Optional[int]]:
    vals: dict[str, int] = {}
    try:
        with open("/proc/meminfo", "r", encoding="utf-8") as fh:
            for line in fh:
                if ":" in line:
                    k, rest = line.split(":", 1)
                    parts = rest.split()
                    if parts:
                        vals[k.strip()] = int(parts[0])
    except (OSError, ValueError):
        return None, None, None, None
    total = vals.get("MemTotal")
    avail = vals.get("MemAvailable", vals.get("MemFree"))
    swap_t = vals.get("SwapTotal")
    swap_f = vals.get("SwapFree")
    mem_used = round(max(0, total - avail) / 1024.0) if total is not None and avail is not None else None
    mem_tot = round(total / 1024.0) if total is not None else None
    sw_used = round(max(0, swap_t - swap_f) / 1024.0) if swap_t is not None and swap_f is not None else None
    sw_tot = round(swap_t / 1024.0) if swap_t is not None else None
    return mem_used, mem_tot, sw_used, sw_tot


def _check(cid: str, category: str, label: str, status: str, value: str, detail: str = "") -> dict[str, str]:
    return {
        "host": "jetson",
        "category": category,
        "id": cid,
        "label": label,
        "status": status,
        "value": value,
        "detail": detail,
    }


def collect_jetson_health(
    eth_iface: str = DEFAULT_ETH_IFACE,
    wifi_iface: str = DEFAULT_WIFI_IFACE,
    ts_iface: str = DEFAULT_TS_IFACE,
    xml_path: str = DEFAULT_XML_PATH,
) -> dict[str, Any]:
    eth_ip = get_interface_ipv4(eth_iface)
    wifi_ip = get_interface_ipv4(wifi_iface)
    ts_ip = get_interface_ipv4(ts_iface)

    xml_res = inspect_fastdds_xml(xml_path, eth_ip, wifi_ip, ts_ip)
    udp_res = inspect_dds_udp(port=7400, eth_ip=eth_ip)
    rmem = _read_int("/proc/sys/net/core/rmem_max")
    wmem = _read_int("/proc/sys/net/core/wmem_max")
    ifrag = _read_int("/proc/sys/net/ipv4/ipfrag_high_thresh")
    therms = read_thermals()
    peak_c = therms.get("peak_c")
    aurora_usb = aurora_usb_present()
    aurora_svc = _cmd_out(["systemctl", "is-active", "trackmate-jetson-aurora.service"]) or "inactive"
    nvp = _cmd_out(["nvpmodel", "-q"])
    nvp_first = nvp.splitlines()[0] if nvp else "unknown"
    mem_used, mem_tot, sw_used, sw_tot = _read_meminfo_mb()
    disk_pct = None
    try:
        du = shutil.disk_usage("/")
        disk_pct = round(100.0 * du.used / float(du.total), 1)
    except Exception:
        pass
    load_1m = None
    try:
        load_1m = round(os.getloadavg()[0], 2)
    except Exception:
        pass

    checks: list[dict[str, str]] = [
        _check(
            "fastdds_xml",
            "fastdds",
            "FastDDS Ethernet-only XML",
            "ok" if xml_res["ok"] else "fail",
            "Verified" if xml_res["ok"] else "Invalid",
            xml_res["reason"],
        ),
        _check(
            "dds_wildcard",
            "fastdds",
            "DDS wildcard 0.0.0.0:7400",
            "ok" if udp_res["wildcard_count"] == 0 else "warn",
            f"{udp_res['wildcard_count']} sockets",
            "Clean Ethernet-only binds" if udp_res["wildcard_count"] == 0 else "Idle ros2 daemon or un-whitelisted node",
        ),
    ]

    if aurora_svc == "active" and eth_ip:
        checks.append(
            _check(
                "aurora_dds_bind",
                "fastdds",
                "Aurora Ethernet DDS bind",
                "ok" if udp_res["eth_bound"] else "fail",
                "Bound" if udp_res["eth_bound"] else "Missing",
                f"{eth_iface}:7400",
            )
        )

    buf_ok = (
        rmem is not None
        and wmem is not None
        and ifrag is not None
        and rmem >= MIN_UDP_BUFFER_BYTES
        and wmem >= MIN_UDP_BUFFER_BYTES
        and ifrag >= MIN_UDP_BUFFER_BYTES
    )
    checks.append(
        _check(
            "udp_buffers",
            "fastdds",
            "Kernel UDP buffers",
            "ok" if buf_ok else "warn",
            f"{round(rmem / (1024 * 1024))} MB" if isinstance(rmem, int) else "unknown",
            "rmem/wmem/ipfrag >= 16 MB" if buf_ok else "Below 16 MB — apply 99-trackmate-dds.conf",
        )
    )

    checks.append(
        _check(
            "aurora_service",
            "sensors",
            "Aurora service",
            "ok" if aurora_svc == "active" else "fail",
            aurora_svc,
            "trackmate-jetson-aurora.service",
        )
    )
    checks.append(
        _check(
            "aurora_usb",
            "sensors",
            "Aurora 930 Pro USB",
            "ok" if aurora_usb else "warn",
            "Detected" if aurora_usb else "Missing",
            f"{AURORA_VENDOR}:{AURORA_PRODUCT}",
        )
    )
    if peak_c is not None:
        t_st = "fail" if peak_c >= 85.0 else ("warn" if peak_c >= 70.0 else "ok")
        checks.append(_check("thermal_peak", "system", "Thermal peak", t_st, f"{peak_c:.1f} °C", "CPU/GPU/TJ/SoC"))
    checks.append(
        _check(
            "power_mode",
            "power",
            "Power mode",
            "ok" if "maxn" in nvp_first.lower() else "warn",
            nvp_first.replace("NV Power Mode:", "").strip() or "unknown",
            "",
        )
    )
    if disk_pct is not None:
        d_st = "fail" if disk_pct >= 90.0 else ("warn" if disk_pct >= 80.0 else "ok")
        checks.append(_check("disk", "system", "NVMe /", d_st, f"{disk_pct:.1f}%", ""))

    # Wi-Fi link (no BSSID/MAC/SSID)
    iw_out = _cmd_out(["iw", "dev", wifi_iface, "link"])
    if "Connected to" in iw_out:
        freq_m = re.search(r"freq:\s*([0-9]+(?:\.[0-9]+)?)", iw_out)
        sig_m = re.search(r"signal:\s*(-?[0-9]+)\s*dBm", iw_out)
        freq = float(freq_m.group(1)) if freq_m else None
        rssi = int(sig_m.group(1)) if sig_m else None
        is_5 = freq >= 5000.0 if freq is not None else None
        w_st = "warn" if (is_5 is False or (rssi is not None and rssi < -75)) else "ok"
        band = "5 GHz" if is_5 is True else ("2.4 GHz" if is_5 is False else "Wi-Fi")
        checks.append(
            _check(
                "wifi",
                "network",
                f"Wi-Fi ({wifi_iface})",
                w_st,
                f"{band} {rssi} dBm" if rssi is not None else band,
                "" if is_5 is not False else "Not on 5 GHz",
            )
        )
    else:
        checks.append(_check("wifi", "network", f"Wi-Fi ({wifi_iface})", "warn", "Disconnected", ""))

    checks.append(
        _check(
            "tailscale",
            "network",
            "Tailscale",
            "ok" if ts_ip else "warn",
            "Online" if ts_ip else "Offline",
            "",
        )
    )

    return {
        "ok": True,
        "online": True,
        "summary": {
            "peak_temp_c": peak_c,
            "cpu_load_1m": load_1m,
            "mem_used_mb": mem_used,
            "mem_total_mb": mem_tot,
            "swap_used_mb": sw_used,
            "swap_total_mb": sw_tot,
            "disk_used_pct": disk_pct,
            "power_mode": nvp_first.replace("NV Power Mode:", "").strip(),
            "aurora_usb": aurora_usb,
            "aurora_service": aurora_svc,
        },
        "fastdds": {
            "xml_ok": xml_res["ok"],
            "wildcard_7400": udp_res["wildcard_count"],
            "eth_bound": udp_res["eth_bound"],
            "rmem_max": rmem,
            "wmem_max": wmem,
            "ipfrag_high_thresh": ifrag,
        },
        "checks": checks,
        "timestamp": time.time(),
    }


def _make_handler(eth_iface: str, wifi_iface: str, ts_iface: str, xml_path: str):
    class HealthHandler(BaseHTTPRequestHandler):
        timeout = 5.0

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, code: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)
            self.wfile.flush()

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0].rstrip("/")
            if path == "/health":
                self._send_json(200, collect_jetson_health(eth_iface, wifi_iface, ts_iface, xml_path))
            elif path == "/net_counters":
                self._send_json(200, read_net_counters(eth_iface, wifi_iface, ts_iface))
            else:
                self._send_json(404, {"ok": False, "error": f"Not found: {path}"})

    return HealthHandler


def _resolve_bind_ip(iface: str, explicit_bind: str, wait_sec: float = 20.0) -> str:
    if explicit_bind:
        addr = ipaddress.IPv4Address(explicit_bind)
        if addr.is_unspecified:
            raise ValueError("Refusing to bind 0.0.0.0; bind strictly to dedicated Ethernet IP")
        return str(addr)
    deadline = time.monotonic() + wait_sec
    while True:
        ip_str = get_interface_ipv4(iface)
        if ip_str:
            addr = ipaddress.IPv4Address(ip_str)
            if not addr.is_unspecified:
                return str(addr)
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Timed out waiting for IPv4 on {iface}")
        time.sleep(1.0)


def main() -> int:
    parser = argparse.ArgumentParser(description="Ethernet-only Jetson health collector.")
    parser.add_argument("--iface", default=DEFAULT_ETH_IFACE)
    parser.add_argument("--wifi-iface", default=DEFAULT_WIFI_IFACE)
    parser.add_argument("--ts-iface", default=DEFAULT_TS_IFACE)
    parser.add_argument("--xml", default=DEFAULT_XML_PATH)
    parser.add_argument("--bind", default="")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--once", action="store_true", help="Print JSON health snapshot and exit")
    args = parser.parse_args()

    if args.once:
        print(json.dumps(collect_jetson_health(args.iface, args.wifi_iface, args.ts_iface, args.xml), indent=2))
        return 0

    bind_ip = _resolve_bind_ip(args.iface, args.bind)
    handler = _make_handler(args.iface, args.wifi_iface, args.ts_iface, args.xml)
    server = ThreadingHTTPServer((bind_ip, args.port), handler)
    server.daemon_threads = True
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
