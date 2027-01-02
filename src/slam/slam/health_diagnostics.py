"""Read-only TrackMate (Pi 5) + Jetson health diagnostics and FastDDS anti-flood probe.

Pure Python stdlib (zero ROS imports). Never returns MAC addresses, BSSIDs,
SSIDs, tokens, or hardcoded private IPs.
"""

from __future__ import annotations

from datetime import datetime, timezone
import ipaddress
import json
import os
import re
import subprocess
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from typing import Any, Callable, Optional

try:
    from slam.fastdds_profile import get_interface_ipv4
except ImportError:  # pragma: no cover
    from fastdds_profile import get_interface_ipv4  # type: ignore

DEFAULT_PI5_FASTDDS_XML = "/home/ubuntu/.trackmate_state/trackmate_fastdds_pi5.xml"
DEFAULT_CAMERA_SNAPSHOT_URL = (
    "http://127.0.0.1:8080/snapshot?topic=/ascamera/camera_publisher/rgb0/image"
)
DEFAULT_CAMERA_STREAM_URL = (
    "http://127.0.0.1:8080/stream?topic=/ascamera/camera_publisher/rgb0/image&type=mjpeg&quality=70"
)
MIN_UDP_BUFFER_BYTES = 16777216
FLOOD_WARN_KB = 256.0
FLOOD_FAIL_KB = 1024.0
DROP_FAIL_COUNT = 50
CRITICAL_WILDCARD_FAIL_COUNT = 3
_DDS_NS = {"f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}


def count_recent_failures(
    failures: list[dict[str, Any]],
    *,
    max_age_sec: float = 86400.0,
    now_ts: Optional[float] = None,
) -> int:
    """Count failure records whose `ts` (epoch float/int or ISO string) is within `max_age_sec`."""
    now = float(now_ts) if now_ts is not None else time.time()
    cutoff = now - float(max_age_sec)
    count = 0
    for item in failures:
        if not isinstance(item, dict):
            continue
        raw_ts = item.get("ts")
        ts_val: Optional[float] = None
        if isinstance(raw_ts, (int, float)):
            ts_val = float(raw_ts)
        elif isinstance(raw_ts, str) and raw_ts.strip():
            s = raw_ts.strip()
            try:
                ts_val = float(s)
            except ValueError:
                try:
                    dt = datetime.fromisoformat(s.replace("Z", "+00:00"))
                    if dt.tzinfo is None:
                        dt = dt.replace(tzinfo=timezone.utc)
                    ts_val = dt.timestamp()
                except ValueError:
                    ts_val = None
        if ts_val is not None and ts_val >= cutoff:
            count += 1
    return count


def derive_peer_health_url(
    iface: str = "eth0",
    peer_last_octet: int = 2,
    port: int = 8091,
    ip_fn: Callable[[str], Optional[str]] = get_interface_ipv4,
) -> Optional[str]:
    """Derive Jetson's Ethernet-only health URL from Pi 5's `iface` IPv4."""
    env_override = os.environ.get("TRACKMATE_JETSON_HEALTH_URL", "").strip()
    if env_override:
        return env_override.rstrip("/")
    local_ip = ip_fn(iface)
    if not local_ip:
        return None
    try:
        addr = ipaddress.IPv4Address(local_ip)
    except ValueError:
        return None
    if addr.is_loopback or addr.is_unspecified:
        return None
    parts = str(addr).split(".")
    parts[3] = str(int(peer_last_octet))
    peer_ip = ".".join(parts)
    if peer_ip == str(addr):
        return None
    return f"http://{peer_ip}:{int(port)}"


def read_proc_net_dev(path: str = "/proc/net/dev") -> dict[str, tuple[int, int]]:
    """Parse `/proc/net/dev` into `{iface: (rx_bytes, tx_bytes)}`."""
    result: dict[str, tuple[int, int]] = {}
    try:
        with open(path, "r", encoding="utf-8") as fh:
            for line in fh:
                if ":" not in line:
                    continue
                iface, rest = line.split(":", 1)
                cols = rest.split()
                if len(cols) >= 9:
                    try:
                        result[iface.strip()] = (int(cols[0]), int(cols[8]))
                    except ValueError:
                        continue
    except OSError:
        return {}
    return result


def read_proc_net_snmp(path: str = "/proc/net/snmp") -> dict[str, int]:
    """Extract key UDP/IP-reassembly counters from `/proc/net/snmp`."""
    wanted = {"UdpRcvbufErrors", "UdpInErrors", "IpReasmFails"}
    out: dict[str, int] = {}
    try:
        with open(path, "r", encoding="utf-8") as fh:
            lines = [ln.strip() for ln in fh if ln.strip()]
    except OSError:
        return out
    i = 0
    while i + 1 < len(lines):
        header_parts = lines[i].split()
        value_parts = lines[i + 1].split()
        if (
            header_parts
            and value_parts
            and header_parts[0].endswith(":")
            and header_parts[0] == value_parts[0]
            and len(header_parts) == len(value_parts)
        ):
            prefix = header_parts[0][:-1]
            if prefix in ("Ip", "Udp"):
                for k, v in zip(header_parts[1:], value_parts[1:]):
                    full_key = f"{prefix}{k}" if prefix == "Ip" and not k.startswith("Ip") else k
                    if prefix == "Udp" and k in ("RcvbufErrors", "InErrors"):
                        full_key = f"Udp{k}"
                    if full_key in wanted:
                        try:
                            out[full_key] = int(v)
                        except ValueError:
                            pass
            i += 2
        else:
            i += 1
    return out


def _hex_le_to_ipv4(hex_ip: str) -> str:
    val = int(hex_ip, 16)
    return ".".join(str((val >> (8 * shift)) & 0xFF) for shift in range(4))


def inspect_dds_udp_sockets(
    port: int = 7400,
    eth_ip: Optional[str] = None,
    path: str = "/proc/net/udp",
) -> dict[str, Any]:
    """Inspect `/proc/net/udp` for DDS port binds without subprocess or sudo."""
    wildcard_count = 0
    eth_bound = False
    loopback_bound = False
    total = 0
    try:
        with open(path, "r", encoding="utf-8") as fh:
            lines = fh.readlines()
    except OSError:
        return {
            "wildcard_count": 0,
            "eth_bound": False,
            "loopback_bound": False,
            "total_port_sockets": 0,
            "readable": False,
        }
    for line in lines[1:]:
        cols = line.split()
        if len(cols) < 2 or ":" not in cols[1]:
            continue
        hex_ip, hex_port = cols[1].split(":", 1)
        try:
            sock_port = int(hex_port, 16)
        except ValueError:
            continue
        if sock_port != port:
            continue
        total += 1
        try:
            ip_str = _hex_le_to_ipv4(hex_ip)
        except ValueError:
            continue
        if ip_str == "0.0.0.0":
            wildcard_count += 1
        elif ip_str == "127.0.0.1":
            loopback_bound = True
        elif eth_ip and ip_str == eth_ip:
            eth_bound = True
    return {
        "wildcard_count": wildcard_count,
        "eth_bound": eth_bound,
        "loopback_bound": loopback_bound,
        "total_port_sockets": total,
        "readable": True,
    }


def read_udp_buffer_sysctls(base: str = "/proc/sys/net") -> dict[str, Optional[int]]:
    """Read kernel UDP receive/send buffer and IPv4 reassembly threshold sysctls."""
    paths = {
        "rmem_max": os.path.join(base, "core", "rmem_max"),
        "wmem_max": os.path.join(base, "core", "wmem_max"),
        "ipfrag_high_thresh": os.path.join(base, "ipv4", "ipfrag_high_thresh"),
    }
    out: dict[str, Optional[int]] = {}
    for key, p in paths.items():
        try:
            with open(p, "r", encoding="utf-8") as fh:
                out[key] = int(fh.read().strip())
        except (OSError, ValueError):
            out[key] = None
    return out


def inspect_fastdds_xml(
    xml_path: str,
    eth_ip: Optional[str],
    wifi_ip: Optional[str],
    ts_ip: Optional[str],
) -> dict[str, Any]:
    """Verify runtime FastDDS XML restricts UDPv4 to Ethernet + loopback only."""
    if not os.path.isfile(xml_path):
        return {"ok": False, "reason": f"Missing {xml_path}", "whitelist": []}
    try:
        with open(xml_path, "r", encoding="utf-8") as fh:
            raw = fh.read()
        root = ET.fromstring(raw)
    except (OSError, ET.ParseError) as exc:
        return {"ok": False, "reason": f"Invalid XML: {exc}", "whitelist": []}

    participant = root.find("./f:participant", _DDS_NS)
    if participant is None:
        return {"ok": False, "reason": "Missing <participant>", "whitelist": []}
    use_builtin = (
        participant.findtext("./f:rtps/f:useBuiltinTransports", default="", namespaces=_DDS_NS)
        .strip()
        .lower()
    )
    if use_builtin != "false":
        return {"ok": False, "reason": "useBuiltinTransports != false", "whitelist": []}

    whitelist: list[str] = []
    for td in root.findall("./f:transport_descriptors/f:transport_descriptor", _DDS_NS):
        ttype = td.findtext("f:type", default="", namespaces=_DDS_NS).strip()
        if ttype == "UDPv4":
            whitelist.extend(
                el.text.strip()
                for el in td.findall("./f:interfaceWhiteList/f:address", _DDS_NS)
                if el.text and el.text.strip()
            )
    issues: list[str] = []
    if "127.0.0.1" not in whitelist:
        issues.append("missing 127.0.0.1")
    if eth_ip and eth_ip not in whitelist:
        issues.append("missing Ethernet IP")
    if wifi_ip and wifi_ip in whitelist:
        issues.append("Wi-Fi IP leaked into whitelist")
    if ts_ip and ts_ip in whitelist:
        issues.append("Tailscale IP leaked into whitelist")
    if issues:
        return {"ok": False, "reason": "; ".join(issues), "whitelist": whitelist}
    return {"ok": True, "reason": "Ethernet-only whitelist verified", "whitelist": whitelist}


def read_wifi_link_summary(iface: str = "wlan0") -> dict[str, Any]:
    """Read Wi-Fi band/RSSI/bitrate without exposing BSSID, MAC, or SSID."""
    iw_bin = next(
        (p for p in ("/usr/sbin/iw", "/sbin/iw", "/usr/bin/iw") if os.path.isfile(p)),
        None,
    )
    if iw_bin:
        try:
            proc = subprocess.run(
                [iw_bin, "dev", iface, "link"],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
            out = proc.stdout or ""
            if "Connected to" in out:
                freq_m = re.search(r"freq:\s*([0-9]+(?:\.[0-9]+)?)", out)
                sig_m = re.search(r"signal:\s*(-?[0-9]+)\s*dBm", out)
                tx_m = re.search(r"tx bitrate:\s*([0-9.]+\s*[A-Za-z/]+)", out)
                freq = float(freq_m.group(1)) if freq_m else None
                rssi = int(sig_m.group(1)) if sig_m else None
                return {
                    "connected": True,
                    "freq_mhz": freq,
                    "is_5ghz": (freq >= 5000.0) if freq is not None else None,
                    "rssi_dbm": rssi,
                    "tx_bitrate": tx_m.group(1).strip() if tx_m else None,
                }
        except Exception:
            pass
    # Fallback: /proc/net/wireless
    try:
        with open("/proc/net/wireless", "r", encoding="utf-8") as fh:
            for line in fh:
                if line.strip().startswith(f"{iface}:"):
                    cols = line.split()
                    if len(cols) >= 4:
                        sig = int(float(cols[3].rstrip(".")))
                        return {
                            "connected": True,
                            "freq_mhz": None,
                            "is_5ghz": None,
                            "rssi_dbm": sig,
                            "tx_bitrate": None,
                        }
    except Exception:
        pass
    return {
        "connected": False,
        "freq_mhz": None,
        "is_5ghz": None,
        "rssi_dbm": None,
        "tx_bitrate": None,
    }


def measure_http_snapshot(url: str, timeout_sec: float = 3.0) -> dict[str, Any]:
    """Measure HTTP GET latency and byte count for a camera snapshot."""
    t0 = time.monotonic()
    try:
        req = urllib.request.Request(url, method="GET")
        with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
            data = resp.read()
            ms = round((time.monotonic() - t0) * 1000.0, 1)
            code = int(getattr(resp, "status", 200))
            return {
                "ok": code == 200 and len(data) > 1000,
                "status_code": code,
                "bytes": len(data),
                "latency_ms": ms,
            }
    except urllib.error.HTTPError as exc:
        return {
            "ok": False,
            "status_code": int(exc.code),
            "bytes": 0,
            "latency_ms": round((time.monotonic() - t0) * 1000.0, 1),
        }
    except Exception:
        return {"ok": False, "status_code": 0, "bytes": 0, "latency_ms": None}


def fetch_json_with_rtt(url: str, timeout_sec: float = 1.5) -> tuple[Optional[dict[str, Any]], Optional[float]]:
    """GET JSON from `url` and return `(parsed_dict, rtt_ms)` or `(None, None)`."""
    t0 = time.monotonic()
    try:
        req = urllib.request.Request(url, method="GET")
        with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
            raw = resp.read()
            rtt_ms = round((time.monotonic() - t0) * 1000.0, 1)
            data = json.loads(raw.decode("utf-8"))
            if isinstance(data, dict):
                return data, rtt_ms
    except Exception:
        pass
    return None, None


def _check(
    host: str,
    category: str,
    cid: str,
    label: str,
    status: str,
    value: str,
    detail: str = "",
) -> dict[str, str]:
    return {
        "host": host,
        "category": category,
        "id": cid,
        "label": label,
        "status": status,
        "value": value,
        "detail": detail,
    }


def _evaluate_flood_status(
    wifi_kb: float,
    ts_kb: float,
    udp_drop_delta: int = 0,
    reasm_delta: int = 0,
) -> str:
    if (
        wifi_kb > FLOOD_FAIL_KB
        or ts_kb > FLOOD_FAIL_KB
        or udp_drop_delta > DROP_FAIL_COUNT
        or reasm_delta > DROP_FAIL_COUNT
    ):
        return "fail"
    if wifi_kb > FLOOD_WARN_KB or ts_kb > FLOOD_WARN_KB or udp_drop_delta > 0 or reasm_delta > 0:
        return "warn"
    return "ok"


def run_live_flood_probe(
    *,
    jetson_base_url: Optional[str] = None,
    stream_url: str = DEFAULT_CAMERA_STREAM_URL,
    duration_sec: float = 2.0,
    eth_iface: str = "eth0",
    wifi_iface: str = "wlan0",
    ts_iface: str = "tailscale0",
    net_dev_fn: Callable[[], dict[str, tuple[int, int]]] = read_proc_net_dev,
    snmp_fn: Callable[[], dict[str, int]] = read_proc_net_snmp,
    json_fn: Callable[[str, float], tuple[Optional[dict[str, Any]], Optional[float]]] = fetch_json_with_rtt,
) -> dict[str, Any]:
    """Stream camera MJPEG for `duration_sec` and measure Wi-Fi/Tailscale leak deltas."""
    dur = max(0.5, min(float(duration_sec), 5.0))
    pi_before = net_dev_fn()
    snmp_before = snmp_fn()
    jet_before = json_fn(f"{jetson_base_url}/net_counters", 1.0)[0] if jetson_base_url else None

    stream_bytes = 0
    t0 = time.monotonic()
    try:
        req = urllib.request.Request(stream_url, method="GET")
        with urllib.request.urlopen(req, timeout=dur + 1.0) as resp:
            while (time.monotonic() - t0) < dur:
                chunk = resp.read(16384)
                if not chunk:
                    break
                stream_bytes += len(chunk)
    except Exception:
        pass
    elapsed = round(time.monotonic() - t0, 2)

    pi_after = net_dev_fn()
    snmp_after = snmp_fn()
    jet_after = json_fn(f"{jetson_base_url}/net_counters", 1.0)[0] if jetson_base_url else None

    def _rx_kb(iface: str) -> float:
        b = pi_before.get(iface, (0, 0))[0]
        a = pi_after.get(iface, (0, 0))[0]
        return round(max(0, a - b) / 1024.0, 1)

    pi5_eth_rx_kb = _rx_kb(eth_iface)
    pi5_wlan_rx_kb = _rx_kb(wifi_iface)
    pi5_ts_rx_kb = _rx_kb(ts_iface)
    udp_err_delta = max(0, snmp_after.get("UdpRcvbufErrors", 0) - snmp_before.get("UdpRcvbufErrors", 0))
    reasm_delta = max(0, snmp_after.get("IpReasmFails", 0) - snmp_before.get("IpReasmFails", 0))

    jetson_online = bool(jet_before and jet_after and jet_before.get("ok") and jet_after.get("ok"))
    jetson_eth_tx_kb = 0.0
    jetson_wifi_tx_kb = 0.0
    jetson_ts_tx_kb = 0.0
    if jetson_online and jet_before is not None and jet_after is not None:
        jetson_eth_tx_kb = round(
            max(0, int(jet_after.get("eth_tx_bytes", 0)) - int(jet_before.get("eth_tx_bytes", 0))) / 1024.0,
            1,
        )
        jetson_wifi_tx_kb = round(
            max(0, int(jet_after.get("wifi_tx_bytes", 0)) - int(jet_before.get("wifi_tx_bytes", 0))) / 1024.0,
            1,
        )
        jetson_ts_tx_kb = round(
            max(
                0,
                int(jet_after.get("tailscale_tx_bytes", 0))
                - int(jet_before.get("tailscale_tx_bytes", 0)),
            )
            / 1024.0,
            1,
        )

    anomalies: list[dict[str, str]] = []
    pi5_status = _evaluate_flood_status(pi5_wlan_rx_kb, pi5_ts_rx_kb, udp_err_delta, reasm_delta)
    if pi5_status != "ok":
        anomalies.append(
            _check(
                "pi5",
                "fastdds",
                "flood_probe_pi5",
                "Pi 5 FastDDS flood probe",
                pi5_status,
                f"wlan0 +{pi5_wlan_rx_kb:.0f} KB, tailscale0 +{pi5_ts_rx_kb:.0f} KB",
                f"UDP drops +{udp_err_delta}, IP reasm fails +{reasm_delta}",
            )
        )
    jet_status = (
        _evaluate_flood_status(jetson_wifi_tx_kb, jetson_ts_tx_kb)
        if jetson_online
        else "ok"
    )
    if jet_status != "ok":
        anomalies.append(
            _check(
                "jetson",
                "fastdds",
                "flood_probe_jetson",
                "Jetson FastDDS flood probe",
                jet_status,
                f"wifi +{jetson_wifi_tx_kb:.0f} KB, tailscale0 +{jetson_ts_tx_kb:.0f} KB",
                f"eth TX +{jetson_eth_tx_kb:.0f} KB",
            )
        )

    overall = "fail" if "fail" in (pi5_status, jet_status) else ("warn" if "warn" in (pi5_status, jet_status) else "ok")
    return {
        "ok": True,
        "status": overall,
        "duration_sec": elapsed,
        "stream_bytes": stream_bytes,
        "pi5_eth_rx_kb": pi5_eth_rx_kb,
        "pi5_wlan_rx_kb": pi5_wlan_rx_kb,
        "pi5_tailscale_rx_kb": pi5_ts_rx_kb,
        "pi5_udp_rcvbuf_errors": udp_err_delta,
        "pi5_ip_reasm_fails": reasm_delta,
        "jetson_online": jetson_online,
        "jetson_eth_tx_kb": jetson_eth_tx_kb,
        "jetson_wifi_tx_kb": jetson_wifi_tx_kb,
        "jetson_tailscale_tx_kb": jetson_ts_tx_kb,
        "anomalies": anomalies,
        "timestamp": time.time(),
    }


def build_pi5_health_report(
    ros_ctx: dict[str, Any],
    *,
    jetson_base_url: Optional[str] = None,
    last_probe: Optional[dict[str, Any]] = None,
    xml_path: str = DEFAULT_PI5_FASTDDS_XML,
    snapshot_url: str = DEFAULT_CAMERA_SNAPSHOT_URL,
    ip_fn: Callable[[str], Optional[str]] = get_interface_ipv4,
    xml_fn: Callable[[str, Optional[str], Optional[str], Optional[str]], dict[str, Any]] = inspect_fastdds_xml,
    udp_fn: Callable[..., dict[str, Any]] = inspect_dds_udp_sockets,
    sysctl_fn: Callable[[], dict[str, Optional[int]]] = read_udp_buffer_sysctls,
    wifi_fn: Callable[[str], dict[str, Any]] = read_wifi_link_summary,
    snapshot_fn: Callable[[str, float], dict[str, Any]] = measure_http_snapshot,
    json_fn: Callable[[str, float], tuple[Optional[dict[str, Any]], Optional[float]]] = fetch_json_with_rtt,
) -> dict[str, Any]:
    """Assemble combined Pi 5 + Jetson health report with pinned anomalies."""
    eth_ip = ip_fn("eth0")
    wifi_ip = ip_fn("wlan0")
    ts_ip = ip_fn("tailscale0")

    xml_res = xml_fn(xml_path, eth_ip, wifi_ip, ts_ip)
    udp_res = udp_fn(port=7400, eth_ip=eth_ip)
    sysctls = sysctl_fn()
    wifi = wifi_fn("wlan0")
    sys_info = ros_ctx.get("system") or {}

    checks: list[dict[str, str]] = []

    # FastDDS XML
    checks.append(
        _check(
            "pi5",
            "fastdds",
            "fastdds_xml",
            "FastDDS Ethernet-only XML",
            "ok" if xml_res.get("ok") else "fail",
            "Verified" if xml_res.get("ok") else "Invalid",
            str(xml_res.get("reason") or ""),
        )
    )

    # Wildcard 0.0.0.0:7400 DDS sockets
    wc = int(udp_res.get("wildcard_count", 0))
    wc_status = "ok" if wc == 0 else ("fail" if wc >= CRITICAL_WILDCARD_FAIL_COUNT else "warn")
    checks.append(
        _check(
            "pi5",
            "fastdds",
            "dds_wildcard",
            "DDS wildcard 0.0.0.0:7400",
            wc_status,
            f"{wc} sockets",
            "Clean Ethernet-only binds" if wc == 0 else "Un-whitelisted DDS listener detected",
        )
    )

    # Kernel UDP buffers
    rmem = sysctls.get("rmem_max")
    wmem = sysctls.get("wmem_max")
    ifrag = sysctls.get("ipfrag_high_thresh")
    buf_ok = (
        rmem is not None
        and wmem is not None
        and ifrag is not None
        and rmem >= MIN_UDP_BUFFER_BYTES
        and wmem >= MIN_UDP_BUFFER_BYTES
        and ifrag >= MIN_UDP_BUFFER_BYTES
    )
    buf_val = f"{round(rmem / (1024 * 1024))} MB" if isinstance(rmem, int) else "unknown"
    checks.append(
        _check(
            "pi5",
            "fastdds",
            "udp_buffers",
            "Kernel UDP buffers",
            "ok" if buf_ok else "warn",
            buf_val,
            "rmem/wmem/ipfrag >= 16 MB" if buf_ok else "Below 16 MB — apply 99-trackmate-dds.conf",
        )
    )

    # Camera :8080 snapshot latency
    snap = snapshot_fn(snapshot_url, 2.5)
    snap_ms = snap.get("latency_ms")
    if snap.get("ok") and snap_ms is not None:
        if snap_ms <= 500.0:
            snap_st = "ok"
        elif snap_ms <= 1500.0:
            snap_st = "warn"
        else:
            snap_st = "fail"
        checks.append(
            _check(
                "pi5",
                "latency",
                "camera_snapshot",
                "Camera :8080 snapshot",
                snap_st,
                f"{snap_ms:.0f} ms",
                f"HTTP {snap.get('status_code')} ({snap.get('bytes')} B)",
            )
        )
    else:
        checks.append(
            _check(
                "pi5",
                "latency",
                "camera_snapshot",
                "Camera :8080 snapshot",
                "fail" if eth_ip else "warn",
                "Unavailable",
                f"HTTP {snap.get('status_code')}" if snap.get("status_code") else "No frame from Aurora",
            )
        )

    # LiDAR /scan_raw
    scan_age = ros_ctx.get("scan_age_sec")
    scan_hz = ros_ctx.get("scan_hz")
    if scan_age is None or scan_age > 5.0:
        checks.append(
            _check("pi5", "sensors", "lidar_scan", "LiDAR /scan_raw", "fail", "Stale", "No recent laser scan")
        )
    elif scan_age > 2.0 or (scan_hz is not None and scan_hz < 6.0):
        checks.append(
            _check(
                "pi5",
                "sensors",
                "lidar_scan",
                "LiDAR /scan_raw",
                "warn",
                f"{scan_hz:.1f} Hz" if scan_hz is not None else f"{scan_age:.1f}s age",
                f"age {scan_age:.1f}s",
            )
        )
    else:
        checks.append(
            _check(
                "pi5",
                "sensors",
                "lidar_scan",
                "LiDAR /scan_raw",
                "ok",
                f"{scan_hz:.1f} Hz" if scan_hz is not None else "Fresh",
                f"age {scan_age:.2f}s",
            )
        )

    # Battery & charging lock
    batt_stale = bool(ros_ctx.get("battery_stale"))
    low_batt = bool(ros_ctx.get("low_battery"))
    batt_pct = ros_ctx.get("battery_pct")
    batt_mv = ros_ctx.get("battery_mv")
    charging = bool(ros_ctx.get("charging"))
    charging_src = ros_ctx.get("charging_source") or ""
    if batt_stale:
        checks.append(
            _check("pi5", "power", "battery", "Battery", "fail", "Stale", "No recent battery reading")
        )
    elif low_batt:
        checks.append(
            _check(
                "pi5",
                "power",
                "battery",
                "Battery",
                "fail",
                f"{batt_pct}%",
                f"Low battery ({batt_mv} mV)",
            )
        )
    else:
        src_note = f"charging ({charging_src})" if charging else "discharging"
        checks.append(
            _check(
                "pi5",
                "power",
                "battery",
                "Battery",
                "ok",
                f"{batt_pct}% ({batt_mv / 1000.0:.2f} V)" if isinstance(batt_mv, (int, float)) else "OK",
                src_note,
            )
        )

    # AMCL pose
    pose_known = bool(ros_ctx.get("pose_known"))
    pose_unc = ros_ctx.get("pose_uncertainty")
    room = ros_ctx.get("room") or "unknown"
    if not pose_known:
        checks.append(_check("pi5", "nav", "amcl_pose", "AMCL localization", "warn", "Unknown", "Tap Find Me"))
    elif isinstance(pose_unc, (int, float)) and pose_unc > 0.6:
        checks.append(
            _check("pi5", "nav", "amcl_pose", "AMCL localization", "warn", f"±{pose_unc:.2f} m", f"room={room}")
        )
    else:
        val = f"{room} (±{pose_unc:.2f} m)" if isinstance(pose_unc, (int, float)) else str(room)
        checks.append(_check("pi5", "nav", "amcl_pose", "AMCL localization", "ok", val, "Localized"))

    # Recent nav failures (last 24h)
    recent_fail = int(ros_ctx.get("recent_failures_count") or 0)
    checks.append(
        _check(
            "pi5",
            "nav",
            "nav_failures",
            "Nav failures (24h)",
            "warn" if recent_fail > 0 else "ok",
            str(recent_fail),
            "In last 24h" if recent_fail > 0 else "None in last 24h",
        )
    )

    # CPU temp
    temp_c = sys_info.get("cpu_temp_c")
    if isinstance(temp_c, (int, float)):
        t_st = "fail" if temp_c >= 85.0 else ("warn" if temp_c >= 75.0 else "ok")
        checks.append(
            _check("pi5", "system", "cpu_temp", "CPU temperature", t_st, f"{temp_c:.1f} °C", "")
        )

    # Disk usage
    disk_pct = sys_info.get("disk_used_pct")
    if isinstance(disk_pct, (int, float)):
        d_st = "fail" if disk_pct >= 90.0 else ("warn" if disk_pct >= 80.0 else "ok")
        checks.append(
            _check("pi5", "system", "disk", "Storage /", d_st, f"{disk_pct:.1f}%", "")
        )

    # Wi-Fi summary (no BSSID/MAC/SSID)
    if wifi.get("connected"):
        is_5 = wifi.get("is_5ghz")
        rssi = wifi.get("rssi_dbm")
        band = "5 GHz" if is_5 is True else ("2.4 GHz" if is_5 is False else "Wi-Fi")
        w_st = "ok"
        w_detail = wifi.get("tx_bitrate") or ""
        if is_5 is False:
            w_st = "warn"
            w_detail = "Not on 5 GHz"
        elif isinstance(rssi, int) and rssi < -75:
            w_st = "warn"
            w_detail = "Weak signal"
        val = f"{band} {rssi} dBm" if isinstance(rssi, int) else band
        checks.append(_check("pi5", "network", "wifi", "Wi-Fi (wlan0)", w_st, val, w_detail))
    else:
        checks.append(_check("pi5", "network", "wifi", "Wi-Fi (wlan0)", "fail", "Disconnected", ""))

    # Jetson health via Ethernet-only daemon
    jetson_eth_rtt_ms: Optional[float] = None
    jetson_report: dict[str, Any] = {
        "online": False,
        "summary": {"status": "offline"},
        "fastdds": {},
        "checks": [],
    }
    if jetson_base_url:
        j_data, j_rtt = json_fn(f"{jetson_base_url}/health", 1.5)
        if j_data and j_data.get("online") is True:
            jetson_eth_rtt_ms = j_rtt
            j_checks = list(j_data.get("checks") or [])
            if j_rtt is not None:
                rtt_st = "ok" if j_rtt <= 250.0 else "warn"
                j_checks.insert(
                    0,
                    _check(
                        "jetson",
                        "latency",
                        "jetson_eth_rtt",
                        "Pi ↔ Jetson Ethernet RPC",
                        rtt_st,
                        f"{j_rtt:.1f} ms",
                        "Dedicated 1 Gbps link (/health RPC)",
                    ),
                )
            jetson_report = {
                "online": True,
                "summary": j_data.get("summary") or {},
                "fastdds": j_data.get("fastdds") or {},
                "checks": j_checks,
            }
        elif eth_ip:
            checks.append(
                _check(
                    "jetson",
                    "system",
                    "jetson_daemon",
                    "Jetson health daemon",
                    "warn",
                    "Unreachable",
                    "eth0 up but :8091 did not respond (powered off or daemon not installed)",
                )
            )

    all_checks = checks + list(jetson_report.get("checks") or [])
    anomalies = [c for c in all_checks if c.get("status") == "fail"] + [
        c for c in all_checks if c.get("status") == "warn"
    ]
    if last_probe and isinstance(last_probe.get("anomalies"), list):
        for a in last_probe["anomalies"]:
            if isinstance(a, dict) and a.get("status") in ("fail", "warn"):
                anomalies.append(a)

    ok_count = sum(1 for c in all_checks if c.get("status") == "ok")
    warn_count = sum(1 for c in anomalies if c.get("status") == "warn")
    fail_count = sum(1 for c in anomalies if c.get("status") == "fail")
    overall = "fail" if fail_count > 0 else ("warn" if warn_count > 0 else "ok")

    return {
        "ok": True,
        "overall": overall,
        "counts": {"ok": ok_count, "warn": warn_count, "fail": fail_count},
        "anomalies": anomalies,
        "camera_snapshot_ms": snap_ms,
        "jetson_eth_rtt_ms": jetson_eth_rtt_ms,
        "pi5": {
            "online": True,
            "summary": {
                "cpu_temp_c": sys_info.get("cpu_temp_c"),
                "cpu_load_1m": sys_info.get("cpu_load_1m"),
                "mem_used_mb": sys_info.get("mem_used_mb"),
                "mem_total_mb": sys_info.get("mem_total_mb"),
                "disk_used_pct": sys_info.get("disk_used_pct"),
                "uptime_sec": sys_info.get("uptime_sec"),
                "eth_up": bool(eth_ip),
                "tailscale_up": bool(ts_ip),
                "wifi_band": "5GHz" if wifi.get("is_5ghz") is True else ("2.4GHz" if wifi.get("is_5ghz") is False else None),
                "wifi_rssi_dbm": wifi.get("rssi_dbm"),
            },
            "fastdds": {
                "xml_ok": bool(xml_res.get("ok")),
                "wildcard_7400": wc,
                "eth_bound": bool(udp_res.get("eth_bound")),
                "rmem_max": rmem,
                "wmem_max": wmem,
                "ipfrag_high_thresh": ifrag,
            },
            "checks": checks,
        },
        "jetson": jetson_report,
        "last_probe": last_probe,
        "timestamp": time.time(),
    }
