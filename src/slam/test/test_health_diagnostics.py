"""Unit tests for Pi 5 + Jetson health diagnostics and FastDDS anti-flood probe."""

import json
import py_compile
import re
import sys
from pathlib import Path

import pytest

from slam.api_auth import ApiAuthPolicy
from slam.health_diagnostics import (
    build_pi5_health_report,
    count_recent_failures,
    derive_peer_health_url,
    inspect_dds_udp_sockets,
    inspect_fastdds_xml,
    read_proc_net_dev,
    read_proc_net_snmp,
    read_udp_buffer_sysctls,
    run_live_flood_probe,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
JETSON_HEALTHD = REPO_ROOT / "deploy" / "jetson" / "trackmate_jetson_healthd.py"
MAC_RE = re.compile(r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}")


def _write_xml(path: Path, addresses: list[str], use_builtin: str = "false") -> str:
    addr_xml = "\n".join(f"<address>{a}</address>" for a in addresses)
    xml = f"""<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList>
        {addr_xml}
      </interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="test" is_default_profile="true">
    <rtps>
      <useBuiltinTransports>{use_builtin}</useBuiltinTransports>
      <userTransports><transport_id>udp</transport_id></userTransports>
    </rtps>
  </participant>
</profiles>
"""
    path.write_text(xml, encoding="utf-8")
    return str(path)


def test_derive_peer_health_url(monkeypatch):
    monkeypatch.delenv("TRACKMATE_JETSON_HEALTH_URL", raising=False)
    # RFC 5737 doc IP range for test safety
    assert (
        derive_peer_health_url("eth0", 2, 8091, ip_fn=lambda _: "198.51.100.1")
        == "http://198.51.100.2:8091"
    )
    assert derive_peer_health_url("eth0", 2, 8091, ip_fn=lambda _: None) is None
    assert derive_peer_health_url("eth0", 2, 8091, ip_fn=lambda _: "127.0.0.1") is None


def test_parse_proc_net_dev_and_snmp(tmp_path: Path):
    dev_file = tmp_path / "dev"
    dev_file.write_text(
        "Inter-|   Receive |  Transmit\n"
        " face |bytes packets errs drop fifo frame compressed multicast|bytes packets errs drop fifo colls carrier compressed\n"
        "  eth0: 1024 10 0 0 0 0 0 0 2048 20 0 0 0 0 0 0\n"
        " wlan0:  512  5 0 0 0 0 0 0  256  3 0 0 0 0 0 0\n",
        encoding="utf-8",
    )
    devs = read_proc_net_dev(str(dev_file))
    assert devs["eth0"] == (1024, 2048)
    assert devs["wlan0"] == (512, 256)

    snmp_file = tmp_path / "snmp"
    snmp_file.write_text(
        "Ip: Forwarding DefaultTTL ReasmFails\n"
        "Ip: 1 64 17\n"
        "Udp: InDatagrams InErrors RcvbufErrors\n"
        "Udp: 100 3 9\n",
        encoding="utf-8",
    )
    snmp = read_proc_net_snmp(str(snmp_file))
    assert snmp == {"IpReasmFails": 17, "UdpInErrors": 3, "UdpRcvbufErrors": 9}


def test_inspect_dds_udp_sockets(tmp_path: Path):
    # Port 7400 = 0x1CE8
    # 0.0.0.0 -> 00000000; 127.0.0.1 -> 0100007F; 198.51.100.1 -> 016433C6
    udp_file = tmp_path / "udp"
    udp_file.write_text(
        "  sl  local_address rem_address st\n"
        "   0: 00000000:1CE8 00000000:0000 07\n"
        "   1: 0100007F:1CE8 00000000:0000 07\n"
        "   2: 016433C6:1CE8 00000000:0000 07\n"
        "   3: 00000000:0035 00000000:0000 07\n",
        encoding="utf-8",
    )
    res = inspect_dds_udp_sockets(port=7400, eth_ip="198.51.100.1", path=str(udp_file))
    assert res["wildcard_count"] == 1
    assert res["loopback_bound"] is True
    assert res["eth_bound"] is True
    assert res["total_port_sockets"] == 3


def test_inspect_fastdds_xml_and_sysctls(tmp_path: Path):
    good = _write_xml(tmp_path / "good.xml", ["198.51.100.1", "127.0.0.1"])
    assert inspect_fastdds_xml(good, "198.51.100.1", "203.0.113.5", "198.18.0.1")["ok"] is True

    leaked_wifi = _write_xml(tmp_path / "wifi.xml", ["198.51.100.1", "127.0.0.1", "203.0.113.5"])
    res_wifi = inspect_fastdds_xml(leaked_wifi, "198.51.100.1", "203.0.113.5", "198.18.0.1")
    assert res_wifi["ok"] is False
    assert "Wi-Fi" in res_wifi["reason"]

    leaked_ts = _write_xml(tmp_path / "ts.xml", ["198.51.100.1", "127.0.0.1", "198.18.0.1"])
    res_ts = inspect_fastdds_xml(leaked_ts, "198.51.100.1", "203.0.113.5", "198.18.0.1")
    assert res_ts["ok"] is False
    assert "Tailscale" in res_ts["reason"]

    builtin = _write_xml(tmp_path / "builtin.xml", ["198.51.100.1", "127.0.0.1"], use_builtin="true")
    assert inspect_fastdds_xml(builtin, "198.51.100.1", None, None)["ok"] is False
    assert inspect_fastdds_xml(str(tmp_path / "missing.xml"), "198.51.100.1", None, None)["ok"] is False

    (tmp_path / "core").mkdir()
    (tmp_path / "ipv4").mkdir()
    (tmp_path / "core" / "rmem_max").write_text("16777216\n", encoding="utf-8")
    (tmp_path / "core" / "wmem_max").write_text("16777216\n", encoding="utf-8")
    (tmp_path / "ipv4" / "ipfrag_high_thresh").write_text("16777216\n", encoding="utf-8")
    sc = read_udp_buffer_sysctls(str(tmp_path))
    assert sc["rmem_max"] == 16777216


def test_build_pi5_health_report_healthy_and_jetson_offline(tmp_path: Path):
    xml = _write_xml(tmp_path / "ok.xml", ["198.51.100.1", "127.0.0.1"])
    ros_ctx = {
        "battery_mv": 8200,
        "battery_pct": 87,
        "battery_stale": False,
        "charging": True,
        "charging_source": "float_rail",
        "low_battery": False,
        "pose_known": True,
        "pose_uncertainty": 0.12,
        "room": "study",
        "scan_age_sec": 0.1,
        "scan_hz": 10.0,
        "recent_failures_count": 0,
        "system": {"cpu_temp_c": 49.0, "disk_used_pct": 12.0, "cpu_load_1m": 0.9},
    }
    report = build_pi5_health_report(
        ros_ctx,
        jetson_base_url="http://198.51.100.2:8091",
        xml_path=xml,
        ip_fn=lambda i: {"eth0": "198.51.100.1", "wlan0": "203.0.113.5", "tailscale0": "198.18.0.1"}.get(i),
        udp_fn=lambda port=7400, eth_ip=None: {"wildcard_count": 0, "eth_bound": True},
        sysctl_fn=lambda: {"rmem_max": 16777216, "wmem_max": 16777216, "ipfrag_high_thresh": 16777216},
        wifi_fn=lambda _: {"connected": True, "is_5ghz": True, "rssi_dbm": -53, "tx_bitrate": "292 MBit/s"},
        snapshot_fn=lambda u, t: {"ok": True, "status_code": 200, "bytes": 70000, "latency_ms": 42.0},
        json_fn=lambda u, t: (
            {
                "online": True,
                "summary": {"peak_temp_c": 51.0, "aurora_usb": True},
                "fastdds": {"xml_ok": True, "wildcard_7400": 0},
                "checks": [
                    {"host": "jetson", "category": "fastdds", "id": "fastdds_xml", "label": "FastDDS XML", "status": "ok", "value": "Verified", "detail": ""}
                ],
            },
            0.8,
        ),
    )
    assert report["overall"] == "ok"
    assert report["counts"]["fail"] == 0
    assert report["counts"]["warn"] == 0
    assert report["jetson"]["online"] is True
    assert report["jetson_eth_rtt_ms"] == 0.8
    assert not MAC_RE.search(json.dumps(report))

    # Jetson powered off (eth0 down -> no daemon warning)
    offline_rep = build_pi5_health_report(
        ros_ctx,
        jetson_base_url=None,
        xml_path=_write_xml(tmp_path / "lo.xml", ["127.0.0.1"]),
        ip_fn=lambda i: {"wlan0": "203.0.113.5", "tailscale0": "198.18.0.1"}.get(i),
        udp_fn=lambda port=7400, eth_ip=None: {"wildcard_count": 0, "eth_bound": False},
        sysctl_fn=lambda: {"rmem_max": 16777216, "wmem_max": 16777216, "ipfrag_high_thresh": 16777216},
        wifi_fn=lambda _: {"connected": True, "is_5ghz": True, "rssi_dbm": -55, "tx_bitrate": "292 MBit/s"},
        snapshot_fn=lambda u, t: {"ok": False, "status_code": 0, "bytes": 0, "latency_ms": None},
        json_fn=lambda u, t: (None, None),
    )
    assert offline_rep["jetson"]["online"] is False
    assert offline_rep["counts"]["fail"] == 0

    # Verify Jetson RPC RTT threshold (25 ms OK, 300 ms WARN)
    for rtt_val, expected in ((25.0, "ok"), (300.0, "warn")):
        rep_rtt = build_pi5_health_report(
            ros_ctx,
            jetson_base_url="http://198.51.100.2:8091",
            xml_path=xml,
            ip_fn=lambda i: {"eth0": "198.51.100.1", "wlan0": "203.0.113.5", "tailscale0": "198.18.0.1"}.get(i),
            udp_fn=lambda port=7400, eth_ip=None: {"wildcard_count": 0, "eth_bound": True},
            sysctl_fn=lambda: {"rmem_max": 16777216, "wmem_max": 16777216, "ipfrag_high_thresh": 16777216},
            wifi_fn=lambda _: {"connected": True, "is_5ghz": True, "rssi_dbm": -53, "tx_bitrate": "292 MBit/s"},
            snapshot_fn=lambda u, t: {"ok": True, "status_code": 200, "bytes": 70000, "latency_ms": 42.0},
            json_fn=lambda u, t, _r=rtt_val: ({"online": True, "summary": {}, "fastdds": {}, "checks": []}, _r),
        )
        rtt_check = next(c for c in rep_rtt["jetson"]["checks"] if c["id"] == "jetson_eth_rtt")
        assert rtt_check["status"] == expected


def test_count_recent_failures():
    now = 1_800_000_000.0
    failures = [
        {"ts": now - 60},                  # recent float
        {"ts": now - 86400 - 10},          # expired float
        {"ts": "2027-01-15T07:59:00Z"},    # check ISO parsing separately below
    ]
    assert count_recent_failures(failures[:2], max_age_sec=86400.0, now_ts=now) == 1
    assert count_recent_failures(
        [{"ts": "2026-12-31T14:00:00Z"}, {"ts": "2026-12-29T14:00:00Z"}],
        max_age_sec=86400.0,
        now_ts=1798726800.0,  # 2026-12-31T14:20:00Z
    ) == 1
    assert count_recent_failures([{"ts": "bad-ts"}, {}], now_ts=now) == 0


def test_run_live_flood_probe_thresholds():
    seq_dev = iter([
        {"eth0": (0, 0), "wlan0": (0, 0), "tailscale0": (0, 0)},
        {"eth0": (20_000_000, 0), "wlan0": (2 * 1024 * 1024, 0), "tailscale0": (0, 0)},
    ])
    seq_snmp = iter([
        {"UdpRcvbufErrors": 10, "IpReasmFails": 5},
        {"UdpRcvbufErrors": 10, "IpReasmFails": 80},
    ])
    res_fail = run_live_flood_probe(
        stream_url="http://127.0.0.1:1/unused",
        duration_sec=0.5,
        net_dev_fn=lambda: next(seq_dev),
        snmp_fn=lambda: next(seq_snmp),
    )
    assert res_fail["status"] == "fail"
    assert res_fail["pi5_wlan_rx_kb"] == 2048.0
    assert res_fail["pi5_ip_reasm_fails"] == 75
    assert res_fail["anomalies"]

    seq_ok = iter([
        {"eth0": (0, 0), "wlan0": (0, 0), "tailscale0": (0, 0)},
        {"eth0": (20_000_000, 0), "wlan0": (4096, 0), "tailscale0": (0, 0)},
    ])
    seq_snmp_ok = iter([
        {"UdpRcvbufErrors": 10, "IpReasmFails": 5},
        {"UdpRcvbufErrors": 10, "IpReasmFails": 5},
    ])
    res_ok = run_live_flood_probe(
        stream_url="http://127.0.0.1:1/unused",
        duration_sec=0.5,
        net_dev_fn=lambda: next(seq_ok),
        snmp_fn=lambda: next(seq_snmp_ok),
    )
    assert res_ok["status"] == "ok"
    assert res_ok["anomalies"] == []


def test_api_auth_policy_for_health_endpoints():
    policy = ApiAuthPolicy(master_token="master-secret", guest_token="guest-secret")
    assert policy.authorize_master(None).status_code == 401
    assert policy.authorize_master("guest-secret").status_code == 403
    assert policy.authorize_master("master-secret").allowed is True
    assert policy.authorize_post("/api/health/probe", "guest-secret").status_code == 403
    assert policy.authorize_post("/api/health/probe", "guest-secret").allowed is False
    assert policy.authorize_post("/api/health/probe", "master-secret").allowed is True


def test_jetson_healthd_compiles_and_runs_payload():
    if not JETSON_HEALTHD.exists():
        pytest.skip("deploy/jetson/trackmate_jetson_healthd.py not present")
    py_compile.compile(str(JETSON_HEALTHD), doraise=True)
    sys.path.insert(0, str(JETSON_HEALTHD.parent))
    try:
        import trackmate_jetson_healthd as jhd
        payload = jhd.collect_jetson_health()
        assert payload["ok"] is True
        assert payload["online"] is True
        assert isinstance(payload["checks"], list)
        assert not MAC_RE.search(json.dumps(payload))
    finally:
        sys.path.remove(str(JETSON_HEALTHD.parent))
