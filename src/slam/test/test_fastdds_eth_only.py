"""Regression tests for TrackMate FastDDS Ethernet-only templates, renderer, and sysctl."""

import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from slam.fastdds_profile import (
    DEFAULT_PI5_PROFILE_OUT,
    ETH_PLACEHOLDER,
    get_interface_ipv4,
    main as fastdds_cli_main,
    prepare_fastdds_profile,
    render_fastdds_profile,
)
from slam.health_diagnostics import DEFAULT_PI5_FASTDDS_XML

REPO_ROOT = Path(__file__).resolve().parents[3]
PI5_XML = REPO_ROOT / "src" / "slam" / "config" / "fastdds_eth_only.xml"
JETSON_XML = REPO_ROOT / "deploy" / "jetson" / "fastdds_eth_only.xml"
PI5_SYSCTL = REPO_ROOT / "deploy" / "pi5" / "99-trackmate-dds.conf"
JETSON_SYSCTL = REPO_ROOT / "deploy" / "jetson" / "99-trackmate-dds.conf"
PI5_HEALTH = REPO_ROOT / "deploy" / "pi5" / "trackmate-pi5-health.sh"
JETSON_HEALTH = REPO_ROOT / "deploy" / "jetson" / "trackmate-jetson-health.sh"

NS = {"f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
PRIVATE_IPV4_RE = re.compile(r"\b(?:10\.\d{1,3}|192\.168|100\.(?:6[4-9]|[7-9]\d|1[01]\d|12[0-7]))\.\d{1,3}\.\d{1,3}\b")


def _parse_profile_text(text: str):
    root = ET.fromstring(text)
    descriptors = {}
    for td in root.findall("./f:transport_descriptors/f:transport_descriptor", NS):
        tid = td.findtext("f:transport_id", default="", namespaces=NS).strip()
        ttype = td.findtext("f:type", default="", namespaces=NS).strip()
        descriptors[tid] = (ttype, td)

    participant = root.find("./f:participant", NS)
    assert participant is not None
    assert participant.attrib.get("is_default_profile") == "true"

    use_builtin = participant.findtext("./f:rtps/f:useBuiltinTransports", namespaces=NS)
    assert use_builtin == "false"

    user_ids = [
        el.text.strip()
        for el in participant.findall("./f:rtps/f:userTransports/f:transport_id", NS)
        if el.text
    ]
    assert set(user_ids) == set(descriptors.keys())
    return descriptors


def _check_template(path: Path):
    text = path.read_text(encoding="utf-8")
    assert not PRIVATE_IPV4_RE.search(text), f"Unexpected private IPv4 literal in {path}"
    assert ETH_PLACEHOLDER in text

    descriptors = _parse_profile_text(text)
    types = {t for t, _ in descriptors.values()}
    assert types == {"UDPv4", "SHM"}

    udp_td = next(td for t, td in descriptors.values() if t == "UDPv4")
    whitelist = [
        el.text.strip()
        for el in udp_td.findall("./f:interfaceWhiteList/f:address", NS)
        if el.text
    ]
    assert whitelist == ["127.0.0.1"]
    assert int(udp_td.findtext("f:sendBufferSize", namespaces=NS)) >= 4194304
    assert int(udp_td.findtext("f:receiveBufferSize", namespaces=NS)) >= 4194304


def test_pi5_template():
    if not PI5_XML.exists():
        pytest.skip("Pi 5 template not present")
    _check_template(PI5_XML)


def test_jetson_template():
    if not JETSON_XML.exists():
        pytest.skip("deploy/jetson template not present in this environment")
    _check_template(JETSON_XML)


def test_render_with_eth_ipv4_and_fallback(tmp_path: Path):
    template = PI5_XML.read_text(encoding="utf-8")

    # RFC 5737 documentation IP for safe testing
    rendered_with_eth = render_fastdds_profile(template, "198.51.100.1")
    assert ETH_PLACEHOLDER not in rendered_with_eth
    descs = _parse_profile_text(rendered_with_eth)
    udp_td = next(td for t, td in descs.values() if t == "UDPv4")
    whitelist = [el.text.strip() for el in udp_td.findall("./f:interfaceWhiteList/f:address", NS)]
    assert whitelist == ["198.51.100.1", "127.0.0.1"]

    # Fallback when Ethernet is down -> loopback-only valid XML
    rendered_lo_only = render_fastdds_profile(template, None)
    assert ETH_PLACEHOLDER not in rendered_lo_only
    descs_lo = _parse_profile_text(rendered_lo_only)
    udp_td_lo = next(td for t, td in descs_lo.values() if t == "UDPv4")
    whitelist_lo = [el.text.strip() for el in udp_td_lo.findall("./f:interfaceWhiteList/f:address", NS)]
    assert whitelist_lo == ["127.0.0.1"]

    # Invalid/loopback eth_ipv4 also drops placeholder cleanly
    assert render_fastdds_profile(template, "127.0.0.1") == rendered_lo_only
    assert render_fastdds_profile(template, "not-an-ip") == rendered_lo_only

    # prepare_fastdds_profile writes atomically to out_path
    out_file = tmp_path / "rendered.xml"
    written = prepare_fastdds_profile(str(PI5_XML), iface="nonexistent_iface0", out_path=str(out_file))
    assert written == str(out_file)
    assert out_file.exists()
    assert _parse_profile_text(out_file.read_text(encoding="utf-8"))


def test_get_interface_ipv4():
    assert get_interface_ipv4("lo") == "127.0.0.1"
    assert get_interface_ipv4("nonexistent_iface0") is None
    assert get_interface_ipv4("") is None


def test_cli_main_renders_valid_xml(tmp_path: Path):
    if not PI5_XML.exists():
        pytest.skip("Pi 5 template not present")
    out_file = tmp_path / "cli_rendered.xml"
    rc = fastdds_cli_main(
        ["--template", str(PI5_XML), "--iface", "lo", "--out", str(out_file)]
    )
    assert rc == 0
    assert out_file.exists()
    assert _parse_profile_text(out_file.read_text(encoding="utf-8"))


def _parse_sysctl(path: Path) -> dict[str, int]:
    values = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        k, v = line.split("=", 1)
        values[k.strip()] = int(v.strip())
    return values


def test_dds_sysctl_configs():
    found = False
    for path in (PI5_SYSCTL, JETSON_SYSCTL):
        if not path.exists():
            continue
        found = True
        vals = _parse_sysctl(path)
        assert vals["net.core.rmem_max"] >= 16777216
        assert vals["net.core.wmem_max"] >= 16777216
        assert vals["net.ipv4.ipfrag_high_thresh"] >= 16777216
    if not found:
        pytest.skip("deploy/ sysctl files not present in this environment")


def test_health_scripts_fastdds_flood_checks():
    found = False
    required_tokens = ("0.0.0.0:7400", "rmem_max", "ipfrag_high_thresh", "ANOMALY")
    for path in (PI5_HEALTH, JETSON_HEALTH):
        if not path.exists():
            continue
        found = True
        res = subprocess.run(["bash", "-n", str(path)], capture_output=True, text=True)
        assert res.returncode == 0, f"bash -n failed for {path}: {res.stderr}"
        text = path.read_text(encoding="utf-8")
        for tok in required_tokens:
            assert tok in text, f"Missing {tok!r} in {path}"
    if PI5_HEALTH.exists():
        pi5_text = PI5_HEALTH.read_text(encoding="utf-8")
        assert not PRIVATE_IPV4_RE.search(pi5_text), "Unexpected private IPv4 literal in Pi 5 health script"
        assert "wlan0" in pi5_text and "tailscale0" in pi5_text
    if JETSON_HEALTH.exists():
        jet_text = JETSON_HEALTH.read_text(encoding="utf-8")
        assert "wlP1p1s0" in jet_text and "tailscale0" in jet_text
    if not found:
        pytest.skip("deploy/ health scripts not present in this environment")


def test_fastdds_runtime_xml_not_in_tmp():
    assert not DEFAULT_PI5_PROFILE_OUT.startswith("/tmp/")
    assert not DEFAULT_PI5_FASTDDS_XML.startswith("/tmp/")
    files_to_check = [
        REPO_ROOT / "deploy" / "jetson" / "trackmate_aurora_launch.py",
        REPO_ROOT / "deploy" / "jetson" / "trackmate_jetson_healthd.py",
        PI5_HEALTH,
        JETSON_HEALTH,
        REPO_ROOT / "deploy" / "pi5" / "trackmate-house-nav.service",
        REPO_ROOT / "src" / "slam" / "launch" / "house_nav.launch.py",
    ]
    for path in files_to_check:
        if not path.exists():
            continue
        text = path.read_text(encoding="utf-8")
        assert "/tmp/trackmate_fastdds_" not in text, f"Found /tmp FastDDS XML path in {path}"


def test_wifi_5g_prefer_script_syntax_and_sec_clean():
    script = REPO_ROOT / "deploy" / "pi5" / "trackmate-wifi-5g-prefer.sh"
    if not script.exists():
        pytest.skip("deploy/pi5/trackmate-wifi-5g-prefer.sh not present in this environment")
    res = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True)
    assert res.returncode == 0, f"bash -n failed for {script}: {res.stderr}"
    text = script.read_text(encoding="utf-8")
    assert not PRIVATE_IPV4_RE.search(text), "Unexpected private IPv4 literal in 5 GHz prefer script"
    assert "moving" in text and "band" in text and "4900" in text
