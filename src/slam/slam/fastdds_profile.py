"""Runtime FastDDS Ethernet-only profile renderer (IP-free templates -> persistent XML).

FastDDS 2.6.x (ROS 2 Humble on Pi 5) requires dotted IPv4 addresses—not interface
names—inside <interfaceWhiteList><address>. Resolving the active Ethernet IPv4
at launch keeps Git strictly free of private IPs while working identically on
both Humble (FastDDS 2.6) and Jazzy (FastDDS 2.14).
"""

from __future__ import annotations

import argparse
import fcntl
import ipaddress
import os
import socket
import struct
import tempfile
from pathlib import Path
from typing import Optional, Sequence

SIOCGIFADDR = 0x8915
ETH_PLACEHOLDER = "<!-- __ETH_ADDRESS__ -->"
DEFAULT_PI5_PROFILE_OUT = "/home/ubuntu/.trackmate_state/trackmate_fastdds_pi5.xml"


def get_interface_ipv4(iface: str) -> Optional[str]:
    """Return the IPv4 address assigned to network interface `iface`, or None."""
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


def render_fastdds_profile(template_xml: str, eth_ipv4: Optional[str]) -> str:
    """Replace the Ethernet placeholder with `<address>{eth_ipv4}</address>` if valid.

    When `eth_ipv4` is None or loopback, strips the placeholder line so the
    resulting XML restricts UDPv4 to 127.0.0.1 (+ SHM).
    """
    valid_ip: Optional[str] = None
    if eth_ipv4:
        try:
            addr = ipaddress.IPv4Address(eth_ipv4.strip())
            if not addr.is_loopback and not addr.is_unspecified:
                valid_ip = str(addr)
        except ValueError:
            valid_ip = None

    if valid_ip:
        return template_xml.replace(ETH_PLACEHOLDER, f"<address>{valid_ip}</address>")

    lines = [ln for ln in template_xml.splitlines() if ETH_PLACEHOLDER not in ln]
    suffix = "\n" if template_xml.endswith("\n") else ""
    return "\n".join(lines) + suffix


def prepare_fastdds_profile(
    template_path: str,
    iface: str = "eth0",
    out_path: str = DEFAULT_PI5_PROFILE_OUT,
) -> str:
    """Render `template_path` with `iface`'s IPv4 atomically to `out_path`."""
    with open(template_path, "r", encoding="utf-8") as fh:
        template_xml = fh.read()

    eth_ipv4 = get_interface_ipv4(iface)
    rendered = render_fastdds_profile(template_xml, eth_ipv4)

    out_dir = os.path.dirname(os.path.abspath(out_path))
    os.makedirs(out_dir, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".trackmate_dds_", suffix=".xml", dir=out_dir)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(rendered)
        os.chmod(tmp_path, 0o644)
        os.replace(tmp_path, out_path)
    except BaseException:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise
    return out_path


def main(argv: Optional[Sequence[str]] = None) -> int:
    default_template = str(
        Path(__file__).resolve().parents[1] / "config" / "fastdds_eth_only.xml"
    )
    parser = argparse.ArgumentParser(
        description="Render TrackMate FastDDS Ethernet-only XML profile."
    )
    parser.add_argument("--template", default=default_template)
    parser.add_argument("--iface", default="eth0")
    parser.add_argument("--out", default=DEFAULT_PI5_PROFILE_OUT)
    args = parser.parse_args(argv)
    print(prepare_fastdds_profile(args.template, iface=args.iface, out_path=args.out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
