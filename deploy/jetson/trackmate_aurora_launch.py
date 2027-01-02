import fcntl
import ipaddress
import os
import socket
import struct
import tempfile

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_SIOCGIFADDR = 0x8915
_ETH_PLACEHOLDER = "<!-- __ETH_ADDRESS__ -->"


def _get_interface_ipv4(iface: str):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        ifreq = struct.pack("256s", iface.encode("utf-8")[:15])
        res = fcntl.ioctl(sock.fileno(), _SIOCGIFADDR, ifreq)
        return socket.inet_ntoa(res[20:24])
    except OSError:
        return None
    finally:
        sock.close()


def _prepare_fastdds_profile(template_path: str, iface: str = "enP8p1s0",
                             out_path: str = "/home/johnk/aurora_ws/.trackmate_fastdds_jetson.xml") -> str:
    with open(template_path, "r", encoding="utf-8") as fh:
        template_xml = fh.read()

    eth_ip = _get_interface_ipv4(iface)
    valid_ip = None
    if eth_ip:
        try:
            addr = ipaddress.IPv4Address(eth_ip)
            if not addr.is_loopback and not addr.is_unspecified:
                valid_ip = str(addr)
        except ValueError:
            valid_ip = None

    if valid_ip:
        rendered = template_xml.replace(_ETH_PLACEHOLDER, f"<address>{valid_ip}</address>")
    else:
        lines = [ln for ln in template_xml.splitlines() if _ETH_PLACEHOLDER not in ln]
        rendered = "\n".join(lines) + ("\n" if template_xml.endswith("\n") else "")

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


def generate_launch_description():
    actions = []
    node_env = {}
    fastdds_template = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "fastdds_eth_only.xml",
    )
    if os.path.isfile(fastdds_template) and "FASTRTPS_DEFAULT_PROFILES_FILE" not in os.environ:
        rendered_profile = _prepare_fastdds_profile(
            fastdds_template,
            iface="enP8p1s0",
            out_path="/home/johnk/aurora_ws/.trackmate_fastdds_jetson.xml",
        )
        node_env = {
            "FASTRTPS_DEFAULT_PROFILES_FILE": rendered_profile,
            "FASTDDS_DEFAULT_PROFILES_FILE": rendered_profile,
        }
        actions.extend([
            SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", rendered_profile),
            SetEnvironmentVariable("FASTDDS_DEFAULT_PROFILES_FILE", rendered_profile),
        ])
    actions.append(
        Node(
            package="deptrum-ros-driver-aurora930",
            executable="aurora930_node",
            namespace="aurora",
            additional_env=node_env,
            parameters=[{
                "rgb_enable": LaunchConfiguration("rgb_enable", default=True),
                "ir_enable": LaunchConfiguration("ir_enable", default=True),
                "depth_enable": LaunchConfiguration("depth_enable", default=True),
                "rgbd_enable": LaunchConfiguration("rgbd_enable", default=False),
                "point_cloud_enable": LaunchConfiguration("point_cloud_enable", default=True),
                "boot_order": LaunchConfiguration("boot_order", default=1),
                "ir_fps": LaunchConfiguration("ir_fps", default=12),
                "rgb_fps": LaunchConfiguration("rgb_fps", default=15),
                "exposure_enable": LaunchConfiguration("exposure_enable", default=False),
                "exposure_time": LaunchConfiguration("exposure_time", default=1),
                "gain_enable": LaunchConfiguration("gain_enable", default=False),
                "gain_value": LaunchConfiguration("gain_value", default=20),
                "usb_port_number": LaunchConfiguration("usb_port_number", default=""),
                "threshold_size": LaunchConfiguration("threshold_size", default=110),
                "depth_correction": LaunchConfiguration("depth_correction", default=True),
                "align_mode": LaunchConfiguration("align_mode", default=True),
                "laser_power": LaunchConfiguration("laser_power", default=1.0),
                "minimum_filter_depth_value": LaunchConfiguration("minimum_filter_depth_value", default=150),
                "maximum_filter_depth_value": LaunchConfiguration("maximum_filter_depth_value", default=4000),
                "resolution_mode_index": LaunchConfiguration("resolution_mode_index", default=2),
                "log_dir": LaunchConfiguration("log_dir", default="/tmp/"),
                "stream_sdk_log_enable": LaunchConfiguration("stream_sdk_log_enable", default=False),
                "heart_enable": LaunchConfiguration("heart_enable", default=False),
                "update_file_path": LaunchConfiguration("update_file_path", default=""),
            }],
            remappings=[
                ("/aurora/depth/image_raw", "/ascamera/camera_publisher/depth0/image_raw"),
                ("/aurora/ir/camera_info", "/ascamera/camera_publisher/depth0/camera_info"),
                ("/aurora/ir/image_raw", "/ascamera/camera_publisher/ir0/image"),
                ("/aurora/points2", "/ascamera/camera_publisher/depth0/points"),
                ("/aurora/rgb/camera_info", "/ascamera/camera_publisher/rgb0/camera_info"),
                ("/aurora/rgb/image_raw", "/ascamera/camera_publisher/rgb0/image"),
            ],
            output="screen",
        ),
    )
    return LaunchDescription(actions)
