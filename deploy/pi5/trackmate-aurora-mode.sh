#!/usr/bin/env bash
# trackmate-aurora-mode.sh — Switch TrackMate Pi 5 between normal (Jetson Aurora)
# and temporary demo mode (local Aurora 930 Pro on Pi 5 USB) without modifying
# the default trackmate-house-nav.service boot configuration.
#
# Usage (on Pi 5):
#   trackmate-aurora-mode demo     # Transient local-camera session (enable_local_camera:=true)
#   trackmate-aurora-mode normal   # Restore default Jetson-camera service (enable_local_camera:=false)
#   trackmate-aurora-mode status   # Show mode, USB camera, publisher count, and :8080 health

set -euo pipefail

NORMAL_UNIT="trackmate-house-nav.service"
DEMO_UNIT="trackmate-house-nav-demo.service"
CONTAINER="MentorPi"
RGB_TOPIC="/ascamera/camera_publisher/rgb0/image"
AURORA_USB_ID="3251:1930"
SNAPSHOT_URL="http://127.0.0.1:8080/snapshot?topic=${RGB_TOPIC}"

usage() {
    cat <<'EOF'
Usage: trackmate-aurora-mode <demo|normal|status>

Commands:
  demo     Start a transient house-nav session with enable_local_camera:=true
           for running Aurora 930 Pro directly on Pi 5 USB. Refuses if a remote
           (Jetson) publisher is already active on /ascamera/camera_publisher/rgb0/image
           or if Aurora (3251:1930) is not plugged into Pi 5 USB.
           Does NOT modify or disable trackmate-house-nav.service (reboot always
           returns to normal Jetson mode).
  normal   Stop demo mode (if running) and restore trackmate-house-nav.service
           (enable_local_camera:=false, camera feed from Jetson).
  status   Show active mode, systemd states, USB presence, ROS publisher count,
           and :8080 snapshot status.
EOF
}

is_unit_active() {
    systemctl is-active --quiet "$1" 2>/dev/null
}

aurora_usb_present() {
    lsusb 2>/dev/null | grep -qi "${AURORA_USB_ID}"
}

local_aurora_running() {
    docker exec "${CONTAINER}" ps -eo stat=,comm= 2>/dev/null \
        | awk '$1 !~ /^Z/ && $2 == "aurora930_node" {found=1} END {exit !found}'
}

rgb_publisher_count() {
    local count
    count="$(docker exec -u ubuntu "${CONTAINER}" bash -lc \
        "source /home/ubuntu/ros2_ws/.robotrc >/dev/null 2>&1 && timeout 6 python3 -c '
import time, rclpy
from rclpy.node import Node
rclpy.init()
n = Node(\"aurora_mode_probe\")
c = 0
t0 = time.monotonic()
while time.monotonic() - t0 < 2.0:
    c = n.count_publishers(\"${RGB_TOPIC}\")
    if c > 0:
        break
    rclpy.spin_once(n, timeout_sec=0.1)
print(c)
n.destroy_node()
rclpy.shutdown()
' 2>/dev/null" | tail -n 1 || true)"
    if [[ "${count}" =~ ^[0-9]+$ ]]; then
        echo "${count}"
    else
        echo "0"
    fi
}

ensure_container_running() {
    if [ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER}" 2>/dev/null || echo false)" != "true" ]; then
        docker start "${CONTAINER}" >/dev/null
        sleep 2
    fi
}

cmd_status() {
    local normal_state demo_state enabled_state mode usb_state local_node pub_count snap_code
    normal_state="$(systemctl is-active "${NORMAL_UNIT}" 2>/dev/null || true)"
    demo_state="$(systemctl is-active "${DEMO_UNIT}" 2>/dev/null || true)"
    enabled_state="$(systemctl is-enabled "${NORMAL_UNIT}" 2>/dev/null || true)"

    if [ "${demo_state}" = "active" ]; then
        mode="demo (local Pi 5 Aurora, transient)"
    elif [ "${normal_state}" = "active" ]; then
        mode="normal (Jetson Aurora, enable_local_camera:=false)"
    else
        mode="stopped"
    fi

    usb_state="absent"
    aurora_usb_present && usb_state="present (${AURORA_USB_ID})"

    local_node="not running"
    local_aurora_running && local_node="running"

    pub_count="$(rgb_publisher_count)"
    snap_code="$(curl -sS --max-time 4 -o /dev/null -w '%{http_code}' "${SNAPSHOT_URL}" 2>/dev/null || echo 000)"

    echo "Mode:                    ${mode}"
    echo "${NORMAL_UNIT}: ${normal_state} (boot: ${enabled_state})"
    echo "${DEMO_UNIT}:   ${demo_state}"
    echo "Pi 5 USB Aurora:         ${usb_state}"
    echo "Local aurora930_node:    ${local_node}"
    echo "RGB topic publishers:    ${pub_count} (${RGB_TOPIC})"
    echo "Snapshot :8080 HTTP:     ${snap_code}"
}

cmd_demo() {
    ensure_container_running

    # 1. Guard against duplicate publishers (Jetson already publishing RGB over Ethernet)
    local pub_count
    pub_count="$(rgb_publisher_count)"
    if [ "${pub_count}" -gt 0 ] && ! local_aurora_running; then
        echo "ERROR: Remote Aurora publisher already active on ${RGB_TOPIC} (Publisher count: ${pub_count})." >&2
        echo "Refusing to start local Aurora driver to prevent duplicate publishers." >&2
        echo "First stop trackmate-jetson-aurora.service on Jetson (or disconnect Ethernet), then retry." >&2
        exit 2
    fi

    # 2. Verify Aurora 930 Pro is physically plugged into Pi 5 USB
    if ! aurora_usb_present; then
        echo "ERROR: Aurora 930 Pro (USB ${AURORA_USB_ID}) not detected on Pi 5 USB." >&2
        echo "Plug Aurora 930 Pro into a Pi 5 USB port, then retry." >&2
        exit 3
    fi

    # 3. Stop default service WITHOUT disabling it (default boot behaviour stays unchanged)
    echo "Stopping ${NORMAL_UNIT} (remains enabled for normal reboot)..."
    sudo systemctl stop "${NORMAL_UNIT}" 2>/dev/null || true
    sudo systemctl reset-failed "${NORMAL_UNIT}" 2>/dev/null || true
    sudo systemctl stop "${DEMO_UNIT}" 2>/dev/null || true
    sudo systemctl reset-failed "${DEMO_UNIT}" 2>/dev/null || true

    # 4. Clean lingering ROS nodes & FastRTPS SHM locks inside MentorPi
    docker exec -u ubuntu "${CONTAINER}" /home/ubuntu/.stop_ros.sh >/dev/null 2>&1 || true
    docker exec -u ubuntu "${CONTAINER}" /bin/bash -c 'sleep 1; rm -f /dev/shm/fastrtps_* 2>/dev/null || true'

    # 5. Launch transient demo unit with enable_local_camera:=true (identical safety/driving/rosbridge defaults)
    echo "Starting transient ${DEMO_UNIT} with enable_local_camera:=true..."
    sudo systemd-run \
        --unit="${DEMO_UNIT%.service}" \
        --description="TrackMate House Nav2 (Aurora Local Demo Mode - Transient)" \
        --property=User=pi \
        --property=Restart=on-failure \
        --property=RestartSec=10 \
        --property=TimeoutStopSec=20 \
        --property=StandardOutput=journal \
        --property=StandardError=journal \
        /usr/bin/docker exec -u ubuntu -w /home/ubuntu/ros2_ws "${CONTAINER}" \
        /bin/bash -c 'source /home/ubuntu/ros2_ws/.robotrc >/dev/null 2>&1; exec ros2 launch slam house_nav.launch.py map_name:=house start_room:=auto auto_localize:=true enable_local_camera:=true'

    sleep 2
    if is_unit_active "${DEMO_UNIT}"; then
        echo "OK: Demo mode active (${DEMO_UNIT}). Camera feed will be live on :8080 in ~12s."
        echo "To return to normal Jetson mode: trackmate-aurora-mode normal"
    else
        echo "ERROR: ${DEMO_UNIT} failed to start. Check: journalctl -u ${DEMO_UNIT} -n 30" >&2
        exit 1
    fi
}

cmd_normal() {
    echo "Stopping ${DEMO_UNIT} (if running)..."
    sudo systemctl stop "${DEMO_UNIT}" 2>/dev/null || true
    sudo systemctl reset-failed "${DEMO_UNIT}" 2>/dev/null || true

    # Ensure no orphaned local aurora930_node survives .stop_ros.sh inside MentorPi
    docker exec "${CONTAINER}" pkill -9 -f aurora930_node >/dev/null 2>&1 || true

    echo "Restoring default ${NORMAL_UNIT} (enable_local_camera:=false, Jetson camera)..."
    sudo systemctl restart "${NORMAL_UNIT}"

    sleep 2
    local normal_state enabled_state
    normal_state="$(systemctl is-active "${NORMAL_UNIT}" 2>/dev/null || true)"
    enabled_state="$(systemctl is-enabled "${NORMAL_UNIT}" 2>/dev/null || true)"
    if [ "${normal_state}" = "active" ]; then
        echo "OK: Normal Jetson mode restored (${NORMAL_UNIT}=${normal_state}, boot=${enabled_state})."
    else
        echo "ERROR: ${NORMAL_UNIT} is ${normal_state}. Check: journalctl -u ${NORMAL_UNIT} -n 30" >&2
        exit 1
    fi
}

case "${1:-}" in
    demo)
        cmd_demo
        ;;
    normal)
        cmd_normal
        ;;
    status)
        cmd_status
        ;;
    -h|--help|"")
        usage
        exit 0
        ;;
    *)
        echo "Unknown command: $1" >&2
        usage >&2
        exit 1
        ;;
esac
