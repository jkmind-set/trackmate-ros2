#!/usr/bin/env bash
# trackmate-pi5-health.sh — Read-only health check for TrackMate Pi 5
# including FastDDS Ethernet-only & anti-flood anomaly checks.
#
# Usage (on TrackMate Pi 5):
#   trackmate-pi5-health            # Full health report (exits 0 if healthy, 1 on FAIL)
#   trackmate-pi5-health --brief    # Skip live 2s camera stream probe
#   trackmate-pi5-health --dds-only # Run only FastDDS & anti-flood section

set -u

BRIEF=0
DDS_ONLY=0
for arg in "$@"; do
    case "${arg}" in
        --brief) BRIEF=1 ;;
        --dds-only) DDS_ONLY=1 ;;
    esac
done

RGB_TOPIC="/ascamera/camera_publisher/rgb0/image"
DDS_XML="/home/ubuntu/.trackmate_state/trackmate_fastdds_pi5.xml"
SYSCTL_BIN="$(command -v sysctl 2>/dev/null || echo /sbin/sysctl)"
IW_BIN="$(command -v iw 2>/dev/null || echo /sbin/iw)"

PASS=0
WARN=0
FAIL=0

ok()   { PASS=$((PASS + 1)); printf "  [OK]   %s\n" "$*"; }
warn() { WARN=$((WARN + 1)); printf "  [WARN] %s\n" "$*"; }
fail() { FAIL=$((FAIL + 1)); printf "  [FAIL] %s\n" "$*"; }

if_rx_bytes() {
    awk -v dev="${1}:" '$1 == dev {print $2}' /proc/net/dev 2>/dev/null | head -n 1
}

read_nstat() {
    nstat -az "${1}" 2>/dev/null | awk -v k="${1}" '$1 == k {print $2}' | head -n 1
}

get_if_ipv4() {
    local cidr
    cidr="$(ip -4 -o addr show dev "$1" 2>/dev/null | awk '{print $4}' | head -n 1)"
    printf "%s" "${cidr%%/*}"
}

if [ "${DDS_ONLY}" -eq 0 ]; then
    echo "================================================================"
    echo " TrackMate Pi 5 Health Check ($(date '+%Y-%m-%d %H:%M:%S %Z'))"
    echo "================================================================"

    # 1. Host System, Power & Storage
    echo ""
    echo "[1] Host System, Power & Storage"
    HOST="$(hostname 2>/dev/null || echo unknown)"
    UPTIME="$(uptime -p 2>/dev/null || uptime)"
    LOAD="$(awk '{print $1" "$2" "$3}' /proc/loadavg 2>/dev/null || echo '?')"
    TEMP_C="$(awk '{printf "%.1f", $1/1000}' /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo '?')"
    ok "Host: ${HOST} | Uptime: ${UPTIME} | Load: ${LOAD} | Temp: ${TEMP_C}C"
    MEM_LINE="$(free -h | awk '/^Mem:/ {printf "used=%s / total=%s (avail=%s)", $3, $2, $7}')"
    ok "RAM: ${MEM_LINE}"
    ROOT_LINE="$(df -h / | awk 'NR==2 {printf "%s used / %s (%s, avail=%s)", $3, $2, $5, $4}')"
    ROOT_PCT="$(df / | awk 'NR==2 {gsub("%","",$5); print $5}')"
    if [ "${ROOT_PCT:-0}" -ge 90 ]; then
        fail "Root /: ${ROOT_LINE}"
    elif [ "${ROOT_PCT:-0}" -ge 80 ]; then
        warn "Root /: ${ROOT_LINE}"
    else
        ok "Root /: ${ROOT_LINE}"
    fi

    # 2. NetworkManager, Wi-Fi & Tailscale
    echo ""
    echo "[2] NetworkManager, Wi-Fi & Tailscale"
    if [ -x "${IW_BIN}" ]; then
        WIFI_LINK="$("${IW_BIN}" dev wlan0 link 2>/dev/null || true)"
        if echo "${WIFI_LINK}" | grep -q "Connected to"; then
            SSID="$(echo "${WIFI_LINK}" | awk -F': ' '/SSID:/ {print $2; exit}')"
            FREQ="$(echo "${WIFI_LINK}" | awk '/freq:/ {print $2; exit}')"
            SIG="$(echo "${WIFI_LINK}" | awk '/signal:/ {print $2" "$3; exit}')"
            ok "Wi-Fi (wlan0): ${SSID} ${FREQ}MHz ${SIG}"
        else
            warn "Wi-Fi (wlan0): not connected"
        fi
    else
        warn "iw not found; skipped wlan0 link check"
    fi
    ETH_IP="$(get_if_ipv4 eth0)"
    if [ -n "${ETH_IP}" ]; then
        ok "Ethernet (eth0): ${ETH_IP}"
    else
        warn "Ethernet (eth0): no IPv4 (Jetson link down or off?)"
    fi
    if command -v tailscale >/dev/null 2>&1; then
        TS_IP="$(tailscale ip -4 2>/dev/null | head -n 1 || true)"
        if [ -n "${TS_IP}" ]; then
            ok "Tailscale: active (${TS_IP})"
        else
            warn "Tailscale: no IPv4 address"
        fi
    else
        warn "Tailscale not installed"
    fi

    # 3. Services & API
    echo ""
    echo "[3] Services & Companion API"
    NAV_ST="$(systemctl is-active trackmate-house-nav.service 2>/dev/null || echo inactive)"
    if [ "${NAV_ST}" = "active" ]; then
        ok "Service trackmate-house-nav.service: active"
    else
        fail "Service trackmate-house-nav.service: ${NAV_ST}"
    fi
    DOCKER_ST="$(docker inspect -f '{{.State.Status}}' MentorPi 2>/dev/null || echo missing)"
    if [ "${DOCKER_ST}" = "running" ]; then
        ok "Container MentorPi: running"
    else
        fail "Container MentorPi: ${DOCKER_ST}"
    fi
    API_OUT="$(curl -sS --max-time 3 -w '\n%{http_code} %{time_total}' http://127.0.0.1:8090/api/status 2>/dev/null || echo -e '\n000 0')"
    API_META="$(echo "${API_OUT}" | tail -n 1)"
    API_CODE="$(echo "${API_META}" | awk '{print $1}')"
    API_TIME="$(echo "${API_META}" | awk '{print $2}')"
    if [ "${API_CODE}" = "200" ]; then
        API_SUMMARY="$(echo "${API_OUT}" | sed '$d' | python3 -c 'import sys,json; d=json.load(sys.stdin); print("room=%s batt=%smV(%s%%) charging=%s moving=%s" % (d.get("room"), d.get("battery_mv"), d.get("battery_pct"), d.get("charging"), d.get("moving")))' 2>/dev/null || echo 'ok')"
        ok "API :8090 /api/status: HTTP 200 (${API_TIME}s) ${API_SUMMARY}"
    else
        fail "API :8090 /api/status: HTTP ${API_CODE}"
    fi
fi

# 4. FastDDS Ethernet-Only & Anti-Flood Guard
echo ""
echo "[4] FastDDS Ethernet-Only & Anti-Flood Guard"
ETH_IP_ONLY="$(get_if_ipv4 eth0)"
WLAN_IP_ONLY="$(get_if_ipv4 wlan0)"
TS_IP_ONLY="$(get_if_ipv4 tailscale0)"

XML_CONTENT="$(docker exec MentorPi cat "${DDS_XML}" 2>/dev/null || true)"
if [ -z "${XML_CONTENT}" ]; then
    fail "ANOMALY: Missing FastDDS runtime profile ${DDS_XML} inside MentorPi"
else
    XML_OK=1
    XML_ERR=""
    echo "${XML_CONTENT}" | grep -q '<useBuiltinTransports>false</useBuiltinTransports>' || { XML_OK=0; XML_ERR="${XML_ERR} useBuiltinTransports!=false"; }
    echo "${XML_CONTENT}" | grep -q '<address>127\.0\.0\.1</address>' || { XML_OK=0; XML_ERR="${XML_ERR} missing-loopback"; }
    if [ -n "${ETH_IP_ONLY}" ] && ! echo "${XML_CONTENT}" | grep -q "<address>${ETH_IP_ONLY}</address>"; then
        XML_OK=0; XML_ERR="${XML_ERR} missing-eth(${ETH_IP_ONLY})"
    fi
    if [ -n "${WLAN_IP_ONLY}" ] && echo "${XML_CONTENT}" | grep -q "<address>${WLAN_IP_ONLY}</address>"; then
        XML_OK=0; XML_ERR="${XML_ERR} wifi-leaked(${WLAN_IP_ONLY})"
    fi
    if [ -n "${TS_IP_ONLY}" ] && echo "${XML_CONTENT}" | grep -q "<address>${TS_IP_ONLY}</address>"; then
        XML_OK=0; XML_ERR="${XML_ERR} tailscale-leaked(${TS_IP_ONLY})"
    fi
    if [ "${XML_OK}" -eq 1 ]; then
        ok "FastDDS XML (${DDS_XML}): Ethernet-only whitelist verified"
    else
        fail "ANOMALY: FastDDS XML invalid (${XML_ERR# })"
    fi
fi

# Audit :7400 DDS listeners (prefer sudo -n ss -unap for process attribution)
SS_LINES="$(sudo -n ss -unap 2>/dev/null || ss -una 2>/dev/null || true)"
WILDCARD_LINES="$(echo "${SS_LINES}" | awk '$4 == "0.0.0.0:7400"')"
if [ -z "${WILDCARD_LINES}" ]; then
    ok "No wildcard 0.0.0.0:7400 DDS sockets"
else
    BAD_NODES=""
    for proc in web_video_serve trackmate_api component_conta cmd_vel_watchdo odom_publisher; do
        if echo "${WILDCARD_LINES}" | grep -q "${proc}"; then
            BAD_NODES="${BAD_NODES} ${proc}"
        fi
    done
    if [ -n "${BAD_NODES}" ]; then
        fail "ANOMALY: un-whitelisted DDS node(s) bound to 0.0.0.0:7400:${BAD_NODES}"
    else
        WC_COUNT="$(echo "${WILDCARD_LINES}" | wc -l)"
        warn "ANOMALY: ${WC_COUNT} wildcard 0.0.0.0:7400 DDS socket(s) detected (non-critical/external)"
    fi
fi

if [ -x "${SYSCTL_BIN}" ]; then
    RMEM="$("${SYSCTL_BIN}" -n net.core.rmem_max 2>/dev/null || echo 0)"
    WMEM="$("${SYSCTL_BIN}" -n net.core.wmem_max 2>/dev/null || echo 0)"
    IFRAG="$("${SYSCTL_BIN}" -n net.ipv4.ipfrag_high_thresh 2>/dev/null || echo 0)"
    if [ "${RMEM:-0}" -ge 16777216 ] && [ "${WMEM:-0}" -ge 16777216 ] && [ "${IFRAG:-0}" -ge 16777216 ]; then
        ok "Kernel UDP buffers: rmem_max=${RMEM} wmem_max=${WMEM} ipfrag_high_thresh=${IFRAG}"
    else
        warn "Kernel UDP buffers below 16MB (rmem_max=${RMEM} wmem_max=${WMEM} ipfrag_high_thresh=${IFRAG}) — apply 99-trackmate-dds.conf"
    fi
else
    warn "sysctl not available to check UDP buffers"
fi

CAM_LISTENING="$(ss -tln 2>/dev/null | awk '$4 ~ /:8080$/ {print $4}' | head -n 1)"
if [ "${BRIEF}" -eq 0 ] && [ -n "${CAM_LISTENING}" ] && [ -n "${ETH_IP_ONLY}" ]; then
    SNAP_INFO="$(curl -sS --max-time 4 -o /dev/null -w '%{http_code} %{size_download} %{time_total}' "http://127.0.0.1:8080/snapshot?topic=${RGB_TOPIC}" 2>/dev/null || echo '000 0 0')"
    SNAP_CODE="$(echo "${SNAP_INFO}" | awk '{print $1}')"
    SNAP_BYTES="$(echo "${SNAP_INFO}" | awk '{print $2}')"
    SNAP_TIME="$(echo "${SNAP_INFO}" | awk '{print $3}')"
    if [ "${SNAP_CODE}" = "200" ] && [ "${SNAP_BYTES:-0}" -gt 5000 ]; then
        SNAP_TIER="$(awk -v t="${SNAP_TIME:-0}" 'BEGIN{if(t<=0.5) print "ok"; else if(t<=1.5) print "warn"; else print "fail"}')"
        if [ "${SNAP_TIER}" = "ok" ]; then
            ok "Camera :8080 snapshot: HTTP 200 (${SNAP_BYTES} bytes in ${SNAP_TIME}s)"
        elif [ "${SNAP_TIER}" = "warn" ]; then
            warn "Camera :8080 snapshot slow: HTTP 200 (${SNAP_BYTES} bytes in ${SNAP_TIME}s)"
        else
            fail "ANOMALY: Camera :8080 snapshot very slow: HTTP 200 (${SNAP_BYTES} bytes in ${SNAP_TIME}s)"
        fi
    else
        warn "Camera :8080 snapshot: HTTP ${SNAP_CODE} (${SNAP_BYTES} bytes) — Jetson Aurora off?"
    fi

    RX_ETH_B="$(if_rx_bytes eth0)"; RX_ETH_B="${RX_ETH_B:-0}"
    RX_WLAN_B="$(if_rx_bytes wlan0)"; RX_WLAN_B="${RX_WLAN_B:-0}"
    RX_TS_B="$(if_rx_bytes tailscale0)"; RX_TS_B="${RX_TS_B:-0}"
    RCV_ERR_B="$(read_nstat UdpRcvbufErrors)"; RCV_ERR_B="${RCV_ERR_B:-0}"
    REASM_B="$(read_nstat IpReasmFails)"; REASM_B="${REASM_B:-0}"

    curl -sS --max-time 2 -o /dev/null "http://127.0.0.1:8080/stream?topic=${RGB_TOPIC}&type=mjpeg&quality=70" 2>/dev/null || true

    RX_ETH_A="$(if_rx_bytes eth0)"; RX_ETH_A="${RX_ETH_A:-0}"
    RX_WLAN_A="$(if_rx_bytes wlan0)"; RX_WLAN_A="${RX_WLAN_A:-0}"
    RX_TS_A="$(if_rx_bytes tailscale0)"; RX_TS_A="${RX_TS_A:-0}"
    RCV_ERR_A="$(read_nstat UdpRcvbufErrors)"; RCV_ERR_A="${RCV_ERR_A:-0}"
    REASM_A="$(read_nstat IpReasmFails)"; REASM_A="${REASM_A:-0}"

    D_ETH_KB="$(( (RX_ETH_A - RX_ETH_B) / 1024 ))"
    D_WLAN_KB="$(( (RX_WLAN_A - RX_WLAN_B) / 1024 ))"
    D_TS_KB="$(( (RX_TS_A - RX_TS_B) / 1024 ))"
    D_RCV_ERR="$(( RCV_ERR_A - RCV_ERR_B ))"
    D_REASM="$(( REASM_A - REASM_B ))"

    if [ "${D_WLAN_KB}" -gt 1024 ] || [ "${D_TS_KB}" -gt 1024 ]; then
        fail "ANOMALY: FastDDS flood on Wi-Fi/Tailscale during 2s stream (wlan0=+${D_WLAN_KB}KB, tailscale0=+${D_TS_KB}KB, eth0=+${D_ETH_KB}KB)"
    elif [ "${D_WLAN_KB}" -gt 256 ] || [ "${D_TS_KB}" -gt 256 ]; then
        warn "Elevated Wi-Fi/Tailscale RX during 2s stream (wlan0=+${D_WLAN_KB}KB, tailscale0=+${D_TS_KB}KB, eth0=+${D_ETH_KB}KB)"
    else
        ok "No DDS flood during 2s stream (eth0=+${D_ETH_KB}KB, wlan0=+${D_WLAN_KB}KB, tailscale0=+${D_TS_KB}KB)"
    fi

    if [ "${D_RCV_ERR}" -gt 50 ] || [ "${D_REASM}" -gt 50 ]; then
        fail "ANOMALY: Kernel UDP/IP-reassembly drops during 2s stream (UdpRcvbufErrors=+${D_RCV_ERR}, IpReasmFails=+${D_REASM})"
    elif [ "${D_RCV_ERR}" -gt 0 ] || [ "${D_REASM}" -gt 0 ]; then
        warn "Minor kernel UDP/IP-reassembly drops during 2s stream (UdpRcvbufErrors=+${D_RCV_ERR}, IpReasmFails=+${D_REASM})"
    else
        ok "Kernel UDP/IP-reassembly drops during 2s stream: 0"
    fi
fi

echo ""
echo "================================================================"
printf " Summary: %d OK | %d WARN | %d FAIL\n" "${PASS}" "${WARN}" "${FAIL}"
echo "================================================================"

[ "${FAIL}" -eq 0 ]
