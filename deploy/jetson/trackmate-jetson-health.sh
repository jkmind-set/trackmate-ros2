#!/usr/bin/env bash
# trackmate-jetson-health.sh — Read-only health check for trackmate-jetson
# (NVIDIA Jetson Orin Nano Super vision coprocessor).
#
# Usage (on trackmate-jetson):
#   trackmate-jetson-health           # Full health report (exits 0 if healthy, 1 on FAIL)
#   trackmate-jetson-health --brief   # Skip slow checks (Pi :8080 snapshot & APT count)

set -u

BRIEF=0
if [ "${1:-}" = "--brief" ]; then
    BRIEF=1
fi

PI5_ETH_IP="10.42.0.1"
AURORA_USB_ID="3251:1930"
RGB_TOPIC="/ascamera/camera_publisher/rgb0/image"

PASS=0
WARN=0
FAIL=0

ok()   { PASS=$((PASS + 1)); printf "  [OK]   %s\n" "$*"; }
warn() { WARN=$((WARN + 1)); printf "  [WARN] %s\n" "$*"; }
fail() { FAIL=$((FAIL + 1)); printf "  [FAIL] %s\n" "$*"; }

echo "================================================================"
echo " TrackMate Jetson Health Check ($(date '+%Y-%m-%d %H:%M:%S %Z'))"
echo "================================================================"

# 1. System, L4T & Power Mode
echo ""
echo "[1] System & Power"
HOST="$(hostname 2>/dev/null || echo unknown)"
KERNEL="$(uname -r 2>/dev/null || echo unknown)"
UPTIME="$(uptime -p 2>/dev/null || uptime)"
LOAD="$(awk '{print $1" "$2" "$3}' /proc/loadavg 2>/dev/null || echo '?')"
L4T="$(head -n 1 /etc/nv_tegra_release 2>/dev/null | sed -E 's/.*R([0-9]+).*REVISION: ([0-9.]+).*/R\1.\2/' || echo unknown)"
TARGET="$(systemctl get-default 2>/dev/null || echo unknown)"
NVP="$(nvpmodel -q 2>/dev/null | head -n 1 || echo 'unknown')"
ok "Host: ${HOST} | L4T: ${L4T} | Kernel: ${KERNEL}"
ok "Uptime: ${UPTIME} | Load: ${LOAD} | Target: ${TARGET}"
if echo "${NVP}" | grep -qi "MAXN"; then
    ok "Power mode: ${NVP}"
else
    warn "Power mode: ${NVP} (expected MAXN_SUPER)"
fi

# 2. Thermals
echo ""
echo "[2] Thermals"
MAX_TEMP=0
THERM_LINE=""
for z in /sys/devices/virtual/thermal/thermal_zone*; do
    [ -r "${z}/type" ] && [ -r "${z}/temp" ] || continue
    t="$(cat "${z}/type" 2>/dev/null)"
    raw="$(cat "${z}/temp" 2>/dev/null)"
    case "${t}" in
        cpu-thermal|gpu-thermal|tj-thermal|soc*-thermal)
            c="$(awk -v v="${raw}" 'BEGIN{printf "%.1f", v/1000}')"
            ci="$(awk -v v="${raw}" 'BEGIN{printf "%d", v/1000}')"
            [ "${ci}" -gt "${MAX_TEMP}" ] && MAX_TEMP="${ci}"
            THERM_LINE="${THERM_LINE}${t}=${c}C "
            ;;
    esac
done
if [ -z "${THERM_LINE}" ]; then
    warn "No thermal zones readable"
elif [ "${MAX_TEMP}" -ge 85 ]; then
    fail "High thermal peak (${MAX_TEMP}C): ${THERM_LINE}"
elif [ "${MAX_TEMP}" -ge 70 ]; then
    warn "Warm thermal peak (${MAX_TEMP}C): ${THERM_LINE}"
else
    ok "${THERM_LINE}"
fi

# 3. Memory, Swap & NVMe
echo ""
echo "[3] Memory, Swap & Storage"
MEM_INFO="$(free -h | awk '/^Mem:/ {printf "used=%s / total=%s (avail=%s)", $3, $2, $7}')"
SWAP_INFO="$(free -h | awk '/^Swap:/ {printf "used=%s / total=%s", $3, $2}')"
SWAPPINESS="$(cat /proc/sys/vm/swappiness 2>/dev/null || echo '?')"
ok "RAM: ${MEM_INFO}"
if free | awk '/^Swap:/ {exit ($2 > 0 ? 0 : 1)}'; then
    ok "Swap: ${SWAP_INFO} (swappiness=${SWAPPINESS})"
else
    warn "Swap: none configured"
fi

ROOT_LINE="$(df -h / | awk 'NR==2 {printf "%s used / %s (%s, avail=%s)", $3, $2, $5, $4}')"
ROOT_PCT="$(df / | awk 'NR==2 {gsub("%","",$5); print $5}')"
if [ "${ROOT_PCT:-0}" -ge 90 ]; then
    fail "NVMe /: ${ROOT_LINE}"
elif [ "${ROOT_PCT:-0}" -ge 80 ]; then
    warn "NVMe /: ${ROOT_LINE}"
else
    ok "NVMe /: ${ROOT_LINE}"
fi

# 4. Networking (Wi-Fi 5 GHz, Pi 5 Ethernet, Tailscale)
echo ""
echo "[4] Networking"
WIFI_IF="wlP1p1s0"
WIFI_LINK="$(iw dev "${WIFI_IF}" link 2>/dev/null || true)"
if echo "${WIFI_LINK}" | grep -q "Connected to"; then
    SSID="$(echo "${WIFI_LINK}" | awk -F': ' '/SSID:/ {print $2; exit}')"
    FREQ="$(echo "${WIFI_LINK}" | awk '/freq:/ {print $2; exit}')"
    SIG="$(echo "${WIFI_LINK}" | awk '/signal:/ {print $2" "$3; exit}')"
    TX="$(echo "${WIFI_LINK}" | awk -F': ' '/tx bitrate:/ {print $2; exit}' | awk '{print $1" "$2}')"
    REG="$(iw reg get 2>/dev/null | awk '/^country / {print $2; exit}' | tr -d ':')"
    FREQ_INT="${FREQ%%.*}"
    if [ "${FREQ_INT:-0}" -ge 5000 ]; then
        ok "Wi-Fi (${WIFI_IF}): ${SSID} ${FREQ}MHz (5GHz) ${SIG} TX=${TX} reg=${REG:-?}"
    else
        warn "Wi-Fi (${WIFI_IF}): ${SSID} ${FREQ}MHz (NOT 5GHz!) ${SIG} reg=${REG:-?}"
    fi
else
    warn "Wi-Fi (${WIFI_IF}): not connected"
fi

ETH_IP="$(ip -4 -o addr show dev enP8p1s0 2>/dev/null | awk '{print $4}' | head -n 1)"
if [ -n "${ETH_IP}" ]; then
    PING_OUT="$(ping -c 2 -W 1 "${PI5_ETH_IP}" 2>/dev/null | tail -n 2 || true)"
    if echo "${PING_OUT}" | grep -q " 0% packet loss"; then
        RTT="$(echo "${PING_OUT}" | awk -F'/' 'END{print $5}')"
        ok "Pi 5 Ethernet (enP8p1s0=${ETH_IP} -> ${PI5_ETH_IP}): 0% loss, avg ${RTT}ms"
    else
        warn "Pi 5 Ethernet (enP8p1s0=${ETH_IP}): Pi 5 (${PI5_ETH_IP}) unreachable (Pi 5 powered off?)"
    fi
else
    warn "Pi 5 Ethernet (enP8p1s0): no IPv4 address (cable disconnected or Pi 5 off)"
fi

if command -v tailscale >/dev/null 2>&1; then
    TS_IP="$(tailscale ip -4 2>/dev/null | head -n 1 || true)"
    TS_ONLINE="$(tailscale status --json 2>/dev/null | python3 -c 'import sys,json; d=json.load(sys.stdin); s=d.get("Self",{}); print(s.get("Online"), s.get("KeyExpiry"))' 2>/dev/null || echo 'False ?')"
    if [ -n "${TS_IP}" ] && echo "${TS_ONLINE}" | grep -q "^True"; then
        ok "Tailscale: ${TS_IP} (online, key_expiry=$(echo "${TS_ONLINE}" | awk '{print $2}'))"
    else
        warn "Tailscale: ip=${TS_IP:-none} state=${TS_ONLINE}"
    fi
else
    warn "Tailscale not installed"
fi

# 5. Services & Aurora 930 Pro
echo ""
echo "[5] Services & Aurora 930 Pro"
for svc in trackmate-jetson-aurora.service docker.service tailscaled.service ssh.service; do
    st="$(systemctl is-active "${svc}" 2>/dev/null || echo inactive)"
    if [ "${st}" = "active" ]; then
        ok "Service ${svc}: active"
    else
        fail "Service ${svc}: ${st}"
    fi
done

FAILED_UNITS="$(systemctl --failed --no-legend 2>/dev/null | awk '{print $1}' | tr '\n' ' ')"
if [ -z "${FAILED_UNITS// /}" ]; then
    ok "Failed systemd units: 0"
else
    warn "Failed systemd units: ${FAILED_UNITS}"
fi

if lsusb 2>/dev/null | grep -qi "${AURORA_USB_ID}"; then
    ok "Aurora 930 Pro USB (${AURORA_USB_ID}): detected"
else
    warn "Aurora 930 Pro USB (${AURORA_USB_ID}): NOT detected (in Pi 5 demo mode?)"
fi

if [ "${BRIEF}" -eq 0 ] && [ -n "${ETH_IP}" ]; then
    SNAP_INFO="$(curl -sS --max-time 4 -o /dev/null -w '%{http_code} %{size_download} %{time_total}' "http://${PI5_ETH_IP}:8080/snapshot?topic=${RGB_TOPIC}" 2>/dev/null || echo '000 0 0')"
    SNAP_CODE="$(echo "${SNAP_INFO}" | awk '{print $1}')"
    SNAP_BYTES="$(echo "${SNAP_INFO}" | awk '{print $2}')"
    SNAP_TIME="$(echo "${SNAP_INFO}" | awk '{print $3}')"
    if [ "${SNAP_CODE}" = "200" ] && [ "${SNAP_BYTES:-0}" -gt 5000 ]; then
        ok "End-to-end Pi 5 :8080 snapshot: HTTP 200 (${SNAP_BYTES} bytes in ${SNAP_TIME}s)"
    else
        warn "End-to-end Pi 5 :8080 snapshot: HTTP ${SNAP_CODE} (${SNAP_BYTES} bytes)"
    fi
fi

# 6. Pending APT updates
if [ "${BRIEF}" -eq 0 ]; then
    echo ""
    echo "[6] OS Packages"
    UPG="$(apt list --upgradable 2>/dev/null | grep -v '^Listing' | wc -l)"
    ok "APT upgradable packages: ${UPG}"
fi

echo ""
echo "================================================================"
printf " Summary: %d OK | %d WARN | %d FAIL\n" "${PASS}" "${WARN}" "${FAIL}"
echo "================================================================"

[ "${FAIL}" -eq 0 ]
