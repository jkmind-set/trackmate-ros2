#!/usr/bin/env bash
# trackmate-wifi-5g-prefer.sh — Promote wlan0 from 2.4 GHz fallback to a
# higher-priority saved 5 GHz (band=a) profile on the same SSID when idle.
#
# Generic and secret-free: discovers active UUID, SSID, and sibling 5 GHz
# profile dynamically via nmcli; never logs SSIDs, BSSIDs, or PSKs.

set -euo pipefail

IFACE="${TRACKMATE_WIFI_IFACE:-wlan0}"
STATUS_URL="${TRACKMATE_STATUS_URL:-http://127.0.0.1:8090/api/status}"
MIN_SIGNAL="${TRACKMATE_5G_MIN_SIGNAL:-45}"
IW_BIN="$(command -v iw 2>/dev/null || echo /sbin/iw)"

if ! command -v nmcli >/dev/null 2>&1 || [ ! -x "${IW_BIN}" ]; then
    exit 0
fi

# 1. Check active link frequency; exit if disconnected or already on 5 GHz.
LINK="$("${IW_BIN}" dev "${IFACE}" link 2>/dev/null || true)"
if ! echo "${LINK}" | grep -q "Connected to"; then
    exit 0
fi
CUR_FREQ="$(echo "${LINK}" | awk '/freq:/ {print int($2); exit}')"
if [ -z "${CUR_FREQ}" ] || [ "${CUR_FREQ}" -ge 4900 ]; then
    exit 0
fi

# 2. Never interrupt active driving or navigation.
MOVING="$(curl -sS --max-time 2 "${STATUS_URL}" 2>/dev/null | python3 -c 'import sys,json; d=json.load(sys.stdin); print("1" if d.get("moving") else "0")' 2>/dev/null || echo "0")"
if [ "${MOVING}" = "1" ]; then
    echo "trackmate-wifi-5g-prefer: robot moving; skipping 5 GHz promotion from ${CUR_FREQ} MHz"
    exit 0
fi

# 3. Inspect active NetworkManager profile on IFACE.
ACTIVE_UUID="$(nmcli -t -f UUID,DEVICE connection show --active 2>/dev/null | awk -F: -v dev="${IFACE}" '$2 == dev {print $1; exit}')"
if [ -z "${ACTIVE_UUID}" ]; then
    exit 0
fi
ACTIVE_SSID="$(nmcli -g 802-11-wireless.ssid connection show "${ACTIVE_UUID}" 2>/dev/null || true)"
ACTIVE_PRIO="$(nmcli -g connection.autoconnect-priority connection show "${ACTIVE_UUID}" 2>/dev/null || echo 0)"
ACTIVE_PRIO="${ACTIVE_PRIO:-0}"
if [ -z "${ACTIVE_SSID}" ]; then
    exit 0
fi

# 4. Find highest-priority autoconnect 5 GHz (band=a) profile for the same SSID.
BEST_UUID=""
BEST_PRIO="${ACTIVE_PRIO}"
while IFS=: read -r cand_uuid cand_type; do
    [ "${cand_type}" = "802-11-wireless" ] || continue
    [ -n "${cand_uuid}" ] || continue
    [ "${cand_uuid}" = "${ACTIVE_UUID}" ] && continue

    cand_auto="$(nmcli -g connection.autoconnect connection show "${cand_uuid}" 2>/dev/null || true)"
    [ "${cand_auto}" = "yes" ] || continue

    cand_ssid="$(nmcli -g 802-11-wireless.ssid connection show "${cand_uuid}" 2>/dev/null || true)"
    [ "${cand_ssid}" = "${ACTIVE_SSID}" ] || continue

    cand_band="$(nmcli -g 802-11-wireless.band connection show "${cand_uuid}" 2>/dev/null || true)"
    [ "${cand_band}" = "a" ] || continue

    cand_prio="$(nmcli -g connection.autoconnect-priority connection show "${cand_uuid}" 2>/dev/null || echo 0)"
    cand_prio="${cand_prio:-0}"
    if [ "${cand_prio}" -gt "${BEST_PRIO}" ]; then
        BEST_PRIO="${cand_prio}"
        BEST_UUID="${cand_uuid}"
    fi
done < <(nmcli -t -f UUID,TYPE connection show 2>/dev/null || true)

if [ -z "${BEST_UUID}" ]; then
    exit 0
fi

# 5. Confirm a strong 5 GHz AP for the same SSID is visible before switching.
BEST_AP="$(nmcli -t -f SSID,FREQ,SIGNAL device wifi list ifname "${IFACE}" --rescan auto 2>/dev/null | \
    python3 -c '
import sys
target = sys.argv[1]
min_sig = int(sys.argv[2])
best_freq = 0
best_sig = -1
for raw in sys.stdin:
    line = raw.rstrip("\n")
    parts = []
    buf = []
    esc = False
    for ch in line:
        if esc:
            buf.append(ch)
            esc = False
        elif ch == "\\":
            esc = True
        elif ch == ":":
            parts.append("".join(buf))
            buf = []
        else:
            buf.append(ch)
    parts.append("".join(buf))
    if len(parts) < 3:
        continue
    ssid, freq_raw, sig_raw = parts[0], parts[-2], parts[-1]
    if ssid != target:
        continue
    try:
        freq = int(freq_raw.split()[0])
        sig = int(sig_raw.strip())
    except (ValueError, IndexError):
        continue
    if freq >= 4900 and sig >= min_sig and sig > best_sig:
        best_sig = sig
        best_freq = freq
if best_freq > 0:
    print(f"{best_freq} {best_sig}")
' "${ACTIVE_SSID}" "${MIN_SIGNAL}" 2>/dev/null || true)"

if [ -z "${BEST_AP}" ]; then
    exit 0
fi

TARGET_FREQ="${BEST_AP%% *}"
TARGET_SIG="${BEST_AP##* }"
echo "trackmate-wifi-5g-prefer: promoting ${IFACE} from ${CUR_FREQ} MHz (prio ${ACTIVE_PRIO}) to 5 GHz (${TARGET_FREQ} MHz, signal=${TARGET_SIG}%, prio ${BEST_PRIO})"
nmcli connection up uuid "${BEST_UUID}"
