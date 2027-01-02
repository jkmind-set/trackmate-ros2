# TrackMate Hardware & Dual-Compute Architecture

> **Status:** Base Raspberry Pi 5 navigation, safety, voice, and chess stack is live in production. **Jetson Orin Nano Super** (`trackmate-jetson`) vision coprocessor is **live** on **L4T R39.2.2 / JetPack 7.2** (Ubuntu 24.04 headless `multi-user.target`, `MAXN_SUPER`, **Samsung 990 PRO 1 TB NVMe**, **ROS 2 Jazzy native**), running Aurora 930 Pro natively on Jetson USB 3 over a dedicated **1 Gbps Ethernet** link to Pi 5. Stacked-plate rebuild, ordered power upgrades, and the ordered **Yahboom DOFBOT SE Standard Kit** onboard arm (integration prep in progress) are not yet installed. No driving or safety defaults are changed by this architecture.

---

## 1. Dual-Compute Architecture (Pi 5 Boss + Jetson Vision GPU)

TrackMate uses a strict **single-boss / isolated-coprocessor** split so heavy GPU vision workloads never compete with real-time navigation, motor safety, or voice control:

```text
           Main Pack (Planned: 2S2P 7.4 V 10000 mAh, 8 A BMS)       Jetson Pack (Planned: 4S1P 14.8 V 5000 mAh)
              ┌───────────────────────┴────────────────┐                          │
              ▼                                        ▼                          ▼ (Direct 9–19 V input, no converter)
      7.4 V (Fused)                             5 V (Regulated)            14.8 V Direct
  ┌───────────────────┐                  ┌─────────────────────┐    ┌──────────────────────────┐
  │ Drive Motors      │                  │ Raspberry Pi 5      │    │ Jetson Orin Nano Super   │
  │ (Drive STM32)     │                  │ (16 GB · Boss)      │    │ (Vision + Arm Motion)    │
  │ + Separate Fused  │                  │                     │    │ (L4T R39.2.2 · Jazzy)    │
  │   7.4 V Arm Rail  │                  │ • Nav2 / AMCL       │    │                          │
  │   (Arm STM32:     │                  │ • SCLiDAR (USB)     │    │ • Aurora 930 Pro (USB 3) │
  │    muscle only)   │                  │ • Drive STM32       │◀──▶│ • GPU Vision / Depth     │
  └─────────▲─────────┘                  │ • Safety / Battery  │Eth │ • MoveIt / Vision Grasp  │
     Drive USB Serial ───────────────────│ • Voice / Chess     │ROS2│   (commands Arm STM32)   │
                                         │ • Safety Veto       │    └──────────────────────────┘
                                         └─────────────────────┘
```

### Role Split & Fault Isolation
| Node / Subsystem | Owner | Interface | Notes |
| --- | --- | --- | --- |
| **Nav2, AMCL, Pose-Drift Guard, Doorway Waypoints** | **Raspberry Pi 5 (Overall Boss)** | Local ROS 2 Humble (`MentorPi` Docker) | Sole owner of localization and path planning |
| **SCLiDAR (`M1CT_D2`, `/scan_raw`)** | **Raspberry Pi 5 (Overall Boss)** | Direct USB serial (`/dev/ldlidar`) | Real-time 360° laser scan for AMCL & costmaps |
| **RRCLite Drive STM32 Controller (Motors, Encoders, IMU, Battery)** | **Raspberry Pi 5 (Overall Boss)** | Direct USB serial (`/dev/rrc`) | Sole owner of `cmd_vel` and chassis telemetry |
| **Safety, Battery & Arm Safety Veto** (`cmd_vel_watchdog`, `rumi_cmd_vel_guard`, `rumi_room_nav_guard`, low-battery watchdog) | **Raspberry Pi 5 (Overall Boss)** | Local ROS 2 + host systemd | Fail-closed defaults (`enable_rumi_driving:=false`, 9-topic read-only rosbridge); enforces **no arm motion while driving** |
| **Voice & Chess** (`trackmate-voice.service`, WonderEcho, PTE, Chess Arbitrator, Stockfish) | **Raspberry Pi 5 (Overall Boss)** | Host systemd + USB audio/serial | Independent of Docker and independent of Jetson |
| **Aurora 930 Pro RGB-D Camera** | **Jetson Orin Nano Super** | **USB 3 directly to Jetson** *(live; temporary Pi 5 USB fallback via `trackmate-aurora-mode demo`)* | Frees Pi 5 USB bus/power and feeds GPU directly |
| **GPU Vision & Future Arm Motion** (detection, depth, **MoveIt / vision-guided grasping**) | **Jetson Orin Nano Super (Vision + Arm-Motion Boss)** | **Ethernet ROS 2** (`Pi 5 Humble ↔ Jetson Jazzy native`) | Plans and executes vision-guided arm trajectories subject to Pi 5 safety veto |
| **Arm STM32 Actuator Bus *(ordered, not installed)*** | **Arm STM32 (Muscle Only)** | **Serial to Jetson** + separate fused arm power rail | Executes low-level servo commands from Jetson only; no autonomy or drive authority |

### Hard Safety Invariant
- **Jetson crash = vision & arm stop, Pi 5 driving stays 100% safe.**
- The Jetson has **zero** direct drive-motor, drive-STM32, or LiDAR authority. If the Jetson hangs, reboots, loses power, or disconnects from Ethernet, the Pi 5 continues operating Nav2, LiDAR obstacle avoidance, watchdogs, E-STOP, voice, and chess without interruption. Pi 5 enforces a strict **safety veto**: no arm motion is permitted while driving.

---

## 2. Power Architecture (Live vs. Ordered Two-Pack & UPS — Not Installed Yet)

- **Current live pack:** Single `7.4 V` 2S `5000 mAh` LiPo pack (`6.90 V` cutoff – `8.40 V` full charge) powering the chassis and Raspberry Pi 5 (Jetson is bench-powered separately). Pi 5 enforces a tightened **`8200 mV` float-rail charging guard** (`src/slam/slam/charging_detector.py` + `POST /api/unplug` 10-minute float-rail override) so topped-off packs on the cord never allow unintended driving or dance motion.
- **Ordered power hardware *(ordered, not installed yet)*:**

| Pack / Module | Voltage & Spec | Powered Loads | Status & Notes |
| --- | --- | --- | --- |
| **Main Pack *(ordered, not installed)*** | **2S2P `7.4 V` `10000 mAh`** with **8 A BMS** | Drive motors, Raspberry Pi 5 (`5 V` regulated), and future arm servos (separate fused `7.4 V` rail) | Doubles runtime over the live 5 Ah pack; separate fused rails isolate servo inrush from Pi 5 |
| **Jetson Pack *(ordered, not installed)*** | **4S1P `14.8 V` `5000 mAh`** + **`16.8 V` charger** | Jetson Orin Nano Super DC input **directly (`9–19 V` input, no converter)** | Eliminates DC-DC boost converter losses and electrically isolates Jetson power from Pi 5 / drive rails |
| **Jetson UPS *(ordered, not installed)*** | **Waveshare UPS Module C for Jetson Orin** (`3×21700` cells + I2C fuel gauge) | Jetson Orin Nano Super UPS / clean low-battery shutdown | Draft fail-safe I2C monitor + systemd unit staged in `deploy/jetson/ups-module-c/` (not deployed/enabled until hardware arrival & bench verification) |

*(Do not alter existing Pi-side battery safety guards: `8200 mV` float-rail lock, start patrol `>= 40%`, abort-to-study `<= 20%`, Pi-side low-battery auto-shutdown `<= 15%` sustained 60 s.)*

---

## 3. Mechanical Deck & Stacked Expansion Plates *(Planned)*

| Structure | Dimensions | Mounting & Clearance Notes |
| --- | --- | --- |
| **TrackMate Chassis Top Deck** | **`100 × 200 mm`** | Base MentorPi rigid tracked aluminum deck with compliant rubber tracks (`278 × 195 × 182 mm` overall chassis) |
| **Plate 1 *(planned)*** | **`148 × 228 mm`** | Raised **`~60 mm`** above the `100 × 200 mm` chassis deck on standoffs |
| **Plate 2 *(planned)*** | **`148 × 228 mm`** | Raised **`~50 mm`** above Plate 1 on standoffs |
| **Plate 3 *(planned)*** | **`148 × 228 mm`** | Planned top tier of the **3-plate stack** supporting the future manipulator arm on top |

- Vertical spacing (`~60 mm` deck → Plate 1, `~50 mm` Plate 1 → Plate 2) provides clean room for the two battery packs, per-rail fuses, Jetson Orin Nano Super airflow, and Pi 5 ↔ Jetson Ethernet cabling.
- Mounting layout must preserve an unobstructed 360° horizontal plane for the SCLiDAR (`M1CT_D2`) so AMCL scan-matching and Nav2 obstacle marking are never occluded.

---

## 4. Onboard Manipulator Arm — Yahboom DOFBOT SE Standard Kit *(Ordered, Not Installed)*

- **Status:** **Ordered** (not yet delivered/installed; integration prep in progress).
- **Mounting:** Mounts **on TrackMate** (never desk-mounted), on the top plate of the **stacked-plate rebuild** (`148 × 228 mm`, 3-plate stack).
- **Eye-in-Hand Camera:** **Aurora 930 Pro** RGB-D camera mounts **eye-in-hand on top above the gripper** (USB 3 to Jetson) — providing both mobile room look-around and close-up grasping/board-vision viewpoints.
- **Architecture & Safety:**
  - **Raspberry Pi 5** = **overall boss** (Nav2, LiDAR, drive STM32, safety, voice, chess, battery, and hard **safety veto — no arm motion while driving**).
  - **Jetson Orin Nano Super** = **vision + arm-motion boss** (owns Aurora 930 perception and **MoveIt / vision-guided grasping**).
  - **Arm STM32** = **muscle only**, connected via **serial to Jetson** (power rating to be verified on arrival).
- **Chess Goal:** Physical board play — grasp radius is **`< 30 cm`**, so TrackMate drives to reposition between moves (arm stationary while driving under Pi 5 veto).
- **Pre-Arrival & On-Arrival Prep Still Owed:**
  - Reach/grasp mocks (MoveIt / geometry checks)
  - Ballast / center-of-gravity test on tracked chassis
  - Jetson + Pi 5 port/GPIO audit
  - Verify physical base footprint / mounting hole pattern and exact arm power rating on arrival

---

## 5. Confirmed Current Baseline (Live on TrackMate Today)

| Component | Current Live Hardware |
| --- | --- |
| **Primary Host (Boss)** | Raspberry Pi 5, arm64, 16 GB RAM, Debian Bookworm (`6.12.119+rpt-rpi-2712`), hostname `trackmate`, 5 GHz Wi-Fi (`SG` regdom) + Tailscale |
| **Storage (Pi 5)** | Lexar NM610 PRO 500 GB NVMe SSD (PCIe boot, microSD removed) |
| **Vision Coprocessor** | **NVIDIA Jetson Orin Nano Super** (`trackmate-jetson`) — **L4T R39.2.2 / JetPack 7.2** (`6.8.12-1029-tegra`, Ubuntu 24.04 headless `multi-user.target`, `MAXN_SUPER`), **Samsung 990 PRO 1 TB NVMe**, **ROS 2 Jazzy native**, 5 GHz Wi-Fi (`SG`), SSH key-only + Tailscale, dedicated 1 Gbps Ethernet to Pi 5 |
| **Robot Controller** | RRCLite STM32 (`/dev/ttyACM0` → `/dev/rrc`) |
| **LiDAR** | SCLiDAR `M1CT_D2` (`/dev/ttyUSB0` → `/dev/ldlidar`, ~10 Hz `/scan_raw`) |
| **Depth Camera** | Aurora 930 Pro (`3251:1930`, **live on Jetson USB 3** via `trackmate-jetson-aurora.service`; temporary Pi 5 USB fallback via `trackmate-aurora-mode demo`) |
| **Voice / Audio** | WonderEcho Pro (`/dev/ttyUSB1` → `/dev/wonderecho`, ALSA `card 2`) |
| **Battery** | 7.4 V 2S 5000 mAh LiPo with BMS (`6.90 V` cutoff – `8.40 V` full charge) |

---

## 6. Jetson Orin Nano Super Bringup Checklist

- [x] Install **JetPack 7.2 / L4T R39.2.2** onto **Samsung 990 PRO 1 TB NVMe**, switch to headless `multi-user.target` (`MAXN_SUPER`), harden SSH key-only + Tailscale + 5 GHz Wi-Fi (`SG`), and install **ROS 2 Jazzy native**
- [x] Configure dedicated **1 Gbps Pi 5 ↔ Jetson Ethernet** link (static point-to-point subnet, bidirectional cross-distro DDS `Pi 5 Humble ↔ Jetson Jazzy` verified)
- [x] Migrate **Aurora 930 Pro** onto **Jetson USB 3** natively on ROS 2 Jazzy (`trackmate-jetson-aurora.service` + NetworkManager link-up dispatcher, streaming `/ascamera/camera_publisher/*` to Pi 5 `:8080`, reboot-survival verified) and add guarded local Pi 5 fallback (`trackmate-aurora-mode`)
- [x] Verify stationary fault isolation: Jetson powered off leaves Pi 5 Nav2, LiDAR, watchdogs, 9-topic read-only rosbridge, and voice unaffected
- [ ] Run full live Jetson-off Nav2 drive + Jetson-back-on camera recovery gate
- [ ] Mount **planned stacked `148 × 228 mm` plates** (deck → Plate 1 `~60 mm`, Plate 1 → Plate 2 `~50 mm`, eventually 3 plates) and install the **ordered power hardware *(not installed yet)***: 2S2P `7.4 V` `10000 mAh` 8 A BMS main pack, 4S1P `14.8 V` `5000 mAh` direct Jetson pack + `16.8 V` charger, and Waveshare UPS Module C (`3×21700`, I2C monitor in `deploy/jetson/ups-module-c/`)
- [ ] Integrate ordered **Yahboom DOFBOT SE Standard Kit** arm *(not yet delivered/installed)* on top of the 3-plate stack (never desk-mounted; Aurora eye-in-hand above gripper; Jetson MoveIt/vision-guided arm motion, arm STM32 muscle only via serial to Jetson, Pi 5 safety veto — no arm motion while driving; owed: reach/grasp mocks, ballast test, port/GPIO audit, and on-arrival base footprint/hole-pattern & power-rating verification)

---

## 7. Aurora Demo Mode (Temporary Local Pi 5 USB Fallback)

### Normal vs. Demo Mode
- **Normal mode (default on boot):** Aurora 930 Pro is plugged into **Jetson USB 3**. `trackmate-jetson-aurora.service` publishes the 6 remapped `/ascamera/camera_publisher/*` topics over direct Ethernet to Pi 5, and Pi 5's `trackmate-house-nav.service` runs with `enable_local_camera:=false` (no local camera driver on Pi 5; `web_video_server :8080` serves Jetson's stream).
- **Demo mode (temporary, non-persistent):** Use when taking TrackMate off-Ethernet / without Jetson and plugging **Aurora 930 Pro directly into a Pi 5 USB port** so live `:8080` video, `trackmate-app`, and voice vision still work locally.

### Safety & Duplicate-Publisher Guard
`deploy/pi5/trackmate-aurora-mode.sh` (installed on Pi 5 as `/usr/local/bin/trackmate-aurora-mode`) enforces:
1. **Default boot unchanged:** Never edits or disables `trackmate-house-nav.service`. Demo mode runs as a **transient** systemd unit (`trackmate-house-nav-demo.service`), so a reboot always returns to normal Jetson mode (`enable_local_camera:=false`).
2. **Duplicate-publisher guard:** Refuses to start demo mode if `/ascamera/camera_publisher/rgb0/image` already has an active remote publisher (Jetson). Stop `trackmate-jetson-aurora.service` on Jetson or disconnect the Jetson Ethernet cable before entering demo mode.
3. **USB presence check:** Refuses if Aurora 930 Pro (`3251:1930`) is not detected on Pi 5 USB.
4. **Driving / safety defaults untouched:** `enable_rumi_driving` remains `false`, rosbridge stays on the 9-topic read-only telemetry allowlist, and patrol/watchdog defaults are unchanged.

### Commands (Run on Pi 5)
```bash
# 1. Enter demo mode (after disconnecting Jetson or stopping trackmate-jetson-aurora.service,
#    and plugging Aurora 930 Pro into Pi 5 USB):
trackmate-aurora-mode demo

# Check current mode, USB camera, publisher count, and :8080 snapshot status:
trackmate-aurora-mode status

# 2. Rollback to normal Jetson mode (move Aurora 930 Pro back to Jetson USB 3, reconnect Ethernet):
trackmate-aurora-mode normal
```

*(Install or update the script on Pi 5 from this repo: `sudo install -m 755 deploy/pi5/trackmate-aurora-mode.sh /usr/local/bin/trackmate-aurora-mode`.)*

---

## 8. Network Exposure, Token Roles & Firewall Baseline (Pi 5)

| Service / Port | Bind Address | Authentication & Scope | Exposure Notes |
| --- | --- | --- | --- |
| **`web_video_server` (`:8080`)** | `0.0.0.0:8080` *(firewalled via `nftables` `trackmate-camera-firewall.service`)* | **Blocked on LAN Wi-Fi (`wlan0` dropped)**; allowed **only** on `lo` (`trackmate-voice`), `tailscale0` (`trackmate-app` over Tailscale), and `eth0` (Pi 5 ↔ Jetson link). | Persistent ruleset in `deploy/pi5/firewall/trackmate-camera-8080.nft` + `trackmate-camera-firewall.service` (enabled on boot; isolated from Docker chains, `policy accept` so SSH/`:8090`/`:9090` stay untouched). |
| **`trackmate_api` (`:8090`)** | `0.0.0.0:8090` | **Fail-closed POST auth (`403` if no token configured)**; `master` token (`/home/ubuntu/.trackmate_api_token`) authorizes all POSTs, health full/probe, and `/api/camera/{snapshot,stream}` proxy; optional `guest` token (`/home/ubuntu/.trackmate_guest_token`) allows lights-only `/api/show/*` POSTs only (`403` on nav/drive/unplug/localize). `GET /api/health`, `/api/status`, `/api/rooms`, `/api/map.png`, and self-hosted Web UI (`/`) remain readable. | Used by `trackmate-app` (Android APK + self-hosted Web UI) and `trackmate-voice`. |
| **`rosbridge_websocket` (`:9090`)** | `0.0.0.0:9090` | Read-only 9-topic telemetry allowlist by default (`enable_rumi_driving:=false`); all velocity/control/param paths blocked. | Driving topics only exposed during explicit transient live-gate sessions. |

- **Current Pi 5 firewall state (live & enabled on boot):** `trackmate-camera-firewall.service` loads `/etc/nftables.d/trackmate-camera-8080.nft` (`table inet trackmate_cam_guard`), dropping unauthenticated LAN Wi-Fi (`wlan0`) traffic to `:8080` while allowing `lo`, `tailscale0`, and `eth0`. `:8090` (fail-closed auth + self-hosted Web UI + authenticated camera proxy) and `:9090` (read-only 9-topic rosbridge) remain reachable over home Wi-Fi and Tailscale.
- **Note for `trackmate-app`:** Live camera streaming and snapshots go through the Master-token-authenticated `:8090` `/api/camera/{stream,snapshot}` proxy, so both home Wi-Fi and Tailscale work without exposing raw `:8080` on `wlan0`.
