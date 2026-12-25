# TrackMate Hardware & Dual-Compute Architecture

> **Status:** Base Raspberry Pi 5 navigation, safety, voice, and chess stack is live in production. **Jetson Orin Nano Super** (`trackmate-jetson`) vision coprocessor is **live** on **L4T R39.2.2 / JetPack 7.2** (Ubuntu 24.04 headless `multi-user.target`, `MAXN_SUPER`, **Samsung 990 PRO 1 TB NVMe**, **ROS 2 Jazzy native**), running Aurora 930 Pro natively on Jetson USB 3 over a dedicated **1 Gbps Ethernet** link to Pi 5. Physical deck/power-rail mounting and future onboard manipulator arm remain pending. No driving or safety defaults are changed by this architecture.

---

## 1. Dual-Compute Architecture (Pi 5 Boss + Jetson Vision GPU)

TrackMate uses a strict **single-boss / isolated-coprocessor** split so heavy GPU vision workloads never compete with real-time navigation, motor safety, or voice control:

```text
                       Single Battery Pack (per-rail fused)
              ┌───────────────────────┼────────────────────────┐
              ▼                       ▼                        ▼
      7.4 V (Fused)              5 V (Fused)             12 V (Fused)
  ┌───────────────────┐     ┌───────────────────┐    ┌────────────────────────┐
  │ Motors (STM32)    │     │ Raspberry Pi 5    │    │ Jetson Orin Nano Super │
  │ + Separate Fused  │     │ (16 GB · Boss)    │    │ (Vision GPU Only)      │
  │   7.4 V Arm Rail  │     │                   │    │ (L4T R39.2.2 · Jazzy)  │
  └─────────▲─────────┘     │ • Nav2 / AMCL     │    │                        │
            │               │ • SCLiDAR (USB)   │    │ • Aurora 930 Pro       │
     USB Serial / Control   │ • RRCLite STM32   │◀──▶│   (USB 3 → Jetson)     │
            └───────────────│ • Safety Guards   │Eth │ • GPU Vision / Depth   │
                            │ • Voice / Chess   │ROS2│ • Eye-in-Hand Targets  │
                            │ • Future Arm Ctrl │    │                        │
                            └───────────────────┘    └────────────────────────┘
```

### Role Split & Fault Isolation
| Node / Subsystem | Owner | Interface | Notes |
| --- | --- | --- | --- |
| **Nav2, AMCL, Pose-Drift Guard, Doorway Waypoints** | **Raspberry Pi 5 (Boss)** | Local ROS 2 Humble (`MentorPi` Docker) | Sole owner of localization and path planning |
| **SCLiDAR (`M1CT_D2`, `/scan_raw`)** | **Raspberry Pi 5 (Boss)** | Direct USB serial (`/dev/ldlidar`) | Real-time 360° laser scan for AMCL & costmaps |
| **RRCLite STM32 Controller (Motors, Encoders, IMU, Battery)** | **Raspberry Pi 5 (Boss)** | Direct USB serial (`/dev/rrc`) | Sole owner of `cmd_vel` and hardware telemetry |
| **Safety & Guardrails** (`cmd_vel_watchdog`, `rumi_cmd_vel_guard`, `rumi_room_nav_guard`, low-battery watchdog) | **Raspberry Pi 5 (Boss)** | Local ROS 2 + host systemd | Fail-closed defaults (`enable_rumi_driving:=false`, 9-topic read-only rosbridge) |
| **Voice & Chess** (`trackmate-voice.service`, WonderEcho, PTE, Chess Arbitrator, Stockfish) | **Raspberry Pi 5 (Boss)** | Host systemd + USB audio/serial | Independent of Docker and independent of Jetson |
| **Future Onboard Arm Control** | **Raspberry Pi 5 (Boss)** | Direct arm control bus + separate fused 7.4 V servo rail | Pi 5 owns all motion execution and safety limits |
| **Aurora 930 Pro RGB-D Camera** | **Jetson Orin Nano Super** | **USB 3 directly to Jetson** *(live; temporary Pi 5 USB fallback via `trackmate-aurora-mode demo`)* | Frees Pi 5 USB bus/power and feeds GPU directly |
| **GPU Vision / Perception** (detection, depth, future eye-in-hand & chess board vision) | **Jetson Orin Nano Super** | **Ethernet ROS 2** (`Pi 5 Humble ↔ Jetson Jazzy native`; Humble Docker optional fallback) | Publishes vision/camera topics over dedicated point-to-point Ethernet |

### Hard Safety Invariant
- **Jetson crash = vision stops, driving stays 100% safe.**
- The Jetson has **zero** direct motor, STM32, LiDAR, or arm-actuator authority. If the Jetson hangs, reboots, loses power, or disconnects from Ethernet, the Pi 5 continues operating Nav2, LiDAR obstacle avoidance, watchdogs, E-STOP, voice, and chess without interruption.

---

## 2. Single-Battery Multi-Rail Power Architecture

TrackMate is powered from **one shared battery pack** distributed into dedicated, independently **fused** rails:

| Rail | Voltage | Powered Loads | Protection & Isolation |
| --- | --- | --- | --- |
| **Drive Motors Rail** | **7.4 V** | Chassis DC geared drive motors via RRCLite STM32 | Dedicated inline fuse |
| **Future Arm Servos Rail** | **7.4 V** *(separate rail)* | Future onboard manipulator arm servos | **Separate fused 7.4 V rail** isolated from Pi 5 / Jetson compute rails to prevent servo stall/inrush brownouts |
| **Pi 5 Compute Rail** | **5 V** (regulated) | Raspberry Pi 5 (16 GB), NVMe SSD, SCLiDAR, STM32 logic, WonderEcho audio | Dedicated inline fuse; independent of 12 V GPU and arm servo rails |
| **Jetson Compute Rail** | **12 V** (regulated) | Jetson Orin Nano Super DC power input | Dedicated inline fuse; Jetson fault or shutdown never drags down Pi 5 5 V rail |

*(All power rails share a common ground reference and per-rail overcurrent fuses. Do not alter existing charging/battery safety guards: start patrol `>= 40%`, abort-to-study `<= 20%`, Pi-side low-battery auto-shutdown `<= 15%` sustained 60 s.)*

---

## 3. Mechanical Deck & Expansion Mounting Plate

| Structure | Dimensions | Mounting & Clearance Notes |
| --- | --- | --- |
| **TrackMate Chassis Top Deck** | **`100 × 200 mm`** | Base MentorPi suspended tracked aluminum deck (`278 × 195 × 182 mm` overall chassis) |
| **Upper Expansion Plate** | **`148 × 228 mm`** | **Raised `~30 mm`** above the `100 × 200 mm` chassis deck on standoffs |

- The raised `~30 mm` gap between the `100 × 200 mm` deck and `148 × 228 mm` upper plate provides clean routing space for per-rail power distribution, inline fuses, DC-DC converters (`5 V` / `12 V`), and Pi 5 ↔ Jetson Ethernet cabling.
- Mounting layout must preserve an unobstructed 360° horizontal plane for the SCLiDAR (`M1CT_D2`) so AMCL scan-matching and Nav2 obstacle marking are never occluded.

---

## 4. Future Manipulator Arm (Onboard TrackMate)

- **Mounting:** Mounted directly **on TrackMate** (supported by the `148 × 228 mm` raised expansion plate).
- **Eye-in-Hand Camera:** The **Aurora 930 Pro** RGB-D camera will mount **eye-in-hand above the gripper**, connecting via **USB 3 to the Jetson Orin Nano Super** — providing both mobile room look-around (with pitch/pan mobility from the arm) and close-up manipulation/board-vision viewpoints.
- **Actuation & Safety:**
  - Servos run on their own **separate fused 7.4 V rail** off the single main battery.
  - **Raspberry Pi 5 controls the arm** (kinematics, joint limits, E-STOP integration); the Jetson remains strictly vision-only and supplies target/object coordinates over Ethernet ROS 2 Humble.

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
- [ ] Mount **`148 × 228 mm`** plate raised **`~30 mm`** over the **`100 × 200 mm`** deck with fused `7.4 V` / `5 V` / `12 V` power distribution (`12 V` boost converter + `5.5 × 2.5 mm` barrel + per-rail fuses)
- [ ] Integrate future onboard arm (separate fused `7.4 V` servo rail, Pi 5 control, Aurora eye-in-hand above gripper)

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
