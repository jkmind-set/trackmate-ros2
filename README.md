# TrackMate: A Distributed AI Robotics Platform

> A multi-node, fault-isolated indoor robotics platform splitting real-time control & navigation (Raspberry Pi 5 · ROS 2 Humble) from GPU perception & future manipulation (NVIDIA Jetson Orin Nano Super · ROS 2 Jazzy) over an isolated 1 Gbps Ethernet DDS link.

![ROS 2 Humble + Jazzy](https://img.shields.io/badge/ROS_2-Humble_%2B_Jazzy-22314E?logo=ros)
![Compute](https://img.shields.io/badge/compute-Pi_5_%2B_Jetson_Orin_Nano_Super-76B900)
![Platform](https://img.shields.io/badge/chassis-MentorPi_tracked-blue)
![License](https://img.shields.io/badge/license-GPL--3.0-blue)

This repository is the primary ROS 2 workspace (`/home/ubuntu/ros2_ws`) and multi-host deployment suite for **TrackMate** — built around a **Hiwonder MentorPi (Suspended Tracked Chassis / Depth Camera Edition)** expanded into a distributed two-compute platform with dedicated transport isolation, RBAC-authenticated HTTP APIs, a self-hosted Flutter Web control UI, autonomous 2D SLAM/Nav2 navigation, Wi-Fi RF heatmap mapping, and episodic SQLite memory.

**Honest status framing:** Live today are distributed multi-node compute, isolated Ethernet DDS streaming, probabilistic localization/SLAM/Nav2 autonomy, safety & charging guards, voice tool-calling (via companion repo), and authenticated Web/Android control. On-device GPU perception/VLM models and the onboard manipulator arm are next-stage layers built onto this live foundation.

---

## Distributed Architecture

```text
                       Home 5 GHz Wi-Fi / Tailscale
      ┌──────────────────────────┬──────────────────────────┐
      │                          │                          │
┌─────▼────────────┐   ┌─────────▼─────────┐   ┌────────────▼────────────┐
│  trackmate-app   │   │   rasp-display    │   │     trackmate-voice     │
│ Android APK +    │   │ Desk Pi 5         │   │ Host service on Pi 5    │
│ Self-hosted Web  │   │ 480×320 SPI kiosk │   │ WonderEcho Pro + Silero │
│ (LAN & Tailscale)│   │ Face/Rooms/E-STOP │   │ VAD + Moonshine + LLM   │
└─────┬────────────┘   └─────────┬─────────┘   └────────────┬────────────┘
      └────────────── HTTP/JSON (RBAC Bearer auth) ─────────┘
                                 │
┌────────────────────────────────▼───────────────────────────────────────┐
│ Control, Navigation & API Node — Raspberry Pi 5 (ROS 2 Humble Docker)  │
│  • Hardened HTTP/1.1 bridge + self-hosted Web UI (:8090)               │
│  • Master-auth camera proxy (/api/camera/*) · :8080 blocked on wlan0   │
│  • SCLiDAR 360° (/scan_raw) + AMCL + 360° correlative scan-matching    │
│  • Nav2 (Tank-tuned DWB) + doorway-crossing transit + frontier SLAM    │
│  • Charging/drive/show/cmd_vel guards + SQLite episodic memory         │
│  • Wi-Fi RF heatmap logger/plotter (BSSID local CSV only, API stripped)│
│  • RRCLite STM32 serial (/dev/rrc) → PID tracked motors, IMU, LEDs     │
│  • Overall safety veto (no arm motion while driving)                   │
└────────────────────────────────┬───────────────────────────────────────┘
                                 │
        Dedicated 1 Gbps Ethernet (FastDDS UDPv4 Eth-only + SHM)
             Zero Wi-Fi/Tailscale DDS leakage · 16 MB UDP buffers
                                 │
┌────────────────────────────────▼───────────────────────────────────────┐
│ Perception & AI Compute Node — Jetson Orin Nano Super (ROS 2 Jazzy)    │
│  • Headless Ubuntu 24.04 · MAXN_SUPER · NVMe root                      │
│  • Aurora 930 Pro RGB-D + 3D point cloud (USB 3, native service)       │
│  • Ethernet-only health collector daemon (trackmate-jetson-healthd)    │
│  • Next stage: GPU perception / VLM + MoveIt arm motion (DOFBOT SE)    │
└────────────────────────────────────────────────────────────────────────┘
```

**Fault-isolation invariant:** *Jetson crash or power-off stops vision and future arm motion; Pi 5 localization, driving, E-STOP, and safety guards keep running safely.*

**Planned MCU tier:** An **ESP32-S3** relay board (standalone repo, currently benched) for remote Wi-Fi hardware power switching.

---

## Transport Isolation, Security & Reliability

| Layer | Implementation |
| --- | --- |
| **Ethernet-only FastDDS** | Runtime IPv4 XML rendered from IP-free templates (`src/slam/config/fastdds_eth_only.xml`, `deploy/jetson/fastdds_eth_only.xml`) restricting UDPv4 to the dedicated 1 Gbps Ethernet link + `127.0.0.1` + `SHM` (works across FastDDS 2.6 Humble & 2.14 Jazzy). Stored persistently off `/tmp` (`/home/ubuntu/.trackmate_state/trackmate_fastdds_pi5.xml` and `/home/johnk/aurora_ws/.trackmate_fastdds_jetson.xml`) so cold-boot NTP clock jumps never trigger `systemd-tmpfiles-clean` deletion. |
| **Kernel UDP tuning** | `deploy/{pi5,jetson}/99-trackmate-dds.conf` raises `rmem_max`, `wmem_max`, and `ipfrag_high_thresh` to `16 MB` to prevent UDP receive-buffer drops and IP reassembly failures during RGB-D streaming. |
| **Camera firewall & proxy** | `deploy/pi5/firewall/trackmate-camera-8080.nft` drops raw `web_video_server` (`:8080`) traffic on `wlan0` (allowing only `lo`, `eth0`, and `tailscale0`). Clients on both Wi-Fi and Tailscale view live MJPEG and snapshots through `trackmate_api`'s Master-token-gated `/api/camera/{stream,snapshot}` proxy on `:8090` (`Authorization: Bearer` header only — never query-string tokens, capped at 4 concurrent streams). |
| **RBAC & safe web hosting** | Two-tier token auth (`Master` vs `Guest` safe light/tune shows only) loaded from `chmod 600` files outside Git. The self-hosted Flutter Web app is served from `/home/ubuntu/.trackmate_webapp` with strict `realpath` traversal, symlink-escape, and `/api/*` isolation checks. |
| **Localization & pose-drift guard** | Coarse-to-fine 360° correlative LiDAR scan-matching against `maps/house.pgm` (`~0.2–0.3 s` on Pi 5) with strict score/margin gates, verified saved-pose tie-breaking for rectangular-room symmetry, and stationary charging fallback so weak matches never overwrite valid poses or scatter AMCL particles. |
| **Power & Wi-Fi resilience** | Server-side charging guard (`charging_detector.py`, `8200 mV` float-rail lock with 10 min `POST /api/unplug` override), `cmd_vel_watchdog`, host-side `battery-watchdog`, and `trackmate-wifi-5g-prefer.timer` (idle-only automatic promotion back to 5 GHz if a reboot or `wpa_supplicant` restart falls back to 2.4 GHz). |
| **Privacy-safe RF mapping** | `wifi_heatmap_logger.py` stores BSSID strictly in the local `chmod 600` CSV (with rotation); `wifi_heatmap_plot.py` and `/api/wifi_survey/status` never emit BSSIDs, MACs, or SSIDs. |

---

## Confirmed Hardware Platform

Full dual-compute wiring, power-rail specs, and stacked expansion-plate dimensions live in [docs/HARDWARE.md](docs/HARDWARE.md). Safety veto design lives in [docs/SAFETY_VETO_SPEC.md](docs/SAFETY_VETO_SPEC.md).

| Component | Specification |
| --- | --- |
| **Control Host (Pi 5)** | Raspberry Pi 5 (arm64, 16 GB RAM, Raspberry Pi OS Bookworm, NVMe-first boot, hostname `trackmate`). Runs `MentorPi` Docker container with Nav2, AMCL, LiDAR, drive STM32, guards, HTTP API/Web UI, voice, and overall safety veto. |
| **AI & Vision Node (Jetson)** | **NVIDIA Jetson Orin Nano Super** (`trackmate-jetson`, L4T R39.2.2 / JetPack 7.2, Ubuntu 24.04 headless, `MAXN_SUPER`, **ROS 2 Jazzy native**, 1 TB NVMe). Owns Aurora 930 Pro (**USB 3**) and future GPU perception & MoveIt arm motion. |
| **Robot Controller** | RRCLite STM32 (`/dev/rrc`) — closed-loop PID motor drive, encoders, IMU, buzzer, RGB LEDs, and battery telemetry. |
| **Chassis & Motors** | Suspended tracked chassis (`278 × 195 × 182 mm`, 1.88 kg net), Hall-coded DC geared motors with AB-phase incremental encoders; planned 3-plate stacked expansion deck. |
| **Depth Camera** | Aurora 930 Pro RGB/IR/depth (`DEPTH_CAMERA_TYPE=aurora`, live on Jetson USB 3 remapped to `/ascamera/camera_publisher/*`, with local Pi 5 USB fallback via `trackmate-aurora-mode demo`). |
| **2D LiDAR** | SCLiDAR (`M1CT_D2` / `LIDAR_TYPE=sclidar`, `/dev/ldlidar`) — 360° scan at ~10 Hz on `/scan_raw`. |
| **Voice / Audio** | WonderEcho Pro USB module (`/dev/wonderecho` + ALSA), driven by host-side [trackmate-voice](https://github.com/jkmind-set/trackmate-voice). |
| **Battery & Power** | **Live:** single 7.4 V 2S 5000 mAh LiPo (`6.90–8.40 V`). **Planned (not installed yet):** 2S2P 7.4 V 10000 mAh main pack (8 A BMS) + separate 4S1P 14.8 V 5000 mAh Jetson pack + Waveshare UPS Module C (`deploy/jetson/ups-module-c/`). |
| **Manipulator Arm (planned)** | **Yahboom DOFBOT SE** (not yet installed; integration/mock packages staged under `src/trackmate_arm_*` and safety veto spec in [docs/SAFETY_VETO_SPEC.md](docs/SAFETY_VETO_SPEC.md)). |
| **Storage & Networking** | Pi 5: 500 GB NVMe; Jetson: 1 TB NVMe. 5 GHz Wi-Fi (`SG`), Tailscale, and dedicated **1 Gbps Ethernet** (`Pi 5 ↔ Jetson`). |
| **Control Clients** | **[trackmate-app](https://github.com/jkmind-set/trackmate-app)** (Android APK + self-hosted Web UI on `:8090`), **[rasp-display](https://github.com/jkmind-set/rasp-display)** (480×320 desk touchscreen), gamepad, RViz2, SSH. |

---

## Workspace Packages (`src/` — 21 ROS 2 Packages)

| Package | Path | Role |
| --- | --- | --- |
| `slam` | `src/slam` | Frozen-map Nav2 (`house_nav.launch.py`), frontier exploration (`autonomous_slam.launch.py`, `frontier_explorer`), 3D RTAB-Map (`rtabmap_slam.launch.py`), `go_to_room`, companion API & Web UI host (`trackmate_api`), `http_server_utils`, `api_auth`, `fastdds_profile`, `health_diagnostics`, `scan_match_guard`, `charging_detector`, `drive_guard`, `show_guard`, `memory_store`, `cmd_vel_watchdog`, `rumi_room_nav_guard`, `rumi_cmd_vel_guard`, `wifi_heatmap_logger`, `wifi_heatmap_plot` |
| `navigation` | `src/navigation` | Nav2 2D (`navigation.launch.py`) and 3D RTAB-Map (`rtabmap_navigation.launch.py`) stacks |
| `bringup` | `src/bringup` | System startup launch files (`bringup.launch.py`) and auto-start scripts |
| `peripherals` | `src/peripherals` | LiDAR (`sclidar`), depth camera (`aurora`), IMU, joystick, and keyboard teleop |
| `controller` | `src/driver/controller` | Chassis kinematics, `odom_publisher_node`, EKF (`ekf.yaml`), and `rf2o` laser odometry |
| `ros_robot_controller` | `src/driver/ros_robot_controller` | Serial interface to RRCLite STM32 (motors, encoders, IMU, buzzer, LED, battery) |
| `ros_robot_controller_msgs` | `src/driver/ros_robot_controller_msgs` | Custom messages/services for RRCLite STM32 |
| `sdk` | `src/driver/sdk` | Shared Python utilities (PID, math, FPS counters, color helpers) |
| `mentorpi_description` | `src/simulations/mentorpi_description` | Robot URDF/Xacro models (`mentorpi.xacro`, `tank.xacro`, `depth_cam.xacro`), meshes, RViz configs |
| `trackmate_safety` | `src/trackmate_safety` | Cross-tier safety supervisor scaffolding (drive/arm veto per [docs/SAFETY_VETO_SPEC.md](docs/SAFETY_VETO_SPEC.md); disabled by default) |
| `trackmate_safety_msgs` | `src/trackmate_safety_msgs` | Safety supervisor message/service definitions |
| `trackmate_arm_description` | `src/trackmate_arm_description` | Staged URDF/description package for planned DOFBOT SE arm |
| `trackmate_arm_moveit_config` | `src/trackmate_arm_moveit_config` | Staged MoveIt configuration for planned DOFBOT SE arm |
| `trackmate_arm_mock` | `src/trackmate_arm_mock` | Mock arm node for pre-hardware safety/veto integration testing |
| `app` | `src/app` | High-level demos: LiDAR avoidance/following/guard, line following, object tracking, hand gesture, AR |
| `example` | `src/example` | Standalone OpenCV, MediaPipe, QR, YOLOv5, and self-driving examples |
| `yolov5_ros2` | `src/yolov5_ros2` | YOLOv5 ROS 2 detector node and pretrained weights |
| `large_models_msgs` | `src/large_models_msgs` | Message/service definitions retained for compatibility with legacy `app` nodes *(voice/LLM replaced by host-side `trackmate-voice`)* |
| `interfaces` | `src/interfaces` | Core workspace custom messages and services |
| `calibration` | `src/calibration` | Linear/angular odometry and IMU calibration |
| `multi` | `src/multi` | Multi-robot formation and TF/costmap launch configs |

> **Note:** The unused 101 MB raw CAD file `src/simulations/mentorpi_description/meshes/tank/wheel_link.stl` is excluded via `.gitignore` (not referenced by `tank.xacro`).

---

## Deployment & Host Operations (`deploy/`)

| Target | Files | Purpose |
| --- | --- | --- |
| **Pi 5 Nav Service** | `deploy/pi5/trackmate-house-nav.service` | Starts `house_nav.launch.py` inside `MentorPi` with persistent Ethernet-only FastDDS XML exported before `exec ros2 launch` |
| **Pi 5 Health & Anti-Flood** | `deploy/pi5/trackmate-pi5-health.sh` | Host/container/API/FastDDS/UDP-buffer/camera anti-flood check (`--brief`, `--dds-only`) |
| **Pi 5 Camera Firewall** | `deploy/pi5/firewall/trackmate-camera-8080.nft`, `.service` | Blocks unauthenticated `:8080` access on `wlan0` while allowing `lo`, `eth0`, `tailscale0` |
| **Pi 5 5 GHz Wi-Fi Guard** | `deploy/pi5/trackmate-wifi-5g-prefer.{sh,service,timer}` | Idle-only promotion from 2.4 GHz fallback back to higher-priority 5 GHz profile (`OnBootSec=25s`, `OnUnitActiveSec=120s`) |
| **Pi 5 Aurora Fallback** | `deploy/pi5/trackmate-aurora-mode.sh` | Transient local Pi 5 USB fallback (`trackmate-aurora-mode demo\|status\|normal`) |
| **Pi 5 Shows & Battery** | `deploy/pi5/trackmate-show/`, `deploy/battery-watchdog/` | Reusable lights/buzzer shows CLI and host-side low-battery shutdown watchdog |
| **Jetson Aurora Service** | `deploy/jetson/trackmate-jetson-aurora.service`, `trackmate_aurora_launch.py`, `fastdds_eth_only.xml` | Native ROS 2 Jazzy Aurora 930 Pro publisher with persistent Ethernet-only FastDDS XML |
| **Jetson Health Daemon & CLI** | `deploy/jetson/trackmate_jetson_healthd.{py,service}`, `trackmate-jetson-health.sh` | Ethernet-only `:8091` telemetry collector (thermals, GPU/power mode, Aurora USB, FastDDS) + CLI audit |
| **Jetson UPS & Power** | `deploy/jetson/ups-module-c/`, `sudoers.trackmate-jetson-power` | Draft Waveshare UPS Module C monitor and scoped least-privilege sudoers |
| **UDP Buffer Sysctls** | `deploy/{pi5,jetson}/99-trackmate-dds.conf` | 16 MB UDP send/receive and IP reassembly buffer limits |

---

## Companion HTTP API & Self-Hosted Web UI (`:8090`)

`trackmate_api` serves both the REST/MJPEG API and the self-hosted Flutter Web app on `:8090` (defaulting to `/home/ubuntu/.trackmate_webapp` inside `MentorPi`, deployed outside Git).

| Method & Path | Auth | Purpose |
| --- | --- | --- |
| `GET /` (non-`/api/*` assets) | Public | Traversal-safe self-hosted Flutter Web app (works on home Wi-Fi or Tailscale with no PC server) |
| `GET /api/health` | Public | Lightweight liveness + Pi 5 system metrics |
| `GET /api/status` | Public | Battery (`mV`/`%` with staleness expiry), charging state, AMCL pose, room, Nav2 progress, mood, active show |
| `GET /api/rooms` · `GET /api/map.png` | Public | Named rooms from `house_rooms.yaml` + rendered dark-theme house map PNG |
| `GET /api/show/list` | Public | Available light/tune/dance shows |
| `GET /api/health/full` · `POST /api/health/probe` | Master | Combined Pi 5 + Jetson diagnostics & live 2 s Ethernet/Wi-Fi/Tailscale FastDDS anti-flood probe |
| `GET /api/camera/snapshot` · `GET /api/camera/stream` | Master | Authenticated JPEG snapshot & MJPEG proxy from loopback `:8080` (header token only) |
| `POST /api/go/<room>` | Master | Async Nav2 `NavigateToPose` with idempotency dedup & charging guard |
| `POST /api/drive` · `POST /api/drive/stop` | Master | Manual joystick velocity (deadman/LiDAR-gated) and instant stop |
| `POST /api/stop` | Master | Emergency stop: cancels Nav2 goal, stops explorer, sustained 0.6 s zero-`Twist` burst |
| `POST /api/unplug` | Master | Clears `float_rail` (`>= 8200 mV`) charging lock for 10 min on a freshly unplugged full pack |
| `POST /api/localize` · `POST /api/pose/<room>` | Master | Gated 360° LiDAR scan-matching (with saved-pose symmetry tie-break) or room-seeded AMCL pose |
| `POST /api/explore/{start\|stop}` | Master | Start/stop autonomous frontier exploration |
| `POST /api/show/{start\|stop\|patrol_lights}` | Master / Guest* | Start/stop shows (*Guest token limited to safe shows in `SAFE_GUEST_SHOWS`) |
| `GET /api/wifi_heatmap.png` · `GET /api/wifi_survey/status` | Master | BSSID-free IDW floorplan heatmap PNG and survey stats |
| `POST /api/wifi_survey/{start\|stop}` | Master | Manual stationary/walk Wi-Fi RF survey logger |
| `GET /api/memory/{recent\|failures}` · `POST /api/memory/note` | Master | Episodic SQLite navigation memory & failure log |
| `POST /api/safety/override` | Master | Scoped safety override endpoint |

**Auth setup:** Place `chmod 600` token files at `/home/ubuntu/.trackmate_api_token` (Master) and optionally `/home/ubuntu/.trackmate_guest_token` (Guest) inside `MentorPi`. Never commit tokens.

---

## Build, Quick Start & Testing

### Build Inside `MentorPi` Container (Pi 5)
```bash
cd /home/ubuntu/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select slam
source install/local_setup.bash
```

### Run Unit Tests Locally (no ROS required for pure-Python guards/API)
```bash
PYTHONPATH=src/slam python3 -m pytest src/slam/test \
  --ignore=src/slam/test/test_copyright.py \
  --ignore=src/slam/test/test_flake8.py \
  --ignore=src/slam/test/test_pep257.py -q
```

### Health & Anti-Flood Verification
```bash
# Pi 5 full & FastDDS-only checks
/usr/local/bin/trackmate-pi5-health
/usr/local/bin/trackmate-pi5-health --dds-only

# Jetson full check
/usr/local/bin/trackmate-jetson-health --brief
```

### Navigation & Fallback Commands
```bash
# Frozen-map navigation + AMCL + HTTP API + self-hosted Web UI
ros2 launch slam house_nav.launch.py map_name:=house start_room:=auto auto_localize:=true enable_local_camera:=false

# Send TrackMate to a named room
ros2 run slam go_to_room --list
ros2 run slam go_to_room study

# Temporary local Pi 5 USB camera fallback (only when Jetson Aurora is stopped/disconnected)
trackmate-aurora-mode demo
trackmate-aurora-mode status
trackmate-aurora-mode normal
```

---

## Ecosystem & Documentation

- **Companion repositories:** [trackmate-app](https://github.com/jkmind-set/trackmate-app) (Flutter Android + Web) · [trackmate-voice](https://github.com/jkmind-set/trackmate-voice) (WonderEcho Pro + Gemini Live) · [rasp-display](https://github.com/jkmind-set/rasp-display) (480×320 desk touchscreen)
- **Design docs:** [docs/HARDWARE.md](docs/HARDWARE.md) · [docs/SAFETY_VETO_SPEC.md](docs/SAFETY_VETO_SPEC.md) · [docs/ROADMAP.md](docs/ROADMAP.md) · [docs/FAILURE_LOG.md](docs/FAILURE_LOG.md)

### Roadmap Snapshot
- [x] Dual-compute distributed architecture (`Pi 5 Humble ↔ Jetson Jazzy` over 1 Gbps Ethernet, fault-isolated)
- [x] Ethernet-only FastDDS isolation, 16 MB UDP buffers, persistent XML off `/tmp`, and live anti-flood diagnostics
- [x] 2D SLAM, Nav2 house navigation, doorway-crossing transit, and gated LiDAR scan-matching with saved-pose tie-breaking
- [x] RBAC HTTP API (`:8090`), Master-auth camera proxy (`:8080` firewalled on `wlan0`), and self-hosted Flutter Web app
- [x] Wi-Fi RF heatmap survey & floorplan overlay (BSSID-free API/PNG)
- [x] Tightened `8200 mV` float-rail charging guard, `cmd_vel` watchdog, SQLite episodic memory, and idle-only 5 GHz auto-promotion
- [x] Host-side voice ([trackmate-voice](https://github.com/jkmind-set/trackmate-voice)), desk display ([rasp-display](https://github.com/jkmind-set/rasp-display)), and Android/Web companion ([trackmate-app](https://github.com/jkmind-set/trackmate-app))
- [ ] Dual-pack power upgrade (2S2P main + 4S1P Jetson + Waveshare UPS Module C) & 3-plate expansion stack
- [ ] On-device Jetson GPU perception / VLM models
- [ ] **Yahboom DOFBOT SE** arm integration & `trackmate_safety` live drive/arm veto enforcement
- [ ] Auto-charging dock & remote **ESP32-S3** Wi-Fi power switch (benched pending external 5 V buck supply)
