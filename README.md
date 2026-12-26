# TrackMate 🤖

> A tracked robot project built to map its surroundings, recognize what's around it, and respond to natural-language requests.

![ROS 2 Humble in Docker](https://img.shields.io/badge/ROS_2-Humble_in_Docker-22314E?logo=ros)
![Platform](https://img.shields.io/badge/chassis-MentorPi_tracked-blue)
![License](https://img.shields.io/badge/license-GPL--3.0-blue)

TrackMate is built around the **Hiwonder MentorPi (Suspended Tracked Chassis / Depth Camera Edition)** running **ROS 2 Humble** inside the `MentorPi` Docker container on a Raspberry Pi 5. This repository contains the ROS 2 Humble workspace (`/home/ubuntu/ros2_ws`), comprising 17 ROS 2 packages for hardware drivers, sensor peripherals, 2D/3D SLAM, Nav2 navigation, computer vision, and LLM/VLLM task planning.

## Project goals

- 🗺️ **SLAM and navigation:** 2D (`slam_toolbox`) and 3D (`rtabmap_ros`) mapping and Nav2 autonomous navigation
- 👁️ **Vision:** object detection (YOLOv5, MediaPipe, OpenCV) and depth scene understanding
- 💬 **Task planning:** natural-language and voice requests translated into robot actions via LLM/VLLM agents
- 🛞 **Tracked mobility:** closed-loop differential/tracked drive over indoor terrain using the suspended chassis
- 🔌 **Modular ROS 2 nodes:** independently extensible capabilities across 17 workspace packages

The system flow is:

```text
Voice/Text → LLM planner → Task manager → Nav2 / Vision / Motion → MentorPi chassis
```

## Confirmed hardware

**Product:** Hiwonder MentorPi (Suspended Tracked Chassis / Depth Camera Edition). Full dual-compute, power-rail, and mechanical expansion specs live in [docs/HARDWARE.md](docs/HARDWARE.md).

| Component | Hardware |
| --- | --- |
| Primary host (Overall Boss) | Raspberry Pi 5 motherboard, arm64, 16 GB RAM (Debian Bookworm / Raspberry Pi OS, kernel `6.12.119+rpt-rpi-2712`, NVMe-first EEPROM `BOOT_ORDER=0xf416`, hostname `trackmate`). Owns Nav2, AMCL, LiDAR, drive STM32, safety guards/watchdogs, voice, chess, battery, and **safety veto** (no arm motion while driving). |
| Vision & arm-motion coprocessor | **NVIDIA Jetson Orin Nano Super** (`trackmate-jetson`, **L4T R39.2.2 / JetPack 7.2**, Ubuntu 24.04 headless `multi-user.target`, `MAXN_SUPER`, **ROS 2 Jazzy native**, Samsung 990 PRO 1 TB NVMe, 5 GHz Wi-Fi `SG`, SSH key-only + Tailscale). Owns Aurora 930 Pro (**USB 3**, `trackmate-jetson-aurora.service`), GPU perception, and **Yahboom DOFBOT SE** arm motion (**MoveIt / vision-guided grasping**, arm STM32 serial to Jetson) over dedicated **1 Gbps Ethernet ROS 2 (`Pi 5 Humble ↔ Jetson Jazzy`)**. Fault-isolated: **Jetson crash = vision & arm stop, Pi 5 driving stays safe**. |
| Robot controller | RRCLite STM32 controller (`/dev/rrc`) for real-time PID motor drive, low-level sensing, and power management |
| Chassis & expansion deck | Suspended tracked chassis (`278 × 195 × 182 mm`, 1.88 kg net); **`100 × 200 mm`** top deck with **planned** stacked `148 × 228 mm` expansion plates (**deck → plate 1 `~60 mm`**, **plate 1 → plate 2 `~50 mm`**, eventually **3 stacked plates** with future arm on top) |
| Motors and encoders | Hall-coded DC geared motors with AB-phase incremental Hall-effect encoders for closed-loop wheel odometry |
| Depth camera | Aurora 930 Pro RGB/IR/depth camera (`DEPTH_CAMERA_TYPE=aurora`; live on **Jetson USB 3** remapped to `/ascamera/camera_publisher/*`, with temporary Pi 5 USB fallback via `trackmate-aurora-mode demo`; future **eye-in-hand mount above gripper**) |
| LiDAR | SCLiDAR (`M1CT_D2` / `LIDAR_TYPE=sclidar`, `/dev/ldlidar`) 360° LiDAR (~10 Hz on `/scan_raw`) for 2D SLAM and Nav2 obstacle clearance |
| Voice / Audio | WonderEcho Pro USB voice & audio module (`/dev/wonderecho` + ALSA `card 2`), driven by host-side [trackmate-voice](https://github.com/jkmind-set/trackmate-voice) on Pi 5 |
| Battery & power | **Live:** single 7.4 V 2S 5000 mAh LiPo pack (`6.90 V` – `8.40 V`) for chassis/Pi 5 (with tightened `8200 mV` float-rail charging guard + `POST /api/unplug` override). **Ordered *(not installed yet)*:** **2S2P 7.4 V 10000 mAh** main pack with **8 A BMS** (motors + Pi 5 + future arm), separate **4S1P 14.8 V 5000 mAh** Jetson pack + **16.8 V charger** (direct `9–19 V` input, no converter), and **Waveshare UPS Module C for Jetson Orin** (`3×21700` cells, I2C fuel gauge; draft monitor in `deploy/jetson/ups-module-c/`). |
| Robotic arm *(ordered, not installed)* | **Yahboom DOFBOT SE Standard Kit** *(ordered, integration prep in progress)* — mounts **on TrackMate** (never desk-mounted) on the top plate of the stacked-plate rebuild, **Aurora eye-in-hand on top above gripper**; **Jetson** owns MoveIt / vision-guided arm motion, **arm STM32** is muscle only (serial to Jetson), and **Pi 5** holds overall safety veto (no arm motion while driving). Chess goal: physical board play (`< 30 cm` grasp radius → TrackMate drives to reposition between moves). |
| Storage | Pi 5: Lexar NM610 PRO 500 GB NVMe SSD (PCIe boot, microSD removed); Jetson: Samsung 990 PRO 1 TB NVMe SSD (live `/` root) |
| Networking | 5 GHz Wi-Fi (`SG`), Tailscale, and dedicated **1 Gbps Pi 5 ↔ Jetson Ethernet** link |
| Control interfaces | WonderROS iOS/Android app, **[rasp-display](https://github.com/jkmind-set/rasp-display)** 480×320 desk touchscreen companion, **[trackmate-app](https://github.com/jkmind-set/trackmate-app)**, gamepad/handle, RViz2, or SSH |
| Product software | Raspberry Pi OS host running the `MentorPi` ROS 2 Humble Docker container |
| Programming languages | Python and C/C++ |

The LFD-01 anti-jam servo is for the monocular pan-tilt tier and is **not included** with this fixed-bracket Aurora 930 Pro model.

See [docs/HARDWARE.md](docs/HARDWARE.md) for the full dual-compute diagram, live vs. planned two-pack power specs, and stacked plate dimensions.

## Workspace Architecture (`src/`)

This repository is the `/home/ubuntu/ros2_ws` workspace containing **17 ROS 2 packages**:

| Package | Path | Description |
| --- | --- | --- |
| `bringup` | `src/bringup` | System startup launch files, hardware bringup (`bringup.launch.py`), and auto-start scripts |
| `peripherals` | `src/peripherals` | Launch files and nodes for LiDAR (`sclidar` / `MS200`), Depth Camera (`aurora`), IMU, joystick, and keyboard teleop |
| `controller` | `src/driver/controller` | Chassis kinematics, odometry publisher (`odom_publisher_node`), EKF localization (`ekf.yaml`), and `rf2o` laser odometry |
| `ros_robot_controller` | `src/driver/ros_robot_controller` | Serial driver interface to the RRCLite STM32 controller board (motors, encoders, IMU, buzzer, LED, battery) |
| `ros_robot_controller_msgs` | `src/driver/ros_robot_controller_msgs` | Custom ROS 2 messages and services for the RRCLite STM32 board |
| `sdk` | `src/driver/sdk` | Shared Python utilities (PID, common math, colour spaces, FPS counters) |
| `mentorpi_description` | `src/simulations/mentorpi_description` | Robot URDF/Xacro models (`mentorpi.xacro`, `tank.xacro`, `depth_cam.xacro`), STL meshes, and RViz configs |
| `slam` | `src/slam` | 2D SLAM (`slam.launch.py`), autonomous frontier exploration (`autonomous_slam.launch.py`, `frontier_explorer`), frozen-map named-room Nav2 (`house_nav.launch.py`, `go_to_room`, `maps/house.*`, `maps/house_rooms.yaml`), companion HTTP API (`trackmate_api`), and 3D RTAB-Map VSLAM (`rtabmap_slam.launch.py`) |
| `navigation` | `src/navigation` | Nav2 2D navigation (`navigation.launch.py`) and 3D RTAB-Map navigation (`rtabmap_navigation.launch.py`) |
| `app` | `src/app` | High-level application service nodes: LiDAR obstacle avoidance/following/guard, line following, object tracking, hand gesture, and AR |
| `example` | `src/example` | Standalone vision & autonomy demos (OpenCV, MediaPipe, QRcode, YOLOv5 demos, self-driving, color/body tracking) |
| `yolov5_ros2` | `src/yolov5_ros2` | ROS 2 YOLOv5 detector node and pretrained weights (`yolov5s.pt`, traffic signs, garbage classification) |
| `large_models` | `src/large_models` | LLM/VLLM agent nodes (movement control, visual patrol, color/object tracking, camera Q&A, navigation, ASR/TTS) |
| `large_models_msgs` | `src/large_models_msgs` | Custom ROS 2 messages and services for LLM/VLLM agent pipelines |
| `interfaces` | `src/interfaces` | Core workspace custom messages and services (`Pose2D`, `ObjectsInfo`, `SetInt64`, `SetColorRGBA`, etc.) |
| `calibration` | `src/calibration` | Linear and angular odometry/IMU calibration nodes and configs |
| `multi` | `src/multi` | Multi-robot formation and synchronized TF/costmap launch configurations |

> **Note on `wheel_link.stl`:** The unused 101 MB raw CAD file `src/simulations/mentorpi_description/meshes/tank/wheel_link.stl` is excluded via `.gitignore` to stay within GitHub's 100 MB file limit. It is not referenced by `tank.xacro`.

## Environment & Build Setup

On the MentorPi Raspberry Pi 5 host, ROS 2 Humble runs inside the **`MentorPi`** Docker container under `/home/ubuntu/ros2_ws`.

1. **Environment configuration (`.typerc` & `.robotrc`):**
   When opening a shell inside the container, `.zshrc` sources `.robotrc` and `.typerc`, which configure:
   - `MACHINE_TYPE=MentorPi_Tank`
   - `LIDAR_TYPE=sclidar`
   - `DEPTH_CAMERA_TYPE=aurora`
   - ROS 2 Humble (`/opt/ros/humble/setup.sh`), prebuilt vendor SDKs (`/home/ubuntu/third_party_ros2/third_party_ws/install/local_setup.*`), and this workspace (`/home/ubuntu/ros2_ws/install/local_setup.*`).

2. **Build workspace with `colcon`:**
   Inside the `MentorPi` container (`/home/ubuntu/ros2_ws`):
   ```bash
   source /opt/ros/humble/setup.zsh
   colcon build --symlink-install
   source install/local_setup.zsh
   ```
   To build a single package after editing:
   ```bash
   colcon build --symlink-install --packages-select <package_name>
   ```

## Quick Start & Launch Commands

### Verify Bringup & Sensor Health
Inside the `MentorPi` container (`docker exec -it -u ubuntu -w /home/ubuntu/ros2_ws MentorPi zsh`):
```bash
# List active ROS 2 bringup nodes (~25 nodes)
ros2 node list

# Read battery voltage in mV (2S LiPo: 6900 mV = 0%, 8400 mV = 100%)
ros2 topic echo --once /ros_robot_controller/battery

# Verify LiDAR scan stream (~10 Hz)
ros2 topic hz /scan_raw
```

Before launching individual demos on the robot, stop the background auto-start bringup service inside the container if it is running:
```bash
~/.stop_ros.sh
```

### Peripherals & Teleop
```bash
# Keyboard teleoperation
ros2 launch peripherals teleop_key_control.launch.py

# Aurora 930 Pro depth camera
ros2 launch peripherals depth_camera.launch.py

# SCLiDAR (M1CT_D2) LiDAR viewer
ros2 launch peripherals lidar_view.launch.py

# IMU viewer
ros2 launch peripherals imu_view.launch.py
```

### Built-in Application Services (`app`)
With `bringup` or `start_app.launch.py` running:
```bash
# LiDAR App (1 = Obstacle Avoidance, 2 = Following, 3 = Guard)
ros2 service call /lidar_app/enter std_srvs/srv/Trigger {}
ros2 service call /lidar_app/set_running interfaces/srv/SetInt64 "{data: 1}"

# Line Following
ros2 service call /line_following/enter std_srvs/srv/Trigger {}
ros2 service call /line_following/set_running std_srvs/srv/SetBool "{data: True}"

# Object Tracking
ros2 service call /object_tracking/enter std_srvs/srv/Trigger {}
ros2 service call /object_tracking/set_running std_srvs/srv/SetBool "{data: True}"
```

### SLAM & Autonomous Navigation
```bash
# Autonomous 2D frontier exploration (auto_start:=false for safety; start via service)
ros2 launch slam autonomous_slam.launch.py map_name:=house auto_start:=false
ros2 service call /frontier_explorer/start std_srvs/srv/Trigger {}
ros2 service call /frontier_explorer/stop std_srvs/srv/Trigger {}

# Frozen-map house navigation (AMCL + Tank-tuned Nav2 + instant LiDAR room discovery + HTTP API)
ros2 launch slam house_nav.launch.py map_name:=house start_room:=auto auto_localize:=true

# Send TrackMate to a named room from src/slam/maps/house_rooms.yaml
ros2 run slam go_to_room --list
ros2 run slam go_to_room kitchen
ros2 run slam go_to_room study

# Manual 2D SLAM / 3D RTAB-Map VSLAM
ros2 launch slam slam.launch.py
ros2 launch slam rtabmap_slam.launch.py
```

#### Automatic Room Discovery & Pose Persistence
- **Last-pose persistence:** `trackmate_api` periodically saves converged AMCL poses to `/home/ubuntu/.trackmate_last_pose.yaml`; launching `house_nav.launch.py` with `start_room:=auto` resumes from that saved pose.
- **Instant LiDAR localization (`POST /api/localize` / `auto_localize:=true`) & pose-drift guard:** Performs coarse-to-fine 2D correlative scan-matching against `maps/house.pgm` using a Gaussian wall distance field and dual-point ray-consistency check (~0.3 s on Pi 5). Full-house overrides are strictly gated (`score >= 0.72` and `margin >= 0.08`, protecting valid poses from weak/ambiguous overrides), with `/initialpose` zero-timestamp publishing and pre-flight verification before patrol legs. Straight-crossing doorway transit waypoints (`doorways:` in `house_rooms.yaml`) align TrackMate perpendicular before crossing low threshold strips.

#### Aurora Demo Mode (Temporary Local Pi 5 USB Fallback)
Normally Aurora 930 Pro runs on **Jetson USB 3** (`trackmate-jetson-aurora.service`) and Pi 5 boots with `enable_local_camera:=false`. For standalone demos with Aurora plugged directly into Pi 5 USB (after stopping `trackmate-jetson-aurora.service` or disconnecting Ethernet), use `deploy/pi5/trackmate-aurora-mode.sh` (installed on Pi 5 as `/usr/local/bin/trackmate-aurora-mode`):
```bash
trackmate-aurora-mode demo     # Transient enable_local_camera:=true (refuses if Jetson is publishing)
trackmate-aurora-mode status   # Check active mode, USB presence, publisher count, :8080 snapshot
trackmate-aurora-mode normal   # Restore default trackmate-house-nav.service (enable_local_camera:=false)
```
See [docs/HARDWARE.md](docs/HARDWARE.md#7-aurora-demo-mode-temporary-local-pi-5-usb-fallback) for full guardrails and rollback details.

### Companion Display Integration (`rasp-display`)

TrackMate pairs over home Wi-Fi with **[jkmind-set/rasp-display](https://github.com/jkmind-set/rasp-display)** — a Raspberry Pi 5 + 3.5" 480×320 SPI touchscreen desk companion that runs as a photo frame when TrackMate is powered off and automatically wakes into TrackMate's expressive Robot Face, 3×2 room selector, E-STOP, and live floorplan when TrackMate is online.

```text
TrackMate (ROS 2 Humble)                              rasp-display (Desk Pi 5 · 480×320)
┌────────────────────────────────────────┐            ┌──────────────────────────────────────┐
│ Nav2 + AMCL + sclidar + RRC Controller │            │ FastAPI proxy + cached room/map meta │
│            │                           │  Wi-Fi     │            │                         │
│   trackmate_api (stdlib HTTP :8090) ───┼─HTTP/JSON─▶│  480×320 SPI-safe Firefox Kiosk      │
│   (Bearer token auth on POST)          │            │  (Robot Face ↔ 3×2 Rooms ↔ Mini-Map) │
└────────────────────────────────────────┘            └──────────────────────────────────────┘
```

`trackmate_api` (`ros2 run slam trackmate_api`) starts automatically with `house_nav.launch.py` and `autonomous_slam.launch.py` (`enable_api:=true`, `api_port:=8090`) and exposes:

| Method & Endpoint | Purpose |
| --- | --- |
| `GET /api/health` | Liveness check |
| `GET /api/status` | Live battery (`mV`/`%` with 15 s staleness expiry), voltage-curve charging detection, AMCL/TF pose, nearest room, Nav2 progress, and expressive `mood` |
| `GET /api/rooms` | Named rooms from `src/slam/maps/house_rooms.yaml` + map metadata |
| `GET /api/map.png` | Dark-themed PNG rendered directly from `src/slam/maps/house.pgm` (pure Python stdlib) |
| `POST /api/go/<room>` | Async Nav2 `NavigateToPose` dispatch with goal-sequence race protection |
| `POST /api/stop` | Emergency stop: cancels Nav2 goal, stops explorer, and sends a sustained 0.6 s zero-`Twist` burst |
| `POST /api/unplug` | Clears `float_rail` (`>= 8200 mV`) charging lock for 10 min on a freshly unplugged full pack (never overrides active charging) |
| `POST /api/localize` | Runs gated LiDAR scan-matching (with AMCL global localization fallback) |
| `POST /api/explore/{start\|stop}` | Triggers `/frontier_explorer/{start\|stop}` |

**Securing `POST` endpoints:** Create a `chmod 600` token file at `/home/ubuntu/.trackmate_api_token` inside the `MentorPi` container (or pass `TRACKMATE_API_TOKEN` / `api_token:=...`), and set the matching `trackmate.api_token` in `rasp-display`'s `config.json`. All `POST` requests then require `Authorization: Bearer <token>` (or `X-TrackMate-Token`). Keep token files out of Git.

### LLM / VLLM Demos (`large_models`)
Configure your API keys in `src/large_models/large_models/config.py`, then run:
```bash
ros2 launch large_models llm_control_move.launch.py
ros2 launch large_models llm_color_track.launch.py
ros2 launch large_models llm_visual_patrol.launch.py
ros2 launch large_models vllm_with_camera.launch.py
ros2 launch large_models vllm_track.launch.py
ros2 launch large_models vllm_navigation.launch.py map:=map_01
```

## Roadmap

Full details in [docs/ROADMAP.md](docs/ROADMAP.md) and [docs/HARDWARE.md](docs/HARDWARE.md).

- [x] Establish repository packages for the confirmed ROS 2 Humble platform
- [x] Chassis bringup and teleop (`bringup`, `controller`, `peripherals`)
- [x] SLAM mapping (`slam` — autonomous 2D frontier exploration + whole-house map & 3D RTAB-Map)
- [x] Nav2 autonomous navigation (`house_nav.launch.py`, named rooms, instant LiDAR localization, tank-tuned DWB, straight doorway crossing waypoints)
- [x] Desk companion display integration (`trackmate_api` ↔ [rasp-display](https://github.com/jkmind-set/rasp-display))
- [x] Onboard voice, PTE drills, and offline chess ([trackmate-voice](https://github.com/jkmind-set/trackmate-voice))
- [x] Guarded Rumi embodiment Steps 1–4, server-side patrol policy (`enable_rumi_driving:=false` default), and pose-drift / scan-match guard
- [x] **Jetson Orin Nano Super** vision GPU coprocessor software & camera bringup *(L4T R39.2.2 / Samsung 990 PRO 1 TB NVMe, ROS 2 Jazzy native, dedicated 1 Gbps Ethernet `Pi 5 ↔ Jetson`, Aurora 930 Pro native on Jetson USB 3 + `trackmate-aurora-mode` local Pi 5 fallback)*
- [x] **Tightened `8200 mV` float-rail charging guard & `trackmate-show` CLI** *(server-side `charging_detector.py` + `POST /api/unplug`, reusable `deploy/pi5/trackmate-show/` lights/buzzer/LiDAR games with lights-only default and auto-off)*
- [ ] Install ordered power hardware (2S2P `7.4 V` `10000 mAh` 8 A BMS main pack, 4S1P `14.8 V` `5000 mAh` Jetson pack + `16.8 V` charger, Waveshare UPS Module C `3×21700` I2C monitor — *ordered, not installed yet*), stacked expansion plates (deck → plate 1 `~60 mm`, plate 1 → plate 2 `~50 mm`, eventually 3 plates), and onboard GPU perception models
- [ ] Auto-charging dock (prerequisite before enabling self-initiated patrols)
- [ ] Onboard **Yahboom DOFBOT SE Standard Kit** manipulator arm *(ordered, not yet delivered/installed; integration prep in progress)* mounted on top of the 3-plate stack (Aurora eye-in-hand above gripper; Jetson MoveIt/vision-guided arm motion, arm STM32 muscle only via serial to Jetson, Pi 5 safety veto — no arm motion while driving; physical chess board play with `< 30 cm` grasp radius + drive-to-reposition; owed: reach/grasp mocks, ballast test, port/GPIO audit, and on-arrival footprint/hole-pattern & power-rating verification)
