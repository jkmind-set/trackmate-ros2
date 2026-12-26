# TrackMate Roadmap

> **Safety & Master-Switch Policy:** All autonomous driving remains **disabled by default** (`enable_rumi_driving:=false`, `patrol_lookaround:=false`, `auto_patrol_enabled: false`, rosbridge read-only 9-topic allowlist). No driving or safety defaults change until explicitly gated and approved with John physically present.

---

## Completed Milestones

- [x] **Core Platform & Chassis Bringup:** ROS 2 Humble inside `MentorPi` Docker on Raspberry Pi 5 (16 GB, 500 GB NVMe PCIe boot), STM32 controller (`/dev/rrc`), SCLiDAR (`/dev/ldlidar`), 5 GHz Wi-Fi (`SG`), Tailscale, SSH key-only hardening, bare-metal NVMe backup.
- [x] **2D SLAM & Named-Room Nav2 (`house_nav.launch.py`):** Frozen whole-house map (`house.pgm`), 6 named rooms (`house_rooms.yaml`), tank-tuned DWB controller, instant LiDAR scan-match localization with charger-room prior, last-pose persistence.
- [x] **Companion Interfaces:** Desk touchscreen **[rasp-display](https://github.com/jkmind-set/rasp-display)** (`trackmate_api :8090` with system metrics) and **[trackmate-app](https://github.com/jkmind-set/trackmate-app)** mobile PWA.
- [x] **Onboard Voice, PTE & Chess ([trackmate-voice](https://github.com/jkmind-set/trackmate-voice)):** Host-side Pi 5 service with offline Silero VAD + Moonshine ASR wake (`$0` idle), Gemini 4 Live, PTE speaking drills, offline `python-chess` Arbitrator, and local Stockfish Opponent.
- [x] **Safety Layers:** `cmd_vel_watchdog` (Layer 2 zero-on-drop), Pi-side low-battery auto-shutdown watchdog (`<= 15%` for 60 s + spoken 20%/17% warnings), tightened **`8200 mV` float-rail charging guard** (`charging_detector.py` + `POST /api/unplug` override), and reusable **`trackmate-show`** lights/buzzer/LiDAR CLI (`deploy/pi5/trackmate-show/`, lights-only default + auto-off).
- [x] **Rumi Embodiment Steps 1–4:**
  - Step 1: Guarded `/rumi/cmd_vel` proxy (`rumi_cmd_vel_guard`) + scoped `/rumi/go_room` / `/rumi/stop` / `/rumi/nav_status` (live-gated).
  - Step 2: Sequential `/rumi/patrol`, dwell, retry-once-then-skip, battery guards (live-gated).
  - Step 3: Stepped 360° look-around (`4 × 90°`) with guarded `/rumi/cmd_vel` pulses, AMCL uncertainty guard, and pluggable `TiltController` (live-gated).
  - Step 4: Server-side `rumi_patrol_policy` (`start >= 40%`, `abort <= 20%`, `auto_patrol_enabled: false`, 3 h interval, `07:00–23:59` SGT, manual exemptions, pluggable `PeopleAnnouncer`, 90 s leg timeout; live-gated).
- [x] **Pose-Drift Guard & Straight Doorway Crossings:** Shared `scan_match_guard.py` (strict `0.72 / 0.08` override protection against weak matches like `0.665 / 0.051`, pre-flight + immediate-planner-abort stationary re-localization + costmap clear, `/initialpose` zero timestamp) and declarative `study_door` straight-crossing transit waypoints (live-gated `hall,study` in `59.4 s`, 0 stalls).

---

## Upcoming Milestones

### Phase A — Jetson Orin Nano Super Vision GPU Coprocessor *(Software & Camera Live; Mechanical Mounting Pending)*
- [x] **JetPack & Storage Bringup:** L4T R39.2.2 / JetPack 7.2 installed on Samsung 990 PRO 1 TB NVMe, headless `multi-user.target`, `MAXN_SUPER`, SSH key-only + Tailscale + 5 GHz Wi-Fi (`SG`), **ROS 2 Jazzy native** installed.
- [x] **Pi 5 ↔ Jetson Ethernet ROS 2 Link:** Dedicated 1 Gbps point-to-point Ethernet link between Pi 5 (boss, ROS 2 Humble) and Jetson (vision-only, ROS 2 Jazzy native) with bidirectional cross-distro DDS verified.
- [x] **Aurora 930 Pro USB 3 Migration & Demo Fallback:** Native ROS 2 Jazzy Aurora driver running via `trackmate-jetson-aurora.service` (6 topics remapped to `/ascamera/camera_publisher/*`, cold-boot & Ethernet link-up recovery verified) + guarded Pi 5 local USB demo mode (`trackmate-aurora-mode`).
- [ ] **Fault-Isolation Drive Gate:** Power off Jetson during live LiDAR-only Nav2 navigation, confirm camera pauses while driving succeeds, then power Jetson back on and verify automatic camera recovery.
- [ ] **Power & Mechanical Expansion *(ordered, not installed yet)*:** Mount stacked `148 × 228 mm` expansion plates (deck → Plate 1 `~60 mm`, Plate 1 → Plate 2 `~50 mm`, eventually 3 stacked plates); install ordered 2S2P `7.4 V` `10000 mAh` main pack (`8 A` BMS), 4S1P `14.8 V` `5000 mAh` direct Jetson pack + `16.8 V` charger, and **Waveshare UPS Module C** (`3×21700`, draft I2C monitor in `deploy/jetson/ups-module-c/`).

### Phase B — Onboard GPU Vision & Autonomy
- [ ] **Real-Time GPU Perception (Jetson):** Local object/person detection, scene understanding, and camera-based chess board change detection (confirm-by-voice).
- [ ] **Auto-Charging Dock:** Reliable self-docking prerequisite before ever enabling `auto_patrol_enabled`.

### Phase C — Onboard Manipulator Arm (Eye-in-Hand — Planned)
- [ ] **Arm Mounted on TrackMate:** Mount arm on top of the planned **3-plate stack** with its own **separate fused 7.4 V servo rail** off the planned `10000 mAh` main pack.
- [ ] **Eye-in-Hand Vision:** Mount **Aurora 930 Pro above the gripper** (USB 3 to Jetson) for elevated room look-around, board vision, and visual servoing.
- [ ] **Split Arm Control & Safety Veto:** **Jetson** acts as vision + arm-motion boss (**MoveIt / vision-guided grasping**), **arm STM32** is muscle only, and **Pi 5** holds overall boss authority + hard safety veto (**no arm motion while driving**).
