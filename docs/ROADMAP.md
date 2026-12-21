# TrackMate Roadmap

> **Safety & Master-Switch Policy:** All autonomous driving remains **disabled by default** (`enable_rumi_driving:=false`, `patrol_lookaround:=false`, `auto_patrol_enabled: false`, rosbridge read-only 9-topic allowlist). No driving or safety defaults change until explicitly gated and approved with John physically present.

---

## Completed Milestones

- [x] **Core Platform & Chassis Bringup:** ROS 2 Humble inside `MentorPi` Docker on Raspberry Pi 5 (16 GB, 500 GB NVMe PCIe boot), STM32 controller (`/dev/rrc`), SCLiDAR (`/dev/ldlidar`), 5 GHz Wi-Fi (`SG`), Tailscale, SSH key-only hardening, bare-metal NVMe backup.
- [x] **2D SLAM & Named-Room Nav2 (`house_nav.launch.py`):** Frozen whole-house map (`house.pgm`), 6 named rooms (`house_rooms.yaml`), tank-tuned DWB controller, instant LiDAR scan-match localization with charger-room prior, last-pose persistence.
- [x] **Companion Interfaces:** Desk touchscreen **[rasp-display](https://github.com/jkmind-set/rasp-display)** (`trackmate_api :8090` with system metrics) and **[trackmate-app](https://github.com/jkmind-set/trackmate-app)** mobile PWA.
- [x] **Onboard Voice, PTE & Chess ([trackmate-voice](https://github.com/jkmind-set/trackmate-voice)):** Host-side Pi 5 service with offline Silero VAD + Moonshine ASR wake (`$0` idle), Gemini 4 Live, PTE speaking drills, offline `python-chess` Arbitrator, and local Stockfish Opponent.
- [x] **Safety Layers:** `cmd_vel_watchdog` (Layer 2 zero-on-drop), Pi-side low-battery auto-shutdown watchdog (`<= 15%` for 60 s + spoken 20%/17% warnings), fail-closed charging guard.
- [x] **Rumi Embodiment Steps 1–4:**
  - Step 1: Guarded `/rumi/cmd_vel` proxy (`rumi_cmd_vel_guard`) + scoped `/rumi/go_room` / `/rumi/stop` / `/rumi/nav_status` (live-gated).
  - Step 2: Sequential `/rumi/patrol`, dwell, retry-once-then-skip, battery guards (live-gated).
  - Step 3: Stepped 360° look-around (`4 × 90°`) with guarded `/rumi/cmd_vel` pulses, AMCL uncertainty guard, and pluggable `TiltController` (live-gated).
  - Step 4: Server-side `rumi_patrol_policy` (`start >= 40%`, `abort <= 20%`, `auto_patrol_enabled: false`, 3 h interval, `07:00–23:59` SGT, manual exemptions, pluggable `PeopleAnnouncer`, 90 s leg timeout; live-gated).
- [x] **Pose-Drift Guard & Straight Doorway Crossings:** Shared `scan_match_guard.py` (strict `0.72 / 0.08` override protection against weak matches like `0.665 / 0.051`, pre-flight + immediate-planner-abort stationary re-localization + costmap clear, `/initialpose` zero timestamp) and declarative `study_door` straight-crossing transit waypoints (live-gated `hall,study` in `59.4 s`, 0 stalls).

---

## Upcoming Milestones

### Phase A — Jetson Orin Nano Super Vision GPU Coprocessor *(Board Delivery & Install Pending)*
- [x] **Prep Ready:** JetPack 7.2.1 / Jetson Linux 39.2.1 flashed to 64 GB USB stick; Samsung 990 PRO 1 TB NVMe acquired; stacking plates ordered.
- [ ] **JetPack & Storage Bringup:** Install JetPack 7.2.1 onto Samsung 990 PRO NVMe (QSPI firmware check + DisplayPort adapter) and install **ROS 2 Jazzy native** *(ROS 2 Humble Docker optional fallback)*.
- [ ] **Power & Mechanical Expansion:** Mount `148 × 228 mm` expansion plate raised `~30 mm` above the `100 × 200 mm` chassis deck; wire single-battery fused rails (`7.4 V` motors, separate `7.4 V` arm rail, `5 V` Pi 5, `12 V` boost + `5.5 × 2.5 mm` barrel for Jetson).
- [ ] **Pi 5 ↔ Jetson Ethernet ROS 2 Link:** Direct Ethernet link between Pi 5 (boss, ROS 2 Humble) and Jetson (vision-only, ROS 2 Jazzy native; Humble Docker fallback if needed).
- [ ] **Aurora 930 Pro USB 3 Migration:** Move Aurora 930 from Pi 5 USB to Jetson USB 3; stream camera/depth/vision detections to Pi 5 over Ethernet.
- [ ] **Fault-Isolation Gate:** Verify live that crashing/powering off Jetson stops vision cleanly while Pi 5 driving, Nav2, LiDAR, watchdogs, voice, and chess remain 100% safe and unaffected.

### Phase B — Onboard GPU Vision & Autonomy
- [ ] **Real-Time GPU Perception (Jetson):** Local object/person detection, scene understanding, and camera-based chess board change detection (confirm-by-voice).
- [ ] **Auto-Charging Dock:** Reliable self-docking prerequisite before ever enabling `auto_patrol_enabled`.

### Phase C — Onboard Manipulator Arm (Eye-in-Hand)
- [ ] **Arm Mounted on TrackMate:** Mount arm on the `148 × 228 mm` raised plate with its own **separate fused 7.4 V servo rail** off the main battery.
- [ ] **Eye-in-Hand Vision:** Mount **Aurora 930 Pro above the gripper** (USB 3 to Jetson) for elevated room look-around, board vision, and visual servoing.
- [ ] **Pi 5 Arm Control:** Pi 5 boss owns arm kinematics, joint limits, and E-STOP integration; Jetson provides vision target poses only.
