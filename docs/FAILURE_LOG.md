# TrackMate Navigation Failure Log & Regression Cases

Seeded record of confirmed field stalls/failures, root causes, fixes, and automated regression tests. Every new nav failure captured by `TrackMateMemoryStore` (`GET /api/memory/failures`) follows the same structured fields (`pose`, `uncertainty`, `goal_room`, `scan_min`, `sector_mins`, `battery_mv`, `params_hash`, `outcome`).

---

## Case 1 — Hall 180° Reverse Oscillation Stall

- **Symptom**: Returning from Kitchen/Hall to Study while facing ~180° away from the goal, DWB alternated between creeping backwards and spinning in place in open Hall space until `SimpleProgressChecker` tripped repeatedly.
- **Root Cause**: `explore_dwb_params.yaml` had `min_vel_x: -0.20`, allowing DWB to score short reverse trajectories competitively against rotating in place. In addition, `/api/go/<room>` dispatched a single `NavigateToPose` instead of using the `study_door` straight-crossing waypoints.
- **Fix**:
  - Set `FollowPath.min_vel_x: 0.0` in `src/slam/config/explore_dwb_params.yaml` (keeping `behavior_server` `backup` recovery intact when boxed in).
  - Routed `/api/go/<room>` through `plan_room_transit_waypoints()` in `src/slam/slam/trackmate_api.py`.
- **Fix Commit**: `4fb74e3` (follow-up fix `0ffd803`).
- **Regression Test**: `test_dwb_min_vel_x_zero_backup_intact_and_study_door_waypoints` in `src/slam/test/test_drive_guard.py`.

---

## Case 2 — Study Doorway Pinch Wedge

- **Symptom**: Starting from inside the Study doorway pinch (`x=-0.07, y=-0.37`, `yaw=-112°`) and commanding **Study**, TrackMate stalled against the south doorframe for 38 s until manual E-STOP.
- **Root Cause**:
  1. `plan_room_transit_waypoints()` checked only `pose_x >= inside_min_x (0.55)`, so a robot already past `outside_x (-0.35)` inside the doorway frame was commanded to back out to waypoint 1 `(-0.35, -0.10)` behind it.
  2. With `min_vel_x: 0.0` and `movement_time_allowance: 20.0`, Nav2 took ~40 s (two progress timeouts) before `BackUp` recovery could fire.
- **Fix**:
  - Lowered `progress_checker.movement_time_allowance` from `20.0` → `10.0` in `src/slam/config/explore_dwb_params.yaml` (`BackUp` fires in ~20 s total).
  - Added `_in_doorway_pinch()` in `src/slam/slam/rumi_room_nav_guard.py` to skip waypoint 1 (`doorway_approach`) and proceed directly to `doorway_cross` when already inside the doorway corridor (`0 < along < length`, `|perp| <= 0.50 m`).
- **Fix Commit**: `1c31173`.
- **Regression Test**: `test_dwb_min_vel_x_zero_backup_intact_and_study_door_waypoints` in `src/slam/test/test_drive_guard.py` and `test_seeded_regression_doorway_pinch_and_amcl_uncertainty` in `src/slam/test/test_memory_store.py`.

---

## Case 3 — AMCL High-Uncertainty / Kidnapped-Robot Plan Failure

- **Symptom**: After manually picking up and relocating TrackMate by hand without re-localizing, commanding **Study** produced repeated `GridBased: failed to create plan` and `Collision Ahead - Exiting Spin/Backup` aborts (`status=6`) with `uncertainty: 1.69 m` (`pose.known: false`).
- **Root Cause**: AMCL particle cloud remained anchored at the pre-pickup pose, causing live LiDAR returns to overlap mapped walls in the local/global costmaps.
- **Mitigation & Prevention**:
  - `MapScanMatcher` preflight + `POST /api/localize` (**Find Me**) snaps pose when 360° LiDAR scan matches the map cleanly (`score >= 0.72`, `margin >= 0.08`).
  - `TrackMateMemoryStore.log_failure()` records `uncertainty`, `scan_min`, `sector_mins`, and `params_hash` on every aborted goal so high-uncertainty aborts are immediately visible in `GET /api/memory/failures` and surfaced in the voice memory digest.
- **Regression Test**: `test_seeded_regression_doorway_pinch_and_amcl_uncertainty` in `src/slam/test/test_memory_store.py` and `test_preflight_refuses_pose_unverified_with_zero_motion_and_populates_nav_status` in `src/slam/test/test_scan_match_guard.py`.

---

## Case 4 — Wall-Hugging Corner Recoveries & Hallway Turn-in-Place Stall

- **Symptom**: During the 6-room Wi-Fi survey tour, `Study → Hallway` crossed cleanly with `0` recoveries once on open floor `(1.60, 0.44)`, but:
  - Starting from the Study charger corner `(2.64, 0.93)` trapped `GridBased` inside the static wall inflation ring (`#245`, `status=6`, `16` recoveries).
  - `Hallway → Bedroom` (`#251–255`) spent `42 s` tripping `Failed to make progress` turning from East to North before `spin` freed it (`6` recoveries).
  - `Bedroom → Hall` (`#260–264`), `Hall → Kitchen` (`#271–273`), and `Portico → Study` pinch `(-0.50, -1.20)` (`#286–289`) grazed walls at `0.126–0.228 m`, causing `4–5` recoveries each.
- **Root Cause**:
  1. `inflation_radius: 0.20` (only `4.5 cm` beyond `robot_radius: 0.155`), steep `cost_scaling_factor: 8.0`, and tiny `BaseObstacle.scale: 0.05` gave Nav2 almost no soft wall repulsion until right next to corners.
  2. `FollowPath.min_speed_theta: 0.35` / `max_vel_theta: 0.75` and `PathAlign.scale: 24.0` hesitated during in-place 90°–180° turns with `min_vel_x: 0.0`.
- **Fix**:
  - `src/slam/config/explore_nav2_params.yaml` (`local_costmap` & `global_costmap`): `inflation_radius: 0.20 → 0.35`, `cost_scaling_factor: 8.0 → 4.0` (preserving `robot_radius: 0.155`).
  - `src/slam/config/explore_dwb_params.yaml`: `min_speed_theta: 0.35 → 0.20`, `max_vel_theta: 0.75 → 0.90`, `BaseObstacle.scale: 0.05 → 0.15`, `PathAlign.scale: 24.0 → 32.0`.
- **Regression Test**: `test_nav2_doorway_inflation_and_dwb_tuning_invariants` in `src/slam/test/test_scan_match_guard.py`.

---

## Case 5 — Track Stiction Turn Hesitation & Bedroom Doorway-Corner Pin

- **Symptom**: Commanding `Study → Bedroom` hesitated ~10 s rotating in place at the Study start (`yaw` unchanged in open floor with `0.39–0.80 m` clearance). Departing Bedroom repeatedly triggered 5–9 recovery cycles because TrackMate parked at `(0.10–0.13, 2.97)` with only `0.11–0.16 m` clearance on the right/front.
- **Root Cause**:
  1. `FollowPath.min_speed_theta: 0.20` (introduced in `01957ce`) fell below the MentorPi_Tank rubber-track skid-steer breakaway torque (`~0.35–0.45 rad/s`), stalling in-place turns.
  2. The `bedroom` pin (`x: 0.1, y: 3.2`) stopped 25 cm early on south approach at `(0.11, 2.97)`, only `0.141 m` from the `y=2.87` doorway corner, trapping departure inside the `0.35 m` inflation halo.
  3. Downstream velocity caps (`velocity_smoother.max_velocity: [0.35, 0.0, 0.75]` and `odom_publisher_node.py` `app_cmd_vel_callback` `±0.35 / ±0.75`) also capped Nav2 cruise speed below Stage 2 targets.
- **Fix**:
  - Shifted `rooms.bedroom.y` from `3.2` → `3.5` in `src/slam/maps/house_rooms.yaml` (`0.552 m` center clearance, `0.412 m` clearance 25 cm south).
  - After live testing showed Humble RPP (`b0b8fc7`, `784b882`) caused bang-bang 360° goal overshoot at `0.80 rad/s` (`#423–438`) and an infinite `0.17 rad/s` track-stiction spin loop at `0.50 rad/s` (`#442–445`, `status=6`), rolled `FollowPath` back to Stage-2 **DWB** (`dwb_core::DWBLocalPlanner`, `controller_frequency: 10.0`, `min_vel_x: 0.0`, `max_vel_x: 0.45`, `max_speed_xy: 0.45`, `min_speed_xy: 0.16`, `min_speed_theta: 0.55`, `max_vel_theta: 0.95`, `acc_lim_x: 1.5`, `acc_lim_theta: 2.5`, `decel_lim_x: -1.8`, `decel_lim_theta: -2.5`, `xy_goal_tolerance: 0.28`, `yaw_goal_tolerance: 0.50`, keeping `movement_time_allowance: 10.0`). Note: in `dwb_plugins` `StandardTrajectoryGenerator`, `min_speed_theta` is only enforced when `hypot(vx, vy) < min_speed_xy` — setting `min_speed_xy: 0.16` activates `min_speed_theta: 0.55` on pure turns while preserving smooth steering while moving.
  - Updated `src/slam/config/explore_nav2_params.yaml`: `amcl.update_min_d: 0.10`, `local_costmap` `update_frequency: 10.0` / `publish_frequency: 5.0`, `behavior_server` `max_rotational_vel: 0.85` / `min_rotational_vel: 0.55` / `rotational_acc_lim: 2.5`, and `velocity_smoother` `max_velocity: [0.45, 0.0, 0.95]`, `min_velocity: [-0.20, 0.0, -0.95]`, `max_accel: [1.5, 0.0, 2.5]`, `max_decel: [-1.8, 0.0, -2.5]`.
  - Kept `odom_publisher_node.py` `app_cmd_vel_callback` ceiling at `±0.50 / ±1.00` (with proportional breakaway floor `0.16 / 0.35` and `drive_guard.py` / `rumi_cmd_vel_guard` caps unchanged).
- **Regression Tests**: `test_dwb_min_vel_x_zero_backup_intact_and_study_door_waypoints` (`test_drive_guard.py`), `test_nav2_doorway_inflation_and_dwb_tuning_invariants` (`test_scan_match_guard.py`), and `test_seeded_regression_doorway_pinch_and_amcl_uncertainty` (`test_memory_store.py`).
