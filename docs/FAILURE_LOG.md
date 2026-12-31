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
  - Switched `FollowPath.plugin` in `src/slam/config/explore_dwb_params.yaml` to `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` (`controller_frequency: 15.0`, `desired_linear_vel: 0.45`, `use_rotate_to_heading: True`, `rotate_to_heading_angular_vel: 0.80`, `allow_reversing: False`, `regulated_linear_scaling_min_speed: 0.18`, `inflation_cost_scaling_factor: 4.0`, `approach_velocity_scaling_dist: 0.50`, keeping `movement_time_allowance: 10.0`).
  - Updated `src/slam/config/explore_nav2_params.yaml`: `amcl.update_min_d: 0.10`, `local_costmap` `update_frequency: 10.0` / `publish_frequency: 5.0`, and `velocity_smoother` `max_velocity: [0.45, 0.0, 0.90]`, `min_velocity: [-0.20, 0.0, -0.90]`, `max_accel: [1.5, 0.0, 2.5]`, `max_decel: [-1.8, 0.0, -2.5]`.
  - Raised `odom_publisher_node.py` `app_cmd_vel_callback` ceiling from `±0.35 / ±0.75` to `±0.50 / ±1.00` (keeping the proportional breakaway floor `0.16 / 0.35` and `drive_guard.py` / `rumi_cmd_vel_guard` caps unchanged).
- **Regression Tests**: `test_dwb_min_vel_x_zero_backup_intact_and_study_door_waypoints` (`test_drive_guard.py`), `test_nav2_doorway_inflation_and_dwb_tuning_invariants` (`test_scan_match_guard.py`), and `test_seeded_regression_doorway_pinch_and_amcl_uncertainty` (`test_memory_store.py`).
- **RPP Goal-Approach Follow-up (360° Spin Overshoot)**: Post-RPP `Study → Hall → Study` field logs (`#423, #429–430, #435, #438`) showed fast cruising (`4–7 s`) but 13–24 s circling at `0.26–0.36 m` from every pin because bang-bang `rotate_to_heading_angular_vel: 0.80` overshot `yaw_goal_tolerance: 0.30`, unset `min_approach_linear_velocity` (default `0.05`) got ~3× amplified by the `0.16 m/s` track breakaway floor, and `min_lookahead_dist: 0.30` exceeded `xy_goal_tolerance: 0.25`. Fixed with `min_approach_linear_velocity: 0.16`, `approach_velocity_scaling_dist: 0.40`, `lookahead_dist: 0.40`, `min_lookahead_dist: 0.20`, `max_lookahead_dist: 0.65`, `lookahead_time: 1.0`, `use_interpolation: True`, `rotate_to_heading_min_angle: 0.40`, `rotate_to_heading_angular_vel: 0.50`, `max_angular_accel: 3.5` (and `velocity_smoother` angular accel/decel `±3.5`), `xy_goal_tolerance: 0.28`, and `yaw_goal_tolerance: 0.55`.
