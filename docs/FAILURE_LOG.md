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
