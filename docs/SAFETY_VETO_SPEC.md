# TrackMate Safety Veto & Arm Interlock Specification (v2.3)

## 1. Scope & Architecture

TrackMate uses a split dual-compute architecture over a dedicated 1 Gbps Ethernet link:

- **Primary Safety Boss — Raspberry Pi 5** (ROS 2 Humble inside MentorPi container): owns Nav2, LiDAR, chassis STM32, battery/charging detection, voice, chess, and the **Safety Supervisor** (`trackmate_safety/safety_supervisor`).
- **Vision & Arm Coprocessor — Jetson Orin Nano Super** (ROS 2 Jazzy native): owns Aurora 930 Pro vision and onboard robotic arm motion (`MoveIt` / grasping; arm STM32 is muscle only via serial to Jetson).

**Core invariant**: Chassis motion and robotic arm motion are **strictly mutually exclusive**. The Pi 5 Safety Supervisor is the single authority that grants or revokes motion leases. A Jetson crash, link loss, or clock jump can never permit unintended driving or arm motion.

---

## 2. Mutually Exclusive Modes

| Mode | Value | Chassis Drive | Arm Motion | Notes |
|---|---|---|---|---|
| `IDLE` | `0` | Blocked | Blocked | Default safe resting state on boot; `trackmate-show` `lights_only` allowed. |
| `DRIVE` | `1` | Permitted | Blocked | Requires arm `STOWED` + `gripper_empty`, not charging, no E-STOP. |
| `MANIPULATE` | `2` | Blocked | Permitted (`arm_permitted=true`) | Requires chassis velocity `== 0` for `>= 500 ms`, fresh arm status, not charging (unless authenticated `bench_arm_on_charger` override). `lights_only` allowed. |
| `ESTOP` | `3` | Blocked | Blocked | Immediate zero velocity + arm `HOLD` (default) or `TORQUE_OFF` on severe fault / authenticated `estop_torque_off` override. |

---

## 3. Hard Authentication Boundary (CRITICAL)

Because ROS 2 services over DDS cannot cryptographically distinguish local processes from LAN/Ethernet peers:

1. **Plain ROS `/trackmate/request_mode` MUST ALWAYS REJECT any override** (`override_type != ""` or `torque_off == true`), even if invoked from localhost or the same node. There is **no** `is_master` boolean on `RequestMode.srv`.
2. **All overrides MUST enter via a Bearer-token-authenticated HTTP endpoint**: `POST /api/safety/override` on `trackmate_api` (`:8090`, master token only from `/home/ubuntu/.trackmate_api_token`). Missing/invalid tokens return `401`; guest tokens or unconfigured auth fail closed with `403`.
3. `trackmate_api` forwards verified override requests to `safety_supervisor` **ONLY** via:
   - an in-process Python call (`handle_authenticated_override(...)`), or
   - a local **Unix domain socket** at `/home/ubuntu/.trackmate_state/safety_override.sock` (**never** TCP, **never** LAN, **never** ROS DDS).

### 3.1 Unix Domain Socket & Bind-Mount Permissions (v2.3)

- State directory: `/home/ubuntu/.trackmate_state` (bind-mounted from the Pi 5 host), directory mode **`0700`**, owned by container `ubuntu` UID/GID.
- Socket file: `/home/ubuntu/.trackmate_state/safety_override.sock`, **`chmod 0600`** applied immediately after `bind()`.
- Startup persistence & permission check: `safety_supervisor` verifies that the state directory exists, is writable by the current UID, and resides on a persistent host mount (checking `/proc/mounts` for non-persistent `overlay`/`tmpfs`/`ramfs`); if missing, non-persistent, or unwritable, it logs a clear `WARN`/`ERROR`.
- **Stale socket recovery & live-collision protection (v2.3)**:
  - Before `bind()`, if the socket path already exists, the supervisor attempts a **non-blocking `connect()`**.
  - If `connect()` is refused (`ECONNREFUSED` / `ENOENT`) → stale socket from an unclean crash → `unlink()` and proceed with `bind()`.
  - If `connect()` succeeds → another live supervisor is already running → raise/exit cleanly without overwriting the active socket.
  - On `SIGTERM` / clean shutdown → `unlink()` the socket cleanly.

---

## 4. Humble ↔ Jazzy Cross-Distro Wire Contract & Anti-Replay

All messages in `src/trackmate_safety_msgs` use **flat primitive fields only** (no `builtin_interfaces/Time`, no nested `Header`) for guaranteed CDR compatibility across ROS 2 Humble (Pi 5) and ROS 2 Jazzy (Jetson).

### 4.1 Lease QoS & Timing

- Topic: `/trackmate/safety_lease` (`trackmate_safety_msgs/msg/SafetyLease`)
- QoS: **Best-Effort**, **Volatile**, **Keep Last (depth=1)**
- Rate: **10 Hz** (`100 ms` period)
- TTL: **`300 ms`** (`lease_ttl_ms = 300`)

### 4.2 NTP Wall-Clock Jump Immunity

- Wall-clock timestamps (`time.time()` / ROS wall time) are **NEVER** compared across hosts.
- Every lease carries:
  - `boot_id`: UUIDv4 generated once per supervisor boot.
  - `seq`: strictly monotonically increasing `uint64` counter (starts at `1`).
  - `mono_ns`: supervisor's local `CLOCK_MONOTONIC` nanoseconds (informational/diagnostic only).
- **Jetson arm node anti-replay & timeout**:
  - Tracks `(active_boot_id, last_seq)`. On a new `boot_id`, resets `last_seq = 0` and accepts `seq >= 1`. Within the same `boot_id`, any packet with `seq <= last_seq` is **rejected as replay/out-of-order**.
  - Measures lease freshness strictly using **Jetson's own local `CLOCK_MONOTONIC` arrival delta** (`now_mono - last_valid_arrival_mono > 300 ms` → lease expired → transition arm to `HOLD`). An NTP wall-clock jump on either host has zero effect.

---

## 5. Interlock Guard Rules

### 5.1 STOWED & Gripper-Empty Guard

An arm reports `STATE_STOWED` **only** when:
- All 6 joints satisfy `|joint_positions[i] - stow_joint_targets[i]| <= stow_joint_tol_rad` (default `0.08 rad` around `[0.0]*6`), **AND**
- `gripper_empty == true`.

The Pi 5 supervisor independently re-verifies joint tolerances and `gripper_empty == true` from `/trackmate/arm_status` before granting `DRIVE`.

### 5.2 Chassis Velocity Settle Guard

Transitioning into `MANIPULATE` requires observed chassis linear and angular velocity to be `0.0` (within deadband `1e-3`) continuously for **`>= 500 ms`** (`CLOCK_MONOTONIC`).

### 5.3 Jetson Loss (`arm_state == UNKNOWN`) & `DRIVE` Override

- If `/trackmate/arm_status` stops arriving for **`> 500 ms`** (Pi 5 local `CLOCK_MONOTONIC`), `arm_state` becomes `STATE_UNKNOWN`.
- Entering `DRIVE` while `arm_state == STATE_UNKNOWN` is **blocked by default**.
- It is allowed **ONLY** if **both**:
  1. `last_known_arm_state == STATE_STOWED` (if the arm was `MOVING`, `HOLD`, `FAULT`, or never seen stowed → **always blocked**), **AND**
  2. An authenticated master override `override_type="drive_with_unknown_arm"` arrives via `POST /api/safety/override` (Unix socket / in-process).

### 5.4 `ESTOP` Arm Behavior

- Default on `ESTOP`: arm enters **`HOLD`** (position hold so a raised arm does not collapse onto the chassis or a person).
- Arm enters **`TORQUE_OFF`** **ONLY** on:
  - Hardware fault: `FAULT_OVER_CURRENT` (`1`), `FAULT_THERMAL` (`2`), or `FAULT_GRIPPER_OVERLOAD` (`3`), **OR**
  - Authenticated master override `override_type="estop_torque_off"` with `torque_off=true` via the authenticated override path (`SafetyLease.estop_torque_off = true`).

### 5.5 Battery & Charging Guard (`8200 mV` Float-Rail Compatible)

- When `charging == true` (including `charging_detector.py` `>= 8200 mV` float-rail lock without active `/api/unplug` override):
  - **`DRIVE`**: **always blocked** (no override permitted).
  - **`MANIPULATE`**: **blocked by default**, **EXCEPT** when authenticated master override `override_type="bench_arm_on_charger"` arrives via the authenticated override path (for tethered bench testing; recorded in audit JSONL).

### 5.6 `trackmate-show` Interlock Guard

- `lights_only` shows: allowed in **`IDLE`** and **`MANIPULATE`** (never requires `DRIVE`; blocked in `ESTOP`).
- `chassis_motion` shows (`--dance`): requires mode **`DRIVE`** with arm **`STOWED`** + `gripper_empty == true` (strictly blocked in `IDLE`, `MANIPULATE`, and `ESTOP`).

---

## 6. Immutable JSONL Audit Log

- Default path: `/home/ubuntu/.trackmate_state/safety_audit.jsonl` (configurable via `audit_log_path`).
- Every mode transition, rejected override attempt, authenticated override, E-STOP, lease fault, and startup persistence warning appends one single-line JSON record (`ts_utc`, `mono_ns`, `boot_id`, `seq`, `event`, `source`, `requested_mode`, `active_mode`, `accepted`, `override_type`, `override_reason`, `arm_state`, `reason`).

---

## 7. Launch Integration Gate (v2.3)

`safety_supervisor` is **disabled by default** in `src/slam/launch/house_nav.launch.py`, gated behind:

```bash
enable_safety_supervisor:=false
```

It will only be flipped to `true` after live Pi 5 ↔ Jetson mock-arm soak tests pass end-to-end.
