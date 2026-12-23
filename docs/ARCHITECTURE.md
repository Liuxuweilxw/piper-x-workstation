# System Architecture Specification

This document defines the architectural boundaries, invariants, coordinate conventions, safety interlocks, and API contracts for the **PiPER X Local Workstation**.

---

## 1. Architectural Principles

1. **Strict Acyclic Layering (4-Layer DAG)**:
   - `core` → pure stdlib domain math, config, errors, logging, safety geometry. **Zero** imports from `hardware`, `services`, or `server`.
   - `hardware` → device drivers (`pyAgxArm` CAN, `OrbbecSDK` ctypes). May import `core` only.
   - `services` → stateful workflows (`Controller`, `DatasetRecorder`, `hand_eye`, `demos`). May import `core` and `hardware`.
   - `server` → HTTP transport, RPC routing, graceful shutdown, terminal console. Composes `core`, `hardware`, and `services`.
   - Enforced automatically by `tests/test_architecture.py` via AST import inspection.
2. **Single Source of Truth**:
   - Python MDH kinematics live exclusively in `app/core/config.py` + `app/core/kinematics.py`.
   - Frontend MDH kinematics live exclusively in `app/web/js/kinematics.js` (shared by `scene.js` and `vision_link.js`).
   - Cross-language parity between Python and JavaScript MDH tables is verified by unit tests.
3. **Zero-Dependency Portability**:
   - Application code uses Python 3.13 stdlib + browser native ES modules (no npm bundler, no external web CDN, no cloud calls).
4. **Atomic Persistence**:
   - Configuration (`app/hand_eye.json`) and recording metadata (`datasets/<session>/meta.json`) are written atomically via temp-file + `fsync` + `os.replace`.

---

## 2. Backend Layer Diagram

```mermaid
flowchart TD
    MAIN["app/main.py<br/>CLI & Signal Bootstrap"]
    SRV["app/server/<br/>station.py · http_handler.py · console.py"]
    SVC["app/services/<br/>controller.py · hand_eye.py · recorder.py · demos.py"]
    HW["app/hardware/<br/>arm_driver.py · depth_camera.py · orbbec_sdk.py"]
    CORE["app/core/<br/>config.py · errors.py · kinematics.py · safety.py · logging_setup.py"]

    MAIN --> SRV
    MAIN --> CORE
    SRV --> SVC
    SRV --> HW
    SRV --> CORE
    SVC --> HW
    SVC --> CORE
    HW --> CORE
```

Backward-compatible top-level facades (`app/arm.py`, `app/demos.py`, `app/depth.py`, `app/hand_eye.py`, `app/recorder.py`) re-export public symbols so legacy scripts remain functional without importing internal paths.

---

## 3. Coordinate Frame & Kinematics Conventions

- **Base Frame (`base_link`)**: `+X` forward, `+Y` left, `+Z` up (origin at base mounting plate, tabletop `Z ≈ 0 mm`).
- **Flange Frame (`link6` at zero pose `q = [0,0,0,0,0,0]`)**:
  - `+X6 = [0, -1, 0]` (right)
  - `+Y6 = [+0.087, 0, -0.996]` (down)
  - `+Z6 = [+0.996, 0, +0.087]` (forward along gripper axis)
- **TCP Offset**: `GRIPPER_TIP_LEN = 135 mm` along `+Z6`.
- **Eye-in-Hand Camera Optical Frame (`+X` right, `+Y` down, `+Z` forward)**:
  - Default mount `T_flange_cam`: `x = 0 mm, y = -65 mm, z = +35 mm, rx = -15°, ry = 0°, rz = 0°`.
  - Stationary visual target locking computes `p_base = T_base_flange(q_obs) · T_flange_cam · p_cam` **once** at click time using frozen observation angles `q_obs`, preventing target drift when the wrist camera moves.
- **Inverse Kinematics**:
  - Damped-least-squares Levenberg-Marquardt (`solve_pose_ik`) using exact geodesic rotation angle `acos((tr(R^T R_des) - 1) / 2)`.
  - Multi-seed solver (`solve_pose_ik_best`) evaluates 5 joint seeds + parallel-jaw symmetric `rz` / `rz + 180°` orientations, strongly favoring minimal wrist twist (`J5/J6 ≈ 0`) and falling back to gently tilted downward pitches (`180° → -165° → -150° → -135°`) when constrained by `J4 = ±89°`.

---

## 4. Safety Interlocks & Security Boundaries

### Motion Safety
- **Fresh Telemetry Gate**: Every CAN feedback frame (`joint_12/34/56`, `arm_status`, 6x `driver_states`) must arrive within `[-0.03s, +0.35s]`; stale or missing frames lock the controller immediately.
- **Mandatory Safe Homing**: Real hardware starts locked and unhomed; homing closes the gripper first, plans a multi-stage tabletop-safe trajectory (`plan_safe_home`), and verifies arrival before unlocking.
- **Tabletop Clearance Guard**: Joint moves, Cartesian moves, vision plans, and bookmark sequences validate `segment_min_z` across both linear and equal-speed joint interpolations.
- **Optimistic Concurrency & Single-Use Tickets**:
  - Mutating arm RPCs require matching `rev` and a single-use `ticket` (TTL `1.5 s`), preventing replay or stale-state commands.
  - Emergency commands (`stop`, `lock`, `cancel`) bypass ticket checks for immediate intervention.
- **Graceful Shutdown (`Station.safe_shutdown`)**:
  1. Sets `shutting_down = True` (restricting RPCs to `SHUTDOWN_ALLOWED`).
  2. Flushes any active dataset episode.
  3. Stops Orbbec SDK camera pipelines immediately.
  4. Parks real hardware via safe home + slow `PARK_POSE` wrist soft-landing + MIT torque fade + disable + CAN close (second `Ctrl+C` triggers immediate E-stop abort).

### Local HTTP Security
- Binds strictly to loopback `127.0.0.1:<ephemeral-port>`.
- Ephemeral URL-safe session token delivered via URL fragment (`#<secret>`), moved to `sessionStorage`, and scrubbed from the address bar.
- Every `POST /api` and authenticated binary `GET` enforces `Host`, `Origin` (for POST), and `X-Session`.
- Response headers enforce `Cache-Control: no-store`, `X-Content-Type-Options: nosniff`, `X-Frame-Options: DENY`, `Referrer-Policy: no-referrer`, and strict `Content-Security-Policy`.
- Static asset handlers (`/meshes/`, `/js/`, `/datasets/*.zip`) validate canonical resolved paths with `Path.is_relative_to()` and reject `\`, `\x00`, and `..`.

---

## 5. Runtime Provisioning Note (OrbbecSDK)

When deploying `runtime/orbbec/bin/x64/OrbbecSDKConfig_v1.0.xml`, keep `<FileLogLevel>2</FileLogLevel>` (Warning+) instead of `0` (Debug) to prevent multi-megabyte log growth (`Log/OrbbecSDK.log.txt`) during long streaming sessions.
