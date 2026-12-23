# PiPER X Local Workstation

> **Local-only Windows 11 robotics workstation** for the AgileX **PiPER X** 6-DOF arm (100 mm AGX parallel gripper) and wrist-mounted **Orbbec DaBai DC1** RGB-D/IR camera.  
> Zero cloud telemetry · Zero external pip dependencies at runtime · Strict hardware safety interlocks.

---

## Key Capabilities

- **Safety-First Arm Control**:
  - Automatic tabletop-safe multi-stage homing on connect (optional) and soft-landing MIT torque fade on disconnect, preserving exact last pose in 3D view.
  - Explicit bounded joint sliders, numeric target entry, step jogging, gripper control, and wait-for-arrival motion locking.
  - 6-DOF Cartesian (`TCP` / `Flange`) control with damped Levenberg-Marquardt IK, geodesic orientation error, wrist-flip prevention, and live translucent 3D ghost preview.
  - Built-in safe demo trajectories (Wave, TCP-stabilized Chicken-Head, Vision Scan, Pick-Place Rehearsal, 6-Axis Sweep) + teachable bookmarks with per-step width/speed/dwell/loops and 3D ghost rehearsal.
  - Global `Space` E-stop / `Esc` cancel shortcuts + interactive terminal safe shutdown (`q` park & exit, `d` direct disconnect, `e` E-stop, `Ctrl+C` staged abort).
- **Real-CAD 3D Digital Twin (Three.js)**:
  - Official AgileX `agx_arm_urdf` meshes compiled to compact 4-byte-aligned `PMH1` binaries (`app/web/meshes/piper_x/*.bin`) with real URDF kinematics, Light/Dark studio lighting, wrist DaBai FOV frustum, base-frame target marker, and live colored 3D point cloud overlay.
- **Multi-Stream Orbbec DaBai RGB-D / IR Vision & Eye-in-Hand Linking**:
  - Pure-stdlib `ctypes` wrapper for `OrbbecSDK v1.10.37` (`RGB`, `Depth`, `IR`, hardware/software D2C alignment, stale-FPS decay).
  - Windows 11 Snap Layout SVG view switcher dynamically adapting to selected streams.
  - Click-to-lock stationary 3D world targets (`Eye-in-Hand` frozen at observation pose `qObs`), 1-point fingertip touch calibration (`app/hand_eye.json`), and automatic multi-stage vision approach / 4-step pick planner.
- **Synchronized Dataset Recording & Point Cloud Export**:
  - Pure-stdlib lossless 16-bit depth PNG (mm), 8/16-bit IR PNG, RGB frames, `frames.jsonl` kinematics logs, ASCII PLY point clouds, and authenticated one-click ZIP archive export under `datasets/`.

---

## Project Architecture

The codebase follows a strict, acyclic 4-layer backend architecture paired with zero-build browser ES modules:

```text
PiPER-X/
├── Start.cmd                      # Windows portable launcher
├── build.py                       # Portable Windows x64 archive builder
├── pyproject.toml                 # Project metadata, Ruff & MyPy rules
├── docs/
│   └── ARCHITECTURE.md            # Layered DAG, coordinate frames, API & safety design
├── app/
│   ├── main.py                    # Thin CLI entrypoint & signal wiring
│   ├── core/                      # Layer 1: Domain foundation (zero upward imports)
│   │   ├── config.py              # Paths, MDH, arm profiles, thresholds, atomic JSON I/O
│   │   ├── errors.py              # StationError -> Refused / DepthError / RecorderError
│   │   ├── logging_setup.py       # Structured stdlib logging
│   │   ├── kinematics.py          # Single-source PiPER X FK & damped-LM / multi-seed IK
│   │   └── safety.py              # Tabletop clearance (fk_min_z / segment_min_z) & safe home planner
│   ├── hardware/                  # Layer 2: Device adapters
│   │   ├── arm_driver.py          # pyAgxArm CAN driver & USB-CAN discovery
│   │   ├── orbbec_sdk.py          # OrbbecSDK v1 ctypes C-API structs & bindings
│   │   └── depth_camera.py        # Threaded RGB-D/IR streaming & depth measurement
│   ├── services/                  # Layer 3: Application services
│   │   ├── controller.py          # Safety-interlocked motion state machine
│   │   ├── demos.py               # Built-in safe choreography trajectories
│   │   ├── hand_eye.py            # Eye-in-Hand extrinsics, touch calibration & vision planner
│   │   └── recorder.py            # Synchronized RGB-D/IR + kinematics recorder & PNG/PLY encoders
│   ├── server/                    # Layer 4: Transport & terminal UI
│   │   ├── http_handler.py        # Hardened loopback HTTP handler (CSP, session, traversal guards)
│   │   ├── station.py             # Declarative RPC action router & safe_shutdown lifecycle
│   │   └── console.py             # Interactive terminal control loop
│   ├── arm.py / demos.py / ...    # Thin backward-compatible facade re-exports
│   └── web/                       # Windows 11 Fluent UI (zero-build ES modules)
│       ├── index.html / style.css
│       ├── ui.js                  # Main workstation orchestrator
│       ├── scene.js               # Real-CAD Three.js 3D viewport
│       ├── vision.js              # Multi-stream renderer, Snap Layouts & point cloud builder
│       ├── js/                    # Cohesive frontend ES modules
│       │   ├── api.js             # Session bootstrap & authenticated fetch client
│       │   ├── icons.js           # Fluent SVG icon registry
│       │   ├── kinematics.js      # Single-source JS PiPER X MDH FK & camToBase
│       │   ├── vision_link.js     # Locked world target, calibration & vision planning UI
│       │   └── dataset.js         # Point cloud projection & dataset recorder UI
│       └── meshes/piper_x/*.bin   # Official PiPER X CAD meshes (PMH1 binary)
└── tests/
    ├── test_station.py            # Offline end-to-end safety, CAN SDK, depth & HTTP tests
    ├── test_architecture.py       # Layer DAG, facade parity, security & cross-lang MDH tests
    └── test_web_modules.mjs       # Native Node.js ES module unit tests
```

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the complete architectural specification.

---

## Quick Start (Windows 10/11 x64)

1. Provision the portable `runtime/` folder (embeddable Python 3.13 + `pyAgxArm` + `agx_cando` + `OrbbecSDK v1.10.37` DLLs in `runtime/orbbec/bin/x64/`, with `<FileLogLevel>2</FileLogLevel>` in `OrbbecSDKConfig_v1.0.xml`).
2. Launch the workstation:
   ```cmd
   Start.cmd
   ```
3. The browser opens automatically to `http://127.0.0.1:<port>/#<session-secret>`. Keep the console window open for terminal safety commands (`q`, `d`, `e`, `s`, `h`).

---

## Testing & Verification

All tests run completely **offline** without opening any physical CAN or USB camera device.

```powershell
# Python backend & architecture tests
runtime\python.exe -X utf8 -m unittest discover -s tests -v

# Frontend JS syntax checks & unit tests (Node.js >= 20)
node --check app\web\ui.js
node --check app\web\scene.js
node --check app\web\vision.js
node --test tests\test_web_modules.mjs
```

---

## Third-Party Licenses

- **Three.js r164** (MIT): `app/web/three.LICENSE`
- **AgileX `agx_arm_urdf` CAD Meshes** (MIT): `app/web/meshes/agx_arm_urdf.LICENSE`
- **pyAgxArm / python-can-agx-cando / OrbbecSDK v1**: provisioned in `runtime/` (excluded from Git).
