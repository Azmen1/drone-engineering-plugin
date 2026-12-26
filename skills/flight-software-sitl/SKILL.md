---
name: flight-software-sitl
description: >-
  Simulation-first flight software verification, PID/EKF tuning, ROS 2/MAVLink
  integration, and pre-flight safety workflow for PX4, ArduPilot, and custom
  UAV firmware. Use when configuring SITL/Gazebo, converting coordinate frames,
  tuning controllers, or preparing bench/flight tests (use flight-log-analysis
  for post-flight ULog/DataFlash/CSV diagnosis).
---

# UAV Flight Software, SITL & Pre-Flight Safety Workflow

Use this structured workflow when developing, tuning, or validating flight firmware, ROS 2 autonomy nodes, or MAVLink/offboard behaviors. Use [scripts/frame_transform.py](scripts/frame_transform.py) (`vec`, `quat`, `euler`, `board-rot`, `lla`, `notch`) for deterministic coordinate/quaternion/Euler/WGS84-LLA conversions, `SENS_BOARD_ROT`/`AHRS_ORIENTATION` enum lookups, and harmonic notch frequency/parameter calculation (`INS_HNTCH_*`, `IMU_GYRO_NF0_*`), use [scripts/uav_export.py](scripts/uav_export.py) to export `uav_physics_sim.py` JSON specifications (or presets `quad`/`hex`/`coax`) directly to Gazebo Harmonic `.sdf`, ROS 2 `.urdf`, PX4 `CA_ROTOR*` (`.px4params`), and ArduCopter `.parm` files, and consult [references/frames-and-failsafes.md](references/frames-and-failsafes.md) for NED/FRD vs ENU/FLU mappings and PX4/ArduPilot safety parameters.

## 1. Frame & Interface Sanity Check

Before writing or reviewing control/navigation code, verify and state explicitly:
- **Coordinate frames**:
  - Flight controllers (PX4 / ArduPilot / MAVLink): `FRD` (body: Forward-Right-Down) and `NED` (local: North-East-Down).
  - ROS 2 / Gazebo: `FLU` (body: Forward-Left-Up) and `ENU` (local: East-North-Up).
- **Quaternion order & units**: Confirm `(w, x, y, z)` vs `(x, y, z, w)`, radians vs degrees, `m/s`, and timestamp synchronization (monotonic clock / XRCE-DDS time sync).
- **ROS 2 QoS**: Match `BEST_EFFORT` + `VOLATILE` for PX4 uXRCE-DDS sensor/state topics and verify heartbeat/setpoint publish rate (`>= 2 Hz` minimum for PX4 offboard, typically `20-50 Hz`).

## 2. Simulation-First Verification (SITL + Gazebo)

Never test untested autonomy or flight-mode logic directly on real hardware:
1. **Model & parameter export**: Run [scripts/uav_export.py](scripts/uav_export.py) (`--config <json|->` or `--preset quad|hex|coax`, `--format sdf|urdf|px4|parm|all`, `--out-dir <dir>`, optional `--force` to overwrite regular files — symlinks are always refused) to generate consistent `FLU m` Gazebo Harmonic `.sdf`/`.urdf`, `FRD m` PX4 `CA_ROTOR0..11` (max 12 rotors, `.px4params` with per-cell `BAT1_V_*`), and ArduPilot `.parm` (linearized `MOT_THST_HOVER = mean(T_i)/T_max_local`, `ARMING_CHECK 1`, canonical `AP_MotorsMatrix` `SERVO1..SERVOn` map). By default it exports commented near-hover `motorConstant`/`momentConstant` plus conservative forward-flight `rotorDragCoefficient`/`rollingMomentCoefficient`; pass `--hover-only` to zero the drag/rolling coefficients or override any constant explicitly via CLI. Verify CW/CCW turning directions and `CA_ROTOR*_KM` signs match the airframe mixer before spinning motors.
2. **Nominal mission test**: Run takeoff, hover, waypoint/offboard trajectory, and landing in PX4 SITL or ArduPilot SITL with Gazebo.
3. **Fault injection tests**: Explicitly verify behavior under:
   - Offboard/companion heartbeat loss (timeout fallback to Hold/Loiter/RTL).
   - RC link loss and GCS link loss.
   - Low-battery warning and critical-battery RTL/Land thresholds.
   - Geofence breach (horizontal + altitude ceiling).
   - Sensor degradation (GNSS loss, compass disturbance, EKF innovation spike).
4. **Log inspection**: Delegate post-flight log analysis (`.ulg`, `.bin`, or CSV) to the `flight-log-analysis` skill (`log_analyzer.py` + `binary_log_decoders.py`) to check tracking error, `VIBE`/clipping, FFT gyro harmonics, actuator saturation, `pack_ir`, and EKF innovation ratios.

## 3. Vibration, Filtering & PID/EKF Tuning Sequence

Follow strict ordering—never tune PIDs on top of noisy raw gyro data:
1. **Mechanical check first**: Ensure balanced props, tight motor bolts, and proper FC mounting.
2. **Gyro FFT & notch filtering**: Inspect pre- and post-filter gyro spectra; configure dynamic/RPM harmonic notch filters (bidirectional DShot/ESC telemetry when available) before increasing D-gain.
3. **Rate loop first (`P`, `D`, `I`, feedforward)**: Tune roll/pitch/yaw rate tracking on step responses; watch motor temperatures and D-term noise.
4. **Attitude & position loops**: Tune outer loops only after clean rate tracking.
5. **EKF checks**: Verify IMU/baro/mag/GNSS/optical-flow innovations remain well inside test-ratio limits (`< 0.5` nominal).

## 4. Bench & Pre-Flight Safety Gate

Always enforce this staged gate before real flight:
- **Stage A — Bench Test (PROPELLERS REMOVED)**:
  - Verify board orientation (roll right -> positive roll, pitch up -> positive pitch, yaw CW -> positive yaw in NED/FRD).
  - Verify RC channel mapping, stick directions, arm/disarm switch, and kill/emergency-stop switch.
  - Verify motor order and spin direction against the exact frame mixer diagram.
  - Verify battery voltage/current telemetry against a calibrated multimeter.
- **Stage B — Controlled First Hover**:
  - Confirm all pre-arm checks are re-enabled (`ARMING_CHECK 1`, all `CBRK_* 0`). Any temporary bench override (`ARMING_CHECK != 1` or `CBRK_* != 0`) requires **explicit human confirmation** (`# PROPS-OFF` comments are documentary only and do not bypass `safety_hook.py`).
  - Test manual/stabilized mode before altitude/position hold, and position hold before autonomous/offboard modes.
  - Confirm immediate manual override works at any moment.

## 5. Output Format

Provide:
1. Exact commands, parameter diffs, or code changes with units and frames clearly documented.
2. Specific SITL test cases and pass/fail criteria.
3. Explicit **Props-OFF Bench Checklist** and **Failsafe Verification** steps.
