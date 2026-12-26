# Coordinate Frames, Quaternions & PX4/ArduPilot Failsafe Reference

## 1. Standard Coordinate Frames

| System | Local World Frame | Body Frame | Quaternion Order | Yaw Sign (`+`) |
| --- | --- | --- | --- | --- |
| **PX4 / ArduPilot / MAVLink** | **NED** (`+X` North, `+Y` East, `+Z` Down) | **FRD** (`+X` Forward, `+Y` Right, `+Z` Down) | `(w, x, y, z)` | Clockwise from above (North toward East) |
| **ROS 2 / Gazebo / RViz** | **ENU** (`+X` East, `+Y` North, `+Z` Up) | **FLU** (`+X` Forward, `+Y` Left, `+Z` Up) | `(x, y, z, w)` | Counter-clockwise from above (East toward North) |

### Vector Transform Formulas
- **World (`NED <-> ENU`)**: Swap `X` and `Y`, negate `Z`:
  - `x_enu = y_ned`, `y_enu = x_ned`, `z_enu = -z_ned`
  - `x_ned = y_enu`, `y_ned = x_enu`, `z_ned = -z_enu`
- **Body (`FRD <-> FLU`)**: Keep `X`, negate `Y` and `Z`:
  - `x_flu = x_frd`, `y_flu = -y_frd`, `z_flu = -z_frd`
  - `x_frd = x_flu`, `y_frd = -y_flu`, `z_frd = -z_flu`

Use [scripts/frame_transform.py](../scripts/frame_transform.py) to convert vectors, quaternions, and compute motor/blade-pass notch harmonics reliably.

## 2. Critical PX4 vs ArduPilot Parameter Map (Verify Against Exact Firmware Version)

| Safety / Tuning Area | PX4 (`px4_fmu`) | ArduPilot (`ArduCopter`) | Engineering Notes |
| --- | --- | --- | --- |
| **Board Rotation** | `SENS_BOARD_ROT` | `AHRS_ORIENTATION` | Must match physical arrow vs airframe `+X` forward (`FRD`). |
| **RC Loss Failsafe** | `NAV_RCL_ACT`, `COM_RC_LOSS_T` | `FS_THR_ENABLE`, `FS_THR_VALUE` | Verify RTL/Land/Hold behavior in SITL with RC disabled. |
| **Data Link / GCS Failsafe** | `NAV_DLL_ACT`, `COM_DL_LOSS_T` | `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT` | Enable for BVLOS/autonomous flights. |
| **Offboard / Companion Loss** | `COM_OBL_ACT` (no RC), `COM_OBL_RC_ACT` (with RC), `COM_OF_LOSS_T` | `FS_GCS_ENABLE` / Lua watchdog | Companion must stream heartbeat/setpoints at `>= 2 Hz` (`20-50 Hz` typical). |
| **Low Battery Failsafe** | `BAT1_N_CELLS`, `BAT_LOW_THR`, `BAT_CRIT_THR`, `COM_LOW_BAT_ACT` | `BATT_FS_LOW_ACT`, `BATT_FS_CRT_ACT`, `BATT_LOW_VOLT`, `BATT_CRT_VOLT`, `BATT_LOW_MAH` | Set based on **usable** capacity and cell sag under load (`FS_BATT_ENABLE` was removed in ArduCopter 4.x). |
| **Geofence** | `GF_ACTION`, `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST` | `FENCE_ENABLE`, `FENCE_TYPE`, `FENCE_ALT_MAX`, `FENCE_RADIUS` | Always keep hard altitude/radius fence active in test ranges. |
| **Harmonic Notch Filter** | `IMU_GYRO_NF0_FRQ`, `IMU_GYRO_NF0_BW`, `IMU_GYRO_DNF_*`, `IMU_GYRO_DNF_EN` | `INS_HNTCH_ENABLE`, `INS_HNTCH_MODE`, `INS_HNTCH_FREQ`, `INS_HNTCH_HMNCS`, `INS_HNTCH_REF` | Configure from FFT of hover log or bidirectional DShot RPM telemetry (`INS_HNTCH_REF=1.0` in `MODE=3`). |
| **Pre-arm / Safety Checks** | `CBRK_*` (circuit breakers — keep `0` for flight!) | `ARMING_CHECK` (`1` = all enabled) | Never fly with pre-arm checks disabled; restore immediately after bench tests. |
