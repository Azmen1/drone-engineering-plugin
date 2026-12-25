---
trigger: glob
globs: "**/*.parm, **/*.param, **/*.params, **/*.px4params, **/px4*.cmake, **/uorb/**/*.msg, **/mavlink/**/*.xml, **/*.urdf, **/*.xacro, **/*.sdf, **/*.world"
description: Coordinate-frame, SITL, and pre-arm safety guardrails for UAV firmware and simulation files.
---

- Explicitly state coordinate frames (`NED/FRD` for PX4/ArduPilot/MAVLink vs `ENU/FLU` for ROS 2/Gazebo) and quaternion order (`w,x,y,z` vs `x,y,z,w`) whenever editing transforms, URDF/SDF models, or parameter files.
- Validate flight modes, offboard timeouts, and failsafes (`RC loss`, `GCS/offboard loss`, `low battery`, `geofence`) in SITL before hardware testing.
- Never silently disable pre-arm or safety checks (`ARMING_CHECK`, `CBRK_*`); if temporarily bypassed for bench testing, add explicit **props-OFF** warnings and instructions to re-enable before flight.
