---
trigger: glob
globs: "**/*.parm, **/*.param, **/*.params, **/*.px4params, **/px4*.cmake, **/uorb/**/*.msg, **/mavlink/**/*.xml, **/*.urdf, **/*.xacro, **/*.sdf, **/*.sdf.jinja, **/*.world, **/*.plan, **/*.waypoints"
description: Coordinate-frame, SITL, and pre-arm safety guardrails for UAV firmware and simulation files.
---

- Explicitly state coordinate frames (`NED/FRD` right-handed for PX4/ArduPilot/MAVLink vs `ENU/FLU` for ROS 2/Gazebo), quaternion order (`w,x,y,z` vs `x,y,z,w`), and airspeed convention (`EAS/CAS` for autopilot speed params) whenever editing transforms, URDF/SDF models, or parameter files.
- Validate flight modes, offboard timeouts, and failsafes (`RC loss`, `GCS/offboard loss`, `low battery`, `geofence`) in SITL before hardware testing.
- Never silently disable pre-arm or safety checks (`ARMING_CHECK != 1` or `CBRK_* != 0`). **Explicit human confirmation** is required before any bypass or bench-arming override; `# PROPS-OFF` comments are documentary metadata only and do not bypass `safety_hook.py`. Always include **props-OFF** warnings and instructions to re-enable checks before flight.
