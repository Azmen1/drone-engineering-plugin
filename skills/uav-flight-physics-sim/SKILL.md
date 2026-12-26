---
name: uav-flight-physics-sim
description: >-
  UAV flight-physics, aerodynamics, CG/payload trim, rotor-rotor and coaxial
  wake interference, motor thrust/torque/voltage-sag, motor-out redundancy, and
  6-DOF gust simulation workflow. Use when testing or simulating center of
  mass, air resistance (drag), propeller wake interference, thrust, motor
  torque, payload limits, or wind-gust stability.
---

# UAV Flight Physics, Aerodynamics & Wake Interference Simulation

Use [scripts/uav_physics_sim.py](scripts/uav_physics_sim.py) to run deterministic static trim, payload/CG sweeps, forward-flight aerodynamic polars, rotor-wake interference checks, motor-out feasibility tests, and 6-DOF rigid-body gust simulations using Python 3 standard library only.

Consult [references/aero-wake-models.md](references/aero-wake-models.md) for the exact equations, FRD sign conventions, motor/battery models, and validity boundaries (when to escalate to Gazebo SITL, BEM/QPROP, or CFD).

## 1. Choose or Export a Vehicle Configuration

Generate a baseline preset (`quad`, `hex`, or `coax`) or pass your own custom JSON file:

```bash
python3 -B scripts/uav_physics_sim.py example --preset quad > my_uav.json
```

Verify key geometry and propulsion inputs:
- **Components (`components`)**: Each item has `name`, `mass_g`, and FRD coordinates `(x_mm, y_mm, z_mm)` (`+X` forward, `+Y` right, `+Z` down).
- **Rotors (`rotors`)**: Each rotor has `id`, position `(x_mm, y_mm, z_mm)`, `spin` (`1` = CCW viewed from above producing `+Mz` yaw reaction, `-1` = CW producing `-Mz`), and `enabled` (`true`/`false`).
- **Propeller & Motor**: `diameter_in`, `pitch_in`, `blades`, `solidity`, `cd0`, `kappa_ind`, `max_thrust_g`, `max_rpm`, motor `kv`, winding resistance `r_ohm`, no-load current `i0_a`, and ESC/battery specs (`cells_s`, `pack_ir_ohm`).
- **Airframe Drag**: Parasitic `cd_area_top_m2`, `cd_area_side_m2`, `cd_area_front_m2`, plus payload frontal/top area and arm blockage factor.

## 2. Run the 4 Simulation Modes

1. **Static Trim, CG Balance, Wake Interference & Motor Torque (`trim`)**:
   ```bash
   python3 -B scripts/uav_physics_sim.py trim --preset quad --payload-g 350 --payload-x-mm 60 --wind-ms 8
   ```
   - Checks 3D CG offset, induced-power wake penalties (`kappa_wake` for tip-to-tip clearance, coaxial slipstream, skewed forward wake, and arm blockage), per-rotor thrust/RPM/torque (`N·m`), motor current, terminal voltage vs battery sag at nominal and low SoC, and motor-out survivability (`--fail-rotor <id>`).

2. **Payload & CG Envelope Sweep (`payload-sweep`)**:
   ```bash
   python3 -B scripts/uav_physics_sim.py payload-sweep --preset quad --max-payload-g 1200 --steps 8
   ```
   - Identifies `max_safe_payload_g` before hitting thrust, motor-torque, voltage-saturation, or ESC/battery limits.

3. **Forward Airspeed & Aerodynamic Drag Polar (`speed-sweep`)**:
   ```bash
   python3 -B scripts/uav_physics_sim.py speed-sweep --preset quad --max-speed-ms 24 --step-ms 2
   ```
   - Computes fuselage/payload drag (`N`), required forward pitch tilt (`deg`), Glauert induced power + skewed-wake penalty, best-endurance speed (`V_be`), best-range speed (`V_br`), and maximum feasible groundspeed (`V_max`) across headwind (`V_gnd` vs `V_air`).

4. **6-DOF Rigid-Body Time-Domain Gust / Payload-Drop Sim (`sim`)**:
   ```bash
   python3 -B scripts/uav_physics_sim.py sim --preset quad --duration-s 8 --gust-ms 6 --gust-start-s 2 --gust-duration-s 2
   ```
   - Integrates 6-DOF FRD/NED rigid-body dynamics (RK4) with first-order motor lag, CG-offset moments, quadratic body drag (updated dynamically on payload drop), cascaded PID stabilization with anti-windup integral trim, and instantaneous torque/current/voltage-sag tracking. Supports `--wind-ms`, `--altitude-m`, `--payload-g`, `--payload-x-mm`, `--payload-y-mm`, `--fail-rotor`, and optional `--csv` trace export.

## 3. Interpret Results & Escalation Gates

- **Tight tip clearance (`s/D < 0.15`) or coaxial overlap**: Expect measurable induced power loss (`kappa_wake > 1.05`) and acoustic/structural vibration—increase arm wheelbase or validate on a thrust stand.
- **Asymmetric CG (`xy_offset > 3%` wheelbase)**: Front/rear or left/right motors saturate early in wind gusts and lose yaw authority; shift battery/payload or verify via `sim --gust-ms`.
- **Voltage saturation at low SoC**: Even if static TWR > 2.0 at nominal voltage, check `min_voltage_margin_low_v > 0` before clearing high-speed or high-altitude flights.
- **Next fidelity step**: Once `uav_physics_sim.py` reports `PASS`, verify closed-loop EKF/autopilot behavior in Gazebo SITL (`flight-software-sitl`) and bench thrust-stand testing.
