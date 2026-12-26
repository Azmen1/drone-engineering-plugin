# UAV Aerodynamics, Rotor Wake Interference & 6-DOF Physics Models

Technical specification of the analytical and numerical models implemented in [../scripts/uav_physics_sim.py](../scripts/uav_physics_sim.py).

## 1. Coordinate Frame & Sign Conventions (FRD / NED)

- **World Frame (`NED`)**: `+X` North, `+Y` East, `+Z` Down (`g = +9.80665 m/s^2` along `+Z`).
- **Body Frame (`FRD`)**: `+X` Forward, `+Y` Right, `+Z` Down.
- Each rotor `i` sits at `(x_i, y_i, z_i)` relative to the frame origin, and relative to the computed 3D Center of Gravity `(cg_x, cg_y, cg_z)`:
  - `rx_i = (x_i - cg_x) / 1000`, `ry_i = (y_i - cg_y) / 1000` (in meters).
  - Rotor thrust vector acts along `-Z_body`, producing positive roll (`+Mx`, right-wing down) when thrust is on `-Y` (left side) and positive pitch (`+My`, nose up) when thrust is on `+X` (front side):
    - `Mx = -ry_i * T_i`
    - `My = +rx_i * T_i`
    - `Mz = spin_i * Q_i`, where `spin_i = +1` for **CCW** (viewed from above, driving air reaction `+Mz` clockwise) and `spin_i = -1` for **CW**.

## 2. ISA Atmosphere Model

For altitude `h` (`m`, troposphere `h <= 11,000 m`):
- Default convention **`temp_c_mode = "local_oat_c"`**: `temp_c` is local outside air temperature (OAT, `deg C`) at altitude `h`. When `temp_c` is omitted/`null` (default in presets), standard ISA is derived: `T_local(h) = 15.0 - 0.0065 * h`.
- Legacy opt-in **`temp_c_mode = "sea_level_isa_ref"`**: `temp_c` is the sea-level reference temperature (`deg C`) and `T_local(h) = (273.15 + temp_c) - 0.0065 * h` (in `K`).
- `T(h) = max(180.0, T_local_K)` (`K`), lapse rate `L = 0.0065 K/m`, `p(h) = 101325 * (1 - L * h / 288.15)^(5.25588)`.
- `isa_deviation_c = (T(h) - 273.15) - (15.0 - 0.0065 * h)`.
- Air density: `rho = p(h) / (287.058 * T(h))` (`kg/m^3`).
- Speed of sound: `a(h) = sqrt(1.4 * 287.058 * T(h))` (`m/s`), used for temperature-aware blade tip Mach.

## 3. Glauert Forward-Flight Momentum & Parasitic Drag

For total air-relative velocity magnitude `V` and rotor disk angle of attack `alpha >= 0` (positive when tilting into the relative wind so freestream flows downward through the disk):
- Hover induced velocity: `v_h = sqrt(T / (2 * rho * A_disk))`, where `A_disk = pi * R^2`.
- Forward-flight Glauert quartic:
  `v_i^4 + 2 * v_i^3 * V * sin(alpha) + v_i^2 * V^2 = v_h^4`, solved via damped Newton-Raphson iteration.
- Induced shaft power (with wake multiplier `kappa_wake_i` and tip-loss factor `kappa_ind ~ 1.15`):
  `P_ind = kappa_ind * kappa_wake_i * T * v_i`.
- Axial/parasitic climb-through-disk work power:
  `P_axial = T * max(0, V * sin(alpha))`.
- Blade profile drag power:
  `P_prof = rho * A_disk * (Omega * R)^3 * (sigma * C_d0 / 8) * (1 + 4.65 * mu^2)`, where advance ratio `mu = V_par / (Omega * R)`.
- Total rotor shaft power `P_shaft = P_ind + P_axial + P_prof` and shaft reaction torque `Q = P_shaft / Omega` (`N·m`).
- **Domain guard (`alpha < 0`):** negative disk angle of attack (`alpha_rad < -1e-9`) enters descent / vortex-ring state (VRS) / autorotation outside the normal-working-state Glauert model and is explicitly rejected with `ValueError`.
- Body parasitic drag in relative wind `V_body = (u, v, w)`:
  `F_drag_j = -0.5 * rho * CdA_j * |V_body| * V_body_j`, using directional equivalent drag areas (`cd_area_front_m2`, `cd_area_side_m2`, `cd_area_top_m2`) plus payload contribution.

## 4. Rotor-Rotor, Coaxial & Airframe Wake Interference

Each rotor `i` receives a multiplicative induced-power penalty `kappa_wake_i >= 1.0`:
1. **Lateral tip-clearance interference (`s/D`)**:
   - For coplanar/near-coplanar rotor pairs (`|dz| < 0.25 * D`), tip-to-tip gap `s = d_xy - D`.
   - When `s / D < 0.30`, induced power increases smoothly (`delta_kappa = 0.14 * (1 - clamp(s / (0.30 * D), 0, 1))^1.5`).
   - Physical overlap (`s < 0` and `|dz| < 0.08 * D`) triggers an explicit collision/overlap error.
2. **Coaxial upper-to-lower slipstream (`z/D`)**:
   - When rotor `i` lies beneath rotor `j` (`z_i > z_j`, `d_xy < D`), rotor `i` operates in the contracted wake of `j`. Based on momentum theory (`kappa_coax ~ 1.22 - 1.38` pair-equivalent), the lower rotor sees `delta_kappa = overlap_area_frac * (0.28 + 0.12 * exp(-dz / (0.5 * D)))`, plus slight upstream influence on the upper rotor.
3. **Skewed-wake impingement in forward flight / crosswind**:
   - Wake skew angle `chi = atan2(V_xy, max(v_i, 0.5))`. An upstream rotor casts an inclined wake cylinder downstream; downstream rotors intersecting the projected wake disk receive an additional induced-power penalty (`up to ~14%`) proportional to disk overlap and wake decay over distance.
4. **Airframe / arm blockage download**:
   - Vertical fuselage/arm area under the rotor slipstream imposes an effective thrust download (`~2-5%` typical, configurable via `arm_blockage_factor`).

## 5. Brushless Motor & Battery Sag Model

- Motor torque constant: `K_t = 60 / (2 * pi * KV)` (`N·m/A`).
- Phase/equivalent DC current: `I_m = Q / K_t + I_0`.
- Required motor terminal voltage: `V_req = RPM / KV + I_m * R_m`.
- Available bus voltage under total pack current `I_tot`:
  - Nominal (`50%` SoC): `V_bus_nom = S * V_cell_nom - I_tot * R_pack`.
  - Low SoC (`20%` reserve threshold): `V_bus_low = S * V_cell_low - I_tot * R_pack`.
- If `V_req > V_bus_nom * esc_max_duty`, `I_m > max_current_a`, `I_tot > battery_cont_a` (or `battery_burst_a`), `RPM > max_rpm`, `V_bus_nom <= 0.5 * V_oc_nom`, or `torque > max_torque_nm`, the trim is flagged **`REDESIGN`** (and `tip_mach > 0.70` or `|net_yaw_torque_nm| > 0.01` trigger warnings).
- Control allocation iterates per-rotor `c_tau_i = Q_i / T_i` alongside pack `IR` voltage sag so coaxial/asymmetric wake configurations balance net yaw torque.

## 6. 6-DOF Rigid-Body Dynamics & Validity Boundaries

The `sim` subcommand integrates 12 rigid-body states `[x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]` in NED/FRD plus `M` first-order motor thrust states (`dT/dt = (T_cmd - T) / tau_s`) using 4th-order Runge-Kutta (`RK4`), cascaded PID stabilization with anti-windup integral trim, dynamic payload drag updates on drop, and per-step instantaneous motor torque, current, and sagged bus voltage tracking.

**Validity boundaries (when to escalate):**
- **Valid for**: Preliminary airframe sizing, CG/payload placement, motor/prop/battery matching, arm spacing & coaxial penalties, motor-out feasibility, speed/range polars, and gust-rejection margin screening.
- **Escalate to Gazebo / PX4 or ArduPilot SITL**: Full EKF2/EKF3 sensor noise, autopilot mode logic, offboard ROS 2 latency, and mission failsafes.
- **Escalate to BEMT / Vortex / CFD (`QPROP`, `OpenVSP`, `OpenFOAM`)**: High-advance-ratio edgewise flight (`mu > 0.35`), stall/vortex-ring state (`V_descent ~ v_h`), aeroelastic blade flutter, or detailed ducted-fan shroud shaping.
