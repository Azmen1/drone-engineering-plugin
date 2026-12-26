---
name: powertrain-budget
description: >-
  Structured UAV propulsion, mass, thrust-to-weight, power, and endurance
  budgeting workflow. Use when sizing motors, propellers, ESCs, batteries,
  wires, or estimating hover throttle and flight time for a drone.
---

# UAV Powertrain & Mass Budget Workflow

Follow this step-by-step engineering workflow whenever sizing or auditing a drone's propulsion and energy system. Use [scripts/powertrain_calc.py](scripts/powertrain_calc.py) for deterministic powertrain math, [scripts/battery_opt.py](scripts/battery_opt.py) for `S x P` battery pack optimization (DCIR fixed + thermal derating + `chi*(alpha)` mass tradeoff + optional calibrated gray-box `arXiv:2109.04741`), and consult [references/standard-components.md](references/standard-components.md) for AWG ampacity, connector ratings, cell voltage thresholds, reference 21700/18650 cells, and target TWR guidelines.

## 1. Collect or State Baseline Inputs

Gather from the user (or explicitly list as assumptions):
- Airframe class and rotor count `N` (e.g., 4 for quad, 6 for hex, 8 for octo/X8).
- Target mission profile: endurance vs agile/FPV vs heavy-lift, operating altitude/temperature.
- Payload mass and continuous avionics/companion power draw `P_avionics` (W).
- Candidate motor (`KV`, max current, mass), propeller (diameter x pitch, blade count), battery (`S` series, `P` parallel, capacity `mAh`, chemistry LiPo vs Li-Ion, rated `C`, mass).

## 2. Build the Mass Budget (AUW)

Tabulate every subsystem in grams (`g`):
- Airframe structure + fasteners + landing gear + mounts
- Motors (`N`) + propellers (`N`) + ESCs + PDB/harness
- Flight controller + GNSS/compass + RC/telemetry/VTX + companion computer + sensors
- Payload + gimbal/mount
- Battery pack
- **Contingency margin**: add `5-10%` on estimated dry mass for early designs (wiring, solder, zip-ties, adhesives).

Compute total **All-Up Weight (AUW)** in `g` and `kg`, and weight force `W = AUW_kg * 9.80665` (N).

## 3. Verify Thrust-to-Weight & Hover Point

- Required hover thrust per rotor: `T_hover = AUW / N` (or apply ~`10-15%` coaxial efficiency penalty for X8/coaxial layouts).
- Maximum static thrust total: `T_max_total = N * T_max_per_motor` (from actual motor-prop thrust-stand data if available; flag if estimated).
- **Thrust-to-Weight Ratio (`TWR = T_max_total / AUW`)**:
  - Mapping / endurance multirotor: `>= 2.0:1` (target `2.2 - 2.8:1`, hover around `35-45%` throttle).
  - Heavy-lift / windy conditions / redundancy: `>= 2.5:1` (engine-out TWR `>= 1.5:1` recommended for hex/octo; `< 1.0:1` is `REDESIGN`; explicit human confirmation required below `1.5:1`).
  - Agile / FPV / dynamic maneuvers: `>= 4.0:1`.
- Flag designs where hover throttle exceeds `55%` (poor control authority, high thermal stress, poor wind rejection).

## 4. Electrical Power, C-Rating & Flight Time

- Nominal pack voltage: `V_nom = S * 3.7 V` (LiPo) or `S * 3.6 V` (Li-Ion).
- Usable energy (`Wh`): `E_usable = V_nom * (Capacity_mAh / 1000) * DoD`
  - Standard reserve `DoD = 0.80` (20% reserve for LiPo landing safety and cycle life; adjust to cell cutoff for Li-Ion).
- Total hover power: `P_hover = (N * P_motor_hover) + P_avionics` (W), and `I_hover = P_hover / V_nom` (A).
- Estimated hover flight time: `t_hover_min = (E_usable / P_hover) * 60` (note: real mixed-mission endurance is typically `10-20%` lower due to climb, wind, and maneuvers).
- Peak current check:
  - `I_peak_total = (N * I_motor_max) + I_avionics_peak`.
  - Compare `I_peak_total` against realistic battery continuous/burst discharge (`Capacity_Ah * C_real`) and ESC continuous/burst ratings (`>= 20-30%` ESC current margin recommended).
  - Check propeller tip speed (`v_tip = pi * D * RPM / 60`): keep well below Mach `0.7` (~`235 m/s`) to avoid severe noise and efficiency drop.

## 5. Wiring, Connectors & Thermal Check

- Gather optional environment and wiring details (`environment.altitude_m`, `environment.temp_c` as local OAT — defaults to ISA `15 - 6.5*alt_km` when omitted, `battery.pack_ir_ohm`, `wiring.main_lead_length_m`) so `powertrain_calc.py` applies ISA air-density thrust derating, temperature-aware tip Mach, pack voltage sag, disk loading (`g/dm^2`), motor-out TWR (`N >= 6`), and main-lead voltage drop (`%`).
- Verify main battery connector rating (`XT30` ~30A, `XT60` ~60A, `XT90` ~90A continuous) and wire AWG against `I_hover` and `I_peak_total`.
- Verify bulk low-ESR capacitor sizing on ESC power rails (especially for `6S+` or long battery leads).

## 6. Battery Pack (`S x P`) Optimization (`battery_opt.py`)

When selecting cell chemistry/model and `S x P` topology instead of auditing a single fixed pack:
- Run `battery_opt.py catalog` to inspect the 6 reference Li-Ion cells with explicit provenance (`gray_box_coeffs: null` by default).
- Run `battery_opt.py sweep --uav-sim-config <uav.json> --cell p45b,p50b` (or `--config <cfg.json>`) to rank feasible packs and reject configurations violating `I_cont_max`, `V_crit` under load, voltage collapse, or steady thermal limits.
- Use `battery_opt.py mass-tradeoff` to inspect endurance sensitivity around the exact optimum `chi*(alpha) = (2/3)*(1 - alpha)` (`33.3%` for coupled `alpha=0.50`; `66.7%` unconstrained / `33.3%` 50%-elasticity knee for fixed airframe `alpha=0`).
- Pass `--from-log-json <log.json|->` (directly consuming `log_analyzer.py analyze|battery --json`) or `--cell-dcir-mohm <mOhm>` to apply a flight-measured single-point cell DCIR override in `dcir_fixed` mode (mutually exclusive with `--gb-*`).
- Pass `--gb-b0/--gb-b1/--gb-b2/--gb-r-min` (or `battery_model.gray_box` in JSON) **only** when empirically calibrated 4-parameter gray-box coefficients (`arXiv:2109.04741`) are available; never invent gray-box coefficients.

## 7. Output Format

Present:
1. Summary verdict (Pass / Caution / Redesign) with key KPIs (`AUW`, `TWR`, `Hover Throttle`, `Hover Current`, `Peak Current`, `Usable Flight Time`).
2. Clean Markdown tables for Mass Budget and Propulsion/Electrical Margins.
3. Top 2-3 bottleneck recommendations (e.g., larger prop + lower KV, switching LiPo vs Li-Ion, or mass reduction targets).
