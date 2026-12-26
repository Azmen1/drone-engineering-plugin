<p align="center">
  <img src="assets/logo.svg" alt="Drone Engineering Plugin logo" width="96" />
</p>

# Drone Engineering — Antigravity Plugin

[![CI](https://github.com/Azmen1/drone-engineering-plugin/actions/workflows/ci.yml/badge.svg)](https://github.com/Azmen1/drone-engineering-plugin/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/Azmen1/drone-engineering-plugin)](https://github.com/Azmen1/drone-engineering-plugin/releases)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
![Python 3.10+ stdlib](https://img.shields.io/badge/Python-3.10%2B%20stdlib-3776AB?logo=python&logoColor=white)

A multi-agent Google Antigravity plugin for end-to-end UAV / drone development spanning **systems engineering**, **mechanical/structural design**, **electronics/PCB hardware**, **aerodynamics & 6-DOF flight-physics simulation**, and **flight software/autonomy**.

## What's Included

### Agents (`agents/`)

All 5 agents are configured with `mainAgent: true` (selectable directly via `/agents` or `agy --agent <name>`), and the four domain specialists also run with `subagent: true` so the systems lead can delegate work in parallel with clean, isolated context.

| Agent | Role | Focus |
| --- | --- | --- |
| `drone-systems-lead` | Systems Engineer / Coordinator | Requirements, coupled mass/CG/power/link budgets, trade studies, interface control (ICD), and delegating deep work to specialists. |
| `drone-structural` | Structural & Mechanical Specialist | Airframe geometry, CAD scripting (FreeCAD/OpenSCAD/Fusion/SolidWorks), 3D printing & CNC/CFRP DFM, CG/inertia, arm bending/resonance, and vibration isolation. |
| `drone-hardware` | Electronics & Hardware Specialist | Powertrain sizing, KiCad/Altium/EasyEDA schematics & PCBs, power distribution, buses (DroneCAN/UART/SPI/I2C), RF/EMI, and electrical bring-up. |
| `drone-aero-sim` | Aerodynamics & Physics Simulation Specialist | 3D CG/payload trim, parasitic drag polars, rotor-rotor/coaxial wake interference, motor thrust/torque/voltage-sag margins, motor-out redundancy, and 6-DOF gust stability. |
| `drone-software` | Flight Software & Autonomy Specialist | ArduPilot/PX4/MAVLink, custom embedded firmware (STM32/ESP32 in C/C++/Rust), control/estimation (PID/EKF), ROS 2, computer vision, and Gazebo/SITL verification. |

### Skills, Calculators & Reference Docs (`skills/`)

Loaded progressively on demand:

- `uav-flight-physics-sim`
  - `scripts/uav_physics_sim.py`: Pure-Python aerodynamics, CG/payload sweep, rotor-wake interference (with skewed wake and per-rotor `c_tau` yaw balancing), enforced motor/battery/RPM limits and Mach tip-speed warnings, speed polar (`V_gnd` vs `V_air`), motor-out feasibility, and 6-DOF RK4 gust/payload-drop simulator with per-step torque/current/sag tracking.
  - `references/aero-wake-models.md`: FRD/NED equations, ISA atmosphere & speed of sound, Glauert induced-velocity model, wake interference penalties, motor/battery sag equations, and validity boundaries.
- `fixed-wing-vtol`
  - `scripts/fixed_wing_vtol.py`: Pure-stdlib Fixed-Wing and QuadPlane (Lift+Cruise v1) calculator with parabolic polar, stall/Carson/min-power speeds, stall-limit flags, Reynolds check, `SM`/`V_ht`/`V_vt`, boom/rotor `windmilling` penalties (`arXiv:2301.12316`), `+/-4 L/D` sensitivity band (`arXiv:2609.07665`), exact 4-phase energy conservation, battery `c_rating_cont` check, `ROC`, paired `compare`, and PX4/ArduPlane 4.x (`m/s`) parameter baselines (`tilt_rotor`/`tailsitter` reserved in schema).
  - `references/vtol-aero-and-params.md`: SI equations, initial constant provenance/overrides, transition penalty divergence notes, and `VT_*`/`Q_*` parameter unit map.
- `powertrain-budget`
  - `scripts/powertrain_calc.py`: Deterministic AUW, ISA-adjusted TWR, motor-out TWR, disk loading, hover/peak current, pack IR sag, usable Wh, flight time, temperature-aware tip speed, AWG voltage drop, and connector calculator.
  - `scripts/battery_opt.py`: Pure-stdlib `S x P` battery pack optimizer with 6 reference Li-Ion cells (`catalog`), piecewise thermal derating, coupled quadratic voltage-sag solver, `chi*(alpha)` mass-fraction tradeoff, `--uav-sim-config` import, and optional calibrated gray-box (`arXiv:2109.04741`) resistance mode.
  - `references/standard-components.md`: Silicone wire AWG ampacity, XT/MR/AS connector ratings, LiPo/LiHV/Li-Ion cell curves, 21700/18650 reference cells, thermal derating table, and target TWR guidelines.
- `structural-airframe-analysis`
  - `scripts/arm_cg_calc.py`: 3D Center of Gravity, Parallel-Axis Moments of Inertia (`Ixx`, `Iyy`, `Izz` with cuboid/cylinder self-inertia), cantilever arm bending + torsional von Mises stress, safety factor, 1x/peak tip deflection, and 1st natural frequency vs hover-to-max RPM operating-band resonance.
  - `references/materials-and-mounts.md`: CFRP/Al/3D-print properties, standard stack/motor bolt patterns, heat-set insert dimensions, and CFRP edge rules.
- `pcb-hardware-review`
  - `scripts/pcb_trace_calc.py`: IPC-2221/IPC-2152 plane-coupled trace width, stitching vias, HV clearance, I2C pull-up window with cumulative parallel check, battery ADC divider (`BATT_VOLT_MULT`/`BAT1_V_DIV` + power), and current-sense `shunt` calculator (`BATT_AMP_PERVLT`).
  - `scripts/kicad_audit.py`: Pure-stdlib read-only KiCad 6/7/8/9 S-expression auditor (`.kicad_pcb` & `.kicad_sch`, iterative fail-closed parser, spatial-grid distance acceleration, zero external deps) reusing `pcb_trace_calc.py` read-only for power traces/vias & copper-pour metrics, HV/CFRP mounting-hole clearance, cumulative I²C pull-ups (`TI-SLVA689A` + optional `DS-009`/`DS-010` 1.5 kΩ autopilot pull-up), STM32F4-scoped `AN4488` decoupling, RF/GNSS ESD (`PESD0402-140`) & domain-guarded IPC-2141 impedance (`50/90/100 Ω`), DroneCAN direct/split (`60+60 Ω`) termination, JST-GH polarity checks, and hierarchical `(sheet ...)` warnings (`CAUTION` when child sheets are unaudited).
  - `references/drone-bus-specs.md`: Pixhawk/Dronecode JST-GH pinouts, DroneCAN/SPI/I2C routing rules, power-tree isolation best practices, and Phase 7 verified reference/override provenance.
- `rf-link-budget`
  - `scripts/rf_link_calc.py`: Pure-stdlib ITU-R P.525 FSPL, EIRP, fade margin, exact max-range inversion (closed-form + dynamic bisection for atmospheric loss), optional thermal noise (`kTB` vs `NF`-adjusted SNR), 60% 1st Fresnel zone clearance, `k = 4/3` Earth radio horizon, ground-grazing check, advisory regional EIRP sub-band checks (`fcc`/`ce`/`anatel`), and onboard RF/GNSS coexistence audit (harmonics 1st–5th, IMD2, IMD3, near-field, OOB/in-band thresholds).
  - `references/rf-profiles-and-emi.md`: SI/dB equations, profile provenance (`verified_reference` vs `initial_estimate_verify_datasheet`), A2G multipath caveats (`arXiv:1707.04621`), regional ISM advisories, and GNSS *desense* checklist (`UBX-18010802`, `arXiv:2405.07611`).
- `flight-software-sitl`
  - `scripts/frame_transform.py`: Exact `NED/FRD` <-> `ENU/FLU` vector & quaternion converter, Euler ZYX <-> quaternion (`euler`), `SENS_BOARD_ROT`/`AHRS_ORIENTATION` lookup (`board-rot`), WGS84 `LLA` <-> local `NED/ENU` (`lla`), and motor/blade-pass harmonic notch frequency & parameter generator (`notch`).
  - `scripts/uav_export.py`: Pure-stdlib exporter converting `uav_physics_sim.py` JSON specs (or `quad`/`hex`/`coax` presets) into Gazebo Harmonic `.sdf` (`MulticopterMotorModel` with commented near-hover/forward-flight estimates, CLI overrides, and `--hover-only`), ROS 2 `.urdf`, PX4 `CA_ROTOR*` (`.px4params` with per-cell `BAT1_V_*`), and ArduCopter `.parm` (linearized `MOT_THST_HOVER`, `ARMING_CHECK 1`), using exact Steiner inertia decomposition and `CW/CCW` yaw-sign validation.
  - `references/frames-and-failsafes.md`: Coordinate frame conventions and PX4 vs ArduPilot safety/EKF/notch parameter map.
- `flight-log-analysis`
  - `scripts/log_analyzer.py`: Pure-stdlib post-flight analyzer (Phases 6a + 6b) covering CSV (UTF-8 BOM safe), PX4 ULog v1 (`.ulg`), and ArduPilot DataFlash (`.bin`) via `--log` auto-detection (with opt-in `--allow-truncated-eof` salvage raising `CAUTION`), with `VIBE` RMS/P95, reset-proof accelerometer clipping, Welch radix-2 Hann FFT (`1x`/`2x`/`8x` harmonics per `arXiv:2308.04326`), `INS_HNTCH_*`/`IMU_GYRO_NF0_*` notch recommendations (`MODE=3` per `arXiv:2606.19929`), SoC-detrended `pack_ir` regression (exposing `battery_opt_compat.dcir_mohm_25c` / `cell_dcir_est_mohm` for `battery_opt.py --from-log-json` or `--cell-dcir-mohm`; full 4-parameter gray-box mode requires bench calibration of `--gb-b0/--gb-b1/--gb-b2/--gb-r-min`), EKF/motor/GNSS/RC diagnostics, instance selection, and auditable threshold provenance.
  - `scripts/binary_log_decoders.py`: Pure-stdlib (`struct`) fail-closed streaming decoders for PX4 ULog v1 (`.ulg`) and ArduPilot DataFlash (`.bin`), feeding `ParsedFlightLog` / `ChannelSeries` without duplicating analytical code.
  - `references/log-formats-and-thresholds.md`: Binary `.ulg`/`.bin` layouts, DataFlash format table, CSV column aliases, exact equations, instance selection, and threshold provenance table.

### Glob-Scoped Context Rules (`rules/`)

Activated **only** when matching engineering files are in context (zero pollution on unrelated projects):

- `kicad-pcb-safety.md` (`**/*.kicad_sch, **/*.kicad_pcb, **/*.kicad_pro, **/*.kicad_sym, **/*.kicad_mod`)
- `cad-dfm-hygiene.md` (`**/*.scad, **/*.FCStd, **/*.FCMacro, **/*.fcmacro, **/*.step, **/*.stp, **/*.stl, **/*.3mf, **/*.dxf`)
- `flight-firmware-safety.md` (`**/*.parm, **/*.param, **/*.params, **/*.px4params, **/px4*.cmake, **/uorb/**/*.msg, **/mavlink/**/*.xml, **/*.urdf, **/*.xacro, **/*.sdf, **/*.world`)

### Safety Hooks (`hooks.json`)

A native Antigravity `PreToolUse` hook (`flight-param-safety-gate` → `scripts/safety_hook.py`) intercepts `edit_file`, `write_file`, and `run_command` on `.parm`, `.param`, `.params`, and `.px4params` files using pure Python 3 stdlib in **fail-closed** mode (always exits `0` with `{"decision": "deny"}` on malformed payloads or internal errors):

- Uses a **strict read-only allowlist** for `run_command` (any unapproved command, shell mutation, redirection, script interpreter, symlink/rsync, or obfuscated write triggers `force_ask`).
- Resolves `Path` relative to `payload.cwd`, resolves symlinks on both `edit_file` and `write_file`, trims trailing whitespace, parses quoted parameter names, strips UTF-8 BOM, sanitizes lone surrogates, and evaluates `Edits[]` simultaneously against the original file text (with `> 512 KB` files falling back to `force_ask`).
- Triggers `force_ask` whenever `ARMING_CHECK != 1` (including partial bitmasks like `2`, `0`, or non-numeric values) or `CBRK_* != 0` across ArduPilot, QGC 5-column (TSV/space), and PX4 `param set`/`param set-default`.
- **`# PROPS-OFF` is documentary only** — it never auto-bypasses the gate; disabling any safety check always requires explicit human approval.

### What's New in v2.2.0 (Contract Changes)

- **`safety_hook.py`:** Switched `run_command` to a strict read-only allowlist, enforced `ARMING_CHECK == 1` (bitmasks trigger `force_ask`), removed `# PROPS-OFF` auto-waiver (now documentary metadata only), added `cwd` + symlink resolution for `edit_file`/`write_file`, and sanitized lone surrogates.
- **`environment.temp_c` (`local_oat_c`):** Standardized across `uav_physics_sim.py`, `battery_opt.py`, `powertrain_calc.py`, and `fixed_wing_vtol.py` as local outside air temperature (OAT). Presets use `"temp_c": null` (deriving ISA `15.0 - 0.0065 * h`), exposing `temp_local_c` and `isa_deviation_c`, with legacy opt-in `"temp_c_mode": "sea_level_isa_ref"`.
- **`fixed_wing_vtol.py`:** Exported `autopilot_params` airspeeds in **`EAS_CAS_m_s`** and added `Q_ASSIST_SPEED` / `Q_TRANSITION_MS` / `VT_ARSP_BLEND` safety guards; `compare` now rejects reserved architectures (`tilt_rotor`/`tailsitter`) and `mission: null`.
- **`uav_export.py` & `uav_physics_sim.py`:** Aligned `AP_MotorsMatrix` angles, spin parity, and `SERVO1..SERVOn` ordering; enforced PX4 12-rotor cap; refused silent overwrites and symlink destinations without `--force` (plus `O_NOFOLLOW`).
- **`frame_transform.py` & `arm_cg_calc.py`:** Upgraded `LLA <-> local NED/ENU` to exact **WGS84 ECEF** (Bowring refinement, `alt_ellipsoidal_m`, `< 1 mm` round-trip) and standardized `EXAMPLE_COMPONENTS` on right-handed **`FRD`**.
- **Domain & input hardening:** Added `PcbZone.filled_polygons` HV clearance checks (`kicad_audit.py`), `r_bot_power_mw` and `px4_bat1_a_per_v` (`pcb_trace_calc.py`), GNSS L5 worst-case isolation and `max(2*D^2/lambda, 2*lambda)` near-field checks across TX/TX2 (`rf_link_calc.py`), 10 MB JSON input caps across all 7 JSON-reading calculators, `<= 50,000` sweep candidate cap (`battery_opt.py`), and strict `math.isfinite()` / enum validation on public Python APIs.

### Design & Reference Docs (`docs/`)

- [`docs/analise-referencias.md`](docs/analise-referencias.md) and [`docs/roadmap-melhorias.md`](docs/roadmap-melhorias.md) are preserved in their original Portuguese as **historical engineering records** from the `v1.3.6 → v2.0.0` audit and upgrade cycle (completed and superseded by `v2.2.0`). They remain at their original paths and section numbers because calculator provenance fields cite them directly.

## Physics Simulator Quick Examples

```bash
# Static trim, CG balance, rotor wake interference, and motor torque/voltage margins
python3 -B skills/uav-flight-physics-sim/scripts/uav_physics_sim.py trim --preset quad --payload-g 350 --payload-x-mm 60 --wind-ms 8

# Payload sweep to find max safe payload
python3 -B skills/uav-flight-physics-sim/scripts/uav_physics_sim.py payload-sweep --preset quad --max-payload-g 1200

# Forward-flight aerodynamic drag, tilt, endurance, and range polar
python3 -B skills/uav-flight-physics-sim/scripts/uav_physics_sim.py speed-sweep --preset quad --max-speed-ms 24

# 6-DOF rigid-body gust response simulation
python3 -B skills/uav-flight-physics-sim/scripts/uav_physics_sim.py sim --preset quad --duration-s 8 --gust-ms 6

# Export Gazebo Harmonic SDF, ROS 2 URDF, PX4 CA_*, and ArduPilot .parm from preset or JSON
python3 -B skills/flight-software-sitl/scripts/uav_export.py --preset quad --format all --out-dir ./sitl_export
python3 -B skills/flight-software-sitl/scripts/uav_export.py --preset quad --format sdf --hover-only

# Battery pack S x P sweep, thermal derating, and chi*(alpha) mass-fraction tradeoff
python3 -B skills/powertrain-budget/scripts/battery_opt.py catalog
python3 -B skills/powertrain-budget/scripts/battery_opt.py sweep --cell p45b,p50b --temp-c -20 --json
python3 -B skills/powertrain-budget/scripts/battery_opt.py mass-tradeoff --cell p45b --structural-mass-fraction 0.5 --ideal-no-sag

# Fixed-Wing & QuadPlane (Lift+Cruise v1) sizing, speed sweep, and paired comparison
python3 -B skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py analyze --preset quadplane_mapping
python3 -B skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py compare --preset quadplane_mapping
python3 -B skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py speed-sweep --preset fixed_wing_mapping --step-ms 1.0

# RF link budget, Fresnel zone, 4/3 horizon & onboard GNSS coexistence
python3 -B skills/rf-link-budget/scripts/rf_link_calc.py profiles
python3 -B skills/rf-link-budget/scripts/rf_link_calc.py analyze --preset elrs_915_50hz --distance-km 10
python3 -B skills/rf-link-budget/scripts/rf_link_calc.py fresnel --freq-mhz 2400 --distance-km 2 --d1-km 1
python3 -B skills/rf-link-budget/scripts/rf_link_calc.py coexistence --tx-freq-mhz 1250 --tx2-freq-mhz 915 --separation-m 0.15

# Post-flight log analysis (.ulg, .bin, or CSV), Welch Hann FFT & pack_ir regression (Phases 6a + 6b)
python3 -B skills/flight-log-analysis/scripts/log_analyzer.py thresholds
python3 -B skills/flight-log-analysis/scripts/log_analyzer.py analyze --log flight.ulg --cells-s 6 --chemistry lipo --json
python3 -B skills/flight-log-analysis/scripts/log_analyzer.py analyze --log flight.bin --imu-instance 0 --json
python3 -B skills/flight-log-analysis/scripts/log_analyzer.py example --csv-template | python3 -B skills/flight-log-analysis/scripts/log_analyzer.py analyze --csv - --json

# Read-only KiCad 6/7/8/9 S-expression audit (.kicad_pcb & .kicad_sch — Phase 7)
python3 -B skills/pcb-hardware-review/scripts/kicad_audit.py thresholds
python3 -B skills/pcb-hardware-review/scripts/kicad_audit.py inspect --pcb board.kicad_pcb --sch board.kicad_sch --json
python3 -B skills/pcb-hardware-review/scripts/kicad_audit.py audit --pcb board.kicad_pcb --sch board.kicad_sch --bus-standard ds009 --json
```

## Installation & Verification

### Validate and test locally

```bash
./scripts/verify_plugin.py
agy plugin validate --strict .
```

### Install locally

```bash
agy plugin install .
```

### Install from GitHub (after publishing)

```bash
agy plugin install https://github.com/Azmen1/drone-engineering-plugin
```

## Usage

- List available agents:
  ```bash
  agy agents
  ```
- Start directly with the systems coordinator or any specialist:
  ```bash
  agy --agent drone-systems-lead
  agy --agent drone-structural
  agy --agent drone-hardware
  agy --agent drone-aero-sim
  agy --agent drone-software
  ```
- Inside an active CLI session, switch agents with `/agents`, or invoke any skill directly with `/uav-flight-physics-sim`, `/fixed-wing-vtol`, `/powertrain-budget`, `/structural-airframe-analysis`, `/pcb-hardware-review`, `/rf-link-budget`, `/flight-software-sitl`, or `/flight-log-analysis`.
- Enable or disable the plugin globally at any time:
  ```bash
  agy plugin disable drone-engineering
  agy plugin enable drone-engineering
  ```
