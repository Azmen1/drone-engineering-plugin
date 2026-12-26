---
name: structural-airframe-analysis
description: >-
  Structured UAV airframe sizing, Center of Gravity (CG), Moments of Inertia
  (MoI), arm bending/resonance analysis, CAD/DFM checks (CFRP, 3D printing,
  CNC), and IMU vibration isolation workflow. Use when designing or reviewing
  drone frames, arms, mounts, or CAD scripts.
---

# UAV Structural & Airframe Analysis Workflow

Follow this structured workflow when sizing, auditing, or scripting UAV mechanical structures.

## 1. Airframe Geometry & Clearance Check

Verify baseline geometric constraints first:
- **Propeller clearances**: Minimum `10-15%` of propeller diameter between adjacent rotor tips (larger separation reduces acoustic beating and wake interference) and clear fuselage/mast/antenna keep-out zones.
- **Sensor & payload FOV**: Check gimbal, camera, downward optical flow/rangefinder, and LiDAR fields of view against arms, landing gear, and props under maximum pitch/roll angles.
- **Landing stability**: Verify landing gear height keeps underbelly payload/battery clear during hard touchdown and prevents tip-over at target slope angles.

## 2. Mass Properties, CG & Moments of Inertia

Use [scripts/arm_cg_calc.py](scripts/arm_cg_calc.py) (`cg` subcommand) rather than estimating by eye:
1. Tabulate every major component (`name`, `mass_g`, `x_mm`, `y_mm`, `z_mm`, plus optional `dims_mm: [lx, ly, lz]` or `radius_mm`/`height_mm` for parallel-axis self-inertia) relative to the geometric thrust center in right-handed **FRD** (`+X` Forward, `+Y` Right, `+Z` Down).
2. Check 3D CG offset: keep lateral/longitudinal `(x, y)` CG within `<= 2-3%` of wheelbase from thrust center (tighter for hover efficiency; check both full-payload and no-payload configs if payload is detachable).
3. Minimize moments of inertia (`Ixx`, `Iyy`, `Izz`) by placing heavy masses (battery, companion compute, gimbal) close to the CG.

## 3. Arm Bending, Stiffness & Resonance Check

Use [scripts/arm_cg_calc.py](scripts/arm_cg_calc.py) (`arm` subcommand) with peak thrust load factor (typically `2.5x - 3.5x` max static thrust per motor to cover crash/gust/hard-maneuver loads):
- Verify structural safety factor (`SF >= 2.0` for static peak load on CFRP/aluminum; `>= 2.5-3.0` on printed polymers due to creep and anisotropy), and pass `--motor-torque-nm` to check motor reaction torque (which induces in-plane arm bending; note that isotropic von Mises does not capture CFRP interlaminar/bearing shear limits).
- Verify both static 1x and design-load tip deflection remain small enough to avoid altering rotor plane alignment or inducing dynamic coupling.
- **Resonance margin**: Compare the arm's 1st cantilever natural frequency `f_n` against motor 1x rotational frequency (`RPM / 60`) and blade-pass frequency (`N_blades * RPM / 60`) across hover and cruise/max throttle (`--hover-rpm` and `--max-rpm`). Separate `f_n` from operating excitation frequencies by at least `>= 20-25%` and keep it outside the operating sweep band.

## 4. Materials, Fasteners & DFM Audit

Consult [references/materials-and-mounts.md](references/materials-and-mounts.md) for standard UAV properties, mounting patterns, and tolerances:
- **CFRP**: Enforce `>= 2.5x` hole-diameter edge distance, chamfer/seal cut edges, isolate bare carbon from electronics/power leads, and avoid galvanic corrosion with bare aluminum/steel fasteners.
- **3D printing (FDM/SLS)**: Orient layers so primary tensile/bending stresses run along XY filament lines rather than across Z-layer boundaries; avoid PLA near motors/ESCs/VTX (use PETG, ASA, or PA12-CF); size heat-set insert bosses properly.
- **Vibration isolation**: Mount the flight controller/IMU on symmetric elastomeric dampers tuned away from frame modes, and ensure heavy silicone wires do not bridge and stiffen the isolation mount.

## 5. Output Format

Deliver:
1. Summary verdict (`PASS` / `CAUTION` / `REDESIGN`) with key metrics (`AUW`, `CG offset`, `Ixx/Iyy/Izz`, `Arm SF`, `Tip Deflection`, `1st Natural Freq vs Excitation`).
2. Parametric CAD / DFM checklist (fasteners, edge distances, clearances, print orientation).
3. Cross-domain interface notes for Hardware (keep-outs, carbon insulation, airflow) and Software (IMU orientation, expected structural modes for notch filters, inertia changes).
