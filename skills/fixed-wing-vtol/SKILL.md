---
name: fixed-wing-vtol
description: >-
  Fixed-wing and QuadPlane (Lift+Cruise) aerodynamic sizing, stall/Carson speed
  polars, static margin, tail volumes, boom/rotor windmilling drag penalties,
  +/-4 L/D transition sensitivity, 4-phase VTOL energy budgets, and PX4/ArduPlane
  airspeed parameter workflow.
---

# Fixed-Wing & QuadPlane (Lift+Cruise) Sizing Workflow

Use [scripts/fixed_wing_vtol.py](scripts/fixed_wing_vtol.py) (pure Python 3 stdlib) to evaluate **fixed-wing (`fixed_wing`)** and **QuadPlane Lift+Cruise (`quadplane`)** UAVs in v1. Architectures `tilt_rotor` and `tailsitter` are reserved in the schema and rejected cleanly with exit code `2` in v1.

Consult [references/vtol-aero-and-params.md](references/vtol-aero-and-params.md) for SI equations, initial constant provenance/overrides, Mathur (`arXiv:2301.12316`) & Westcott (`arXiv:2609.07665`) transition penalty rationale, and PX4/ArduPlane 4.x parameter units.

## 1. Export or Customize a Preset

```bash
python3 -B scripts/fixed_wing_vtol.py example --preset quadplane_mapping > qp.json
python3 -B scripts/fixed_wing_vtol.py example --preset fixed_wing_mapping > fw.json
```

Override any initial estimate (`cd0_clean`, `oswald_e`, `cl_max`, `delta_cd0_boom`, `delta_cd0_lift_rotors_override`, `ld_sensitivity_delta`, `hover_fm`, `eta_prop`) when wind-tunnel or flight-log data is available.

## 2. Run Analysis, Speed Sweep & Paired Comparison

1. **Single-point analysis (`analyze`):**
   ```bash
   python3 -B scripts/fixed_wing_vtol.py analyze --preset quadplane_mapping --json
   python3 -B scripts/fixed_wing_vtol.py analyze --config qp.json --lift-rotor-state windmilling
   ```
   Reports ISA density, Reynolds number (warns if `Re < 1e5`), parabolic polar (`V_stall`, `V_min_power`, `V_L/D_max`, `V_Carson`), stall-limit flags (`min_power_stall_limited`, `max_range_stall_limited`), stability (`SM`, `V_ht`, `V_vt`), `ROC` (propulsion power only), `+/-4 L/D` sensitivity band, exact 4-phase energy budget, battery `c_rating_cont` check, and `VT_*`/`Q_*` parameter baselines.

2. **Speed polar sweep (`speed-sweep`):**
   ```bash
   python3 -B scripts/fixed_wing_vtol.py speed-sweep --preset fixed_wing_mapping --step-ms 1.0
   ```

3. **Paired Fixed-Wing vs. QuadPlane trade (`compare`):**
   ```bash
   python3 -B scripts/fixed_wing_vtol.py compare --preset quadplane_mapping
   ```
   Evaluates identical mass, wing, clean polar, and battery pack to isolate boom/rotor drag and hover/transition energy penalties.

## 3. Mandatory Safety & Validity Gates

- **Stall margin:** `REDESIGN` if `V_cruise < 1.15 * V_stall` or `CL > CL_max` (including when `--cruise-mode min_power` is stall-limited on a draggy QuadPlane).
- **QuadPlane hover & transition:** `REDESIGN` if `TWR_hover < 1.50` or `V_trans <= 1.10 * V_stall` or `V_trans > V_cruise`; inspect the `+/-4 L/D` pessimistic case before committing range.
- **Battery C-rate & energy:** `REDESIGN` if sustained `I_hover`/`I_cruise` exceeds `I_cont_max`, if mission energy exceeds usable pack Wh, or if `target_range_km > 0` with `headwind_ms >= V_cruise`.
- **Autopilot units:** ArduPlane 4.x `AIRSPEED_MIN`/`AIRSPEED_CRUISE`/`Q_ASSIST_SPEED` and PX4 `FW_AIRSPD_*`/`VT_ARSP_*` are in **`m/s` `EAS/CAS`** (`TAS * sqrt(rho/rho_0)`; legacy `TRIM_ARSPD_CM` was cm/s). `Q_ASSIST_SPEED` must satisfy `<= V_trans` and `< V_cruise` (`REDESIGN` otherwise), `Q_TRANSITION_MS` is the post-`AIRSPEED_MIN` ramp-down window (`3000–5000 ms`, default `5000 ms`), and `VT_ARSP_BLEND` is bounded in `[FW_AIRSPD_MIN, VT_ARSP_TRANS]`. Never disable `ARMING_CHECK` (`!= 1`) or set non-zero `CBRK_*` for flight.
