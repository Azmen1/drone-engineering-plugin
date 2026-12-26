# Fixed-Wing & QuadPlane Aerodynamics, Penalties & Autopilot Parameter Reference

> Scope (v1): **Fixed-Wing (`fixed_wing`)** and **QuadPlane Lift+Cruise (`quadplane`)**. `tilt_rotor` and `tailsitter` are reserved in the schema for future releases and rejected cleanly in v1 (exit `2`).

## 1. Exact SI Equations

### 1.1 Atmosphere (ISA 1976) & Reynolds Number
- Constants: $g = 9.80665\text{ m/s}^2$, $P_0 = 101325\text{ Pa}$, $T_0 = 288.15\text{ K}$, $L = 0.0065\text{ K/m}$, $R_{\text{air}} = 287.058\text{ J/(kg·K)}$, $\rho_0 = 1.225\text{ kg/m}^3$.
- Temperature convention:
  - Default **`temp_c_mode = "local_oat_c"`**: `temp_c` is local outside air temperature (OAT, `deg C`) at altitude $h$. When `temp_c` is `null`/omitted (preset default), standard ISA applies: $T_{\text{local}}(h) = 15.0 - 0.0065\,h$.
  - Legacy opt-in **`temp_c_mode = "sea_level_isa_ref"`**: `temp_c` is the sea-level reference temperature (`deg C`) and $T_{\text{local}}(h) = (273.15 + T_{\text{sl}}) - 0.0065\,h$.
- Local pressure and density ($h \in [-500, 11000]\text{ m}$, $T = \max(180.0,\ T_{\text{local,K}})$):
  $$P(h) = P_0 \left(1 - \frac{L h}{T_0}\right)^{5.25588}, \qquad \rho = \frac{P(h)}{R_{\text{air}} T}$$
- Sutherland dynamic viscosity and mean-chord Reynolds number ($\bar{c} = S/b$ unless overridden):
  $$\mu(T) = 1.716\times 10^{-5}\left(\frac{T}{273.15}\right)^{3/2}\frac{383.55}{T + 110.4}\ [\text{Pa·s}], \qquad Re(V) = \frac{\rho V \bar{c}}{\mu(T)}$$
- Flag `low_reynolds_warning` when $Re < 10^5$ (typical $C_{L,\max}$ and $C_{D0}$ estimates lose accuracy; Westcott et al. `arXiv:2609.07665` tested $Re \in [52\text{k}, 377\text{k}]$).

### 1.2 Parabolic Drag Polar & Optimal Speeds
$$W = mg, \qquad AR = \frac{b^2}{S}, \qquad k = \frac{1}{\pi e AR}, \qquad C_{D0,\text{eff}} = C_{D0,\text{clean}} + \Delta C_{D0,\text{boom}} + \Delta C_{D0,\text{lift\_rotors}}$$
$$C_D(C_L) = C_{D0,\text{eff}} + k C_L^2, \qquad V_{\text{stall}} = \sqrt{\frac{2W}{\rho S C_{L,\max}}}$$

| Regime | $C_L$ | $V$ | Notes |
| --- | --- | --- | --- |
| Best range ($(L/D)_{\max}$) | $\sqrt{C_{D0,\text{eff}}/k}$ | $\sqrt{\frac{2W}{\rho S C_{L,\text{range}}}}$ | $(L/D)_{\max} = \frac{1}{2\sqrt{k C_{D0,\text{eff}}}}$ |
| Best endurance (min power) | $\sqrt{3 C_{D0,\text{eff}}/k}$ | $3^{-1/4} V_{L/D,\max}$ | Maximizes $C_L^{3/2}/C_D$; flagged `min_power_stall_limited` when $C_{L,\text{endurance}} > C_{L,\max}$ |
| Carson | $C_{L,\text{range}}/\sqrt{3}$ | $3^{1/4} V_{L/D,\max}$ | $(L/D)_{\text{Carson}} = \frac{\sqrt{3}}{2}(L/D)_{\max}$ |

Closed-form identity: $\dfrac{V_{L/D,\max}}{V_{\text{min-power}}} = \dfrac{V_{\text{Carson}}}{V_{L/D,\max}} = 3^{1/4} \approx 1.316074$.

### 1.3 Cruise Power, Climb Rate (ROC), Stability & Energy Conservation
- $\eta_{\text{cruise,tot}} = \eta_{\text{prop}}\eta_{\text{motor}}\eta_{\text{esc}}$
- $P_{\text{prop,elec}} = \dfrac{P_{\text{aero,cruise}}}{\eta_{\text{cruise,tot}}}$, $P_{\text{elec,total}} = P_{\text{prop,elec}} + P_{\text{avionics}}$
- **ROC (m/s):** strictly propulsion power without mixing avionics:
  $$\text{ROC} = \frac{P_{\text{elec,max}} \cdot \eta_{\text{cruise,tot}} - P_{\text{aero,cruise}}}{W}$$
- **Stability:** $SM = \frac{x_{np} - x_{cg}}{\bar{c}}$ (target $8\text{–}12\%$), $V_{ht} = \frac{S_h l_h}{S \bar{c}}$ (target $0.35\text{–}0.50$), $V_{vt} = \frac{S_v l_v}{S b}$ (target $0.02\text{–}0.05$).
- **QuadPlane hover (Actuator Disk):**
  $$P_{\text{ideal}} = \frac{W^{3/2}}{\sqrt{2\rho A_{\text{disk,tot}}}}, \qquad P_{\text{elec,hover}} = \frac{P_{\text{ideal}}}{FM \cdot \eta_{\text{vtol,elec}}} + P_{\text{avionics}}, \qquad \text{TWR}_{\text{hover}} = \frac{N_{\text{lift}} T_{\text{max,SL}} (\rho/\rho_0)}{W}$$
- **4-Phase Energy Conservation:**
  $$E_{\text{mission,total}} = E_{\text{hover}} + E_{\text{transition}} + E_{\text{cruise}} + E_{\text{reserve}}, \qquad E_{\text{margin}} = E_{\text{pack,usable}} - E_{\text{mission,total}}$$
  - Headwind edge: if `headwind_ms >= V_cruise`, `groundspeed_ms = 0.0` and `max_range_km = 0.0` (no `Inf`/`NaN`). If `target_range_km > 0` in that state, `cruise_wh = 0.0`, `planned_cruise_time_min = 0.0`, and verdict is `REDESIGN`.
- **Battery C-rate check:** $I_{\text{phase}} = P_{\text{elec,phase}} / (N_s V_{\text{cell,nom}})$ compared against $I_{\text{cont,max}} = (C_{\text{mAh}}/1000) \cdot C_{\text{rating,cont}}$.

## 2. Initial Estimate Constants (Origin, Physical Range & Overrides)

No values are read visually from non-textual PDF plots or attributed to external `NASA/TM-2018-219895`.

| Parameter | v1 Default | Physical Range | Origin / Rationale | Explicit Override |
| --- | --- | --- | --- | --- |
| `cd0_clean` | `0.025` (FW) / `0.028` (QP) | `0.018 – 0.045` | Initial conceptual estimate for small composite UAV wing | `aerodynamics.cd0_clean` / `--cd0-clean` |
| `oswald_e` | `0.80` (FW) / `0.78` (QP) | `0.70 – 0.85` | Typical moderate-$AR$ ($7\text{–}11$) finite wing | `aerodynamics.oswald_e` / `--oswald-e` |
| `cl_max` | `1.35` (FW) / `1.30` (QP) | `1.00 – 1.60` | Unflapped airfoil at $Re \sim 1.5\text{–}3\times 10^5$ | `aerodynamics.cl_max` / `--cl-max` |
| `delta_cd0_boom` | `0.012` (QP) / `0.0` (FW) | `0.008 – 0.025` | Vertical booms/nacelles in cruise (Mathur `2301.12316`) | `quadplane.delta_cd0_boom` / `--delta-cd0-boom` |
| `delta_cd0_lift_rotors` (`stopped_aligned` / `stopped_random` / `windmilling`) | `0.006` / `0.014` / `0.026` | `0.002–0.008` / `0.008–0.020` / `0.015–0.040` | Lift-rotor cruise drag penalty; windmilling grounded in Mathur `2301.12316` | `quadplane.delta_cd0_lift_rotors_override` / `--delta-cd0-lift-rotors` |
| `ld_sensitivity_delta` | `4.0` (QP) | `0.0 – 6.0` | Westcott `2609.07665`: $\sim\pm 4$ $L/D$ rear-rotor axial effect in $J \in [0, 0.25]$ | `quadplane.ld_sensitivity_delta` / `--ld-sensitivity-delta` |
| `eta_prop` | `0.72` (FW) / `0.70` (QP) | `0.60 – 0.80` | Fixed-pitch small-UAV cruise prop estimate | `cruise_propulsion.eta_prop` |
| `eta_motor`, `eta_esc` | `0.85`, `0.95` | `0.78–0.90`, `0.92–0.98` | Brushless motor + ESC cruise efficiency | `cruise_propulsion.eta_motor` / `eta_esc` |
| `hover_fm`, `eta_vtol_elec` | `0.65`, `0.82` | `0.55–0.78`, `0.75–0.88` | Actuator-disk estimate for 12–20 in lift rotors | `quadplane.hover_fm`, `eta_vtol_elec`, or `hover_power_elec_override_w` |
| `transition_hover_power_frac`, `transition_cruise_power_frac` | `0.65`, `1.15` | `0.50–0.85`, `1.00–1.50` | Blended vertical + cruise overlap during transition | `quadplane.transition_*_power_frac` or `transition_power_elec_override_w` |

## 3. Ideal Polar vs. Real QuadPlane Transition Penalties (Divergence #2)

A clean parabolic polar with fixed $C_{D0}$ overpredicts QuadPlane cruise and transition performance:
- **Mathur & Atkins (`arXiv:2301.12316`):** wind-tunnel testing showed **windmilling (negative net thrust)** below ~50% throttle at $15\text{ m/s}$, crossflow thrust loss, extra drag from vertical booms/motors, and strong **pitch-up moment** during transition.
- **Westcott et al. (`arXiv:2609.07665`):** across $Re \in [52\text{k}, 377\text{k}]$, early transition ($J \in [0, 0.25]$) is strongly sensitive to vertical rotor axial placement: **rear upright** improved $L/D$ by ~`+4`, while **rear inverted** degraded $L/D$ by ~`-4`. The short-boom `FURU` layout maximizes $\Delta C_L/\Delta C_D$ at the cost of **cyclic super-vortex structural loads**.
- **Scope separation:** `tilt_rotor` MPC (`arXiv:2402.07375`) and `tailsitter` WLS-INDI (`arXiv:2503.02158`) control allocation are intentionally excluded from v1.

## 4. Autopilot Parameter Map & Units

All autopilot airspeed parameters below are reported in **`EAS/CAS` (`m/s`)**: $V_{\text{EAS}} = V_{\text{TAS}}\sqrt{\rho / \rho_0}$.

| Firmware | Parameter | Unit | Formula / Bound |
| --- | --- | --- | --- |
| PX4 | `FW_AIRSPD_STALL` | `m/s` (EAS/CAS) | $V_{\text{stall,EAS}}$ |
| PX4 | `FW_AIRSPD_MIN` | `m/s` (EAS/CAS) | $1.15\,V_{\text{stall,EAS}}$ |
| PX4 | `FW_AIRSPD_TRIM` | `m/s` (EAS/CAS) | $V_{\text{cruise,EAS}}$ |
| PX4 | `FW_AIRSPD_MAX` | `m/s` (EAS/CAS) | $\max(1.35\,V_{\text{Carson}},\ 1.20\,V_{\text{cruise}}) \cdot \sqrt{\rho/\rho_0}$ |
| PX4 (QP) | `VT_ARSP_TRANS` | `m/s` (EAS/CAS) | $V_{\text{trans,EAS}}$ (default $1.25\,V_{\text{stall,EAS}}$) |
| PX4 (QP) | `VT_ARSP_BLEND` | `m/s` (EAS/CAS) | $\min(V_{\text{trans}}, \max(1.15\,V_{\text{stall}}, 0.85\,V_{\text{trans}})) \cdot \sqrt{\rho/\rho_0}$ (`[FW_AIRSPD_MIN, VT_ARSP_TRANS]`) |
| ArduPlane 4.x | `AIRSPEED_MIN` | `m/s` (EAS/CAS) | $1.15\,V_{\text{stall,EAS}}$ |
| ArduPlane 4.x | `AIRSPEED_CRUISE` | `m/s` (EAS/CAS) | $V_{\text{cruise,EAS}}$ *(note: legacy ArduPlane used `TRIM_ARSPD_CM` in `cm/s`)* |
| ArduPlane (QP) | `Q_ENABLE` | flag | `1` |
| ArduPlane (QP) | `Q_ASSIST_SPEED` | `m/s` (EAS/CAS) | $1.15\,V_{\text{stall,EAS}}$ (must satisfy `Q_ASSIST_SPEED <= V_trans` and `< V_cruise`) |
| ArduPlane (QP) | `Q_TRANSITION_MS` | `ms` | Post-`AIRSPEED_MIN` lift-motor ramp-down window (`3000–5000 ms`, default `5000 ms`) |
| ArduPlane (QP) | `Q_TRANS_FAIL` | `s` | $\max(15,\ \lceil 1.5 \max(5, t_{\text{fwd,trans}})\rceil)$ |
