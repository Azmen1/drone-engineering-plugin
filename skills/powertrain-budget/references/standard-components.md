# UAV Standard Powertrain & Wiring Reference

Reference guidelines for preliminary powertrain sizing. Always confirm exact motor thrust-stand curves, ESC thermal limits, and battery cell internal resistance (`IR`) before finalizing hardware.

## 1. Target Design Guidelines by UAV Class

| UAV Class | Target TWR (`T_max / AUW`) | Target Hover Throttle | Standard Chemistry | Usable Depth of Discharge (`DoD`) |
| --- | --- | --- | --- | --- |
| **Endurance / Mapping / Inspection** | `2.0 - 2.6 : 1` | `35 - 45%` | Li-Ion (`21700` / `18650`) or High-Density LiPo | `80 - 85%` (mind voltage sag cutoff) |
| **Heavy-Lift / Cinema / Cargo** | `2.5 - 3.2 : 1` (`>= 1.5:1` engine-out for hex/octo) | `32 - 42%` | High-discharge LiPo (`6S - 12S`) | `75 - 80%` |
| **Agile / Freestyle / FPV** | `4.0 - 8.0+ : 1` | `20 - 32%` | High-C LiPo / LiHV | `75 - 80%` |
| **Coaxial (X8 / Y6)** | `2.3 - 3.0 : 1` (apply `10-15%` thrust/efficiency penalty) | `35 - 45%` | High-discharge LiPo | `75 - 80%` |

## 2. Battery Cell Voltage Reference (`V` per cell)

| State | Standard LiPo (`3.7 V` nom) | LiHV (`3.8 V` nom) | Li-Ion (`3.6 V` nom, e.g. Molicel P42A/P45B) |
| --- | --- | --- | --- |
| **Fully Charged (100%)** | `4.20 V` | `4.35 V` | `4.20 V` |
| **Nominal** | `3.70 V` | `3.80 V` | `3.60 V` |
| **Storage** | `3.80 - 3.85 V` | `3.85 V` | `3.65 - 3.75 V` |
| **Low-Battery Warning (under load)** | `3.50 - 3.55 V` | `3.55 - 3.60 V` | `3.10 - 3.20 V` |
| **Critical / Land-Now (under load)** | `3.30 - 3.35 V` | `3.35 - 3.40 V` | `2.80 - 2.90 V` |

> **Threshold domain distinction:** Under-load telemetry warnings (`log_analyzer.py`) use `3.50 V/cell` (LiPo/LiHV), whereas pre-sag `20%`-SoC open-circuit baselines in `battery_opt.py` and `uav_physics_sim.py` use `3.45 V/cell` (LiPo) and `3.50 V/cell` (LiHV). Similarly, `4.20 V/cell` is nominal full charge (`BAT1_V_CHARGED` in `uav_export.py`), while `4.25 V/cell` in `pcb_trace_calc.py` and `kicad_audit.py` adds a conservative ADC over-charge protection margin.
>
> **Li-Ion note:** High-drain `21700` cells (e.g., Molicel P42A/P45B) typically support `~30-45 A` continuous per parallel cell (`1P`), whereas high-capacity `18650`/`21700` energy cells may only support `10-15 A` continuous before severe voltage sag and overheating. Check real continuous cell discharge rating, not marketing peak numbers.

## 3. Silicone Wire AWG Ampacity & Resistance (Chassis/Air-Cooled UAV Leads)

Values below are practical UAV air-cooled guidelines for short `200 deg C` silicone-insulated runs (keep total round-trip voltage drop at peak `< 3-5%` of `V_nom`).

| Wire Gauge (`AWG`) | Cross Section (`mm^2`) | DC Resistance (`mOhm/m` @ 20 C) | Practical Continuous (`A`) | Short Burst (`A`) | Typical Use |
| --- | --- | --- | --- | --- | --- |
| **8 AWG** | `8.37` | `2.06` | `130 - 170` | `220+` | High-current heavy-lift / `AS150` main battery leads |
| **10 AWG** | `5.26` | `3.28` | `90 - 120` | `160+` | Main battery leads on heavy-lift (`XT90`/`AS150`) |
| **12 AWG** | `3.31` | `5.21` | `60 - 80` | `120` | Main battery leads `5"-10"` (`XT60`/`XT90`) |
| **14 AWG** | `2.08` | `8.29` | `40 - 55` | `85` | Sub-micro/5" battery (`XT60`) or large ESC motor leads |
| **16 AWG** | `1.31` | `13.17` | `25 - 35` | `55` | `XT30` main leads or `28xx` motor phase leads |
| **18 AWG** | `0.82` | `20.95` | `16 - 22` | `35` | Small `XT30` / `22xx` motor leads / companion `5V` bus |
| **20 AWG** | `0.52` | `33.31` | `10 - 14` | `22` | Micro motors / peripheral `5V/12V` power |
| **22 AWG** | `0.33` | `52.96` | `5 - 7` | `12` | Avionics power / auxiliary payloads |

## 4. Standard UAV Connector Ratings

| Connector | Continuous Current (`A`) | Burst Current (`A`) | Recommended Wire (`AWG`) | Notes |
| --- | --- | --- | --- | --- |
| **XT30** | `30` | `40 - 45` | `16 - 18` | Micro to lightweight 3"-4" builds |
| **XT60** | `60` | `90` | `12 - 14` | Standard 5"-7" multirotors |
| **XT90 / XT90-S** | `90` | `120+` | `10 - 12` | Heavy-lift (`XT90-S` adds anti-spark resistor for `6S+`) |
| **AS150** | `150` | `200+` | `8 - 10` | High-voltage / heavy-lift (`8S - 14S`) with built-in anti-spark |
| **MR30 / MR60** | `30` / `60` | `40` / `75` | `16-18` / `12-14` | 3-pin polarized motor phase quick-disconnects |

## 5. Bulk Capacitor Sizing Guideline (ESC / PDB Rails)

- On `4S-6S` multirotors, place `470 uF - 1000 uF` low-ESR electrolytic capacitor (`35V` for `4S-6S`, `50V-63V` for `8S-12S`) directly across the ESC/PDB battery pads with the shortest possible leads.
- Add a fast unidirectional/bidirectional TVS diode (rated above `V_max` battery voltage and below buck/FET `V_ds_max`) if using long battery wires or regenerative braking (`DShot` + active braking).

## 6. Reference Li-Ion Cells, Thermal Derating & Optimal Mass Fraction (`battery_opt.py`)

All values below are nominal reference figures (`data_status: "nominal_reference"`, `gray_box_coeffs: null`). Always verify actual batch DCIR and thermal cutoff rules against the supplier datasheet before flight.

| Cell ID | Model (Format) | `V_full / V_nom / V_low / V_crit` (V) | Cap. (mAh) | Mass (g) | `I_cont` (A) | `DCIR @ 25 C` (mOhm) | `T_max` (C) | Provenance |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `p45b` | Molicel INR-21700-P45B | `4.20 / 3.60 / 3.10 / 2.80` | `4500` | `70.0` | `45` | `15.0` | `80` | `verified_in_roadmap_benchmarks` |
| `p50b` | Molicel INR-21700-P50B | `4.20 / 3.60 / 3.10 / 2.80` | `5000` | `71.0` | `60` | `12.8` *(upper bound)* | `80` | `verified_in_roadmap_benchmarks` |
| `p42a` | Molicel INR-21700-P42A | `4.20 / 3.60 / 3.10 / 2.80` | `4200` | `70.0` | `45` | `16.0` | `80` | `nominal_public_datasheet_reference` |
| `samsung_50s` | Samsung INR21700-50S | `4.20 / 3.60 / 3.10 / 2.80` | `5000` | `72.0` | `25` *(45 temp-lim)* | `14.0` | `80` | `nominal_public_datasheet_reference` |
| `ampace_jp40` | Ampace JP40 (21700 tabless) | `4.20 / 3.60 / 3.10 / 2.80` | `4000` | `70.0` | `60` | `7.0` | `80` | `nominal_public_datasheet_reference` |
| `murata_vtc6` | Murata/Sony US18650VTC6 | `4.20 / 3.60 / 3.10 / 2.80` | `3000` | `46.6` | `15` *(30 temp-lim)* | `20.0` | `80` | `nominal_public_datasheet_reference` |

### Default Piecewise-Linear Thermal Derating Anchors (`[-40, 60] C`)

| Ambient Temp (C) | `-40` | `-20` | `0` | `25` | `45` | `60` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Capacity Factor `k_C(T)` | `0.60` | `0.78` | `0.85` | `1.00` | `1.00` | `1.00` |
| DCIR Multiplier `k_R(T)` | `3.50` | `2.50` | `1.50` | `1.00` | `0.85` | `0.80` |

### Optimal Battery Mass Fraction & Optional Gray-Box (`arXiv:2109.04741`)
- Under momentum hover scaling `P ~ m^(3/2)` with coupled structural mass fraction `alpha = m_struct / m_total`: `chi*(alpha) = (2/3)*(1 - alpha)` (`33.3%` for clean-sheet `alpha = 0.50`; `66.7%` unconstrained / `33.3%` 50%-elasticity knee for fixed airframe `alpha = 0`).
- Optional gray-box resistance model (activated only with user-supplied calibrated parameters): `R0_cell(P_cell, C_cell) = max(b0 + b1*P_cell + b2*C_cell, R_min)` with `P_cell` in `W`, `C_cell` in `Ah`, and `b0`/`R_min` in `ohm`.
