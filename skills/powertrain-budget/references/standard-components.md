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

> **Li-Ion note:** High-drain `21700` cells (e.g., Molicel P42A/P45B) typically support `~30-45 A` continuous per parallel cell (`1P`), whereas high-capacity `18650`/`21700` energy cells may only support `10-15 A` continuous before severe voltage sag and overheating. Check real continuous cell discharge rating, not marketing peak numbers.

## 3. Silicone Wire AWG Ampacity & Resistance (Chassis/Air-Cooled UAV Leads)

Values below are practical UAV air-cooled guidelines for short `200 deg C` silicone-insulated runs (keep total round-trip voltage drop at peak `< 3-5%` of `V_nom`).

| Wire Gauge (`AWG`) | Cross Section (`mm^2`) | DC Resistance (`mOhm/m` @ 20 C) | Practical Continuous (`A`) | Short Burst (`A`) | Typical Use |
| --- | --- | --- | --- | --- | --- |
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
