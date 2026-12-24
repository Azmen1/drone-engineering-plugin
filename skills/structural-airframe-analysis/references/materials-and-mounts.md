# UAV Structural Materials, Mounting Patterns & Fastener Reference

Reference values for preliminary UAV structural sizing and DFM checks. Always verify final design allowables against supplier/manufacturer material datasheets and coupon tests.

## 1. Common UAV Structural Materials (Typical Baseline Properties)

| Material | Density (`g/cm^3`) | Tensile / Flexural Strength (`MPa`) | Elastic Modulus `E` (`GPa`) | Thermal Limit (`HDT`, `deg C`) | Notes & Recommended Safety Factor |
| --- | --- | --- | --- | --- | --- |
| **CFRP Plate (Quasi-Isotropic 0/90/+-45)** | `1.50 - 1.60` | `450 - 600` | `45 - 55` | `> 120` (resin dep.) | Conductive! Insulate from PCB/VBAT. `SF >= 2.0` |
| **CFRP Tube (UD / Roll-Wrapped)** | `1.55` | `600 - 1000` (axial) | `70 - 110` (axial) | `> 120` | Weak in radial crushing—use internal plugs/sleeves at clamps. `SF >= 2.0` |
| **Aluminum 6061-T6** | `2.70` | `276` (yield) / `310` (UTS) | `68.9` | `> 200` | Good CNC machinability, motor mounts, landing hubs. `SF >= 1.8` |
| **Aluminum 7075-T6** | `2.81` | `434 - 503` (yield) | `71.7` | `> 180` | High strength-to-weight CNC brackets/gimbals. `SF >= 1.8` |
| **PA12-CF (Carbon-Filled Nylon, FDM/SLS)** | `1.15 - 1.25` | `60 - 85` (XY) | `4.5 - 6.5` (XY) | `140 - 170` | Stiff, heat resistant; moisture-sensitive when printing. `SF >= 2.5` |
| **ASA / ABS (FDM)** | `1.05 - 1.07` | `35 - 45` (XY) | `1.8 - 2.2` | `85 - 95` | UV-resistant enclosures, canopies, GPS masts. `SF >= 2.5` |
| **PETG (FDM)** | `1.27` | `45 - 50` (XY) | `2.0 - 2.2` | `65 - 75` | Tough, easy to print; keep away from hot ESC/motor mounts. `SF >= 2.5` |
| **TPU 95A (FDM)** | `1.20` | `25 - 35` (elong. >300%) | `0.02 - 0.05` | `80+` | Camera/antenna mounts, skids, bumpers (not rigid arms). |
| **PLA** | `1.24` | `50 - 60` | `3.0 - 3.5` | `50 - 55` | Avoid for flight parts (low HDT, brittle fracture, UV creep). |

> **Anisotropy rule (FDM):** Z-axis interlayer strength is typically `40-65%` of XY strength. Orient arms, motor mounts, and clamps so bending loads run parallel to printed layers.

## 2. Standard UAV Mounting Hole Patterns

### Flight Controller / ESC / Companion Stacks (Square, `mm`)
- **Micro / Whoop**: `16 x 16 mm` (M2)
- **Mini**: `20 x 20 mm` (M2 or M3)
- **Standard**: `30.5 x 30.5 mm` (M3 — most 5"-10" FCs, 4-in-1 ESCs, PDBs)
- **Heavy / Industrial**: `45 x 45 mm` (M3/M4) or Cube/Pixhawk carrier footprints

### Brushless Motor Bolt Circles (`mm`)
- **Micro (`11xx - 14xx`)**: `9 x 9 mm` or `12 x 12 mm` (M2)
- **5"–7" (`22xx - 28xx`)**: `16 x 16 mm` or `16 x 19 mm` (M3)
- **Heavy-lift (`31xx - 50xx+`)**: `19 x 19 mm`, `25 x 25 mm`, or `30 x 30 mm` (M3/M4)
- Always verify motor shaft/circlip center bore clearance (`5-8 mm` typical center cutout) so the bottom shaft circlip does not rub the arm plate.

## 3. Fasteners, Tolerances & CFRP Edge Rules (`mm`)

| Thread | Clearance Hole (Close / Normal) | Thread-Forming / Tap Pilot (Al) | Brass Heat-Set Insert Hole (Typical) | Minimum Wall Around Insert |
| --- | --- | --- | --- | --- |
| **M2** | `2.2` / `2.4` | `1.6` | `3.2` (for OD `3.5`) | `>= 1.5` |
| **M3** | `3.2` / `3.4` | `2.5` | `4.0 - 4.2` (for OD `4.6 - 5.0`) | `>= 2.0` |
| **M4** | `4.3` / `4.5` | `3.3` | `5.6` (for OD `6.0 - 6.3`) | `>= 2.5` |

- **3D print fit allowances (FDM)**: Add `+0.15 to +0.25 mm` radial clearance for sliding/slip fits (`+0.3 to +0.5 mm` total diameter) and `+0.05 to +0.10 mm` for snug press fits depending on printer calibration.
- **CFRP hole spacing & edge distance**:
  - Edge distance (hole center to plate edge): `>= 2.5 x D` (e.g., `>= 7.5 mm` for an M3 hole where structural loads are carried).
  - Center-to-center hole spacing: `>= 3.0 x D`.
  - Use large-OD washers or load-spreader plates under socket-head screws on thin carbon plates (`<= 2 mm`) to prevent pull-through and delamination.
  - Seal raw CNC-milled CFRP edges with thin CA glue or epoxy if operating in humid/marine environments, and deburr with wet sanding (wear dust protection).
