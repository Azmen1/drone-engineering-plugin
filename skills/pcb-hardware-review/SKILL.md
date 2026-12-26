---
name: pcb-hardware-review
description: >-
  Structured schematic and PCB layout review checklist for drone flight
  controllers, PDBs, ESCs, and avionics boards (KiCad, Altium, EasyEDA).
  Use when reviewing schematics, PCB layouts, BOMs, or preparing for first power-on.
---

# UAV Schematic & PCB Hardware Review Workflow

Run this systematic audit whenever reviewing drone electronics (`.kicad_sch`, `.kicad_pcb`, PDFs/netlists, or design descriptions). Use [scripts/pcb_trace_calc.py](scripts/pcb_trace_calc.py) (`trace`, `i2c`, `divider`, `shunt`) to verify IPC-2221/IPC-2152 plane-coupled trace widths, stitching via count, HV clearances, cumulative parallel I2C pull-ups, ADC battery dividers (`BATT_VOLT_MULT`/`BAT1_V_DIV`), and current-sense shunt scaling (`BATT_AMP_PERVLT`). When KiCad 6/7/8/9 S-expression files are available, run [scripts/kicad_audit.py](scripts/kicad_audit.py) (`audit`, `inspect`, `thresholds`, `example`) for read-only automated checks across power traces/vias, HV/CFRP mounting-hole clearance, cumulative I2C pull-ups (`--bus-standard ds009|ds010` adds the autopilot 1.5 kΩ pull-up), AN4488 decoupling (with `VCAP1/2` and `PA0` strictly scoped to STM32F4 via auto-detection or `--mcu stm32f4`), RF/GNSS ESD & impedance (`50/90/100 Ω`), DroneCAN direct/split (`60+60 Ω`) termination, and Pixhawk JST-GH pin-1 polarity—it reuses `pcb_trace_calc.py` read-only and complements (does not replace) full `kicad-cli` ERC/DRC. Consult [references/drone-bus-specs.md](references/drone-bus-specs.md) for Pixhawk/Dronecode JST-GH pinouts, threshold provenance, and bus design rules. Classify every finding as **Critical** (will damage hardware or prevent boot/flight), **Major** (reliability, noise, or thermal risk), or **Minor** (DFM/maintainability improvement).

## 1. Power Tree & Protection Audit

- **Input protection**: Check max battery voltage (`S * 4.25 V` for LiPo, `4.35 V` for LiHV) plus inductive ESC kickback headroom (`>= 1.5x` peak rail rating on buck converter `Vin_max` and input caps).
- **Transient & reverse polarity**: Verify TVS diode standoff/clamping voltage, low-ESR bulk capacitance on high-current rails, and reverse-polarity protection on logic/PDB inputs.
- **Regulation & isolation**:
  - Dedicated low-noise LDO post-regulation for IMU, barometer, magnetometer, and analog `VDDA/VREF+`.
  - Companion computer (e.g., Raspberry Pi / Jetson) powered from a separate high-current regulator so brownouts or surge loads cannot reset the flight controller MCU.
  - Current/voltage sense divider ratings, ADC input clamping (`<= 3.3 V`), and Kelvin sensing on shunt resistors.

## 2. High-Current Layout & Thermal Integrity

- Verify copper weight (`1 oz` vs `2 oz+`), trace/polygon width (IPC-2152 for expected temperature rise), and via stitching across layers for battery and motor-phase paths.
- Check clearances/creepage between `VBAT+` and `GND` **and** between separate HV rails (HV-to-HV, especially on `6S-12S` designs and near carbon-fiber mounting holes). Consult [references/drone-bus-specs.md](references/drone-bus-specs.md) for the canonical Pixhawk DS-009 **GPS1 10-pin** (UART + I2C + safety switch/LED + buzzer, no CAN) vs **GPS2 6-pin** (UART + I2C) pinouts.
- Confirm mounting holes are electrically isolated (or explicitly grounded where intended) with keep-out clearance for M2/M3 screw heads and standoffs.

## 3. MCU, Clocks & Avionics Buses

- **MCU essentials**: All `VDD/VSS` pins decoupled with `100 nF` close to pins + bulk cap, `VDDA` filtered, `VCAP` capacitors per STM32 datasheet, `NRST` pull-up/cap, `BOOT0` defined state, SWD (`SWDIO`, `SWCLK`, `NRST`, `GND`) exposed for debugging.
- **Clocks**: Short, guarded HSE crystal traces with matched load capacitors and unbroken ground reference underneath.
- **SPI (IMUs / Flash / OSD)**: Separate high-rate IMU SPI bus from slow peripherals where possible; short traces, clean ground return, dedicated `CS` pull-ups so peripherals don't clash during MCU reset.
- **I2C**: Appropriate pull-up resistors (`2.2k - 4.7k` typical for 3.3V) placed once per bus (avoid double pull-ups across modules), voltage-level compatibility.
- **DroneCAN / CAN FD**: Proper transceiver (`3.3 V` or level-shifted), `120 Ω` selectable/end termination, differential pair routing (`120 Ω` nominal), ESD diode array rated for CAN bus capacitance.
- **UART / RC / Telemetry**: Verify TX-to-RX crossover on connectors, ESD protection on external connectors, and logic-level matching (`3.3 V` vs `5 V`).

## 4. Sensor Hygiene & RF/EMI Coexistence

- **IMU placement**: Near board center/mounting symmetry, away from switching inductors, high `di/dt` buck loops, and mechanical stress concentrators.
- **Barometer**: Shielded from prop-wash/direct airflow and heat sources (LDOs/buck/VTX); check for acoustic/light sensitivity (foam cover plan).
- **Magnetometer**: Keep far from high-current traces and ferromagnetic components (inductors, steel screws, buzzers); prefer external mast-mounted compass on high-current drones.
- **RF/Antenna**: Controlled impedance (`50 Ω`) for RF traces, solid ground reference, antenna keep-out zone clear of copper pours and carbon fiber.

## 5. Safe Bench Bring-Up Checklist

Include a brief bring-up sequence when the board is ready for hardware testing:
1. Visual inspection under magnification (solder bridges, IC pin-1 orientation, polarized caps/diodes).
2. Multimeter resistance check (`VBAT`, `5 V`, `3.3 V` to `GND`) before applying power.
3. First power-on with a current-limited bench PSU (e.g., `100-200 mA` limit) or smoke stopper, **with motors/ESCs disconnected**.
4. Verify all rails and ripple with an oscilloscope, then verify SWD connection and sensor `WHO_AM_I` registers.

## 6. Output Format

Deliver:
1. Prioritized Findings Table (`Severity | Subsystem | Location/Component | Issue | Recommended Fix`).
2. Verification gaps (missing datasheet checks, unverified pinmux/DMA conflicts).
3. Concise bring-up & test plan.
