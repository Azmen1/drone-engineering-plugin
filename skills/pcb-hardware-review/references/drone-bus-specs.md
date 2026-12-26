# UAV Avionics Bus, Pinout & PCB Layout Reference

Quick engineering reference for Pixhawk/Dronecode interoperability and clean UAV flight-controller PCB design. Always confirm exact pinouts against your specific board and peripheral datasheets.

## 1. Pixhawk / Dronecode Standard JST-GH Connector Conventions

> **Pin 1** is traditionally marked with a red wire or PCB triangle, and carries **`+5V`** on most Dronecode JST-GH buses (never plug blindly without verifying!).

| Port | Connector | Pin 1 | Pin 2 | Pin 3 | Pin 4 | Pin 5 | Pin 6 | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **TELEM (6-pin)** | JST-GH 6P | `+5V` | `TX` (out) | `RX` (in) | `CTS` | `RTS` | `GND` | `3.3V` TTL UART; cross `TX <-> RX` |
| **CAN / DroneCAN (4-pin)** | JST-GH 4P | `+5V` | `CAN_H` | `CAN_L` | `GND` | — | — | `120 Ω` termination at physical bus ends only |
| **I2C (4-pin)** | JST-GH 4P | `+5V` | `SCL` | `SDA` | `GND` | — | — | `3.3V` logic with pull-ups (`2.2k - 4.7k` total) |
| **GPS1 / GNSS+Mag (10-pin)** | JST-GH 10P | `+5V` | `TX` (out) | `RX` (in) | `I2C1_SCL` | `I2C1_SDA` | `SAFETY_SW` | Pins 7-10: `SAFETY_LED`, `VDD_3V3`, `BUZZER` (`5-24V`), `GND` (Pixhawk DS-009; no CAN pins) |
| **GPS2 / Secondary GNSS (6-pin)** | JST-GH 6P | `+5V` | `TX` (out) | `RX` (in) | `I2C2_SCL` | `I2C2_SDA` | `GND` | Standard 6-pin UART+I2C GNSS port (no safety switch/buzzer) |
| **POWER / SMBus (6-pin)** | JST-GH 6P | `+5V` | `+5V` | `I_SENSE` / `SCL` | `V_SENSE` / `SDA` | `GND` | `GND` | Analog PM or I2C/SMBus smart power module |
| **DEBUG / SWD (6-pin)** | JST-SH 6P | `+3.3V_TARGET` | `TX` | `RX` | `SWDIO` | `SWCLK` | `GND` | Target `3.3V` sense (not power output on standard debuggers) |

## 2. Bus Design Rules

### DroneCAN / CAN FD
- **Topology**: Linear daisy-chain bus with very short stubs (`< 0.3 m` preferred); avoid star topologies.
- **Termination**: Exactly two `120 Ω` resistors—one at each physical end of the bus (measure `~60 Ω` between `CAN_H` and `CAN_L` when unpowered).
- **Routing**: Differential pair (`~120 Ω` differential impedance on PCB), twisted pair off-board, low-capacitance CAN ESD protection (`< 15-30 pF`, e.g., `PESD2CAN` / `NUP2105L`) at the connector.

### SPI (IMUs, OSD, Flash, Baro)
- Keep high-rate IMU SPI buses (`8 - 24 MHz`) separate from slower peripherals (OSD, SD card, external baro) to avoid interrupt jitter and bus stalls.
- Route `SCK`, `MOSI`, `MISO`, `CS` over an unbroken `GND` plane; add `22 - 33 Ω` series source damping on `SCK`/`MOSI` if traces exceed `~25-30 mm`.
- Place `10k - 47k` pull-up resistors on every SPI `CS` line so floating chips do not drive `MISO` during MCU reset or SWD flashing.

### I2C (Magnetometer, Barometer, Airspeed, Rangefinder)
- Calculate `Rp_min` and `Rp_max` from `Vdd`, sink current (`3 mA` standard/fast, `20 mA` fast-plus), and total bus capacitance (`C_bus`). Use [scripts/pcb_trace_calc.py](../scripts/pcb_trace_calc.py) (`i2c` subcommand).
- Beware **cumulative pull-ups**: if FC, GNSS/compass puck, and airspeed sensor each have `4.7k` pull-ups in parallel, equivalent resistance drops to `~1.57k` (or lower!), degrading `V_OL` or exceeding sink limits.

### Power Tree & ADC Protection
- Size battery voltage dividers so `V_ADC_max <= 3.0 - 3.15 V` at `S * 4.25 V` (or `4.35 V` LiHV) with a `10-100 nF` filter cap and Schottky/Zener clamp to `3.3V` rail.
- Always power IMUs and `VDDA` from a dedicated low-noise LDO (`PSRR >= 60 dB` at switching frequencies) fed from an intermediate `5V` buck rail—never directly from raw `VBAT` or the noisy `5V` servo/companion rail.
- Never let a flight controller's `5V` USB diode backfeed servos/motors or high-power companion computers; isolate `5V_USB`, `5V_FC`, and `5V_SERVO/COMPANION`.

## 3. Verified Reference Specifications & Automated Audit Provenance (`kicad_audit.py`)

Automated static checks in [scripts/kicad_audit.py](../scripts/kicad_audit.py) run read-only over KiCad 6/7/8/9 S-expressions (`.kicad_sch`, `.kicad_pcb`), reusing [scripts/pcb_trace_calc.py](../scripts/pcb_trace_calc.py) without duplicating IPC-2221/IPC-2221B/TI-SLVA689 constants. They complement—and do **not** replace—full `kicad-cli` ERC/DRC.

| Reference Document | Verified Parameter / Equation | Scope & Caveats |
| --- | --- | --- |
| **TI SLVA689A / NXP UM10204** | $R_{P(\min)}=(V_{DD}-V_{OL(\max)})/I_{OL}$, $R_{P(\max)}=t_r/(0.8473\,C_b)$; Fast-mode example (`3.3 V`, `0.4 V`, `3 mA`, `200 pF`): **966.67 Ω – 1770.33 Ω**; for **`VDD <= 2.0 V`** (`UM10204`): $V_{OL(\max)}=0.2\,V_{DD}$ (`0.36 V` @ `1.8 V`), $I_{OL}=2\text{ mA}$ → **720 Ω** | Multi-board UAV buses must evaluate cumulative parallel equivalent $R_{\text{eq}} = (\sum 1/R_k)^{-1}$ across all non-DNP pull-ups. |
| **DS-009 / DS-010** | **1.5 kΩ** embedded I²C pull-up on autopilot/FMUM; controlled impedance targets: **50 Ω SE** (RF), **90 Ω diff** (USB), **100 Ω diff** (Ethernet); JST-GH Pin 1 `+5V` / last pin `GND` (non-DEBUG) | Pass `--bus-standard ds009\|ds010` or `--include-autopilot-i2c-pullup` to include the 1.5 kΩ internal pull-up. *Editorial caveat:* `DS-009` extracted text contains a `"0-50A"` typo on the `VOLTAGE` sense line; do not hardcode voltage scaling from it. |
| **STM32-AN4488 Rev 7** | `100 nF` per `VDD` pin; **`100 nF + 1 µF`** on `VDDA`/`VREF+` (+ optional ferrite bead); `VCAP1/2` (`1.8–4.7 µF`) and `PA0` supply-tie guard | Pin/regulator checks (`VCAP1/2`, `PA0`) apply **only** to **STM32F4** (`--mcu stm32f4` or auto-detected). Do not apply to **STM32H7** (`DS-012`) or **i.MX RT1176** (`DS-020`), which have distinct power architectures; unverified graphical pinouts from `DS-012`/`DS-020` are intentionally not encoded. |
| **u-blox ZED-F9P (`UBX-18010802` §8.9)** | Low-capacitance RF ESD protection (`PESD0402-140`, `0.25 pF`) and isolation from switching DC-DC/digital noise | High-capacitance TVS parts (e.g., `SMBJ`/`SMAJ`/`PESD2CAN`/`NUP2105`) on RF lines are flagged `FAIL`. |
| **IPC-2221 / IPC-2221B Table 6-1** | Trace width & B1/B2/B4 spacing (incl. `> 500 V` linear formulas) imported directly from `pcb_trace_calc.py` | IPC-2152 plane-coupled width factors (`0.65` external / `0.55` internal relative to the external IPC-2221 baseline in `pcb_trace_calc.py`) ensure internal plane-coupled width `<=` external width. Internal policy ratios (`hv_tight_margin_factor=1.5`, `i2c_asymmetry_pct=20%` in `kicad_audit.py`) are fixed model constants; `via_amp_a=1.2 A`, CFRP mounting-hole margins (`1.5 mm`/`3.0 mm`), RF switching spacing (`3.0 mm`/`5.0 mm`), IPC-2141 first-order impedance (`±15%`, domain-guarded to `5.98h/(0.8w+t) > 1` and `0.1 <= w/h <= 2.0`), and diff-pair skews (`1.0`/`0.5`/`5.0 mm`) are labeled `initial_estimate` and overridable via CLI or `--config`. |
