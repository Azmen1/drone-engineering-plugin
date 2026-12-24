# UAV Avionics Bus, Pinout & PCB Layout Reference

Quick engineering reference for Pixhawk/Dronecode interoperability and clean UAV flight-controller PCB design. Always confirm exact pinouts against your specific board and peripheral datasheets.

## 1. Pixhawk / Dronecode Standard JST-GH Connector Conventions

> **Pin 1** is traditionally marked with a red wire or PCB triangle, and carries **`+5V`** on most Dronecode JST-GH buses (never plug blindly without verifying!).

| Port | Connector | Pin 1 | Pin 2 | Pin 3 | Pin 4 | Pin 5 | Pin 6 | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **TELEM (6-pin)** | JST-GH 6P | `+5V` | `TX` (out) | `RX` (in) | `CTS` | `RTS` | `GND` | `3.3V` TTL UART; cross `TX <-> RX` |
| **CAN / DroneCAN (4-pin)** | JST-GH 4P | `+5V` | `CAN_H` | `CAN_L` | `GND` | — | — | `120 Ω` termination at physical bus ends only |
| **I2C (4-pin)** | JST-GH 4P | `+5V` | `SCL` | `SDA` | `GND` | — | — | `3.3V` logic with pull-ups (`2.2k - 4.7k` total) |
| **GPS1 / GNSS+Mag (10-pin)** | JST-GH 10P | `+5V` | `TX` | `RX` | `CAN1_H` | `CAN1_L` | `SCL` | Pins 7-10: `SDA`, `SAFETY_SW`, `SAFETY_LED`, `GND` |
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
