---
name: flight-log-analysis
description: >-
  Pure-stdlib UAV flight log analyzer (Phase 6a + 6b: CSV, PX4 ULog .ulg, and
  ArduPilot DataFlash .bin) covering VIBE RMS/P95 and reset-proof accelerometer
  clipping, Welch radix-2 Hann FFT with 1x/2x/8x harmonic detection,
  INS_HNTCH_*/IMU_GYRO_NF0_* notch recommendations, SoC-detrended pack_ir
  regression, EKF/motor/GNSS/RC diagnostics, and auditable threshold provenance.
---

# Flight Log Analysis Workflow (Phase 6a + 6b — CSV, ULog `.ulg` & DataFlash `.bin`)

Use [scripts/log_analyzer.py](scripts/log_analyzer.py) with native binary decoders in [scripts/binary_log_decoders.py](scripts/binary_log_decoders.py) (pure Python 3 stdlib, zero external dependencies) for deterministic post-flight diagnosis over PX4 ULog v1 (`.ulg`), ArduPilot DataFlash (`.bin`), and CSV exports.

Consult [references/log-formats-and-thresholds.md](references/log-formats-and-thresholds.md) for binary layouts, DataFlash format scaling, accepted CSV column aliases, exact equations, threshold provenance (`verified_reference` vs `initial_estimate`), and multi-instance selection rules.

## 1. Quick Start Commands

```bash
# Auto-detected universal input (--log accepts .ulg, .bin, .csv, or binary/text stdin '-')
python3 -B scripts/log_analyzer.py analyze --log flight.ulg --cells-s 6 --chemistry lipo --json
python3 -B scripts/log_analyzer.py analyze --log flight.bin --imu-instance 1 --bat-instance 0 --json
python3 -B scripts/log_analyzer.py fft --log flight.ulg --fft-size 1024 --has-esc-telemetry
python3 -B scripts/log_analyzer.py battery --log flight.bin --cells-s 6 --cells-p 1

# CSV modes (Phase 6a compatible)
python3 -B scripts/log_analyzer.py analyze --csv flight.csv --cells-s 6 --chemistry lipo --json
python3 -B scripts/log_analyzer.py analyze --csv-dir ./ulog_csv_export/ --hover-rpm 5400

# Auditable threshold catalog & templates
python3 -B scripts/log_analyzer.py thresholds --json
python3 -B scripts/log_analyzer.py example --csv-template | python3 -B scripts/log_analyzer.py analyze --csv - --json
```

## 2. Diagnostic Scope & Binary Safety

- **Unified pipeline:** Native `.ulg` and `.bin` `struct` decoders populate the exact `ParsedFlightLog` / `ChannelSeries` contract used by the Phase 6a analytical engine — zero duplicated math.
- **Strict `--log` vs `--csv`:** `--log <path|->` auto-detects format by magic bytes (`ULog\x01\x12\x35` for PX4 `.ulg`, `0xA3 0x95` for ArduPilot `.bin`, else UTF-8 CSV). Passing a binary `.ulg`/`.bin` to `--csv` exits cleanly with code `2` instructing `--log`.
- **Fail-closed binary parsing:** Rejects truncated headers/payloads, invalid magic bytes, unsupported ULog `incompat_flags`, cyclic `'F'` definitions, conflicting DataFlash `FMT` redefinitions, non-finite payloads (`NaN` in active slots or `Inf` anywhere), regressive timestamps within any stream/instance, and oversized inputs (`--max-file-mb`, `--max-rows`).
- **Sensor instance selection:** Supports `--imu-instance`, `--bat-instance`, `--ekf-instance`, and `--gnss-instance` (defaulting to `0` or the lowest available instance; explicit missing instance exits `2`).

## 3. Mandatory Safety & Validity Gates

- **Clipping priority:** Any positive accelerometer clipping increment (`Clip > 0`, reset-proof accumulation) forces `vibe.status = "FAIL"` and `flight_ready = false` with `CRITICAL` priority — even when `VIBE` RMS/P95 looks low.
- **Passive log limits:** Diagnoses passive flight logs offline. Active closed-loop system identification (multisine / MRFT per `NASA-20250010439`, `arXiv:2303.14573`) and full RPM factor-graph pre-integration (`arXiv:2606.19929`) are out of scope.
- **Harmonic notch guidance:** Always prefer `INS_HNTCH_MODE=3` (ESC/RPM tracking with `INS_HNTCH_REF=1.0` and `INS_HNTCH_FREQ` set to the ~`0.5x` hover fundamental tracking floor) when RPM telemetry is available (`arXiv:2606.19929`), and inspect `2x`/`8x` interactional harmonics (`arXiv:2308.04326`) alongside `1x`/blade-pass.
- **No silent battery assumptions:** `cell_dcir_est_mohm` and `dcir_mohm_25c` stay `null` unless `--cells-s` is explicitly supplied, and non-positive `pack_ir_ohm <= 0` estimates are withheld from `battery_opt_compat`.
- **Cross-skill handoffs:** Feed `analyze`/`battery --json` output directly into `battery_opt.py --from-log-json <log.json|->` (or `--cell-dcir-mohm <mOhm>`) for flight-measured single-point DCIR in `dcir_fixed` mode, and route SITL/failsafe/parameter-export work to the `flight-software-sitl` skill.
