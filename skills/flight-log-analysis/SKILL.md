---
name: flight-log-analysis
description: >-
  Pure-stdlib UAV flight log analyzer (Phase 6a CSV engine) covering VIBE
  RMS/P95 and reset-proof accelerometer clipping, Welch radix-2 Hann FFT with
  1x/2x/8x harmonic detection, INS_HNTCH_*/IMU_GYRO_NF0_* notch
  recommendations, SoC-detrended pack_ir regression, EKF/motor/GNSS/RC
  diagnostics, and auditable threshold provenance.
---

# Flight Log Analysis Workflow (Phase 6a — CSV Analytical Engine)

Use [scripts/log_analyzer.py](scripts/log_analyzer.py) (pure Python 3 stdlib, zero external dependencies) for deterministic post-flight diagnosis over CSV exports and notch/battery feedback into tuning and sizing tools.

Consult [references/log-formats-and-thresholds.md](references/log-formats-and-thresholds.md) for accepted CSV column aliases, exact equations, threshold provenance (`verified_reference` vs `initial_estimate`), and the `ParsedFlightLog` boundary prepared for Phase 6b binary `.ulg`/`.bin` decoders.

## 1. Quick Start Commands

```bash
# Full diagnostic analysis (unified CSV, stdin, or per-topic directory)
python3 -B scripts/log_analyzer.py analyze --csv flight.csv --cells-s 6 --chemistry lipo --json
python3 -B scripts/log_analyzer.py analyze --csv-dir ./ulog_csv_export/ --hover-rpm 5400

# Focused Welch Hann FFT & notch parameter recommendations
python3 -B scripts/log_analyzer.py fft --csv flight.csv --fft-size 1024 --has-esc-telemetry

# Focused battery sag, energy & pack_ir regression (compatible with battery_opt.py)
python3 -B scripts/log_analyzer.py battery --csv flight.csv --cells-s 6 --cells-p 1

# Auditable threshold catalog & templates
python3 -B scripts/log_analyzer.py thresholds --json
python3 -B scripts/log_analyzer.py example --csv-template | python3 -B scripts/log_analyzer.py analyze --csv - --json
```

## 2. Diagnostic Scope & Phase Boundary

- **Phase 6a (this tool):** Full analytical engine over normalized or per-topic **CSV** (`ulog2csv`, Mission Planner, `mavlogdump`). Exposes a decoupled `ParsedFlightLog` / `ChannelSeries` internal contract for reuse in Phase 6b.
- **Binary `.ulg` / `.bin` rejection:** Passing PX4 `.ulg` (`ULog\x01\x12\x35`) or ArduPilot `.bin` (`0xA3 0x95`) exits cleanly with code `2` and instructs exporting to CSV; native binary decoders belong to **Phase 6b**.

## 3. Mandatory Safety & Validity Gates

- **Clipping priority:** Any positive accelerometer clipping increment (`Clip > 0`, reset-proof accumulation) forces `vibe.status = "FAIL"` and `flight_ready = false` with `CRITICAL` priority — even when `VIBE` RMS/P95 looks low.
- **Passive log limits:** Diagnoses passive flight logs offline. Active closed-loop system identification (multisine / MRFT per `NASA-20250010439`, `arXiv:2303.14573`) and full RPM factor-graph pre-integration (`arXiv:2606.19929`) are out of scope.
- **Harmonic notch guidance:** Always prefer `INS_HNTCH_MODE=3` (ESC/RPM tracking) when RPM telemetry is available (`arXiv:2606.19929`), and inspect `2x`/`8x` interactional harmonics (`arXiv:2308.04326`) alongside `1x`/blade-pass.
- **No silent battery assumptions:** `cell_dcir_est_mohm` stays `null` unless `--cells-s` is explicitly supplied, and non-positive `pack_ir_ohm <= 0` estimates are withheld from `battery_opt_compat`.
