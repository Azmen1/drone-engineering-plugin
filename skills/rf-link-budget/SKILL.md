---
name: rf-link-budget
description: >-
  UAV RF link budget, ITU-R P.525 FSPL, EIRP, fade margin, max range inversion,
  60% 1st Fresnel zone clearance, 4/3 Earth radio horizon, regional EIRP
  advisories, and onboard RF/GNSS coexistence and desense analysis.
---

# RF Link Budget, Fresnel Zone & GNSS Coexistence Workflow

Use [scripts/rf_link_calc.py](scripts/rf_link_calc.py) (pure Python 3 stdlib) for deterministic UAV radio link sizing, Fresnel/horizon checks, distance sweeps, and onboard RF/GNSS coexistence audits.

Consult [references/rf-profiles-and-emi.md](references/rf-profiles-and-emi.md) for exact SI/dB equations, profile provenance (`verified_reference` vs `initial_estimate_verify_datasheet`), A2G multipath caveats (`arXiv:1707.04621`), regional ISM advisories (`FCC`/`CE`/`Anatel`), and the GNSS *desense* checklist (`UBX-18010802`, `arXiv:2405.07611`).

## 1. Inspect Profiles or Export a Preset JSON

```bash
python3 -B scripts/rf_link_calc.py profiles
python3 -B scripts/rf_link_calc.py example --preset pmddl2450_4mhz_bpsk > link.json
```

Override any initial estimate (`tx_power_dbm`, `rx_sensitivity_dbm`, gains, cable/connector losses, polarization, atmospheric loss, noise figure) via JSON or CLI flags when datasheet or bench data is available.

## 2. Run Link Analysis, Range Sweep & Fresnel Checks

1. **Full link budget (`analyze`):**
   ```bash
   python3 -B scripts/rf_link_calc.py analyze --preset elrs_915_50hz --distance-km 10 --json
   python3 -B scripts/rf_link_calc.py analyze --config link.json --region ce --environment urban
   ```
   Computes Friis/FSPL (ITU-R P.525), EIRP, received power $P_{\text{rx}}$, fade margin, exact max-range inversion (`0 dB`, minimum, target margin), optional thermal noise ($kTB$ always separated from $NF$-adjusted SNR), 60% 1st Fresnel clearance, $k=4/3$ radio horizon, ground-grazing check, and regional EIRP advisories.

2. **Distance sweep (`range-sweep`):**
   ```bash
   python3 -B scripts/rf_link_calc.py range-sweep --preset pmddl2450_4mhz_bpsk --d-min-km 1 --d-max-km 20 --steps 10
   ```

3. **Standalone Fresnel & horizon (`fresnel`):**
   ```bash
   python3 -B scripts/rf_link_calc.py fresnel --freq-mhz 2400 --distance-km 2 --d1-km 1 --tx-height-m 2 --rx-height-m 120
   ```

4. **Onboard RF / GNSS coexistence (`coexistence`):**
   ```bash
   python3 -B scripts/rf_link_calc.py coexistence --tx-freq-mhz 1250 --tx2-freq-mhz 915 --tx-power-dbm 27 --separation-m 0.15
   ```
   Audits TX harmonics (1st–5th), **IMD2** ($|f_1 \pm f_2|$), **IMD3** ($|2f_1 - f_2|$, $|2f_2 - f_1|$, $2f_1 + f_2$, $2f_2 + f_1$), near-field boundary, out-of-band coupling, and in-band GNSS spurious power against configurable thresholds (`--gnss-oob-blocking-dbm`, `--gnss-jam-threshold-dbm`).

## 3. Mandatory Safety, Regulatory & Validity Gates

- **Fade margin:** `REDESIGN` if margin `< min_fade_margin_db` (default `15 dB`) or LOS is blocked / beyond the $k=4/3$ radio horizon; `CAUTION` for `15–20 dB`, urban links `< 25 dB`, or Fresnel `< 60%`.
- **No false extrapolation:** Ideal FSPL does not model ray-traced terrain, foliage diffraction, or mmWave coefficients. Out-of-ISM frequencies return `reference_eirp_limit_dbm: null` instead of borrowing another band's limit.
- **Regulatory compliance:** EIRP checks against `fcc`/`ce`/`anatel` sub-bands are advisory only; always confirm legal limits for the specific country and modulation.
- **GNSS vulnerability:** GNSS signals arrive around `-166 dBm`. Treat any harmonic/IMD2/IMD3 collision or threshold exceedance as `REDESIGN` and monitor `UBX-MON-RF` during bench TX sweeps.
