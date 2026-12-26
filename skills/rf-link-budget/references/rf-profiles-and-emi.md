# RF Link Budget, Profiles, Multipath & GNSS Coexistence Reference

> Scope: Pure-stdlib analytical RF link budget, Fresnel clearance, radio horizon, advisory regulatory check, and onboard GNSS coexistence audit. Does **not** perform ray tracing, DEM/SRTM terrain propagation, antenna S-parameter simulation, or extrapolate mmWave coefficients (`arXiv:1707.04621`) to sub-6 GHz.

## 1. Exact Equations & Units

### 1.1 Fundamental Constants
- Speed of light: $c = 299\,792\,458\text{ m/s}$ (exact SI)
- Boltzmann constant: $k_B = 1.380649\times 10^{-23}\text{ J/K}$ (exact SI 2019)
- Mean Earth radius (IUGG): $R_E = 6\,371\,000\text{ m}$; standard atmospheric refractivity $k = 4/3 \Rightarrow R_{\text{eff}} = k R_E \approx 8\,494\,666.67\text{ m}$

### 1.2 Friis, FSPL (ITU-R P.525), EIRP & Fade Margin
$$\lambda = \frac{c}{f_{\text{MHz}}\cdot 10^6}\ [\text{m}], \qquad \text{FSPL}_{\text{dB}} = 20\log_{10}\!\left(\frac{4\pi d_{\text{m}}}{\lambda}\right) = 20\log_{10}(d_{\text{km}}) + 20\log_{10}(f_{\text{MHz}}) + 32.44778\dots$$

$$\text{EIRP}_{\text{dBm}} = P_{\text{tx,dBm}} - (L_{\text{tx,cable}} + L_{\text{tx,conn}}) + G_{\text{tx,dBi}}$$

$$P_{\text{rx,dBm}} = \text{EIRP}_{\text{dBm}} + G_{\text{rx,dBi}} - (L_{\text{rx,cable}} + L_{\text{rx,conn}}) - \text{FSPL}_{\text{dB}} - \gamma_{\text{atm}} d_{\text{km}} - L_{\text{extra,fixed}}$$

$$M_{\text{fade,dB}} = P_{\text{rx,dBm}} - S_{\text{rx,dBm}}$$

- **Polarization loss $L_{\text{pol}}$:** `matched` = `0.0 dB`; `linear_circular` = $10\log_{10}(2) \approx 3.0103\text{ dB}$; `linear_angle` = $-20\log_{10}(\cos\theta)$ for $\theta \in [0^\circ, 85^\circ)$; `custom` = explicit value $\ge 0\text{ dB}$.
- **Max range inversion:** $\text{MAPL}(M) = \text{EIRP} + G_{\text{rx}} - L_{\text{rx,feed}} - L_{\text{extra,fixed}} - S_{\text{rx}} - M$. Closed-form when $\gamma_{\text{atm}} = 0$; dynamically bracketed bisection in $\log_{10}(d_{\text{km}})$ when $\gamma_{\text{atm}} > 0$.
- **Thermal noise (when `bandwidth_hz` provided):** $N_{kTB} = 10\log_{10}(k_B T_{\text{K}} B_{\text{Hz}} \cdot 1000)\ [\text{dBm}]$. Ideal `snr_vs_ktb_db = P_rx - N_kTB` is always kept distinct from `effective_noise_floor_dbm = N_kTB + NF` and `snr_effective_db = P_rx - (N_kTB + NF)` (both `null` when `rx_noise_figure_db` is omitted).

### 1.3 1st Fresnel Zone, Earth Curvature & Radio Horizon
For total path $D = d_1 + d_2$:
$$r_1(d_1) = \sqrt{\frac{\lambda\, d_{1,\text{m}}\, d_{2,\text{m}}}{D_{\text{m}}}}\ [\text{m}], \qquad h_{\text{bulge}}(d_1) = \frac{d_{1,\text{m}}\, d_{2,\text{m}}}{2 k R_E}\ [\text{m}]$$
$$d_{\text{horizon,m}} = \sqrt{2 k R_E h_{\text{tx}}} + \sqrt{2 k R_E h_{\text{rx}}}\ [\text{m}]$$

- Required clearance defaults to `60%` of $r_1$ (`min_fresnel_clearance_fraction = 0.60`).
- Curved-Earth ($k = 4/3$) **ground grazing check** solves for the minimum normalized clearance fraction along the link via bisection when both antennas are $> 0\text{ m AGL}$. If either antenna is at `0.0 m AGL`, `clearance_fraction` is assigned `0.0` directly (without dividing by $r_1 = 0$) and `grazing_warning = true`.

## 2. Preset Provenance & Initial Estimates

No values are read visually from non-textual PDF plots or attributed to external `NASA/TM-2018-219895`.

| Profile / Constant | Value | Status | Source / Range |
| --- | --- | --- | --- |
| `elrs_915_50hz` | `915 MHz`, `S_rx = -120 dBm` | `verified_reference` | `roadmap-melhorias.md` Fase 5; ELRS 915 range `-123` to `-111 dBm` (`analise-referencias.md` §3.4). TX default `20 dBm` is an initial estimate. |
| `elrs_2400_50hz` | `2440 MHz`, `S_rx = -115 dBm` | `verified_reference` | Long-range endpoint of ELRS 2.4 GHz (`-115` to `-101 dBm`, `analise-referencias.md` §3.4). TX default `20 dBm` is an initial estimate. |
| `pmddl2450_4mhz_bpsk` | `2450 MHz`, `+30 dBm`, `-102.5 dBm`, `4 MHz` | `verified_reference` | `02-Benchmarks` / `roadmap-melhorias.md` Fase 5 (BPSK 1/2). |
| `doodle_rm2450` | `2450 MHz`, `+30 dBm` (`S_rx = -98 dBm`, `3 MHz`) | TX verified / RX+BW estimate | `+30 dBm` from `02-Benchmarks`; `S_rx` (`-105` to `-85 dBm`) and BW must be verified in Doodle Labs datasheet. |
| `crossfire_915` | `915 MHz`, `20 dBm`, `-120 dBm` | `initial_estimate_verify_datasheet` | Typical range `-130` to `-110 dBm`; verify mode in TBS datasheet. |
| `rfd900x` | `915 MHz`, `30 dBm`, `-110 dBm` | `initial_estimate_verify_datasheet` | Typical range `-121` to `-95 dBm` depending on air data rate; verify RFDesign datasheet. |
| `dji_o3_5800` | `5800 MHz`, `25 dBm`, `-90 dBm`, `20 MHz` | `initial_estimate_verify_datasheet` | Typical range `-96` to `-82 dBm`; output varies by region (`14–30 dBm`). |
| Feed / antenna defaults | `2 dBi`, `0.5 dB` cable + `0.5 dB` conn | `initial_estimate_verify_datasheet` | Override via `--tx-gain-dbi`, `--tx-cable-loss-db`, `--tx-conn-loss-db`, etc. |
| `atmospheric_loss_db_per_km` | `0.0 dB/km` | neutral default | Override explicitly for rain/fog tests; sub-6 GHz clear air is typically `< 0.05 dB/km`. |
| `gnss_signal_dbm` | `-166.0 dBm` | `verified_reference` | `[-167, -165] dBm` (`analise-referencias.md` §3.4). |

*(Qualitative industrial benchmark: **Herelink 1.1** is documented in `02-Benchmarks` as **20 km FCC vs. 12 km CE**, illustrating the real range penalty of stricter regional EIRP limits; no unverified dBm sensitivity is fabricated for it.)*

## 3. Divergence #3 — Ideal FSPL vs. Real A2G Channel
- **Khawaja et al. (`arXiv:1707.04621`):** Ray-tracing at 28/60 GHz shows A2G links follow **two-ray** fading with height in open/rural/maritime environments, while tall urban scatterers introduce strong fluctuations above ideal FSPL.
- **Boundary:** mmWave path-loss coefficients are **not** extrapolated numerically to sub-6 GHz (`915 MHz / 2.4 GHz / 5.8 GHz`). Instead, the tool enforces a **`15–25 dB` fade margin** (`>= 25 dB` advisory in `urban` environments) and checks flat-earth ground grazing.

## 4. Regional ISM EIRP Reference Sub-Bands (Advisory)
Checks compare **effective `eirp_dbm`** (reporting `tx_plus_gain_dbm` separately as the no-loss upper bound):
- **`fcc`**: `902–928 MHz` (`36 dBm`), `2400–2483.5 MHz` (`36 dBm`), `5725–5850 MHz` (`36 dBm`)
- **`ce`**: `863–870 MHz` (`14 dBm`), `2400–2483.5 MHz` (`20 dBm`), `5725–5875 MHz` (`14 dBm`) — note `902–928 MHz` is **unmapped** under CE
- **`anatel`**: `902–907.5` / `915–928 MHz` (`36 dBm`), `2400–2483.5 MHz` (`36 dBm`), `5725–5850 MHz` (`36 dBm`)
- Out-of-band frequencies return `ism_band_matched: null`, `reference_eirp_limit_dbm: null`, and `exceeds_reference_limit: false` unless `--eirp-limit-dbm` is explicitly passed.

## 5. Onboard RF / GNSS Coexistence & EMI Checklist
- **Reference sources:** `u-blox ZED-F9P Integration Manual (UBX-18010802, R02)` §8.9, `Spanghero et al. (arXiv:2405.07611)`, and `Pixhawk Radio Interface Standard (DS-017)` (`10–20 V` Ethernet radio envelope context).
- **Spectral checks:** TX harmonics (`1st–5th`), **IMD2** ($|f_1 \pm f_2|$), and **IMD3** difference and sum products ($|2f_1 - f_2|$, $|2f_2 - f_1|$, $2f_1 + f_2$, $2f_2 + f_1$) against GNSS L1 (`1575.42 MHz`), L2 (`1227.60 MHz`), and L5 (`1176.45 MHz`).
- **Coupling & thresholds:**
  - Near-field / far-field boundary: $d_{\text{nf}} = \max(2 D_{\text{ant}}^2 / \lambda, 2\lambda)$, evaluated as the worst case across TX and optional TX2 (far-field FSPL is clamped $\ge 0\text{ dB}$ inside the near field to forbid passive gain).
  - OOB blocking estimate vs. `--gnss-oob-blocking-dbm` (default `-20.0 dBm`, initial estimate `[-30, 0] dBm`).
  - In-band GNSS spurious power at worst-case L5 (`1176.45 MHz`, lowest FSPL) vs. `--gnss-jam-threshold-dbm` (default `-130.0 dBm`, initial estimate `[-140, -110] dBm`), using explicit `--spurious-rejection-db`, `--tx-spur-gain-dbi`, and `--gnss-inband-gain-dbi`.
- **Hardware mitigations:** monitor `UBX-MON-RF` during bench TX sweeps; fit low-capacitance RF ESD (`PESD0402-140`, `0.25 pF`); keep 50 Ω controlled-impedance RF traces; maximize separation from VTX/ESC/DC-DC/USB3 noise sources.
