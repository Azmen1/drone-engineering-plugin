# Flight Log Formats, Equations & Threshold Provenance (Phase 6a)

Reference specification for [../scripts/log_analyzer.py](../scripts/log_analyzer.py). Sources are strictly [docs/roadmap-melhorias.md](../../../docs/roadmap-melhorias.md) (Phase 6a, locked Decision #6) and pertinent sections of [docs/analise-referencias.md](../../../docs/analise-referencias.md) (`Modulo-D`, `arXiv:2308.04326`, `arXiv:2606.19929`, `arXiv:2303.14573`, `NASA-20250010439`).

> **Citation transparency note:** `NASA/TM-2018-219895` is not mirrored in the local reference archive and no internal metrics or figure constants are attributed to it. No constants are invented from non-textual PDF figures.

## 1. Input Formats & Phase 6b Integration Boundary

### 1.1 Supported Phase 6a Inputs (Pure Python 3 `csv`)
- **Unified normalized CSV** (`--csv <path>` or `--csv -` via `stdin`), supporting sparse multi-message rows (empty cells allowed only for entire absent subsystems, never for timestamps).
- **Per-topic directory** (`--csv-dir <dir>`) matching `ulog2csv` / DataFlash CSV filenames (`imu.csv`, `*sensor_gyro*.csv`, `vibe.csv`, `*vehicle_imu_status*.csv`, `bat.csv`, `*battery_status*.csv`, `ekf.csv`, `xkf4.csv`, `*estimator_innovations*.csv`, `mot.csv`, `rcou.csv`, `*actuator_outputs*.csv`, `gnss.csv`, `gps.csv`, `*vehicle_gps_position*.csv`, `rc.csv`, `rcin.csv`, `*input_rc*.csv`).
- **Explicit per-topic flags:** `--imu-csv`, `--vibe-csv`, `--bat-csv`, `--ekf-csv`, `--mot-csv`, `--gnss-csv`, `--rc-csv`.
- **Binary rejection:** Files/streams matching PX4 ULog magic `0x55 0x4C 0x6F 0x67 0x01 0x12 0x35` (`.ulg`) or DataFlash magic `0xA3 0x95` (`.bin`) fail cleanly with `exit 2` pointing to Phase 6b decoders.

### 1.2 Phase 6b Contract (`ParsedFlightLog`)
Phase 6a decouples parsing from math via two dataclasses in `log_analyzer.py`:
- `ChannelSeries(time_s: list[float], columns: dict[str, list[float]], source: str, meta: dict[str, Any])`
- `ParsedFlightLog(mode: str, sources: list[str], time_unit_used: str, subsystems: dict[str, ChannelSeries])`

Phase 6b binary `.ulg` and `.bin` `struct` decoders will populate these exact structures without duplicating any diagnostic or FFT code.

### 1.3 Deterministic Unit & Scale Rules
- **`--time-unit auto`:** Resolved strictly by column name (`*_us`, `timeus`, `timestamp` -> `us`; `*_ms` -> `ms`; `*_s` and generic fallback `t`/`time` -> `s`). Override explicitly via `--time-unit s|ms|us`.
- **Duplicate timestamps (`t_i == t_{i-1}`):** Allowed on load (strictly decreasing `t_i < t_{i-1}` and zero-duration logs where `t[-1] <= t[0]` exit `2`). Interpolation returns `y_right` when `t_right == t_left` (zero division impossible).
- **`--motor-scale auto`:** Values `> 2.0` select PWM normalization `u = clamp((pwm - motor_pwm_min) / (motor_pwm_max - motor_pwm_min), 0.0, 1.0)` (default `1000..2000 us`, validated `motor_pwm_min < motor_pwm_max`).
- **`--rc-rssi-mode auto`:** Any negative value selects `dBm`; otherwise `%`.

## 2. Core Column Aliases (Case-Insensitive)

| Subsystem | Canonical Fields | Accepted Aliases | Internal Unit |
| --- | --- | --- | --- |
| Time | `time_s` | `time_s`, `t_s`, `timestamp_s`, `time_ms`, `timestamp_ms`, `time_us`, `TimeUS`, `timestamp_us`, `timestamp`, `t`, `time` | `s` |
| `imu` | `gyro_x/y/z`, `acc_x/y/z`, `rpm`, `throttle` | `gyro_{x,y,z}`, `gyr_{x,y,z}`, `IMU.Gyr{X,Y,Z}` (plus `x/y/z` in topic-only IMU CSV); `acc_{x,y,z}`, `IMU.Acc{X,Y,Z}`; `rpm`, `motor_rpm`, `esc_rpm`, `ESC.RPM`; `throttle`, `thr_out`, `CTUN.ThO` | `rad/s`, `m/s^2`, `RPM`, `[0..1]` |
| `vibe` | `vibe_x/y/z`, `clip_0/1/2` | `vibe_{x,y,z}`, `Vibe{X,Y,Z}`, `VIBE.Vibe{X,Y,Z}`; `clip_{0,1,2}`, `Clip{0,1,2}`, `VIBE.Clip{0,1,2}`, `accel_clipping_{0,1,2}`, `clip_count` | `m/s^2`, count |
| `battery` | `volt`, `curr`, `volt_r` | `volt`, `voltage_v`, `batt_volt`, `BAT.Volt`, `voltage_filtered_v`; `curr`, `current_a`, `batt_curr`, `BAT.Curr`, `current_filtered_a`; `volt_r`, `VoltR`, `BAT.VoltR` | `V`, `A` |
| `ekf` | `vel_ratio`, `pos_ratio`, `hgt_ratio`, `mag_ratio`, `fault_flags` | `sv`/`XKF4.SV`/`ekf_vel_ratio`/`vel_test_ratio`, `sp`/`XKF4.SP`/`ekf_pos_ratio`/`pos_test_ratio`, `sh`/`XKF4.SH`/`ekf_hgt_ratio`/`hgt_test_ratio`, `sm`/`XKF4.SM`/`ekf_mag_ratio`/`mag_test_ratio`, `ekf_flags`/`XKF4.FS`/`fs` | ratio, bitmask |
| `motors` | `mot_1..mot_8` | `mot_{1..8}`, `motor_{1..8}`, `c{1..8}`, `RCOU.C{1..8}`, `output[0..7]` | `[0..1]` |
| `gnss` | `hdop`, `nsats`, `fix_type` | `hdop`/`GPS.HDop`/`eph`, `nsats`/`GPS.NSats`/`satellites_used`, `fix_type`/`GPS.Status` | ratio, count, enum |
| `rc` | `rc_rssi`, `rc_failsafe` | `rc_rssi`/`rssi`/`RCIN.RSSI`/`lq`/`link_quality`, `rc_failsafe`/`rc_lost`/`failsafe`/`rc_signal_lost` | `%` or `dBm`, `0/1` |

## 3. Exact Mathematical Formulas

### 3.1 Reset-Proof Clipping & Vibration
- Primary `vibe`: per-axis `mean`, `rms`, `std`, `p50`, `p95`, `p99`; evaluated on `max_axis(P95(vibe))`.
- Reset-proof clip accumulation per counter:
  $$\Delta \text{Clip} = \sum_{i=1}^{N-1} \begin{cases} \max(0, c_i) & \text{if } c_i < c_{i-1}\;\text{(sets } \texttt{clip\_reset\_detected=true}\text{)} \\ \max(0, c_i - c_{i-1}) & \text{otherwise} \end{cases}$$
- Raw-accel fallback (`source: "derived_from_accel"`): 0.5 s sliding-window AC standard deviation and saturation count `|a| >= accel_clip_g * 9.80665`.

### 3.2 Welch Radix-2 Cooley-Tukey Hann FFT
- Periodic Hann window: $w[n] = 0.5(1 - \cos(2\pi n / N))$, $S_1 = \sum w[n]$, $S_2 = \sum w[n]^2$.
- Single-sided Welch spectrum (50% overlap, capped by `--max-fft-windows`, default `64`, `c_k = 1` at `0, N/2`, else `2`):
  $$A^{(m)}[k] = \frac{c_k |X^{(m)}[k]|}{S_1}, \qquad P_{xx}^{(m)}[k] = \frac{c_k |X^{(m)}[k]|^2}{f_s S_2}$$
- Log-floor (`1e-30`) SNR and parabolic peak interpolation (guarded by `|denom| > 1e-12`):
  $$\delta = \text{clamp}_{[-0.5, 0.5]}\!\left(\frac{1}{2}\frac{\ln P[k-1] - \ln P[k+1]}{\ln P[k-1] - 2\ln P[k] + \ln P[k+1]}\right), \quad f_{\text{peak}} = (k + \delta)\frac{f_s}{N}$$
- Short segments: `64 <= N < fft_size` auto-reduces `n_fft` to the largest power of 2 `<= N`; `N < 64` reports `fft.status = "NOT_PRESENT"`.
- Timing jitter/duplicates trigger uniform linear resampling over the longest contiguous segment (`dt <= 2.5 * median(dt_pos)`).

### 3.3 Battery `pack_ir` Regression & Energy Integration
- 1-variable OLS (active samples `I >= min_active_curr_a`, conditioning `n >= 5` and `std(I) >= min_current_std_a`):
  $$R_{\text{ols}} = -\frac{\sum (I_i - \bar{I})(V_i - \bar{V})}{\sum (I_i - \bar{I})^2}$$
- 2-variable SoC-detrended OLS (`V = V_0 - R I - \alpha t`) selected automatically when `t_span >= 5.0 s`, `|corr(I, t)| < 0.95`, and `|det| > 1e-12`.
- Non-positive `pack_ir_ohm <= 0` raises `CAUTION` and withholds `battery_opt_compat` values as `null`. `cell_dcir_est_mohm` is computed only when `--cells-s` is provided.
- Trapezoidal integration computes `mah_used` and `wh_used`.

## 4. Threshold Provenance Summary

| Key | Default | Unit | Provenance | Override Flag / Config Key |
| --- | --- | --- | --- | --- |
| `vibe_caution_ms2` | `15.0` | `m/s^2` | `verified_reference` (`Modulo-D`) | `--vibe-caution-ms2` |
| `vibe_fail_ms2` | `30.0` | `m/s^2` | `verified_reference` (`Modulo-D`) | `--vibe-fail-ms2` |
| `vibe_clip_delta_max` | `0` | count | `verified_reference` (`Phase 6a`) | fixed critical safety rule |
| `ins_hntch_mode_rpm_ref` | `3` | enum | `verified_reference` (`arXiv:2606.19929`) | `--has-esc-telemetry` / RPM column |
| `fft_caution_amp_rads` / `fft_fail_amp_rads` | `0.25` / `0.60` | `rad/s` | `initial_estimate` | `--fft-caution-amp-rads`, `--fft-fail-amp-rads` |
| `fft_caution_snr_db` / `fft_fail_snr_db` | `15.0` / `25.0` | `dB` | `initial_estimate` | `--fft-caution-snr-db`, `--fft-fail-snr-db` |
| `ekf_caution_ratio` / `ekf_fail_ratio` | `0.5` / `1.0` | ratio | `initial_estimate` | `--ekf-caution-ratio`, `--ekf-fail-ratio` |
| `mot_sat_*`, `mot_spread_*` | `0.95`, `2/10%`, `0.12/0.25` | norm / `%` | `initial_estimate` | `--mot-sat-*`, `--mot-spread-*` |
| `sag_*`, `v_cell_*` | `15/25%`, chem defaults | `%` / `V` | `initial_estimate` | `--sag-*`, `--v-cell-*` |
| `gnss_*`, `rc_rssi_*` | `2/3/5`, `8/6`, `40/20%`, `-95/-105 dBm` | varied | `initial_estimate` | `--gnss-*`, `--rc-rssi-*` |

Run `python3 -B scripts/log_analyzer.py thresholds --json` for the complete machine-readable catalog.
