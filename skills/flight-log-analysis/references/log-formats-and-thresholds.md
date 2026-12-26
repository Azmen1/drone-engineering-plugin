# Flight Log Formats, Equations & Threshold Provenance (Phase 6a + 6b)

Reference specification for [../scripts/log_analyzer.py](../scripts/log_analyzer.py) and [../scripts/binary_log_decoders.py](../scripts/binary_log_decoders.py). Sources are strictly [docs/roadmap-melhorias.md](../../../docs/roadmap-melhorias.md) (Phases 6a & 6b, locked Decision #6) and pertinent sections of [docs/analise-referencias.md](../../../docs/analise-referencias.md) (`Modulo-D`, `arXiv:2308.04326`, `arXiv:2606.19929`, `arXiv:2303.14573`, `NASA-20250010439`).

> **Citation transparency note:** `NASA/TM-2018-219895` is not mirrored in the local reference archive and no internal metrics or figure constants are attributed to it. No constants are invented from non-textual PDF figures.

## 1. Input Formats & Phase 6b Native Binary Decoders

### 1.1 Supported Inputs (Pure Python 3 `struct` + `csv`)
- **Universal auto-detected log (`--log <path|->`):** Detects PX4 ULog v1 (`ULog\x01\x12\x35`), ArduPilot DataFlash (`0xA3 0x95`), or UTF-8 CSV by magic bytes (enforces extension guard for `.ulg`/`.bin` when magic mismatches).
- **Unified normalized CSV** (`--csv <path>` or `--csv -` via `stdin`), supporting sparse multi-message rows (empty cells allowed only for entire absent subsystems, never for timestamps). Passing binary `.ulg`/`.bin` to `--csv` fails cleanly (`exit 2`) pointing to `--log`.
- **Per-topic directory** (`--csv-dir <dir>`) matching `ulog2csv` / DataFlash CSV filenames (`imu.csv`, `*sensor_gyro*.csv`, `vibe.csv`, `*vehicle_imu_status*.csv`, `bat.csv`, `*battery_status*.csv`, `ekf.csv`, `xkf4.csv`, `*estimator_innovations*.csv`, `mot.csv`, `rcou.csv`, `*actuator_outputs*.csv`, `gnss.csv`, `gps.csv`, `*vehicle_gps_position*.csv`, `rc.csv`, `rcin.csv`, `*input_rc*.csv`).
- **Explicit per-topic flags:** `--imu-csv`, `--vibe-csv`, `--bat-csv`, `--ekf-csv`, `--mot-csv`, `--gnss-csv`, `--rc-csv`.

### 1.2 Decoupled Contract (`DecodedBinaryLog` → `ParsedFlightLog`)
`binary_log_decoders.py` returns `DecodedBinaryLog` / `DecodedSeries` (zero circular imports with `log_analyzer.py`), wrapped directly into:
- `ChannelSeries(time_s: list[float], columns: dict[str, list[float]], source: str, meta: dict[str, Any])`
- `ParsedFlightLog(mode: str, sources: list[str], time_unit_used: str, subsystems: dict[str, ChannelSeries], instances_selected, instances_available, binary_meta)`

Auxiliary streams (`rpm`, `throttle`, separate `sensor_accel`) are linearly interpolated with boundary clamping onto `imu.time_s` so every column satisfies `len(col) == len(cs.time_s)`.

### 1.3 PX4 ULog v1 (`.ulg`) Binary Layout
- **Header (16 B, `<7sBQ`):** `magic = b"ULog\x01\x12\x35"`, `version = 1`, `timestamp` (`uint64` µs).
- **Framing (`<HB`):** `msg_size` (`uint16`, payload only) + `msg_type` (printable ASCII `0x20..0x7E`).
- **`'B'` (`FLAG_BITS`, 40 B `<8B8B3Q`):** Rejects any unsupported `incompat_flags` (`(b[0] & 0xFE) != 0` or `b[1:] != 0`). When `DATA_APPENDED` (`b[0] & 0x01`) is set, validates strictly increasing non-zero `appended_offsets` against `total_size` (both file size and bounded `stdin` buffer length).
- **`'F'` (`FORMAT`):** Strips at most one trailing `;`, rejects internal empty fields (`;;`), treats `char[N]` as single `Ns` field (avoiding `MAX_FLAT_FIELDS` explosion), flattens arrays/nested structs with cycle (`visiting`), depth (`<= 16`), array-length (`<= 4096`), field-count (`<= 2048`), and struct-size (`<= 65535 B`) limits. Accepts both `full_size` and `stripped_size` (trailing root `_padding*` omitted) on `'D'`.
- **`'A'`/`'R'`/`'O'`/`'D'`:** Validates subscriptions, dropouts, and per-`(msg_name, multi_id)` monotonic timestamps and `--max-rows`.
- **PX4 Topic Mapping:**
  - `imu`: `sensor_gyro` (+ `sensor_accel`) or `sensor_combined`; auxiliary `rpm` (`esc_status.esc[i].esc_rpm` / `rpm.indicated_frequency_rpm`), `throttle` (`-vehicle_thrust_setpoint.xyz[2]` / `actuator_controls_0.control[3]`).
  - `vibe`: `vehicle_imu_status` (`vibe_x/y/z`, `accel_vibration_metrics[0..2]`, or scalar `accel_vibration_metric` → `vibe_x`, plus `accel_clipping[0..2]`).
  - `battery`: `battery_status` (prefers unfiltered `voltage_v`/`current_a`, falling back to `voltage_filtered_v`/`current_filtered_a`; ignores PX4 invalid sentinel `current_a == -1.0`).
  - `ekf`: `estimator_status` or `estimator_innovation_test_ratios`.
  - `motors`: `actuator_outputs` (skips `noutputs == 0` disarmed rows; filters only persistently inactive channels with global `max(col) <= 0.0` so unused AUX outputs are ignored while mid-flight motor drops to `0.0` still trigger `FAIL`; rejects `NaN` in active slots) or fallback `actuator_motors` (persistently all-`NaN` slots ignored as inactive; mid-stream `NaN` in an active slot fails closed with `exit 2`; zero active slots omits `motors` as `NOT_PRESENT`). `Inf`/`-Inf` rejected everywhere.
  - `gnss`: `vehicle_gps_position` or `sensor_gps` (optional `NaN` channels such as `hdop`/`eph` are filtered per-channel without discarding valid `fix_type`/`nsats` samples).
  - `rc`: `input_rc` (`rssi`, `rc_failsafe` / `rc_lost`).

### 1.4 ArduPilot DataFlash (`.bin`) Binary Layout
- **Framing (3 B):** `0xA3 0x95` + `msg_type` (`uint8`). Sync loss or undefined `msg_type` fails closed with byte offset.
- **`FMT` (`0x80`, 89 B total = 3 B + `<BB4s16s64s`):** Pre-registered bootstrap; identical re-definitions (including self-defining `FMT 0x80`) are accepted idempotently; conflicting re-definitions for an existing `Type` fail closed (`exit 2`). Validates `Length >= 3`, `sum(sizes) + 3 == Length`, and column count match.
- **Format Characters (Little-Endian):** `b`/`B` (1 B), `h`/`H` (2 B), `i`/`I` (4 B), `q`/`Q` (8 B), `f` (4 B), `d` (8 B), `n` (4s), `N` (16s), `Z` (64s), `c`/`C` (2 B, `× 0.01`), `e`/`E` (4 B, `× 0.01`), `L` (4 B, `× 1e-7`), `M` (1 B), plus compat `a` (`32h`, 64 B safe-skip).
- **DataFlash Message Mapping:** `IMU`/`GYR` (picks higher-rate `GYR` when `len(GYR) > len(IMU)`), `VIBE` (`Clip0..2` or single `Clip`; legacy no-instance `VIBE` maps to `0`), `BAT`/`CURR`, `XKF4`/`NKF4` (`C` instance), `RCOU` (`C1..C8` active `> 0`; all-zero omits `motors`), `GPS` (`I` instance), `RCIN`/`RSSI` (`RXRSSI × 100` if `[0..1]`), `ESC` (monotonic per instance, grouped by exact `TimeUS` maintaining latest positive RPM per instance and averaging before interpolation onto `imu.time_s`) / `RPM`, and `CTUN.ThO` (`/1000` if `> 1.5`).

### 1.5 Instance Selection & Deterministic Unit Rules
- **Instance flags:** `--imu-instance`, `--bat-instance`, `--ekf-instance`, `--gnss-instance` (default: `0` if present, else lowest available; explicit missing or negative instance exits `2`). Reported in `input_summary.instances_selected` and `input_summary.instances_available`.
- **Per-stream monotonicity:** `t_i < t_{i-1}` is rejected strictly within each `(topic/msg, instance)` stream, never comparing interleaved timestamps across distinct topics or sensors.

### 1.6 Deterministic CSV Unit & Scale Rules
- **`--time-unit auto`:** Resolved strictly by column name (`*_us`, `timeus`, `timestamp` -> `us`; `*_ms` -> `ms`; `*_s` and generic fallback `t`/`time` -> `s`). Override explicitly via `--time-unit s|ms|us`.
- **Duplicate timestamps (`t_i == t_{i-1}`):** Allowed on load (strictly decreasing `t_i < t_{i-1}` and zero-duration logs where `t[-1] <= t[0]` exit `2`). Interpolation returns `y_right` when `t_right == t_left` (zero division impossible).
- **`--motor-scale auto`:** Values `> 2.0` select PWM normalization `u = clamp((pwm - motor_pwm_min) / (motor_pwm_max - motor_pwm_min), 0.0, 1.0)` (default `1000..2000 us`, validated `motor_pwm_min < motor_pwm_max`).
- **`--rc-rssi-mode auto`:** Ignores PX4 invalid sentinel `-1`; selects `dBm` when `median < 0` or `min <= -20`, else `%`.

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
