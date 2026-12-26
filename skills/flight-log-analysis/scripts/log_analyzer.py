#!/usr/bin/env python3
"""Pure-stdlib UAV flight log analyzer (Phase 6a + 6b: CSV, PX4 ULog .ulg & ArduPilot DataFlash .bin)."""

from __future__ import annotations

import argparse
import bisect
import cmath
import csv
import dataclasses
import fnmatch
import io
import json
import math
import re
import statistics
import struct
import sys
from pathlib import Path
from typing import Any

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from binary_log_decoders import (  # noqa: E402
    DATAFLASH_MAGIC,
    ULOG_MAGIC,
    BinaryDecodeError,
    decode_dataflash_stream,
    decode_ulog_stream,
)

SCHEMA_VERSION = "1.0"
PHASE_SCOPE = "6b_csv_ulog_dataflash_engine"
G_ACCEL = 9.80665
LOG_FLOOR = 1e-30
MIN_FFT_SIZE = 64
MAX_FFT_SIZE = 8192

SUBSYSTEM_ORDER = ("vibe", "fft", "battery", "ekf", "motors", "gnss", "rc")
DATA_SUBSYSTEMS = ("imu", "vibe", "battery", "ekf", "motors", "gnss", "rc")

CHEM_CELL_DEFAULTS: dict[str, tuple[float, float]] = {
    "lipo": (3.50, 3.30),
    "liion": (3.10, 2.80),
    "lihv": (3.50, 3.35),
}

TIME_COL_ALIASES = frozenset({
    "time_s",
    "t_s",
    "timestamp_s",
    "time_ms",
    "timestamp_ms",
    "time_us",
    "timeus",
    "timestamp_us",
    "timestamp",
    "t",
    "time",
})

# Ordered aliases per (subsystem, canonical_field); index 0 = highest priority
FIELD_ALIAS_GROUPS: dict[tuple[str, str], tuple[str, ...]] = {
    # IMU
    ("imu", "gyro_x"): ("gyro_x", "gyr_x", "gyrx", "imu.gyrx", "gyro_rad[0]"),
    ("imu", "gyro_y"): ("gyro_y", "gyr_y", "gyry", "imu.gyry", "gyro_rad[1]"),
    ("imu", "gyro_z"): ("gyro_z", "gyr_z", "gyrz", "imu.gyrz", "gyro_rad[2]"),
    ("imu", "acc_x"): ("acc_x", "accx", "imu.accx", "accelerometer_m_s2[0]"),
    ("imu", "acc_y"): ("acc_y", "accy", "imu.accy", "accelerometer_m_s2[1]"),
    ("imu", "acc_z"): ("acc_z", "accz", "imu.accz", "accelerometer_m_s2[2]"),
    ("imu", "rpm"): ("rpm", "motor_rpm", "esc_rpm", "esc.rpm", "indicated_frequency_rpm"),
    ("imu", "throttle"): ("throttle", "thr_out", "ctun.tho"),
    # Vibration
    ("vibe", "vibe_x"): ("vibe_x", "vibex", "vibe.vibex", "accel_vibration_metrics[0]", "accel_vibration_metric"),
    ("vibe", "vibe_y"): ("vibe_y", "vibey", "vibe.vibey", "accel_vibration_metrics[1]"),
    ("vibe", "vibe_z"): ("vibe_z", "vibez", "vibe.vibez", "accel_vibration_metrics[2]"),
    ("vibe", "clip_0"): ("clip_0", "clip0", "vibe.clip0", "accel_clipping[0]", "accel_clipping_0", "clip_count"),
    ("vibe", "clip_1"): ("clip_1", "clip1", "vibe.clip1", "accel_clipping[1]", "accel_clipping_1"),
    ("vibe", "clip_2"): ("clip_2", "clip2", "vibe.clip2", "accel_clipping[2]", "accel_clipping_2"),
    # Battery (prefer raw voltage_v/current_a over filtered duplicates)
    ("battery", "volt"): ("volt", "voltage_v", "batt_volt", "bat.volt", "voltage_filtered_v"),
    ("battery", "curr"): ("curr", "current_a", "batt_curr", "bat.curr", "current_filtered_a"),
    ("battery", "volt_r"): ("volt_r", "voltr", "bat.voltr"),
    # EKF
    ("ekf", "vel_ratio"): ("sv", "xkf4.sv", "ekf_vel_ratio", "vel_test_ratio"),
    ("ekf", "pos_ratio"): ("sp", "xkf4.sp", "ekf_pos_ratio", "pos_test_ratio"),
    ("ekf", "hgt_ratio"): ("sh", "xkf4.sh", "ekf_hgt_ratio", "hgt_test_ratio"),
    ("ekf", "mag_ratio"): ("sm", "xkf4.sm", "ekf_mag_ratio", "mag_test_ratio"),
    ("ekf", "fault_flags"): ("ekf_flags", "xkf4.fs", "fs", "filter_fault_flags", "innovation_check_flags"),
    # GNSS (prefer dimensionless hdop over eph in meters)
    ("gnss", "hdop"): ("hdop", "gps.hdop", "eph"),
    ("gnss", "nsats"): ("nsats", "gps.nsats", "satellites_used"),
    ("gnss", "fix_type"): ("fix_type", "gps.status"),
    # RC
    ("rc", "rc_rssi"): ("rc_rssi", "rssi", "rcin.rssi", "lq", "link_quality"),
    ("rc", "rc_failsafe"): ("rc_failsafe", "rc_lost", "failsafe", "rc_signal_lost"),
}

for _m in range(1, 9):
    FIELD_ALIAS_GROUPS[("motors", f"mot_{_m}")] = (
        f"mot_{_m}",
        f"motor_{_m}",
        f"c{_m}",
        f"rcou.c{_m}",
        f"output[{_m - 1}]",
        f"control[{_m - 1}]",
    )

ALIAS_TO_FIELD: dict[str, tuple[str, str]] = {}
ALIAS_PRIORITY: dict[tuple[str, str, str], int] = {}
for _target, _aliases in FIELD_ALIAS_GROUPS.items():
    for _prio, _alias in enumerate(_aliases):
        ALIAS_TO_FIELD[_alias] = _target
        ALIAS_PRIORITY[(_target[0], _target[1], _alias)] = _prio

PX4_MOTOR_ARRAY_ALIASES = frozenset(
    {f"output[{_m}]" for _m in range(8)} | {f"control[{_m}]" for _m in range(8)}
)

# Multi-component EKF innovation columns exported by PX4 ulog2csv (used via max(abs(...)))
EKF_COMPONENT_ALIASES: dict[str, str] = {
    "gps_hvel": "vel_ratio",
    "gps_hvel[0]": "vel_ratio",
    "gps_hvel[1]": "vel_ratio",
    "gps_vvel": "vel_ratio",
    "gps_hpos": "pos_ratio",
    "gps_hpos[0]": "pos_ratio",
    "gps_hpos[1]": "pos_ratio",
    "baro_vpos": "hgt_ratio",
    "gps_vpos": "hgt_ratio",
    "ev_vpos": "hgt_ratio",
    "mag_field": "mag_ratio",
    "mag_field[0]": "mag_ratio",
    "mag_field[1]": "mag_ratio",
    "mag_field[2]": "mag_ratio",
}

GYRO_XYZ_FALLBACK = {
    "x": ("imu", "gyro_x"),
    "y": ("imu", "gyro_y"),
    "z": ("imu", "gyro_z"),
}

TOPIC_DIR_PATTERNS: list[tuple[str, tuple[str, ...]]] = [
    ("imu", ("imu.csv", "*sensor_gyro*.csv", "*sensor_combined*.csv")),
    ("vibe", ("vibe.csv", "*vehicle_imu_status*.csv")),
    ("battery", ("bat.csv", "battery.csv", "*battery_status*.csv")),
    ("ekf", ("ekf.csv", "xkf4.csv", "*estimator_status*.csv", "*estimator_innovation_test_ratios*.csv", "*estimator_innovations*.csv")),
    ("motors", ("mot.csv", "motors.csv", "rcou.csv", "*actuator_outputs*.csv", "*actuator_motors*.csv")),
    ("gnss", ("gnss.csv", "gps.csv", "*vehicle_gps_position*.csv", "*sensor_gps*.csv")),
    ("rc", ("rc.csv", "rcin.csv", "*input_rc*.csv")),
]

# Auditable catalog of all diagnostic thresholds and tuning parameters
THRESHOLD_CATALOG: dict[str, dict[str, Any]] = {
    "vibe_caution_ms2": {
        "default": 15.0,
        "unit": "m/s^2",
        "formula": "max_axis(P95(vibe)) >= vibe_caution_ms2",
        "provenance": "verified_reference",
        "source": "docs/roadmap-melhorias.md Phase 6a & docs/analise-referencias.md §3.4 (Modulo-D)",
        "override_key": "vibe_caution_ms2",
    },
    "vibe_fail_ms2": {
        "default": 30.0,
        "unit": "m/s^2",
        "formula": "max_axis(P95(vibe)) > vibe_fail_ms2",
        "provenance": "verified_reference",
        "source": "docs/roadmap-melhorias.md Phase 6a & docs/analise-referencias.md §3.4 (Modulo-D)",
        "override_key": "vibe_fail_ms2",
    },
    "vibe_clip_delta_max": {
        "default": 0,
        "unit": "count",
        "formula": "sum(max(0, Clip[i]-Clip[i-1]) or max(0, Clip[i]) on reset) > 0",
        "provenance": "verified_reference",
        "source": "docs/roadmap-melhorias.md Phase 6a (Clip > 0 triggers CRITICAL FAIL priority)",
        "override_key": None,
    },
    "accel_clip_g": {
        "default": 16.0,
        "unit": "g",
        "formula": "count(|acc_axis| >= accel_clip_g * 9.80665) > 0 (fallback when Clip* absent)",
        "provenance": "initial_estimate",
        "source": "Common +/-16g MEMS accelerometer full-scale range; override for +/-8g or +/-32g IMUs",
        "override_key": "accel_clip_g",
    },
    "fft_min_freq_hz": {
        "default": 10.0,
        "unit": "Hz",
        "formula": "f_k >= fft_min_freq_hz excluded from low-frequency attitude motion floor",
        "provenance": "initial_estimate",
        "source": "Heuristic cutoff above typical rigid-body attitude bandwidth",
        "override_key": "fft_min_freq_hz",
    },
    "fft_min_snr_db": {
        "default": 10.0,
        "unit": "dB",
        "formula": "10*log10(max(Pxx[k], 1e-30) / max(median(Pxx[f>=f_min]), 1e-30)) >= fft_min_snr_db",
        "provenance": "initial_estimate",
        "source": "Initial spectral peak detection threshold; tune to airframe noise floor",
        "override_key": "fft_min_snr_db",
    },
    "fft_caution_snr_db": {
        "default": 15.0,
        "unit": "dB",
        "formula": "peak_snr_db >= fft_caution_snr_db AND peak_amp >= fft_caution_amp_rads",
        "provenance": "initial_estimate",
        "source": "Heuristic paired SNR+amplitude gate preventing false positives on quiet gyros",
        "override_key": "fft_caution_snr_db",
    },
    "fft_fail_snr_db": {
        "default": 25.0,
        "unit": "dB",
        "formula": "peak_snr_db >= fft_fail_snr_db AND peak_amp >= fft_fail_amp_rads",
        "provenance": "initial_estimate",
        "source": "Heuristic severe tonal vibration gate; validate on target flight controller",
        "override_key": "fft_fail_snr_db",
    },
    "fft_caution_amp_rads": {
        "default": 0.25,
        "unit": "rad/s",
        "formula": "single-sided Welch Hann amplitude >= fft_caution_amp_rads paired with fft_caution_snr_db",
        "provenance": "initial_estimate",
        "source": "Conservative initial amplitude gate avoiding false CAUTION from weak residual tones",
        "override_key": "fft_caution_amp_rads",
    },
    "fft_fail_amp_rads": {
        "default": 0.60,
        "unit": "rad/s",
        "formula": "single-sided Welch Hann amplitude >= fft_fail_amp_rads paired with fft_fail_snr_db",
        "provenance": "initial_estimate",
        "source": "Conservative severe gyro-noise amplitude gate requiring filtering/balancing",
        "override_key": "fft_fail_amp_rads",
    },
    "harmonic_tol_pct": {
        "default": 5.0,
        "unit": "%",
        "formula": "|f_peak - h * f_1x| / (h * f_1x) <= harmonic_tol_pct / 100",
        "provenance": "initial_estimate",
        "source": "Relative frequency tolerance for matching 1x/2x/3x/4x/8x and blade-pass peaks",
        "override_key": "harmonic_tol_pct",
    },
    "notch_bw_ratio": {
        "default": 0.5,
        "unit": "ratio",
        "formula": "BW_Hz = min(0.5 * f_notch, max(10.0, notch_bw_ratio * f_ref)) (PX4 capped at 100.0 Hz)",
        "provenance": "initial_estimate",
        "source": "Conservative FFT-driven ArduPilot harmonic notch bandwidth (0.5 * f_ref clamped to <= 0.5 * INS_HNTCH_FREQ; frame_transform.py uses a narrower 0.25 * f_notch analytical baseline)",
        "override_key": "notch_bw_ratio",
    },
    "dt_jitter_caution_pct": {
        "default": 5.0,
        "unit": "%",
        "formula": "100 * std(dt_pos) / mean(dt_pos) > dt_jitter_caution_pct",
        "provenance": "initial_estimate",
        "source": "Triggers uniform linear resampling before FFT and raises CAUTION",
        "override_key": "dt_jitter_caution_pct",
    },
    "min_active_curr_a": {
        "default": 1.0,
        "unit": "A",
        "formula": "active battery regression samples require curr >= min_active_curr_a",
        "provenance": "initial_estimate",
        "source": "Excludes idle/disarmed baseline before pack_ir OLS regression",
        "override_key": "min_active_curr_a",
    },
    "min_current_std_a": {
        "default": 0.5,
        "unit": "A",
        "formula": "std(I_active) >= min_current_std_a required for pack_ir observability",
        "provenance": "initial_estimate",
        "source": "Conditioning guard preventing ill-posed -dV/dI regression on constant load",
        "override_key": "min_current_std_a",
    },
    "sag_caution_pct": {
        "default": 15.0,
        "unit": "%",
        "formula": "100 * (V_max - V_min) / V_max >= sag_caution_pct",
        "provenance": "initial_estimate",
        "source": "Heuristic pack voltage drop screening threshold",
        "override_key": "sag_caution_pct",
    },
    "sag_fail_pct": {
        "default": 25.0,
        "unit": "%",
        "formula": "100 * (V_max - V_min) / V_max >= sag_fail_pct",
        "provenance": "initial_estimate",
        "source": "Heuristic severe pack voltage sag threshold",
        "override_key": "sag_fail_pct",
    },
    "v_cell_caution_v": {
        "default": 3.50,
        "unit": "V/cell",
        "formula": "min(V) / cells_s < v_cell_caution_v (chemistry default: lipo=3.50, liion=3.10, lihv=3.50)",
        "provenance": "initial_estimate",
        "source": "Nominal under-load warning level aligned with battery_opt.py chemistry curves",
        "override_key": "v_cell_caution_v",
    },
    "v_cell_fail_v": {
        "default": 3.30,
        "unit": "V/cell",
        "formula": "min(V) / cells_s < v_cell_fail_v (chemistry default: lipo=3.30, liion=2.80, lihv=3.35)",
        "provenance": "initial_estimate",
        "source": "Nominal under-load critical cutoff aligned with battery_opt.py chemistry curves",
        "override_key": "v_cell_fail_v",
    },
    "ekf_caution_ratio": {
        "default": 0.5,
        "unit": "ratio",
        "formula": "max(SV, SP, SH, SM) >= ekf_caution_ratio",
        "provenance": "initial_estimate",
        "source": "Half of normalized EKF2/EKF3 innovation gate (1.0)",
        "override_key": "ekf_caution_ratio",
    },
    "ekf_fail_ratio": {
        "default": 1.0,
        "unit": "ratio",
        "formula": "max(SV, SP, SH, SM) >= ekf_fail_ratio OR fault_flags != 0",
        "provenance": "initial_estimate",
        "source": "Standard normalized EKF innovation rejection boundary (1.0)",
        "override_key": "ekf_fail_ratio",
    },
    "mot_sat_threshold": {
        "default": 0.95,
        "unit": "norm [0..1]",
        "formula": "motor sample saturated when normalized output u >= mot_sat_threshold",
        "provenance": "initial_estimate",
        "source": "Upper actuator headroom screening boundary",
        "override_key": "mot_sat_threshold",
    },
    "mot_sat_caution_pct": {
        "default": 2.0,
        "unit": "%",
        "formula": "max_motor_sat_pct > mot_sat_caution_pct",
        "provenance": "initial_estimate",
        "source": "Initial actuator saturation warning threshold",
        "override_key": "mot_sat_caution_pct",
    },
    "mot_sat_fail_pct": {
        "default": 10.0,
        "unit": "%",
        "formula": "max_motor_sat_pct > mot_sat_fail_pct",
        "provenance": "initial_estimate",
        "source": "Initial severe actuator saturation failure threshold",
        "override_key": "mot_sat_fail_pct",
    },
    "mot_spread_caution": {
        "default": 0.12,
        "unit": "norm [0..1]",
        "formula": "max(mean(u_m)) - min(mean(u_m)) > mot_spread_caution",
        "provenance": "initial_estimate",
        "source": "Mean motor output asymmetry warning (CG offset / twisted arm / weak motor)",
        "override_key": "mot_spread_caution",
    },
    "mot_spread_fail": {
        "default": 0.25,
        "unit": "norm [0..1]",
        "formula": "max(mean(u_m)) - min(mean(u_m)) > mot_spread_fail",
        "provenance": "initial_estimate",
        "source": "Severe motor output asymmetry risking saturation and yaw/attitude loss",
        "override_key": "mot_spread_fail",
    },
    "gnss_hdop_p95_caution": {
        "default": 2.0,
        "unit": "ratio",
        "formula": "P95(HDOP) > gnss_hdop_p95_caution",
        "provenance": "initial_estimate",
        "source": "Typical GNSS geometry warning level",
        "override_key": "gnss_hdop_p95_caution",
    },
    "gnss_hdop_p95_fail": {
        "default": 3.0,
        "unit": "ratio",
        "formula": "P95(HDOP) > gnss_hdop_p95_fail OR max(HDOP) > gnss_hdop_max_fail",
        "provenance": "initial_estimate",
        "source": "Typical GNSS geometry rejection level",
        "override_key": "gnss_hdop_p95_fail",
    },
    "gnss_hdop_max_fail": {
        "default": 5.0,
        "unit": "ratio",
        "formula": "max(HDOP) > gnss_hdop_max_fail",
        "provenance": "initial_estimate",
        "source": "Peak GNSS HDOP spike rejection level",
        "override_key": "gnss_hdop_max_fail",
    },
    "gnss_sats_caution": {
        "default": 8,
        "unit": "count",
        "formula": "min(nsats) < gnss_sats_caution",
        "provenance": "initial_estimate",
        "source": "Low satellite count warning threshold",
        "override_key": "gnss_sats_caution",
    },
    "gnss_sats_fail": {
        "default": 6,
        "unit": "count",
        "formula": "min(nsats) < gnss_sats_fail OR any(fix_type < 3)",
        "provenance": "initial_estimate",
        "source": "Critical GNSS satellite count / 3D fix loss threshold",
        "override_key": "gnss_sats_fail",
    },
    "rc_rssi_pct_caution": {
        "default": 40.0,
        "unit": "%",
        "formula": "min(rc_rssi) < rc_rssi_pct_caution (when rssi_mode == 'pct')",
        "provenance": "initial_estimate",
        "source": "Conservative RC percentage link warning threshold",
        "override_key": "rc_rssi_pct_caution",
    },
    "rc_rssi_pct_fail": {
        "default": 20.0,
        "unit": "%",
        "formula": "min(rc_rssi) < rc_rssi_pct_fail OR any(rc_failsafe > 0)",
        "provenance": "initial_estimate",
        "source": "Critical RC percentage link threshold",
        "override_key": "rc_rssi_pct_fail",
    },
    "rc_rssi_dbm_caution": {
        "default": -95.0,
        "unit": "dBm",
        "formula": "min(rc_rssi) < rc_rssi_dbm_caution (when rssi_mode == 'dbm')",
        "provenance": "initial_estimate",
        "source": "Conservative RC dBm link warning threshold",
        "override_key": "rc_rssi_dbm_caution",
    },
    "rc_rssi_dbm_fail": {
        "default": -105.0,
        "unit": "dBm",
        "formula": "min(rc_rssi) < rc_rssi_dbm_fail OR any(rc_failsafe > 0)",
        "provenance": "initial_estimate",
        "source": "Critical RC dBm link threshold",
        "override_key": "rc_rssi_dbm_fail",
    },
    "ins_hntch_mode_rpm_ref": {
        "default": 3,
        "unit": "enum",
        "formula": "INS_HNTCH_MODE=3, INS_HNTCH_REF=1.0, INS_HNTCH_FREQ=max(10.0, 0.5 * f_1x) when ESC/RPM telemetry is present or --has-esc-telemetry is set",
        "provenance": "verified_reference",
        "source": "docs/roadmap-melhorias.md Phase 6a & docs/analise-referencias.md §3.1 (arXiv:2606.19929)",
        "override_key": None,
    },
}

VALID_CONFIG_KEYS = {
    k for k, meta in THRESHOLD_CATALOG.items() if meta["override_key"] is not None
} | {
    "fft_size",
    "max_fft_windows",
    "blades",
    "hover_rpm",
    "hover_throttle",
    "has_esc_telemetry",
    "cells_s",
    "cells_p",
    "chemistry",
    "expected_pack_ir_ohm",
    "motor_scale",
    "motor_pwm_min",
    "motor_pwm_max",
    "rc_rssi_mode",
    "gyro_unit",
    "time_unit",
    "delimiter",
    "max_file_mb",
    "max_rows",
    "imu_instance",
    "bat_instance",
    "ekf_instance",
    "gnss_instance",
}

SEVERITY_RANK = {"NOT_PRESENT": 0, "PASS": 1, "CAUTION": 2, "FAIL": 3}
PRIORITY_RANK = {"CRITICAL": 0, "HIGH": 1, "MEDIUM": 2, "INFO": 3}


class LogError(ValueError):
    """Expected user/input error reported cleanly with exit code 2."""


# ---------------------------------------------------------------------------
# Phase 6b-ready normalized flight log contract
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class ChannelSeries:
    time_s: list[float]
    columns: dict[str, list[float]]
    source: str
    meta: dict[str, Any] = dataclasses.field(default_factory=dict)
    sparse_columns: dict[str, tuple[list[float], list[float]]] = dataclasses.field(default_factory=dict)


@dataclasses.dataclass
class ParsedFlightLog:
    mode: str
    sources: list[str]
    time_unit_used: str
    subsystems: dict[str, ChannelSeries]
    instances_selected: dict[str, int] = dataclasses.field(default_factory=dict)
    instances_available: dict[str, list[int]] = dataclasses.field(default_factory=dict)
    binary_meta: dict[str, Any] = dataclasses.field(default_factory=dict)


# ---------------------------------------------------------------------------
# Numeric & formatting helpers
# ---------------------------------------------------------------------------

def _clean_zero(obj: Any) -> Any:
    if isinstance(obj, bool):
        return obj
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise LogError(f"Non-finite value produced during calculation: {obj!r}")
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, list):
        return [_clean_zero(v) for v in obj]
    if isinstance(obj, tuple):
        return [_clean_zero(v) for v in obj]
    if isinstance(obj, dict):
        return {k: _clean_zero(v) for k, v in obj.items()}
    return obj


def _round_clean(val: float, digits: int = 6) -> float:
    r = round(val, digits)
    return 0.0 if r == 0.0 else r


def _fmt_num(val: float | int | None, digits: int = 3) -> str:
    if val is None:
        return "n/a"
    if isinstance(val, int) and not isinstance(val, bool):
        return str(val)
    v = 0.0 if val == 0.0 else float(val)
    r = round(v, digits)
    if r == 0.0:
        r = 0.0
    return f"{r:.{digits}f}"


def percentile(sorted_vals: list[float], q: float) -> float:
    n = len(sorted_vals)
    if n == 0:
        raise LogError("Cannot compute percentile of empty series.")
    if n == 1:
        return sorted_vals[0]
    pos = (q / 100.0) * (n - 1)
    lo = int(math.floor(pos))
    hi = min(lo + 1, n - 1)
    frac = pos - lo
    return sorted_vals[lo] + frac * (sorted_vals[hi] - sorted_vals[lo])


def basic_stats(vals: list[float]) -> dict[str, Any]:
    n = len(vals)
    if n == 0:
        raise LogError("Cannot compute statistics of empty series.")
    sv = sorted(vals)
    mean_v = sum(vals) / n
    rms_v = math.sqrt(sum(v * v for v in vals) / n)
    if n > 1:
        var_v = sum((v - mean_v) ** 2 for v in vals) / (n - 1)
        std_v = math.sqrt(max(0.0, var_v))
    else:
        std_v = 0.0
    return {
        "count": n,
        "min": _round_clean(sv[0], 6),
        "max": _round_clean(sv[-1], 6),
        "mean": _round_clean(mean_v, 6),
        "rms": _round_clean(rms_v, 6),
        "std": _round_clean(std_v, 6),
        "p50": _round_clean(percentile(sv, 50.0), 6),
        "p95": _round_clean(percentile(sv, 95.0), 6),
        "p99": _round_clean(percentile(sv, 99.0), 6),
    }


def interp_series(t_src: list[float], y_src: list[float], t_query: float) -> float | None:
    """Linearly interpolate y_src(t_src) at t_query without extrapolation or dt==0 division."""
    if not t_src or len(t_src) != len(y_src):
        return None
    if t_query < t_src[0] or t_query > t_src[-1]:
        return None
    idx = bisect.bisect_left(t_src, t_query)
    if idx == 0:
        return y_src[0]
    if idx >= len(t_src):
        return y_src[-1]
    t_l = t_src[idx - 1]
    t_r = t_src[idx]
    if t_r == t_l:
        return y_src[idx]
    frac = (t_query - t_l) / (t_r - t_l)
    return y_src[idx - 1] + frac * (y_src[idx] - y_src[idx - 1])


def _max_severity(*statuses: str) -> str:
    best = "NOT_PRESENT"
    for st in statuses:
        if SEVERITY_RANK.get(st, 0) > SEVERITY_RANK.get(best, 0):
            best = st
    return best


def _diag(
    priority: str,
    subsystem: str,
    severity: str,
    code: str,
    message: str,
    action: str,
    reference: str,
) -> dict[str, str]:
    return {
        "priority": priority,
        "subsystem": subsystem,
        "severity": severity,
        "code": code,
        "message": message,
        "action": action,
        "reference": reference,
    }


def _reject_json_constant(token: str) -> Any:
    raise LogError(f"Non-finite constant in JSON config: {token!r}")


def _load_config_json(path_str: str | None) -> dict[str, Any]:
    if not path_str:
        return {}
    p = Path(path_str)
    if not p.is_file():
        raise LogError(f"Config JSON file not found: {path_str}")
    try:
        raw = p.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise LogError(f"Failed to read config JSON '{path_str}': {exc}") from exc
    try:
        data = json.loads(raw, parse_constant=_reject_json_constant)
    except json.JSONDecodeError as exc:
        raise LogError(f"Invalid JSON in config file '{path_str}': {exc}") from exc
    if not isinstance(data, dict):
        raise LogError(f"Config JSON root must be an object, got {type(data).__name__}.")
    unknown = sorted(set(data.keys()) - VALID_CONFIG_KEYS)
    if unknown:
        raise LogError(f"Unknown config override key(s): {', '.join(unknown)}")
    for k, v in data.items():
        if isinstance(v, float) and not math.isfinite(v):
            raise LogError(f"Config key '{k}' must be finite.")
    return data


def _resolve_opt(cli_val: Any, cfg: dict[str, Any], key: str, default: Any) -> Any:
    if cli_val is not None:
        return cli_val
    if key in cfg and cfg[key] is not None:
        return cfg[key]
    return default


def _parse_finite_float(raw: str, label: str) -> float:
    s = raw.strip()
    try:
        val = float(s)
    except ValueError as exc:
        hint = (
            " (hint: decimal comma detected; use '.' as decimal separator)"
            if re.fullmatch(r"[+-]?\d+,\d+", s)
            else ""
        )
        raise LogError(f"Invalid numeric value {raw!r} at {label}.{hint}") from exc
    if not math.isfinite(val):
        raise LogError(f"Non-finite numeric value {raw!r} at {label}.")
    return val


def _parse_float_allow_nan(raw: str, label: str) -> float:
    s = raw.strip()
    try:
        val = float(s)
    except ValueError as exc:
        hint = (
            " (hint: decimal comma detected; use '.' as decimal separator)"
            if re.fullmatch(r"[+-]?\d+,\d+", s)
            else ""
        )
        raise LogError(f"Invalid numeric value {raw!r} at {label}.{hint}") from exc
    if math.isinf(val):
        raise LogError(f"Non-finite numeric value {raw!r} at {label}.")
    return 0.0 if val == 0.0 else val


def _is_power_of_two(n: int) -> bool:
    return n > 0 and (n & (n - 1)) == 0


# ---------------------------------------------------------------------------
# Binary rejection, streaming CSV reader & multi-CSV assembly
# ---------------------------------------------------------------------------

def _check_binary_magic(head: bytes, suffix: str, source_label: str) -> None:
    suf = suffix.lower()
    if head.startswith(ULOG_MAGIC) or suf == ".ulg":
        raise LogError(
            f"Binary PX4 ULog (.ulg) detected on --csv ('{source_label}'); "
            "use --log <path|-> for native binary decoding."
        )
    if head.startswith(DATAFLASH_MAGIC) or suf == ".bin":
        raise LogError(
            f"Binary ArduPilot DataFlash (.bin) detected on --csv ('{source_label}'); "
            "use --log <path|-> for native binary decoding."
        )
    if b"\x00" in head:
        raise LogError(f"Binary or invalid UTF-8 input detected in '{source_label}'.")


def _resolve_time_unit(col_name_norm: str, requested_unit: str) -> tuple[str, float]:
    if requested_unit == "s":
        return "s", 1.0
    if requested_unit == "ms":
        return "ms", 1e-3
    if requested_unit == "us":
        return "us", 1e-6
    # Deterministic auto resolution strictly by column name
    if col_name_norm.endswith("_us") or col_name_norm in ("timeus", "timestamp"):
        return "us", 1e-6
    if col_name_norm.endswith("_ms"):
        return "ms", 1e-3
    if col_name_norm.endswith("_s"):
        return "s", 1.0
    return "s", 1.0


def _interp_clamped_csv(t_src: list[float], y_src: list[float], t_dst: list[float]) -> list[float]:
    if not t_src or len(t_src) != len(y_src):
        raise LogError("Internal error: empty or mismatched CSV interpolation source.")
    t_first, t_last = t_src[0], t_src[-1]
    y_first, y_last = y_src[0], y_src[-1]
    n_src = len(t_src)
    out: list[float] = []
    for tq in t_dst:
        if tq <= t_first:
            out.append(y_first)
        elif tq >= t_last:
            out.append(y_last)
        else:
            idx = bisect.bisect_left(t_src, tq)
            if idx == 0:
                out.append(y_first)
            elif idx >= n_src:
                out.append(y_last)
            else:
                t_l, t_r = t_src[idx - 1], t_src[idx]
                if t_r == t_l:
                    out.append(y_src[idx])
                else:
                    frac = (tq - t_l) / (t_r - t_l)
                    out.append(y_src[idx - 1] + frac * (y_src[idx] - y_src[idx - 1]))
    return out


def _step_hold_csv(t_src: list[float], y_src: list[float], t_dst: list[float]) -> list[float]:
    if not t_src or len(t_src) != len(y_src):
        raise LogError("Internal error: empty or mismatched CSV step-hold source.")
    out: list[float] = []
    n_src = len(t_src)
    for tq in t_dst:
        idx = bisect.bisect_right(t_src, tq) - 1
        if idx < 0:
            out.append(y_src[0])
        elif idx >= n_src:
            out.append(y_src[-1])
        else:
            out.append(y_src[idx])
    return out


def _place_events_csv(
    t_src: list[float],
    y_src: list[float],
    t_dst: list[float],
    default_val: float,
) -> list[float]:
    ev_map: dict[float, float] = {}
    for t, y in zip(t_src, y_src):
        if t in ev_map:
            if default_val == 3.0:
                ev_map[t] = min(ev_map[t], y)
            else:
                ev_map[t] = y if y != 0.0 else ev_map[t]
        else:
            ev_map[t] = y
    return [ev_map.get(t, default_val) for t in t_dst]


_OPTIONAL_NAN_CSV_FIELDS = frozenset({
    ("gnss", "hdop"),
    ("battery", "curr"),
    ("battery", "volt_r"),
    ("ekf", "vel_ratio"),
    ("ekf", "pos_ratio"),
    ("ekf", "hgt_ratio"),
    ("ekf", "mag_ratio"),
})


def _read_csv_stream(
    text_stream: io.TextIOBase,
    source_label: str,
    delimiter: str,
    time_unit: str,
    gyro_unit: str,
    max_rows: int,
    allow_xyz_gyro: bool = False,
    expected_topic: str | None = None,
) -> tuple[dict[str, ChannelSeries], str]:
    reader = csv.reader(text_stream, delimiter=delimiter)
    try:
        header = next(reader)
    except StopIteration:
        raise LogError(f"CSV file '{source_label}' is empty.")
    except csv.Error as exc:
        raise LogError(f"CSV syntax error in '{source_label}' header: {exc}") from exc

    if not header or all(not h.strip() for h in header):
        raise LogError(f"CSV file '{source_label}' has an empty header row.")

    if header[0].startswith("\ufeff"):
        header[0] = header[0].lstrip("\ufeff")
    norm_headers = [h.strip().lstrip("\ufeff").lower() for h in header]
    if len(set(norm_headers)) != len(norm_headers):
        seen: set[str] = set()
        dups: list[str] = []
        for nh in norm_headers:
            if nh in seen and nh not in dups:
                dups.append(nh)
            seen.add(nh)
        raise LogError(f"CSV '{source_label}' contains duplicate header column(s): {', '.join(dups)}")

    time_indices = [i for i, h in enumerate(norm_headers) if h in TIME_COL_ALIASES]
    if not time_indices:
        raise LogError(
            f"CSV '{source_label}' is missing a recognized timestamp column "
            f"(e.g. time_s, time_ms, time_us, TimeUS, timestamp)."
        )
    time_idx = time_indices[0]
    unit_used, time_scale = _resolve_time_unit(norm_headers[time_idx], time_unit)

    # Deterministic alias deduplication by priority (index 0 wins)
    best_scalar: dict[tuple[str, str], tuple[int, int, str]] = {}
    failsafe_cidxs: list[int] = []
    ekf_comp_candidates: dict[str, list[int]] = {}
    for idx, nh in enumerate(norm_headers):
        if idx == time_idx:
            continue
        target: tuple[str, str] | None = None
        prio = 100
        if nh in ALIAS_TO_FIELD:
            target = ALIAS_TO_FIELD[nh]
            prio = ALIAS_PRIORITY[(target[0], target[1], nh)]
            if expected_topic == "rc" and target[0] == "motors" and re.fullmatch(r"c[1-8]", nh):
                target = ("rc", f"rc_ch{nh[1:]}")
                prio = 50
        elif allow_xyz_gyro and nh in GYRO_XYZ_FALLBACK:
            target = GYRO_XYZ_FALLBACK[nh]
            prio = 99
        if target is not None:
            if target == ("rc", "rc_failsafe"):
                failsafe_cidxs.append(idx)
            else:
                prev = best_scalar.get(target)
                if prev is None or (prio, idx) < (prev[0], prev[1]):
                    best_scalar[target] = (prio, idx, nh)
        elif nh in EKF_COMPONENT_ALIASES:
            ekf_comp_candidates.setdefault(EKF_COMPONENT_ALIASES[nh], []).append(idx)

    # Only use EKF component reducers when direct scalar ratio column is absent
    ekf_comp_cidxs: dict[str, list[int]] = {
        field: cidxs
        for field, cidxs in ekf_comp_candidates.items()
        if ("ekf", field) not in best_scalar
    }

    if not best_scalar and not failsafe_cidxs and not ekf_comp_cidxs:
        raise LogError(f"CSV '{source_label}' contains no recognized flight-log data columns.")

    # Separate PX4 motor array columns (control[k] / output[k]) from standard scalar motor columns
    scalar_items: dict[str, list[tuple[int, str]]] = {}
    px4_motor_items: list[tuple[int, str]] = []
    for (sub, field), (_, idx, nh) in sorted(best_scalar.items(), key=lambda kv: kv[1][1]):
        if sub == "motors" and nh in PX4_MOTOR_ARRAY_ALIASES:
            px4_motor_items.append((idx, field))
        else:
            scalar_items.setdefault(sub, []).append((idx, field))

    # Coupled atomic vector groups present in header (partial empty row inside a group fails closed)
    atomic_groups: list[tuple[str, list[tuple[int, str]]]] = []
    for g_sub, g_fields in (
        ("imu", ("gyro_x", "gyro_y", "gyro_z")),
        ("imu", ("acc_x", "acc_y", "acc_z")),
        ("vibe", ("vibe_x", "vibe_y", "vibe_z")),
        ("motors", tuple(f"mot_{m}" for m in range(1, 9))),
    ):
        present = [(cidx, fld) for cidx, fld in scalar_items.get(g_sub, []) if fld in g_fields]
        if len(present) > 1:
            atomic_groups.append((g_sub, present))

    # Per-field accumulation (supports sparse multi-rate unified CSV)
    field_times: dict[str, dict[str, list[float]]] = {}
    field_vals: dict[str, dict[str, list[float]]] = {}
    opt_had_nan: set[tuple[str, str]] = set()
    px4_motor_rows: list[tuple[float, dict[str, float]]] = []

    def _record_pt(sub: str, fld: str, t_val: float, val: float) -> None:
        field_times.setdefault(sub, {}).setdefault(fld, []).append(t_val)
        field_vals.setdefault(sub, {}).setdefault(fld, []).append(val)

    gyro_scale = math.pi / 180.0 if gyro_unit == "deg_s" else 1.0
    prev_t: float | None = None
    first_t: float | None = None
    last_t: float | None = None
    row_count = 0
    expected_len = len(header)

    try:
        for line_no, row in enumerate(reader, start=2):
            if not row or (len(row) == 1 and not row[0].strip()):
                continue
            row_count += 1
            if row_count > max_rows:
                raise LogError(
                    f"CSV '{source_label}' exceeds --max-rows limit ({max_rows}). "
                    "Use --t-start/--t-end or increase --max-rows."
                )
            if len(row) != expected_len:
                raise LogError(
                    f"Truncated or ragged CSV row in '{source_label}' line {line_no}: "
                    f"expected {expected_len} columns, got {len(row)}."
                )

            t_raw = row[time_idx].strip()
            if not t_raw:
                raise LogError(f"Empty timestamp in '{source_label}' line {line_no}.")
            t_val = _parse_finite_float(t_raw, f"'{source_label}' line {line_no} col '{norm_headers[time_idx]}'") * time_scale
            if prev_t is not None and t_val < prev_t:
                raise LogError(
                    f"Regressive timestamp in '{source_label}' line {line_no}: "
                    f"{t_val:.6f} s < previous {prev_t:.6f} s."
                )
            prev_t = t_val
            if first_t is None:
                first_t = t_val
            last_t = t_val

            for g_sub, g_items in atomic_groups:
                non_empty = [row[cidx].strip() != "" for cidx, _ in g_items]
                if any(non_empty) and not all(non_empty):
                    missing_fields = [fld for (_, fld), present in zip(g_items, non_empty) if not present]
                    raise LogError(
                        f"Partial empty row for subsystem '{g_sub}' in '{source_label}' "
                        f"line {line_no}: missing {', '.join(missing_fields)}."
                    )

            for sub, items in scalar_items.items():
                for cidx, fld in items:
                    cell = row[cidx].strip()
                    if not cell:
                        continue
                    col_lbl = f"'{source_label}' line {line_no} col '{norm_headers[cidx]}'"
                    if (sub, fld) in _OPTIONAL_NAN_CSV_FIELDS:
                        val = _parse_float_allow_nan(cell, col_lbl)
                        if math.isnan(val):
                            opt_had_nan.add((sub, fld))
                            continue
                    else:
                        val = _parse_finite_float(cell, col_lbl)
                    if sub == "imu" and fld.startswith("gyro_"):
                        val *= gyro_scale
                    _record_pt(sub, fld, t_val, val)

            if failsafe_cidxs:
                fs_non_empty = [cidx for cidx in failsafe_cidxs if row[cidx].strip() != ""]
                if fs_non_empty:
                    fs_flag = 0.0
                    for cidx in fs_non_empty:
                        fv = _parse_finite_float(row[cidx], f"'{source_label}' line {line_no} col '{norm_headers[cidx]}'")
                        if fv != 0.0:
                            fs_flag = 1.0
                    _record_pt("rc", "rc_failsafe", t_val, fs_flag)

            if ekf_comp_cidxs:
                for field, cidxs in ekf_comp_cidxs.items():
                    finite_abs: list[float] = []
                    for cidx in cidxs:
                        cell = row[cidx].strip()
                        if not cell:
                            continue
                        ev = _parse_float_allow_nan(cell, f"'{source_label}' line {line_no} col '{norm_headers[cidx]}'")
                        if not math.isnan(ev):
                            finite_abs.append(abs(ev))
                    if finite_abs:
                        _record_pt("ekf", field, t_val, max(finite_abs))

            if px4_motor_items:
                m_non_empty = [row[cidx].strip() != "" for cidx, _ in px4_motor_items]
                if any(m_non_empty):
                    if not all(m_non_empty):
                        missing_fields = [fld for (_, fld), present in zip(px4_motor_items, m_non_empty) if not present]
                        raise LogError(
                            f"Partial empty row for subsystem 'motors' in '{source_label}' "
                            f"line {line_no}: missing {', '.join(missing_fields)}."
                        )
                    mrow: dict[str, float] = {}
                    for cidx, fld in px4_motor_items:
                        mrow[fld] = _parse_float_allow_nan(
                            row[cidx],
                            f"'{source_label}' line {line_no} col '{norm_headers[cidx]}'",
                        )
                    px4_motor_rows.append((t_val, mrow))
    except csv.Error as exc:
        raise LogError(f"CSV syntax error in '{source_label}': {exc}") from exc
    except UnicodeDecodeError as exc:
        raise LogError(f"Invalid UTF-8 bytes in '{source_label}': {exc}") from exc

    if row_count == 0 or first_t is None or last_t is None:
        raise LogError(f"CSV file '{source_label}' contains only header and zero data rows.")
    if last_t <= first_t:
        raise LogError(f"Zero-duration log in '{source_label}' (all timestamps identical).")

    # Finalize PX4 motor arrays (skip disarmed all-NaN rows; drop 100% NaN slots; reject mid-stream active NaN)
    if px4_motor_rows:
        armed_rows = [
            (t_v, mr) for t_v, mr in px4_motor_rows
            if not all(math.isnan(v) for v in mr.values())
        ]
        if armed_rows:
            motor_flds = [fld for _, fld in px4_motor_items]
            active_flds: list[str] = []
            for fld in motor_flds:
                col_vals = [mr[fld] for _, mr in armed_rows]
                nan_cnt = sum(1 for v in col_vals if math.isnan(v))
                if nan_cnt == len(col_vals):
                    continue
                if nan_cnt > 0:
                    raise LogError(
                        f"Mid-stream NaN corruption in active motor column '{fld}' in '{source_label}' "
                        f"({nan_cnt}/{len(col_vals)} NaN samples)."
                    )
                active_flds.append(fld)
            for t_v, mr in armed_rows:
                for fld in active_flds:
                    _record_pt("motors", fld, t_v, mr[fld])

    result: dict[str, ChannelSeries] = {}
    for sub, f_times in field_times.items():
        f_vals = field_vals[sub]
        if not f_times:
            continue
        fields = list(f_times.keys())
        first_t_list = f_times[fields[0]]
        aligned_cols: dict[str, list[float]] = {}
        sparse_cols: dict[str, tuple[list[float], list[float]]] = {}
        if all(f_times[fld] == first_t_list for fld in fields[1:]) and not any(
            (sub, fld) in opt_had_nan for fld in fields
        ):
            aligned_t = first_t_list
            aligned_cols = {fld: f_vals[fld] for fld in fields}
        else:
            dense_fields = [fld for fld in fields if (sub, fld) not in opt_had_nan]
            if sub == "imu":
                gyro_flds = [f for f in ("gyro_x", "gyro_y", "gyro_z") if f in f_times]
                acc_flds = [f for f in ("acc_x", "acc_y", "acc_z") if f in f_times]
                if gyro_flds:
                    base_t = f_times[gyro_flds[0]]
                elif acc_flds:
                    base_t = f_times[acc_flds[0]]
                else:
                    base_t = max(f_times.values(), key=len)
                aligned_t = list(base_t)
                aligned_cols = {
                    fld: (list(f_vals[fld]) if f_times[fld] == aligned_t else _interp_clamped_csv(f_times[fld], f_vals[fld], aligned_t))
                    for fld in fields
                }
            elif sub == "battery":
                base_t = f_times["volt"] if "volt" in f_times else max(f_times.values(), key=len)
                aligned_t = list(base_t)
                for fld in fields:
                    tl, yl = f_times[fld], f_vals[fld]
                    if (sub, fld) in opt_had_nan and len(tl) < len(aligned_t):
                        if len(tl) >= max(2, int(0.5 * len(aligned_t))):
                            sparse_cols[fld] = (list(tl), list(yl))
                    elif tl == aligned_t:
                        aligned_cols[fld] = list(yl)
                    else:
                        aligned_cols[fld] = _interp_clamped_csv(tl, yl, aligned_t)
            else:
                t_pool = dense_fields if dense_fields else fields
                aligned_t = sorted({t for fld in t_pool for t in f_times[fld]})
                for fld in fields:
                    tl, yl = f_times[fld], f_vals[fld]
                    if (sub, fld) in opt_had_nan and tl != aligned_t:
                        if len(tl) >= max(2, int(0.5 * len(aligned_t))):
                            sparse_cols[fld] = (list(tl), list(yl))
                        continue
                    if tl == aligned_t:
                        aligned_cols[fld] = list(yl)
                    elif sub == "vibe" and fld.startswith("clip_"):
                        aligned_cols[fld] = _step_hold_csv(tl, yl, aligned_t)
                    elif sub == "rc" and fld == "rc_failsafe":
                        aligned_cols[fld] = _place_events_csv(tl, yl, aligned_t, 0.0)
                    elif sub == "ekf" and fld == "fault_flags":
                        aligned_cols[fld] = _place_events_csv(tl, yl, aligned_t, 0.0)
                    elif sub == "gnss" and fld == "nsats":
                        aligned_cols[fld] = _step_hold_csv(tl, yl, aligned_t)
                    elif sub == "gnss" and fld == "fix_type":
                        aligned_cols[fld] = _place_events_csv(tl, yl, aligned_t, 3.0)
                    else:
                        aligned_cols[fld] = _interp_clamped_csv(tl, yl, aligned_t)

        # Enforce len(col) == len(time_s) invariant across all subsystems
        n_t = len(aligned_t)
        for fld, col_vals in aligned_cols.items():
            if len(col_vals) != n_t:
                raise LogError(
                    f"Column length mismatch in '{source_label}' subsystem '{sub}.{fld}': "
                    f"{len(col_vals)} != {n_t}."
                )
        result[sub] = ChannelSeries(
            time_s=aligned_t,
            columns=aligned_cols,
            source=source_label,
            meta={"time_unit_used": unit_used},
            sparse_columns=sparse_cols,
        )
    if not result:
        raise LogError(f"CSV file '{source_label}' yielded zero valid subsystem rows.")
    return result, unit_used


def _load_single_csv_source(
    path_str: str,
    delimiter: str,
    time_unit: str,
    gyro_unit: str,
    max_file_mb: float,
    max_rows: int,
    allow_xyz_gyro: bool = False,
    expected_topic: str | None = None,
) -> tuple[dict[str, ChannelSeries], str]:
    max_bytes = int(max_file_mb * 1024 * 1024)
    if path_str == "-":
        raw = sys.stdin.buffer.read(max_bytes + 1)
        if len(raw) > max_bytes:
            raise LogError(f"Stdin CSV exceeds --max-file-mb limit ({max_file_mb} MB).")
        _check_binary_magic(raw[:16], "", "stdin")
        if b"\x00" in raw:
            raise LogError("Binary NUL byte detected in stdin CSV stream.")
        try:
            text = raw.decode("utf-8-sig")
        except UnicodeDecodeError as exc:
            raise LogError(f"Invalid UTF-8 encoding in stdin CSV: {exc}") from exc
        return _read_csv_stream(
            io.StringIO(text, newline=""),
            "stdin",
            delimiter=delimiter,
            time_unit=time_unit,
            gyro_unit=gyro_unit,
            max_rows=max_rows,
            allow_xyz_gyro=allow_xyz_gyro,
            expected_topic=expected_topic,
        )

    p = Path(path_str)
    if not p.exists():
        # Still provide specific Phase 6b message for .ulg/.bin only if file exists; otherwise missing error
        raise LogError(f"Input file not found: {path_str}")
    if not p.is_file():
        raise LogError(f"Input path is not a regular file: {path_str}")

    size_bytes = p.stat().st_size
    if size_bytes > max_bytes:
        raise LogError(
            f"File '{path_str}' ({size_bytes / (1024 * 1024):.2f} MB) exceeds --max-file-mb limit ({max_file_mb} MB)."
        )
    try:
        with p.open("rb") as fb:
            head = fb.read(16)
    except OSError as exc:
        raise LogError(f"Unable to read file '{path_str}': {exc}") from exc
    _check_binary_magic(head, p.suffix, str(p))

    # Stream in text mode while scanning for embedded NUL bytes on read chunks
    try:
        with p.open("rb") as fb:
            # Quick bounded check for NUL bytes across file in chunks (streaming, low RAM)
            while True:
                chunk = fb.read(65536)
                if not chunk:
                    break
                if b"\x00" in chunk:
                    raise LogError(f"Binary NUL byte detected in '{path_str}'.")
        with p.open("r", encoding="utf-8-sig", newline="") as ft:
            return _read_csv_stream(
                ft,
                p.name,
                delimiter=delimiter,
                time_unit=time_unit,
                gyro_unit=gyro_unit,
                max_rows=max_rows,
                allow_xyz_gyro=allow_xyz_gyro,
                expected_topic=expected_topic,
            )
    except OSError as exc:
        raise LogError(f"Unable to read CSV file '{path_str}': {exc}") from exc
    except UnicodeDecodeError as exc:
        raise LogError(f"Invalid UTF-8 bytes in '{path_str}': {exc}") from exc


def _discover_csv_dir(dir_path_str: str) -> dict[str, Path]:
    d = Path(dir_path_str)
    if not d.exists():
        raise LogError(f"CSV directory not found: {dir_path_str}")
    if not d.is_dir():
        raise LogError(f"Path is not a directory: {dir_path_str}")
    csv_files = sorted(p for p in d.iterdir() if p.is_file() and p.suffix.lower() == ".csv")
    if not csv_files:
        raise LogError(f"No .csv files found in directory: {dir_path_str}")

    matched: dict[str, Path] = {}
    for sub, patterns in TOPIC_DIR_PATTERNS:
        found: Path | None = None
        for pat in patterns:
            for p in csv_files:
                if fnmatch.fnmatch(p.name.lower(), pat):
                    found = p
                    break
            if found is not None:
                break
        if found is not None:
            matched[sub] = found
    if not matched:
        raise LogError(
            f"No recognized topic CSV files found in '{dir_path_str}'. "
            "Expected e.g. imu.csv, vibe.csv, bat.csv, ekf.csv, mot.csv, gnss.csv, rc.csv."
        )
    return matched


def _slice_time_window(
    log: ParsedFlightLog,
    t_start: float | None,
    t_end: float | None,
) -> tuple[ParsedFlightLog, dict[str, Any]]:
    t0_global = min(s.time_s[0] for s in log.subsystems.values())
    t1_global = max(s.time_s[-1] for s in log.subsystems.values())

    if t_start is not None or t_end is not None:
        win_lo = t0_global + (t_start if t_start is not None else 0.0)
        win_hi = t0_global + (t_end if t_end is not None else (t1_global - t0_global))
        sliced: dict[str, ChannelSeries] = {}
        for sub, cs in log.subsystems.items():
            idxs = [i for i, t in enumerate(cs.time_s) if win_lo <= t <= win_hi]
            if idxs:
                new_sparse: dict[str, tuple[list[float], list[float]]] = {}
                for sk, (st, sv) in cs.sparse_columns.items():
                    s_idxs = [i for i, t in enumerate(st) if win_lo <= t <= win_hi]
                    if s_idxs:
                        new_sparse[sk] = ([st[i] for i in s_idxs], [sv[i] for i in s_idxs])
                sliced[sub] = ChannelSeries(
                    time_s=[cs.time_s[i] for i in idxs],
                    columns={k: [v[i] for i in idxs] for k, v in cs.columns.items()},
                    source=cs.source,
                    meta=dict(cs.meta),
                    sparse_columns=new_sparse,
                )
        if not sliced:
            raise LogError(
                f"No samples remain after applying time window "
                f"[t_start={t_start}, t_end={t_end}] s."
            )
        log = ParsedFlightLog(
            mode=log.mode,
            sources=log.sources,
            time_unit_used=log.time_unit_used,
            subsystems=sliced,
            instances_selected=dict(log.instances_selected),
            instances_available={k: list(v) for k, v in log.instances_available.items()},
            binary_meta=dict(log.binary_meta),
        )

    t0_eff = min(s.time_s[0] for s in log.subsystems.values())
    t1_eff = max(s.time_s[-1] for s in log.subsystems.values())
    ov_start = max(s.time_s[0] for s in log.subsystems.values())
    ov_end = min(s.time_s[-1] for s in log.subsystems.values())
    total_span = t1_eff - t0_eff
    if total_span <= 0.0:
        raise LogError("Zero-duration log after time-window filtering.")
    overlap_span = max(0.0, ov_end - ov_start)
    overlap_frac = overlap_span / total_span
    align_warnings: list[str] = []
    if len(log.subsystems) > 1 and overlap_span <= 0.0:
        align_warnings.append("Loaded subsystems do not share an overlapping time interval.")
    elif len(log.subsystems) > 1 and overlap_frac < 0.8:
        align_warnings.append(
            f"Partial subsystem time overlap ({overlap_frac * 100.0:.1f}%); cross-channel interpolation limited to overlap."
        )

    alignment = {
        "overlap_start_s": _round_clean(ov_start - t0_eff, 6),
        "overlap_end_s": _round_clean(ov_end - t0_eff, 6),
        "overlap_fraction": _round_clean(overlap_frac, 4),
        "warnings": align_warnings,
    }
    return log, alignment


def _strict_int(val: Any, name: str) -> int:
    if isinstance(val, bool) or not isinstance(val, int):
        raise LogError(f"Option '{name}' must be an integer (not bool/float/str), got {val!r}.")
    return val


def _strict_float(val: Any, name: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise LogError(f"Option '{name}' must be a finite number (not bool/str), got {val!r}.")
    fval = float(val)
    if not math.isfinite(fval):
        raise LogError(f"Option '{name}' must be finite, got {val!r}.")
    return fval


def _strict_bool(val: Any, name: str) -> bool:
    if not isinstance(val, bool):
        raise LogError(f"Option '{name}' must be a boolean, got {val!r}.")
    return val


def _strict_str(val: Any, name: str) -> str:
    if not isinstance(val, str):
        raise LogError(f"Option '{name}' must be a string, got {val!r}.")
    return val


def _parse_instance_opt(val: Any, name: str) -> int | None:
    if val is None:
        return None
    iv = _strict_int(val, f"{name}_instance")
    if iv < 0:
        raise LogError(f"--{name}-instance must be >= 0, got {iv}.")
    return iv


def _wrap_decoded_binary(decoded: Any) -> ParsedFlightLog:
    subs: dict[str, ChannelSeries] = {
        k: ChannelSeries(
            time_s=ds.time_s,
            columns=ds.columns,
            source=ds.source,
            meta=dict(ds.meta),
            sparse_columns=dict(getattr(ds, "sparse_columns", {})),
        )
        for k, ds in decoded.subsystems.items()
    }
    return ParsedFlightLog(
        mode=decoded.mode,
        sources=[decoded.source],
        time_unit_used=decoded.time_unit_used,
        subsystems=subs,
        instances_selected=dict(decoded.instances_selected),
        instances_available={k: list(v) for k, v in decoded.instances_available.items()},
        binary_meta=dict(decoded.binary_meta),
    )


def _load_auto_log_source(
    path_str: str,
    delimiter: str,
    time_unit: str,
    gyro_unit: str,
    max_file_mb: float,
    max_rows: int,
    imu_instance: int | None,
    bat_instance: int | None,
    ekf_instance: int | None,
    gnss_instance: int | None,
    allow_truncated_eof: bool = False,
) -> ParsedFlightLog:
    max_bytes = int(max_file_mb * 1024 * 1024)
    if path_str == "-":
        raw = sys.stdin.buffer.read(max_bytes + 1)
        if len(raw) > max_bytes:
            raise LogError(f"Stdin log exceeds --max-file-mb limit ({max_file_mb} MB).")
        if not raw:
            raise LogError("Stdin log stream is empty.")
        head = raw[:16]
        if head.startswith(ULOG_MAGIC):
            try:
                decoded = decode_ulog_stream(
                    io.BytesIO(raw),
                    "stdin",
                    total_size=len(raw),
                    max_rows=max_rows,
                    imu_instance=imu_instance,
                    bat_instance=bat_instance,
                    ekf_instance=ekf_instance,
                    gnss_instance=gnss_instance,
                    allow_truncated_eof=allow_truncated_eof,
                )
            except BinaryDecodeError as exc:
                raise LogError(str(exc)) from exc
            return _wrap_decoded_binary(decoded)
        if head.startswith(DATAFLASH_MAGIC):
            try:
                decoded = decode_dataflash_stream(
                    io.BytesIO(raw),
                    "stdin",
                    total_size=len(raw),
                    max_rows=max_rows,
                    imu_instance=imu_instance,
                    bat_instance=bat_instance,
                    ekf_instance=ekf_instance,
                    gnss_instance=gnss_instance,
                    allow_truncated_eof=allow_truncated_eof,
                )
            except BinaryDecodeError as exc:
                raise LogError(str(exc)) from exc
            return _wrap_decoded_binary(decoded)
        if b"\x00" in raw:
            raise LogError("Unrecognized binary format in stdin stream (missing ULog/DataFlash magic bytes).")
        try:
            text = raw.decode("utf-8-sig")
        except UnicodeDecodeError as exc:
            raise LogError(f"Invalid UTF-8 encoding in stdin log: {exc}") from exc
        subs, unit_used = _read_csv_stream(
            io.StringIO(text, newline=""),
            "stdin",
            delimiter=delimiter,
            time_unit=time_unit,
            gyro_unit=gyro_unit,
            max_rows=max_rows,
            allow_xyz_gyro=False,
        )
        return ParsedFlightLog(
            mode="single_csv",
            sources=["stdin"],
            time_unit_used=unit_used,
            subsystems=subs,
        )

    p = Path(path_str)
    if not p.exists():
        raise LogError(f"Input file not found: {path_str}")
    if not p.is_file():
        raise LogError(f"Input path is not a regular file: {path_str}")
    size_bytes = p.stat().st_size
    if size_bytes > max_bytes:
        raise LogError(
            f"File '{path_str}' ({size_bytes / (1024 * 1024):.2f} MB) exceeds --max-file-mb limit ({max_file_mb} MB)."
        )
    if size_bytes == 0:
        raise LogError(f"Input file '{path_str}' is empty.")

    try:
        with p.open("rb") as fb:
            head = fb.read(16)
    except OSError as exc:
        raise LogError(f"Unable to read file '{path_str}': {exc}") from exc

    suf = p.suffix.lower()
    if head.startswith(ULOG_MAGIC):
        try:
            with p.open("rb") as fb:
                decoded = decode_ulog_stream(
                    fb,
                    p.name,
                    total_size=size_bytes,
                    max_rows=max_rows,
                    imu_instance=imu_instance,
                    bat_instance=bat_instance,
                    ekf_instance=ekf_instance,
                    gnss_instance=gnss_instance,
                    allow_truncated_eof=allow_truncated_eof,
                )
        except BinaryDecodeError as exc:
            raise LogError(str(exc)) from exc
        except OSError as exc:
            raise LogError(f"Unable to read ULog file '{path_str}': {exc}") from exc
        return _wrap_decoded_binary(decoded)

    if head.startswith(DATAFLASH_MAGIC):
        try:
            with p.open("rb") as fb:
                decoded = decode_dataflash_stream(
                    fb,
                    p.name,
                    total_size=size_bytes,
                    max_rows=max_rows,
                    imu_instance=imu_instance,
                    bat_instance=bat_instance,
                    ekf_instance=ekf_instance,
                    gnss_instance=gnss_instance,
                    allow_truncated_eof=allow_truncated_eof,
                )
        except BinaryDecodeError as exc:
            raise LogError(str(exc)) from exc
        except OSError as exc:
            raise LogError(f"Unable to read DataFlash file '{path_str}': {exc}") from exc
        return _wrap_decoded_binary(decoded)

    if suf == ".ulg":
        raise LogError(f"Invalid PX4 ULog magic bytes in '{path_str}'.")
    if suf == ".bin":
        raise LogError(f"Invalid ArduPilot DataFlash magic bytes in '{path_str}'.")
    if b"\x00" in head:
        raise LogError(f"Unrecognized binary format in '{path_str}' (missing ULog/DataFlash magic bytes).")

    subs, unit_used = _load_single_csv_source(
        path_str,
        delimiter=delimiter,
        time_unit=time_unit,
        gyro_unit=gyro_unit,
        max_file_mb=max_file_mb,
        max_rows=max_rows,
        allow_xyz_gyro=False,
    )
    return ParsedFlightLog(
        mode="single_csv",
        sources=[p.name],
        time_unit_used=unit_used,
        subsystems=subs,
    )


def _load_flight_log(args: argparse.Namespace, cfg: dict[str, Any]) -> tuple[ParsedFlightLog, dict[str, Any]]:
    log_path = getattr(args, "log", None)
    csv_path = getattr(args, "csv", None)
    csv_dir = getattr(args, "csv_dir", None)
    topic_args = {
        "imu": getattr(args, "imu_csv", None),
        "vibe": getattr(args, "vibe_csv", None),
        "battery": getattr(args, "bat_csv", None),
        "ekf": getattr(args, "ekf_csv", None),
        "motors": getattr(args, "mot_csv", None),
        "gnss": getattr(args, "gnss_csv", None),
        "rc": getattr(args, "rc_csv", None),
    }
    provided_topics = {k: v for k, v in topic_args.items() if v is not None}

    if log_path is not None and (csv_path is not None or csv_dir is not None or provided_topics):
        raise LogError("Option --log is mutually exclusive with --csv, --csv-dir, and per-topic --*-csv flags.")
    if csv_path is not None and csv_dir is not None:
        raise LogError("Options --csv and --csv-dir are mutually exclusive.")
    if csv_path is not None and provided_topics:
        raise LogError("Option --csv cannot be combined with per-topic --*-csv flags.")
    if csv_dir is not None and provided_topics:
        raise LogError("Option --csv-dir cannot be combined with per-topic --*-csv flags.")
    if log_path is None and csv_path is None and csv_dir is None and not provided_topics:
        raise LogError(
            "Provide an input via --log <path|->, --csv <path|->, --csv-dir <dir>, or per-topic --*-csv flags."
        )

    delimiter = _strict_str(_resolve_opt(getattr(args, "delimiter", None), cfg, "delimiter", ","), "delimiter")
    if delimiter == "\\t":
        delimiter = "\t"
    if len(delimiter) != 1:
        raise LogError(f"Delimiter must be a single character, got {delimiter!r}.")
    time_unit = _strict_str(_resolve_opt(getattr(args, "time_unit", None), cfg, "time_unit", "auto"), "time_unit")
    if time_unit not in ("auto", "s", "ms", "us"):
        raise LogError(f"Invalid time unit: {time_unit!r}")
    gyro_unit = _strict_str(_resolve_opt(getattr(args, "gyro_unit", None), cfg, "gyro_unit", "rad_s"), "gyro_unit")
    if gyro_unit not in ("rad_s", "deg_s"):
        raise LogError(f"Invalid gyro unit: {gyro_unit!r}")
    max_file_mb = _strict_float(_resolve_opt(getattr(args, "max_file_mb", None), cfg, "max_file_mb", 50.0), "max_file_mb")
    max_rows = _strict_int(_resolve_opt(getattr(args, "max_rows", None), cfg, "max_rows", 250_000), "max_rows")
    if not math.isfinite(max_file_mb) or max_file_mb <= 0.0:
        raise LogError("--max-file-mb must be a finite value > 0.")
    if max_rows <= 0:
        raise LogError("--max-rows must be an integer > 0.")

    imu_instance = _parse_instance_opt(_resolve_opt(getattr(args, "imu_instance", None), cfg, "imu_instance", None), "imu")
    bat_instance = _parse_instance_opt(_resolve_opt(getattr(args, "bat_instance", None), cfg, "bat_instance", None), "bat")
    ekf_instance = _parse_instance_opt(_resolve_opt(getattr(args, "ekf_instance", None), cfg, "ekf_instance", None), "ekf")
    gnss_instance = _parse_instance_opt(_resolve_opt(getattr(args, "gnss_instance", None), cfg, "gnss_instance", None), "gnss")

    t_start = getattr(args, "t_start", None)
    t_end = getattr(args, "t_end", None)
    if t_start is not None and t_end is not None and t_start >= t_end:
        raise LogError(f"Invalid time window: --t-start ({t_start}) must be < --t-end ({t_end}).")

    if log_path is not None:
        log = _load_auto_log_source(
            log_path,
            delimiter=delimiter,
            time_unit=time_unit,
            gyro_unit=gyro_unit,
            max_file_mb=max_file_mb,
            max_rows=max_rows,
            imu_instance=imu_instance,
            bat_instance=bat_instance,
            ekf_instance=ekf_instance,
            gnss_instance=gnss_instance,
            allow_truncated_eof=bool(getattr(args, "allow_truncated_eof", False)),
        )
    elif csv_path is not None:
        subs, unit_used = _load_single_csv_source(
            csv_path,
            delimiter=delimiter,
            time_unit=time_unit,
            gyro_unit=gyro_unit,
            max_file_mb=max_file_mb,
            max_rows=max_rows,
            allow_xyz_gyro=False,
        )
        log = ParsedFlightLog(
            mode="single_csv",
            sources=["stdin" if csv_path == "-" else Path(csv_path).name],
            time_unit_used=unit_used,
            subsystems=subs,
        )
    else:
        if csv_dir is not None:
            topic_paths = {k: str(p) for k, p in _discover_csv_dir(csv_dir).items()}
        else:
            topic_paths = provided_topics

        merged: dict[str, ChannelSeries] = {}
        sources: list[str] = []
        units_seen: list[str] = []
        for topic_name, tpath in topic_paths.items():
            subs, u_used = _load_single_csv_source(
                tpath,
                delimiter=delimiter,
                time_unit=time_unit,
                gyro_unit=gyro_unit,
                max_file_mb=max_file_mb,
                max_rows=max_rows,
                allow_xyz_gyro=(topic_name == "imu"),
                expected_topic=topic_name,
            )
            sources.append(Path(tpath).name)
            if u_used not in units_seen:
                units_seen.append(u_used)
            if topic_name in subs:
                merged[topic_name] = subs[topic_name]
            elif topic_name != "rc":
                for k, cs in subs.items():
                    if k not in merged:
                        merged[k] = cs
        if not merged:
            raise LogError("No valid subsystem data extracted from multi-CSV inputs.")
        log = ParsedFlightLog(
            mode="multi_csv",
            sources=sources,
            time_unit_used=",".join(units_seen),
            subsystems=merged,
        )

    return _slice_time_window(log, t_start, t_end)


# ---------------------------------------------------------------------------
# Pure-stdlib Radix-2 Cooley-Tukey FFT
# ---------------------------------------------------------------------------

def _fft_radix2(buf: list[complex]) -> list[complex]:
    """Iterative in-place radix-2 Cooley-Tukey FFT (len(buf) must be a power of 2)."""
    n = len(buf)
    if not _is_power_of_two(n):
        raise LogError(f"FFT length must be a power of 2, got {n}.")
    a = list(buf)
    # Bit-reversal permutation
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            a[i], a[j] = a[j], a[i]

    length = 2
    while length <= n:
        half = length >> 1
        wlen = cmath.exp(-2j * math.pi / length)
        for start in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = a[start + k]
                v = a[start + k + half] * w
                a[start + k] = u + v
                a[start + k + half] = u - v
                w *= wlen
        length <<= 1
    return a


def _hann_periodic(n: int) -> list[float]:
    return [0.5 * (1.0 - math.cos(2.0 * math.pi * i / n)) for i in range(n)]


def _longest_contiguous_segment(times: list[float], max_dt: float) -> tuple[int, int]:
    """Return (start_idx, end_idx_exclusive) of longest segment with dt <= max_dt."""
    best_s, best_e = 0, 1
    cur_s = 0
    for i in range(1, len(times)):
        if times[i] - times[i - 1] > max_dt:
            if i - cur_s > best_e - best_s:
                best_s, best_e = cur_s, i
            cur_s = i
    if len(times) - cur_s > best_e - best_s:
        best_s, best_e = cur_s, len(times)
    return best_s, best_e


# ---------------------------------------------------------------------------
# Subsystem analyzers
# ---------------------------------------------------------------------------

def _eval_clip_counters(
    vibe_cs: ChannelSeries,
    diagnostics: list[dict[str, str]],
    *,
    alert_priority: str = "INFO",
    alert_severity: str = "PASS",
) -> tuple[dict[str, int], dict[str, int], int, bool, bool]:
    """Evaluate reset-proof clip_0..2 counters and emit non-zero/reset alerts."""
    clip_delta: dict[str, int] = {}
    clip_initial: dict[str, int] = {}
    clip_reset_detected = False
    for ck in ("clip_0", "clip_1", "clip_2"):
        if ck not in vibe_cs.columns:
            continue
        vals = vibe_cs.columns[ck]
        clip_initial[ck] = max(0, int(round(vals[0])))
        delta = 0
        for i in range(1, len(vals)):
            if vals[i] < vals[i - 1]:
                clip_reset_detected = True
                delta += max(0, int(round(vals[i])))
            else:
                delta += max(0, int(round(vals[i] - vals[i - 1])))
        clip_delta[ck] = delta

    clip_total = sum(clip_delta.values())
    has_clip_alerts = False
    if any(v > 0 for v in clip_initial.values()):
        has_clip_alerts = True
        diagnostics.append(_diag(
            alert_priority, "vibe", alert_severity, "VIBE_CLIP_INITIAL_NONZERO",
            f"Clip counter started non-zero ({clip_initial}); clips occurred before this log window.",
            "Inspect earlier flight segment or reset flight controller before benchmarking vibration.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    if clip_reset_detected:
        has_clip_alerts = True
        diagnostics.append(_diag(
            alert_priority, "vibe", alert_severity, "VIBE_CLIP_COUNTER_RESET",
            "Clip counter decreased mid-log; accumulated positive increments across reset.",
            "Verify FC reboot/log-split timestamps to ensure continuous vibration monitoring.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    return clip_delta, clip_initial, clip_total, clip_reset_detected, has_clip_alerts


def _analyze_vibe(
    log: ParsedFlightLog,
    opts: dict[str, Any],
    diagnostics: list[dict[str, str]],
) -> dict[str, Any]:
    vibe_caution = float(opts["vibe_caution_ms2"])
    vibe_fail = float(opts["vibe_fail_ms2"])
    accel_clip_g = float(opts["accel_clip_g"])
    clip_thresh_ms2 = accel_clip_g * G_ACCEL

    vibe_cs = log.subsystems.get("vibe")
    imu_cs = log.subsystems.get("imu")
    has_clip_cols = vibe_cs is not None and any(k in vibe_cs.columns for k in ("clip_0", "clip_1", "clip_2"))

    if vibe_cs is not None and any(k in vibe_cs.columns for k in ("vibe_x", "vibe_y", "vibe_z")):
        axes_raw = {k: vibe_cs.columns[k] for k in ("vibe_x", "vibe_y", "vibe_z") if k in vibe_cs.columns}
        axes_stats = {k: basic_stats(vals) for k, vals in axes_raw.items()}
        max_axis_p95 = max(st["p95"] for st in axes_stats.values())
        max_axis_rms = max(st["rms"] for st in axes_stats.values())
        min_len = min(len(v) for v in axes_raw.values())
        vec_mag = [math.sqrt(sum(axes_raw[k][i] ** 2 for k in axes_raw)) for i in range(min_len)]
        vec_stats = basic_stats(vec_mag)

        clip_delta, clip_initial, clip_total, clip_reset_detected, _ = _eval_clip_counters(
            vibe_cs, diagnostics, alert_priority="INFO", alert_severity="PASS"
        )

        status = "PASS"
        if max_axis_p95 > vibe_fail:
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "vibe", "FAIL", "VIBE_CRITICAL",
                f"Max axis P95 vibration is {max_axis_p95:.2f} m/s^2 (> {vibe_fail:.1f} m/s^2).",
                "Balance propellers/motors, inspect loose hardware/frame cracks, and review soft-mounting.",
                "docs/roadmap-melhorias.md Phase 6a / analise-referencias.md §3.4 (Modulo-D)",
            ))
        elif max_axis_p95 >= vibe_caution:
            status = "CAUTION"
            diagnostics.append(_diag(
                "MEDIUM", "vibe", "CAUTION", "VIBE_MODERATE",
                f"Max axis P95 vibration is {max_axis_p95:.2f} m/s^2 (>= {vibe_caution:.1f} m/s^2).",
                "Re-balance props, check FC damping foam/grommets, and tune harmonic notch filters.",
                "docs/roadmap-melhorias.md Phase 6a / analise-referencias.md §3.4 (Modulo-D)",
            ))

        if clip_total > 0:
            status = "FAIL"
            diagnostics.append(_diag(
                "CRITICAL", "vibe", "FAIL", "VIBE_CLIP_DETECTED",
                f"Accelerometer clipping detected (+{clip_total} clip events: {clip_delta}).",
                "Ground aircraft immediately: isolate FC mount vibration and eliminate prop/motor imbalance before next flight.",
                "docs/roadmap-melhorias.md Phase 6a (Clip > 0 top priority)",
            ))

        return {
            "status": status,
            "source": "vibe_msg",
            "axes": axes_stats,
            "vector_magnitude": vec_stats,
            "max_axis_p95_ms2": _round_clean(max_axis_p95, 4),
            "max_axis_rms_ms2": _round_clean(max_axis_rms, 4),
            "clip_delta": clip_delta,
            "clip_initial": clip_initial,
            "clip_delta_total": clip_total,
            "clip_reset_detected": clip_reset_detected,
        }

    # Fallback: derive AC std over 0.5 s sliding window from raw accelerometer
    if imu_cs is not None and any(k in imu_cs.columns for k in ("acc_x", "acc_y", "acc_z")):
        times = imu_cs.time_s
        axes_stats = {}
        accel_clip_count = 0
        for ak, vk in (("acc_x", "vibe_x"), ("acc_y", "vibe_y"), ("acc_z", "vibe_z")):
            if ak not in imu_cs.columns:
                continue
            raw_vals = imu_cs.columns[ak]
            accel_clip_count += sum(1 for a in raw_vals if abs(a) >= clip_thresh_ms2)
            mean_a = sum(raw_vals) / len(raw_vals)
            shifted = [a - mean_a for a in raw_vals]
            win_stds: list[float] = []
            left = 0
            s1 = 0.0
            s2 = 0.0
            for right, x in enumerate(shifted):
                s1 += x
                s2 += x * x
                while left < right and times[right] - times[left] > 0.5:
                    lx = shifted[left]
                    s1 -= lx
                    s2 -= lx * lx
                    left += 1
                cnt = right - left + 1
                if cnt >= 2:
                    var = max(0.0, (s2 - (s1 * s1) / cnt) / (cnt - 1))
                    win_stds.append(math.sqrt(var))
            if not win_stds:
                win_stds = [0.0]
            axes_stats[vk] = basic_stats(win_stds)

        max_axis_p95 = max(st["p95"] for st in axes_stats.values())
        max_axis_rms = max(st["rms"] for st in axes_stats.values())
        status = "PASS"
        if max_axis_p95 > vibe_fail:
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "vibe", "FAIL", "VIBE_CRITICAL",
                f"Derived accel P95 vibration is {max_axis_p95:.2f} m/s^2 (> {vibe_fail:.1f} m/s^2).",
                "Balance props/motors and isolate FC mounting.",
                "docs/roadmap-melhorias.md Phase 6a / Modulo-D",
            ))
        elif max_axis_p95 >= vibe_caution:
            status = "CAUTION"
            diagnostics.append(_diag(
                "MEDIUM", "vibe", "CAUTION", "VIBE_MODERATE",
                f"Derived accel P95 vibration is {max_axis_p95:.2f} m/s^2 (>= {vibe_caution:.1f} m/s^2).",
                "Check prop balance and vibration isolation.",
                "docs/roadmap-melhorias.md Phase 6a / Modulo-D",
            ))

        clip_delta_out: dict[str, int] = {"accel_sat_samples": accel_clip_count}
        clip_initial_out: dict[str, int] = {}
        clip_reset_detected = False
        clip_total_out = accel_clip_count
        if has_clip_cols and vibe_cs is not None:
            cd_msg, ci_msg, ct_msg, cr_msg, _ = _eval_clip_counters(
                vibe_cs, diagnostics, alert_priority="INFO", alert_severity="PASS"
            )
            clip_delta_out.update(cd_msg)
            clip_initial_out = ci_msg
            clip_reset_detected = cr_msg
            clip_total_out += ct_msg
            if ct_msg > 0:
                status = "FAIL"
                diagnostics.append(_diag(
                    "CRITICAL", "vibe", "FAIL", "VIBE_CLIP_DETECTED",
                    f"Accelerometer clipping detected (+{ct_msg} clip events: {cd_msg}).",
                    "Ground aircraft immediately: isolate FC mount vibration and eliminate prop/motor imbalance before next flight.",
                    "docs/roadmap-melhorias.md Phase 6a (Clip > 0 top priority)",
                ))

        if accel_clip_count > 0:
            status = "FAIL"
            diagnostics.append(_diag(
                "CRITICAL", "vibe", "FAIL", "VIBE_CLIP_DETECTED",
                f"Raw accelerometer reached +/-{accel_clip_g:.1f}g saturation ({accel_clip_count} samples).",
                "Ground aircraft: reduce mechanical vibration reaching FC.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))

        diagnostics.append(_diag(
            "INFO", "vibe", "PASS", "VIBE_DERIVED_FROM_ACCEL",
            "VIBE message absent; vibration estimated via 0.5 s sliding-window AC std of raw accel.",
            "Include VIBE message columns for exact autopilot Clip0/1/2 counters.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
        return {
            "status": status,
            "source": "derived_from_accel",
            "axes": axes_stats,
            "vector_magnitude": None,
            "max_axis_p95_ms2": _round_clean(max_axis_p95, 4),
            "max_axis_rms_ms2": _round_clean(max_axis_rms, 4),
            "clip_delta": clip_delta_out,
            "clip_initial": clip_initial_out,
            "clip_delta_total": clip_total_out,
            "clip_reset_detected": clip_reset_detected,
        }

    # Evaluate clip_0..2 even when vibe_x/y/z and raw accel are absent
    if has_clip_cols and vibe_cs is not None:
        clip_delta, clip_initial, clip_total, clip_reset_detected, has_clip_alerts = _eval_clip_counters(
            vibe_cs, diagnostics, alert_priority="MEDIUM", alert_severity="CAUTION"
        )
        if clip_total > 0:
            status = "FAIL"
            diagnostics.append(_diag(
                "CRITICAL", "vibe", "FAIL", "VIBE_CLIP_DETECTED",
                f"Accelerometer clipping detected (+{clip_total} clip events: {clip_delta}).",
                "Ground aircraft immediately: isolate FC mount vibration and eliminate prop/motor imbalance before next flight.",
                "docs/roadmap-melhorias.md Phase 6a (Clip > 0 top priority)",
            ))
        else:
            status = "CAUTION" if has_clip_alerts else "PASS"
        return {
            "status": status,
            "source": "clip_counters_only",
            "axes": {},
            "vector_magnitude": None,
            "max_axis_p95_ms2": None,
            "max_axis_rms_ms2": None,
            "clip_delta": clip_delta,
            "clip_initial": clip_initial,
            "clip_delta_total": clip_total,
            "clip_reset_detected": clip_reset_detected,
        }

    return {"status": "NOT_PRESENT"}


def _analyze_fft_axis(
    signal: list[float],
    fs_hz: float,
    n_fft: int,
    max_windows: int,
    min_freq_hz: float,
    min_snr_db: float,
) -> dict[str, Any]:
    n_sig = len(signal)
    hop = n_fft // 2
    all_starts = list(range(0, n_sig - n_fft + 1, hop))
    if not all_starts:
        all_starts = [0]
    if len(all_starts) > max_windows:
        if max_windows == 1:
            starts = [all_starts[0]]
        else:
            starts = [
                all_starts[round(i * (len(all_starts) - 1) / (max_windows - 1))]
                for i in range(max_windows)
            ]
    else:
        starts = all_starts

    win = _hann_periodic(n_fft)
    s1 = sum(win)
    s2 = sum(w * w for w in win)
    n_bins = n_fft // 2 + 1
    df = fs_hz / n_fft

    pxx_sum = [0.0] * n_bins
    amp_sq_sum = [0.0] * n_bins
    var_sum = 0.0

    for st in starts:
        seg = signal[st : st + n_fft]
        mean_w = sum(seg) / n_fft
        var_w = sum((x - mean_w) ** 2 for x in seg) / n_fft
        var_sum += var_w
        buf = [complex((seg[i] - mean_w) * win[i], 0.0) for i in range(n_fft)]
        spec = _fft_radix2(buf)
        for k in range(n_bins):
            c_k = 1.0 if (k == 0 or k == n_fft // 2) else 2.0
            mag = abs(spec[k])
            amp_k = c_k * mag / s1
            pxx_k = c_k * (mag * mag) / (fs_hz * s2)
            amp_sq_sum[k] += amp_k * amp_k
            pxx_sum[k] += pxx_k

    m = len(starts)
    pxx_avg = [v / m for v in pxx_sum]
    amp_avg = [math.sqrt(v / m) for v in amp_sq_sum]
    mean_var = var_sum / m
    parseval_energy = sum(pxx_avg) * df
    parseval_ratio = (parseval_energy / mean_var) if mean_var > LOG_FLOOR else 1.0

    # Noise floor median over bins >= min_freq_hz
    floor_vals = [pxx_avg[k] for k in range(1, n_bins) if k * df >= min_freq_hz]
    if not floor_vals:
        floor_vals = pxx_avg[1:] if n_bins > 1 else [LOG_FLOOR]
    p_floor = max(statistics.median(floor_vals), LOG_FLOOR)

    peaks: list[dict[str, Any]] = []
    for k in range(1, n_bins - 1):
        fk = k * df
        if fk < min_freq_hz:
            continue
        p_c = pxx_avg[k]
        if p_c <= LOG_FLOOR:
            continue
        if (p_c > pxx_avg[k - 1] and p_c >= pxx_avg[k + 1]) or (p_c >= pxx_avg[k - 1] and p_c > pxx_avg[k + 1]):
            snr_db = 10.0 * math.log10(max(p_c, LOG_FLOOR) / p_floor)
            if snr_db < min_snr_db:
                continue
            a_log = math.log(max(pxx_avg[k - 1], LOG_FLOOR))
            b_log = math.log(max(p_c, LOG_FLOOR))
            g_log = math.log(max(pxx_avg[k + 1], LOG_FLOOR))
            denom = a_log - 2.0 * b_log + g_log
            if abs(denom) > 1e-12:
                delta = max(-0.5, min(0.5, 0.5 * (a_log - g_log) / denom))
            else:
                delta = 0.0
            f_peak = (k + delta) * df
            peaks.append({
                "freq_hz": _round_clean(f_peak, 4),
                "amplitude": _round_clean(amp_avg[k], 6),
                "psd": _round_clean(p_c, 8),
                "snr_db": _round_clean(snr_db, 3),
                "bin_index": k,
            })

    peaks.sort(key=lambda p: (p["psd"], p["snr_db"]), reverse=True)
    dominant = peaks[0] if peaks else None
    return {
        "windows_averaged": m,
        "noise_floor_psd": _round_clean(p_floor, 10),
        "parseval_ratio": _round_clean(parseval_ratio, 5),
        "rms_time_domain": _round_clean(math.sqrt(max(0.0, mean_var)), 6),
        "dominant_peak": dominant,
        "peaks": peaks[:12],
    }


def _analyze_fft(
    log: ParsedFlightLog,
    opts: dict[str, Any],
    diagnostics: list[dict[str, str]],
    columns_override: list[str] | None = None,
) -> dict[str, Any]:
    imu_cs = log.subsystems.get("imu")
    if imu_cs is None:
        return {"status": "NOT_PRESENT"}

    if columns_override:
        cols_to_run = [c for c in columns_override if c in imu_cs.columns]
        missing = [c for c in columns_override if c not in imu_cs.columns]
        if missing:
            raise LogError(f"Requested FFT column(s) not present in IMU data: {', '.join(missing)}")
    else:
        cols_to_run = [c for c in ("gyro_x", "gyro_y", "gyro_z") if c in imu_cs.columns]

    if not cols_to_run:
        return {"status": "NOT_PRESENT"}

    times = imu_cs.time_s
    if len(times) < 2:
        return {
            "status": "NOT_PRESENT",
            "reason": "insufficient_samples",
            "sample_count": len(times),
            "min_required_samples": MIN_FFT_SIZE,
        }

    dt_all = [times[i] - times[i - 1] for i in range(1, len(times))]
    dt_pos = [d for d in dt_all if d > 0.0]
    if not dt_pos:
        raise LogError("Zero-duration IMU series (all consecutive timestamps identical).")

    dt_med = statistics.median(dt_pos)
    fs_hz = 1.0 / dt_med
    dt_mean = sum(dt_pos) / len(dt_pos)
    if len(dt_pos) > 1:
        dt_std = math.sqrt(sum((d - dt_mean) ** 2 for d in dt_pos) / (len(dt_pos) - 1))
        dt_jitter_pct = 100.0 * dt_std / dt_mean
    else:
        dt_jitter_pct = 0.0

    dup_count = sum(1 for d in dt_all if d == 0.0)
    gap_count = sum(1 for d in dt_all if d > 2.5 * dt_med)

    seg_s, seg_e = _longest_contiguous_segment(times, 2.5 * dt_med)
    seg_times = times[seg_s:seg_e]
    seg_len = len(seg_times)
    jitter_caution_pct = float(opts["dt_jitter_caution_pct"])
    resampled = False

    if seg_len < MIN_FFT_SIZE:
        diagnostics.append(_diag(
            "INFO", "fft", "PASS", "FFT_INSUFFICIENT_SAMPLES",
            f"Longest contiguous IMU segment has {seg_len} samples (< {MIN_FFT_SIZE} minimum); FFT skipped.",
            "Provide at least 64 contiguous gyro samples for spectral analysis.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
        return {
            "status": "NOT_PRESENT",
            "reason": "insufficient_samples",
            "sample_count": seg_len,
            "min_required_samples": MIN_FFT_SIZE,
            "fs_hz": _round_clean(fs_hz, 4),
            "dt_jitter_pct": _round_clean(dt_jitter_pct, 4),
            "gap_count": gap_count,
            "duplicate_timestamps": dup_count,
        }

    seg_signals: dict[str, list[float]] = {c: imu_cs.columns[c][seg_s:seg_e] for c in cols_to_run}
    seg_dt_pos = [seg_times[i] - seg_times[i - 1] for i in range(1, seg_len) if seg_times[i] > seg_times[i - 1]]
    seg_dup = sum(1 for i in range(1, seg_len) if seg_times[i] == seg_times[i - 1])
    if len(seg_dt_pos) > 1:
        s_mean = sum(seg_dt_pos) / len(seg_dt_pos)
        s_std = math.sqrt(sum((d - s_mean) ** 2 for d in seg_dt_pos) / (len(seg_dt_pos) - 1))
        seg_jitter_pct = 100.0 * s_std / s_mean
    else:
        seg_jitter_pct = 0.0

    if dt_jitter_pct > jitter_caution_pct or seg_jitter_pct > jitter_caution_pct or seg_dup > 0:
        if seg_times[-1] <= seg_times[0]:
            diagnostics.append(_diag(
                "INFO", "fft", "PASS", "FFT_INSUFFICIENT_SAMPLES",
                f"Longest contiguous IMU segment has zero time span ({seg_len} samples); FFT skipped.",
                "Provide gyro samples with strictly increasing timestamps for spectral analysis.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
            return {
                "status": "NOT_PRESENT",
                "reason": "insufficient_samples",
                "sample_count": seg_len,
                "min_required_samples": MIN_FFT_SIZE,
                "fs_hz": _round_clean(fs_hz, 4),
                "dt_jitter_pct": _round_clean(dt_jitter_pct, 4),
                "gap_count": gap_count,
                "duplicate_timestamps": dup_count,
                "resampled": False,
            }
        n_uniform = int(math.floor((seg_times[-1] - seg_times[0]) / dt_med)) + 1
        max_rows_cap = int(opts["max_rows"])
        if n_uniform > max_rows_cap:
            raise LogError(f"Uniform FFT resampling grid ({n_uniform}) exceeds --max-rows ({max_rows_cap}).")
        if n_uniform >= MIN_FFT_SIZE:
            t_grid = [seg_times[0] + k * dt_med for k in range(n_uniform)]
            new_sigs: dict[str, list[float]] = {}
            for c, vals in seg_signals.items():
                rs: list[float] = []
                for tq in t_grid:
                    iv = interp_series(seg_times, vals, tq)
                    rs.append(vals[-1] if iv is None else iv)
                new_sigs[c] = rs
            seg_signals = new_sigs
            seg_len = n_uniform
            resampled = True
        else:
            diagnostics.append(_diag(
                "INFO", "fft", "PASS", "FFT_INSUFFICIENT_SAMPLES",
                f"Uniform FFT resampling yielded {n_uniform} effective sample(s) (< {MIN_FFT_SIZE} minimum) "
                f"from {seg_len} raw samples (duplicates={dup_count}); FFT skipped.",
                "Record at least 64 uniformly spaced gyro samples without excessive duplicate timestamps.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
            return {
                "status": "NOT_PRESENT",
                "reason": "insufficient_samples",
                "sample_count": n_uniform,
                "raw_segment_samples": seg_len,
                "min_required_samples": MIN_FFT_SIZE,
                "fs_hz": _round_clean(fs_hz, 4),
                "dt_jitter_pct": _round_clean(dt_jitter_pct, 4),
                "gap_count": gap_count,
                "duplicate_timestamps": dup_count,
                "resampled": False,
            }

    req_n_fft = int(opts["fft_size"])
    max_windows = int(opts["max_fft_windows"])
    min_freq_hz = float(opts["fft_min_freq_hz"])
    min_snr_db = float(opts["fft_min_snr_db"])
    caution_snr = float(opts["fft_caution_snr_db"])
    fail_snr = float(opts["fft_fail_snr_db"])
    caution_amp = float(opts["fft_caution_amp_rads"])
    fail_amp = float(opts["fft_fail_amp_rads"])
    harm_tol = float(opts["harmonic_tol_pct"]) / 100.0
    bw_ratio = float(opts["notch_bw_ratio"])
    blades = int(opts["blades"])

    n_fft_reduced = False
    if seg_len < req_n_fft:
        n_fft_eff = 1 << (seg_len.bit_length() - 1)
        n_fft_eff = max(MIN_FFT_SIZE, n_fft_eff)
        n_fft_reduced = True
        diagnostics.append(_diag(
            "INFO", "fft", "PASS", "FFT_SIZE_REDUCED",
            f"Contiguous IMU segment ({seg_len} samples) is shorter than --fft-size={req_n_fft}; reduced to n_fft={n_fft_eff}.",
            "Record longer continuous hover/cruise segments for finer frequency resolution.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    else:
        n_fft_eff = req_n_fft

    axes_res: dict[str, Any] = {}
    all_peaks: list[dict[str, Any]] = []
    windows_used = 0
    for c in cols_to_run:
        ax = _analyze_fft_axis(seg_signals[c], fs_hz, n_fft_eff, max_windows, min_freq_hz, min_snr_db)
        axes_res[c] = ax
        windows_used = ax["windows_averaged"]
        for p in ax["peaks"]:
            entry = dict(p)
            entry["axis"] = c
            all_peaks.append(entry)

    all_peaks.sort(key=lambda p: (p["psd"], p["snr_db"]), reverse=True)

    # Determine fundamental frequency f_1x
    rpm_vals = imu_cs.columns.get("rpm")
    has_rpm_channel = rpm_vals is not None and len(rpm_vals) > 0 and any(v > 0.0 for v in rpm_vals)
    cli_hover_rpm = opts.get("hover_rpm")
    if has_rpm_channel:
        pos_rpms = [v for v in rpm_vals if v > 0.0]  # type: ignore[union-attr]
        f_1x = statistics.median(pos_rpms) / 60.0
        f_1x_source = "rpm_channel"
    elif cli_hover_rpm is not None:
        f_1x = float(cli_hover_rpm) / 60.0
        f_1x_source = "cli_hover_rpm"
    elif all_peaks:
        f_dom = all_peaks[0]["freq_hz"]
        half_match = any(
            abs(p["freq_hz"] - 0.5 * f_dom) / (0.5 * f_dom) <= harm_tol
            for p in all_peaks[1:]
            if 0.5 * f_dom >= min_freq_hz
        )
        f_1x = 0.5 * f_dom if half_match else f_dom
        f_1x_source = "spectral_dominant"
    else:
        f_1x = None
        f_1x_source = "none"

    # Label harmonics across all detected peaks (1x, 2x, 3x, 4x, 8x, blade_pass); display top 12
    interactional_detected: list[str] = []
    detected_harmonic_orders: set[int] = set()
    labeled_peaks: list[dict[str, Any]] = []
    for idx_p, p in enumerate(all_peaks):
        label = "broadband_or_other"
        if f_1x is not None and f_1x > 0.0:
            for h in (1, 2, 3, 4, 8):
                target = h * f_1x
                if abs(p["freq_hz"] - target) / target <= harm_tol:
                    label = f"{h}x"
                    detected_harmonic_orders.add(h)
                    if h in (2, 8) and label not in interactional_detected:
                        interactional_detected.append(label)
                    break
            else:
                bpf = blades * f_1x
                if abs(p["freq_hz"] - bpf) / bpf <= harm_tol:
                    label = "blade_pass"
                    if 1 <= blades <= 8:
                        detected_harmonic_orders.add(blades)
        if idx_p < 12:
            labeled_peaks.append({
                "axis": p["axis"],
                "freq_hz": p["freq_hz"],
                "amplitude": p["amplitude"],
                "psd": p["psd"],
                "snr_db": p["snr_db"],
                "harmonic_label": label,
            })

    # Sort interactional labels deterministically
    interactional_detected.sort(key=lambda s: int(s[:-1]))

    # Notch parameter recommendations
    throttle_vals = imu_cs.columns.get("throttle")
    has_throttle_ch = throttle_vals is not None and len(throttle_vals) > 0
    if has_throttle_ch:
        thr_med = statistics.median(throttle_vals)  # type: ignore[arg-type]
        if max(throttle_vals) > 1.5:  # type: ignore[arg-type]
            thr_med /= 1000.0
        thr_est = max(0.05, min(1.0, thr_med))
    elif opts.get("hover_throttle") is not None:
        thr_est = float(opts["hover_throttle"])
    else:
        thr_est = 0.40

    has_esc_telem = has_rpm_channel or bool(opts.get("has_esc_telemetry"))
    if has_esc_telem:
        hntch_mode = 3
        mode_rationale = "ESC/RPM telemetry detected or declared (reinforced by arXiv:2606.19929)."
    elif has_throttle_ch or opts.get("hover_throttle") is not None:
        hntch_mode = 1
        mode_rationale = "Throttle reference used; enable ESC/RPM telemetry (INS_HNTCH_MODE=3) when available."
    else:
        hntch_mode = 4
        mode_rationale = "No RPM or throttle reference available; dynamic FFT tracking fallback."

    nyquist = 0.5 * fs_hz
    safe_max_freq = 0.45 * fs_hz
    notch_rec: dict[str, Any] | None = None
    aliasing_risk = False
    if f_1x is not None and f_1x > 0.0:
        if f_1x >= nyquist or (2.0 * f_1x) > nyquist:
            aliasing_risk = True
        if safe_max_freq < 10.0:
            notch_rec = None
            diagnostics.append(_diag(
                "HIGH", "fft", "FAIL", "FFT_NOTCH_OMITTED_LOW_FS",
                f"Sample rate fs={fs_hz:.1f} Hz (0.45*fs={safe_max_freq:.1f} Hz < 10.0 Hz) is too low for a valid notch recommendation.",
                "Increase IMU logging rate above 25 Hz (ideally >= 200-1000 Hz) before configuring harmonic notch filters.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
        elif f_1x >= nyquist:
            notch_rec = None
            diagnostics.append(_diag(
                "HIGH", "fft", "FAIL", "FFT_NOTCH_OMITTED_ALIASING",
                f"Fundamental frequency ({f_1x:.1f} Hz) meets or exceeds Nyquist ({nyquist:.1f} Hz); notch recommendation omitted.",
                "Increase IMU logging rate above 2*f_1x (ideally >= 5*f_1x) before configuring harmonic notch filters.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
        else:
            rec_freq = min(max(10.0, f_1x), safe_max_freq)
            if hntch_mode == 3:
                ap_ref = 1.0
                ap_freq = min(safe_max_freq, max(10.0, 0.5 * rec_freq))
                ap_bw = min(safe_max_freq, 0.5 * ap_freq, max(10.0, bw_ratio * rec_freq))
                mode_rationale = (
                    "ESC/RPM telemetry detected or declared (reinforced by arXiv:2606.19929); "
                    "INS_HNTCH_REF=1.0 and INS_HNTCH_FREQ set to ~0.5x hover fundamental as minimum tracking floor."
                )
            elif hntch_mode == 4:
                ap_ref = 1.0
                ap_freq = rec_freq
                ap_bw = min(safe_max_freq, 0.5 * ap_freq, max(10.0, bw_ratio * ap_freq))
            else:
                ap_ref = _round_clean(thr_est, 2)
                ap_freq = rec_freq
                ap_bw = min(safe_max_freq, 0.5 * ap_freq, max(10.0, bw_ratio * ap_freq))
            px_freq = rec_freq
            px_bw = min(100.0, safe_max_freq, 0.5 * px_freq, max(10.0, bw_ratio * px_freq))
            hmncs_orders = {1} | {h for h in detected_harmonic_orders if (h * f_1x) < safe_max_freq}
            hmncs_mask = sum(1 << (h - 1) for h in hmncs_orders)
            above_safe = sorted(h for h in detected_harmonic_orders if (h * f_1x) >= safe_max_freq)
            if f_1x > safe_max_freq:
                diagnostics.append(_diag(
                    "MEDIUM", "fft", "CAUTION", "FFT_HARMONIC_NEAR_NYQUIST",
                    f"Fundamental ({f_1x:.1f} Hz) exceeds 0.45*fs ({safe_max_freq:.1f} Hz); notch frequency clamped to {rec_freq:.1f} Hz.",
                    "Log gyro at higher sample rate or verify anti-aliasing low-pass filter cutoff.",
                    "docs/roadmap-melhorias.md Phase 6a",
                ))
            elif above_safe:
                diagnostics.append(_diag(
                    "MEDIUM", "fft", "CAUTION", "FFT_HARMONIC_NEAR_NYQUIST",
                    f"Detected harmonic(s) {above_safe}x lie near or above 0.45*fs ({safe_max_freq:.1f} Hz).",
                    "Log gyro at higher sample rate or verify anti-aliasing low-pass filter cutoff.",
                    "docs/roadmap-melhorias.md Phase 6a",
                ))
            notch_rec = {
                "ardupilot": {
                    "INS_HNTCH_ENABLE": 1,
                    "INS_HNTCH_MODE": hntch_mode,
                    "INS_HNTCH_FREQ": _round_clean(ap_freq, 1),
                    "INS_HNTCH_BW": _round_clean(ap_bw, 1),
                    "INS_HNTCH_HMNCS": hmncs_mask,
                    "INS_HNTCH_ATT": 40.0,
                    "INS_HNTCH_REF": _round_clean(ap_ref, 2),
                    "mode_rationale": mode_rationale,
                },
                "px4": {
                    "IMU_GYRO_NF0_FRQ": _round_clean(px_freq, 1),
                    "IMU_GYRO_NF0_BW": _round_clean(px_bw, 1),
                    "IMU_GYRO_DNF_EN": 1,
                },
            }

    # Severity evaluation (paired SNR + amplitude thresholds)
    status = "PASS"
    if dt_jitter_pct > jitter_caution_pct or gap_count > 0 or dup_count > 0:
        status = _max_severity(status, "CAUTION")
        diagnostics.append(_diag(
            "MEDIUM", "fft", "CAUTION", "FFT_TIMING_JITTER",
            f"IMU timing jitter={dt_jitter_pct:.2f}% (gaps={gap_count}, duplicates={dup_count}, resampled={resampled}).",
            "Check SD card write latency / CPU load; FFT used longest contiguous segment.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    if aliasing_risk:
        status = "FAIL"
        diagnostics.append(_diag(
            "HIGH", "fft", "FAIL", "FFT_ALIASING_RISK",
            f"Sample rate fs={fs_hz:.1f} Hz (Nyquist={nyquist:.1f} Hz) is insufficient to resolve 2x fundamental ({(2.0 * f_1x):.1f} Hz).",  # type: ignore[operator]
            "Increase IMU logging rate or verify gyro anti-alias filter before tuning notches.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    gyro_peaks = [p for p in labeled_peaks if str(p["axis"]).startswith("gyro_")]
    non_gyro_axes = sorted({c for c in cols_to_run if not c.startswith("gyro_")})
    if non_gyro_axes:
        diagnostics.append(_diag(
            "INFO", "fft", "PASS", "FFT_NON_GYRO_UNITS",
            f"Non-gyro FFT column(s) {', '.join(non_gyro_axes)} are in m/s^2 (not rad/s); gyro amplitude FAIL/CAUTION gates skipped for these axes.",
            "Interpret accel spectral peaks relative to VIBE m/s^2 limits rather than gyro rad/s thresholds.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    strong_fail = [p for p in gyro_peaks if p["snr_db"] >= fail_snr and p["amplitude"] >= fail_amp]
    strong_caution = [p for p in gyro_peaks if p["snr_db"] >= caution_snr and p["amplitude"] >= caution_amp]
    if strong_fail:
        status = "FAIL"
        top = strong_fail[0]
        diagnostics.append(_diag(
            "HIGH", "fft", "FAIL", "FFT_SEVERE_TONE",
            f"Severe gyro spectral peak on {top['axis']} at {top['freq_hz']:.2f} Hz "
            f"(amp={top['amplitude']:.3f} rad/s >= {fail_amp:.2f}, SNR={top['snr_db']:.1f} dB >= {fail_snr:.1f}).",
            "Balance propulsion hardware and enable/update harmonic notch filters before next flight.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    elif strong_caution:
        status = _max_severity(status, "CAUTION")
        top = strong_caution[0]
        diagnostics.append(_diag(
            "MEDIUM", "fft", "CAUTION", "FFT_ELEVATED_TONE",
            f"Elevated gyro spectral peak on {top['axis']} at {top['freq_hz']:.2f} Hz "
            f"(amp={top['amplitude']:.3f} rad/s >= {caution_amp:.2f}, SNR={top['snr_db']:.1f} dB >= {caution_snr:.1f}).",
            "Apply recommended INS_HNTCH_* / IMU_GYRO_NF0_* notch settings and re-test.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    if interactional_detected:
        diagnostics.append(_diag(
            "INFO", "fft", "PASS", "FFT_INTERACTIONAL_HARMONICS",
            f"Detected interactional rotor-wake harmonic(s): {', '.join(interactional_detected)} "
            "(2/rev and 8/rev coupling reported in quadcopter hover wake study arXiv:2308.04326).",
            "Ensure notch harmonic bitmask covers detected 2x/8x orders in addition to 1x shaft/blade-pass.",
            "docs/analise-referencias.md §3.1 (arXiv:2308.04326 Park & Jee)",
        ))

    return {
        "status": status,
        "fs_hz": _round_clean(fs_hz, 4),
        "nyquist_hz": _round_clean(nyquist, 4),
        "dt_jitter_pct": _round_clean(dt_jitter_pct, 4),
        "gap_count": gap_count,
        "duplicate_timestamps": dup_count,
        "resampled": resampled,
        "segment_samples": seg_len,
        "n_fft": n_fft_eff,
        "n_fft_requested": req_n_fft,
        "n_fft_reduced": n_fft_reduced,
        "windows_averaged": windows_used,
        "window": "hann_periodic",
        "freq_resolution_hz": _round_clean(fs_hz / n_fft_eff, 6),
        "fundamental_hz": {
            "value": _round_clean(f_1x, 4) if f_1x is not None else None,
            "source": f_1x_source,
        },
        "axes": axes_res,
        "dominant_peaks": labeled_peaks,
        "interactional_harmonics_detected": interactional_detected,
        "notch_recommendations": notch_rec,
    }


def _analyze_battery(
    log: ParsedFlightLog,
    opts: dict[str, Any],
    diagnostics: list[dict[str, str]],
) -> dict[str, Any]:
    bat_cs = log.subsystems.get("battery")
    if bat_cs is None or "volt" not in bat_cs.columns:
        return {"status": "NOT_PRESENT"}

    times = bat_cs.time_s
    volts = bat_cs.columns["volt"]
    if "curr" in bat_cs.columns:
        currs: list[float] | None = bat_cs.columns["curr"]
        c_times = times
        c_volts = volts
    elif "curr" in bat_cs.sparse_columns:
        c_times, currs = bat_cs.sparse_columns["curr"]
        c_volts = _interp_clamped_csv(times, volts, c_times)
    else:
        currs = None
        c_times = []
        c_volts = []

    v_min = min(volts)
    v_max = max(volts)
    sag_max_v = v_max - v_min
    sag_pct = (100.0 * sag_max_v / v_max) if v_max > 0.0 else 0.0

    cells_s = opts.get("cells_s")
    cells_p = int(opts["cells_p"])
    chemistry = str(opts["chemistry"])
    default_vc_caut, default_vc_fail = CHEM_CELL_DEFAULTS[chemistry]
    v_cell_caut = float(opts["v_cell_caution_v"]) if opts.get("v_cell_caution_v") is not None else default_vc_caut
    v_cell_fail = float(opts["v_cell_fail_v"]) if opts.get("v_cell_fail_v") is not None else default_vc_fail
    sag_caut_pct = float(opts["sag_caution_pct"])
    sag_fail_pct = float(opts["sag_fail_pct"])

    v_per_cell_min = (v_min / cells_s) if cells_s is not None else None

    i_mean: float | None = None
    i_peak: float | None = None
    mah_used: float | None = None
    wh_used: float | None = None
    pack_ir_estimable = False
    pack_ir_ohm: float | None = None
    pack_ir_method = "not_estimable"
    pack_ir_simple_ols: float | None = None
    v_oc_est: float | None = None
    r_squared: float | None = None
    rmse_mv: float | None = None
    soc_drift_v_per_s: float | None = None
    ir_reason: str | None = None

    if currs is not None and len(currs) >= 2:
        i_mean = sum(currs) / len(currs)
        i_peak = max(currs)
        mah_acc = 0.0
        wh_acc = 0.0
        for idx in range(1, len(c_times)):
            dt = c_times[idx] - c_times[idx - 1]
            if dt <= 0.0:
                continue
            mah_acc += 0.5 * (currs[idx] + currs[idx - 1]) * dt * (1000.0 / 3600.0)
            wh_acc += 0.5 * (c_volts[idx] * currs[idx] + c_volts[idx - 1] * currs[idx - 1]) * dt / 3600.0
        mah_used = mah_acc
        wh_used = wh_acc

        min_active = float(opts["min_active_curr_a"])
        min_std = float(opts["min_current_std_a"])
        active_idx = [i for i, c in enumerate(currs) if c >= min_active]

        t_act = [c_times[i] - c_times[active_idx[0]] for i in active_idx] if active_idx else []
        i_act = [currs[i] for i in active_idx]
        v_act = [c_volts[i] for i in active_idx]
        n_act = len(active_idx)

        if n_act < 5:
            ir_reason = f"too_few_active_samples ({n_act} < 5 with curr >= {min_active:.2f} A)"
        else:
            i_bar = sum(i_act) / n_act
            v_bar = sum(v_act) / n_act
            t_bar = sum(t_act) / n_act
            s_ii = sum((x - i_bar) ** 2 for x in i_act)
            i_std = math.sqrt(s_ii / (n_act - 1)) if n_act > 1 else 0.0
            if i_std < min_std or s_ii <= 1e-12:
                ir_reason = f"insufficient_current_variation (std={i_std:.3f} A < {min_std:.3f} A)"
            else:
                s_iv = sum((i_act[k] - i_bar) * (v_act[k] - v_bar) for k in range(n_act))
                s_vv = sum((v_act[k] - v_bar) ** 2 for k in range(n_act))
                beta_i_1 = s_iv / s_ii
                r_ols = -beta_i_1
                v_oc_1 = v_bar - beta_i_1 * i_bar
                ss_res_1 = sum((v_act[k] - (v_oc_1 + beta_i_1 * i_act[k])) ** 2 for k in range(n_act))
                r2_1 = (1.0 - ss_res_1 / s_vv) if s_vv > 1e-18 else 1.0
                rmse_1_mv = 1000.0 * math.sqrt(ss_res_1 / n_act)

                pack_ir_simple_ols = r_ols
                pack_ir_estimable = True
                pack_ir_ohm = r_ols
                pack_ir_method = "ols_simple"
                v_oc_est = v_oc_1
                r_squared = r2_1
                rmse_mv = rmse_1_mv

                # 2-variable OLS removing linear SoC voltage drift when t_span >= 5 s
                t_span = t_act[-1] - t_act[0]
                s_tt = sum((x - t_bar) ** 2 for x in t_act)
                s_it = sum((i_act[k] - i_bar) * (t_act[k] - t_bar) for k in range(n_act))
                s_tv = sum((t_act[k] - t_bar) * (v_act[k] - v_bar) for k in range(n_act))
                if t_span >= 5.0 and s_tt > 1e-12:
                    corr_it = abs(s_it) / math.sqrt(s_ii * s_tt)
                    det = s_ii * s_tt - s_it * s_it
                    if corr_it < 0.95 and abs(det) > 1e-12:
                        beta_i_2 = (s_tt * s_iv - s_it * s_tv) / det
                        beta_t_2 = (s_ii * s_tv - s_it * s_iv) / det
                        v0_2 = v_bar - beta_i_2 * i_bar - beta_t_2 * t_bar
                        ss_res_2 = sum(
                            (v_act[k] - (v0_2 + beta_i_2 * i_act[k] + beta_t_2 * t_act[k])) ** 2
                            for k in range(n_act)
                        )
                        pack_ir_ohm = -beta_i_2
                        pack_ir_method = "ols_soc_detrended"
                        v_oc_est = v0_2
                        r_squared = (1.0 - ss_res_2 / s_vv) if s_vv > 1e-18 else 1.0
                        rmse_mv = 1000.0 * math.sqrt(ss_res_2 / n_act)
                        soc_drift_v_per_s = beta_t_2

    status = "PASS"
    if sag_pct >= sag_fail_pct:
        status = "FAIL"
        diagnostics.append(_diag(
            "HIGH", "battery", "FAIL", "BATT_SAG_CRITICAL",
            f"Relative voltage sag reached {sag_pct:.1f}% ({v_max:.2f} V -> {v_min:.2f} V, >= {sag_fail_pct:.1f}%).",
            "Inspect pack health/DCIR, connectors, and C-rating margin before flying again.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    elif sag_pct >= sag_caut_pct:
        status = _max_severity(status, "CAUTION")
        diagnostics.append(_diag(
            "MEDIUM", "battery", "CAUTION", "BATT_SAG_HIGH",
            f"Relative voltage sag reached {sag_pct:.1f}% ({v_max:.2f} V -> {v_min:.2f} V, >= {sag_caution_pct_disp(sag_caut_pct)}%).",
            "Check cell balance, connector resistance, and pack sizing in battery_opt.py.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    if v_per_cell_min is not None:
        if v_per_cell_min < v_cell_fail:
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "battery", "FAIL", "BATT_CELL_UNDERVOLTAGE",
                f"Minimum voltage per cell ({cells_s}S {chemistry}) dropped to {v_per_cell_min:.3f} V (< {v_cell_fail:.2f} V).",
                "Land earlier / increase battery reserve or select lower-DCIR cells.",
                "docs/roadmap-melhorias.md Phase 6a / battery_opt.py",
            ))
        elif v_per_cell_min < v_cell_caut:
            status = _max_severity(status, "CAUTION")
            diagnostics.append(_diag(
                "MEDIUM", "battery", "CAUTION", "BATT_CELL_LOW",
                f"Minimum voltage per cell ({cells_s}S {chemistry}) reached {v_per_cell_min:.3f} V (< {v_cell_caut:.2f} V).",
                "Monitor voltage sag under climb/gust loads and verify cells_s calibration.",
                "docs/roadmap-melhorias.md Phase 6a / battery_opt.py",
            ))

    compat_pack_ir: float | None = None
    compat_cell_dcir: float | None = None
    if pack_ir_estimable and pack_ir_ohm is not None:
        if pack_ir_ohm <= 0.0:
            status = _max_severity(status, "CAUTION")
            diagnostics.append(_diag(
                "MEDIUM", "battery", "CAUTION", "BATT_NONPOSITIVE_IR",
                f"Estimated pack_ir_ohm is non-positive ({_fmt_num(pack_ir_ohm, 5)} ohm); likely voltage relaxation or sensor noise.",
                "Withheld from battery_opt_compat. Provide stepped load maneuvers and verify V/I sensor sync.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
        else:
            compat_pack_ir = _round_clean(pack_ir_ohm, 6)
            if cells_s is not None:
                compat_cell_dcir = _round_clean(pack_ir_ohm * 1000.0 * cells_p / cells_s, 3)

            exp_ir = opts.get("expected_pack_ir_ohm")
            if exp_ir is not None:
                ratio = pack_ir_ohm / float(exp_ir)
                if ratio > 2.0:
                    status = "FAIL"
                    diagnostics.append(_diag(
                        "HIGH", "battery", "FAIL", "BATT_IR_DEGRADED",
                        f"Estimated pack IR ({pack_ir_ohm:.4f} ohm) is {ratio:.2f}x expected ({float(exp_ir):.4f} ohm).",
                        "Retire or inspect aged pack/connectors/solder joints.",
                        "docs/roadmap-melhorias.md Phase 6a",
                    ))
                elif ratio > 1.5:
                    status = _max_severity(status, "CAUTION")
                    diagnostics.append(_diag(
                        "MEDIUM", "battery", "CAUTION", "BATT_IR_ELEVATED",
                        f"Estimated pack IR ({pack_ir_ohm:.4f} ohm) is {ratio:.2f}x expected ({float(exp_ir):.4f} ohm).",
                        "Check battery temperature, connector contact resistance, and cell aging.",
                        "docs/roadmap-melhorias.md Phase 6a",
                    ))
    elif currs is not None and ir_reason:
        diagnostics.append(_diag(
            "INFO", "battery", "PASS", "BATT_IR_NOT_ESTIMABLE",
            f"pack_ir_ohm not estimable: {ir_reason}.",
            "Include throttle steps or load variation >= 0.5 A std to identify pack IR.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    return {
        "status": status,
        "pack_ir_estimable": pack_ir_estimable,
        "pack_ir_reason": ir_reason,
        "pack_ir_ohm": _round_clean(pack_ir_ohm, 6) if pack_ir_ohm is not None else None,
        "pack_ir_method": pack_ir_method,
        "pack_ir_simple_ols_ohm": _round_clean(pack_ir_simple_ols, 6) if pack_ir_simple_ols is not None else None,
        "soc_drift_v_per_s": _round_clean(soc_drift_v_per_s, 6) if soc_drift_v_per_s is not None else None,
        "v_oc_est_v": _round_clean(v_oc_est, 4) if v_oc_est is not None else None,
        "r_squared": _round_clean(r_squared, 5) if r_squared is not None else None,
        "rmse_mv": _round_clean(rmse_mv, 3) if rmse_mv is not None else None,
        "v_min_v": _round_clean(v_min, 4),
        "v_max_v": _round_clean(v_max, 4),
        "sag_max_v": _round_clean(sag_max_v, 4),
        "sag_pct": _round_clean(sag_pct, 3),
        "v_per_cell_min_v": _round_clean(v_per_cell_min, 4) if v_per_cell_min is not None else None,
        "cells_s_used": cells_s,
        "cells_p_used": cells_p,
        "chemistry": chemistry,
        "i_mean_a": _round_clean(i_mean, 3) if i_mean is not None else None,
        "i_peak_a": _round_clean(i_peak, 3) if i_peak is not None else None,
        "mah_used": _round_clean(mah_used, 3) if mah_used is not None else None,
        "wh_used": _round_clean(wh_used, 4) if wh_used is not None else None,
        "battery_opt_compat": {
            "pack_ir_ohm": compat_pack_ir,
            "cell_dcir_est_mohm": compat_cell_dcir,
            "cell_r_ohm": _round_clean(compat_cell_dcir / 1000.0, 6) if compat_cell_dcir is not None else None,
            "cells_s_used": cells_s,
            "cells_p_used": cells_p,
            "dcir_mohm_25c": compat_cell_dcir,
            "cells_s": cells_s,
            "parallel_p": cells_p,
            "model_mode": "dcir_fixed",
        },
    }


def sag_caution_pct_disp(val: float) -> str:
    return f"{val:.1f}"


def _analyze_ekf(
    log: ParsedFlightLog,
    opts: dict[str, Any],
    diagnostics: list[dict[str, str]],
) -> dict[str, Any]:
    ekf_cs = log.subsystems.get("ekf")
    if ekf_cs is None:
        return {"status": "NOT_PRESENT"}

    caut_r = float(opts["ekf_caution_ratio"])
    fail_r = float(opts["ekf_fail_ratio"])
    channels: dict[str, Any] = {}
    status = "PASS"

    for ch in ("vel_ratio", "pos_ratio", "hgt_ratio", "mag_ratio"):
        if ch in ekf_cs.columns:
            vals = ekf_cs.columns[ch]
        elif ch in ekf_cs.sparse_columns:
            vals = ekf_cs.sparse_columns[ch][1]
        else:
            continue
        st = basic_stats(vals)
        n = len(vals)
        frac_c = sum(1 for v in vals if v >= caut_r) / n
        frac_f = sum(1 for v in vals if v >= fail_r) / n
        ch_status = "PASS"
        if st["max"] >= fail_r:
            ch_status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "ekf", "FAIL", "EKF_INNOVATION_FAIL",
                f"EKF channel '{ch}' reached max={st['max']:.3f} (>= {fail_r:.2f}).",
                "Inspect sensor health (GNSS/mag/baro/IMU), vibration levels, and EKF covariance tuning.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
        elif st["max"] >= caut_r:
            ch_status = "CAUTION"
            diagnostics.append(_diag(
                "MEDIUM", "ekf", "CAUTION", "EKF_INNOVATION_CAUTION",
                f"EKF channel '{ch}' reached max={st['max']:.3f} (>= {caut_r:.2f}).",
                "Check compass interference, wind estimation, and vibration isolation.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
        status = _max_severity(status, ch_status)
        channels[ch] = {
            "status": ch_status,
            "stats": st,
            "frac_above_caution": _round_clean(frac_c, 5),
            "frac_above_fail": _round_clean(frac_f, 5),
        }

    fault_nonzero = 0
    if "fault_flags" in ekf_cs.columns:
        fault_nonzero = sum(1 for v in ekf_cs.columns["fault_flags"] if int(round(v)) != 0)
        if fault_nonzero > 0:
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "ekf", "FAIL", "EKF_FAULT_FLAGS",
                f"EKF fault flags (FS) were non-zero in {fault_nonzero} sample(s).",
                "Audit EKF lane switching and sensor failure messages before next flight.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))

    if not channels and "fault_flags" not in ekf_cs.columns:
        return {"status": "NOT_PRESENT"}

    return {
        "status": status,
        "channels": channels,
        "fault_flags_nonzero_count": fault_nonzero,
    }


def _analyze_motors(
    log: ParsedFlightLog,
    opts: dict[str, Any],
    diagnostics: list[dict[str, str]],
) -> dict[str, Any]:
    mot_cs = log.subsystems.get("motors")
    if mot_cs is None:
        return {"status": "NOT_PRESENT"}

    mot_keys = sorted(k for k in mot_cs.columns if re.fullmatch(r"mot_[1-8]", k))
    if not mot_keys:
        return {"status": "NOT_PRESENT"}

    scale_mode = str(opts["motor_scale"])
    pwm_min = float(opts["motor_pwm_min"])
    pwm_max = float(opts["motor_pwm_max"])
    sat_thr = float(opts["mot_sat_threshold"])
    sat_caut_pct = float(opts["mot_sat_caution_pct"])
    sat_fail_pct = float(opts["mot_sat_fail_pct"])
    spread_caut = float(opts["mot_spread_caution"])
    spread_fail = float(opts["mot_spread_fail"])

    raw_max = max(max(mot_cs.columns[k]) for k in mot_keys)
    if scale_mode == "auto":
        scale_detected = "pwm" if raw_max > 2.0 else "norm"
    else:
        scale_detected = scale_mode

    per_motor: dict[str, Any] = {}
    means: list[float] = []
    max_sat_pct = 0.0
    sat_worst_motor = ""

    for k in mot_keys:
        raw_vals = mot_cs.columns[k]
        if scale_detected == "pwm":
            norm_vals = [max(0.0, min(1.0, (v - pwm_min) / (pwm_max - pwm_min))) for v in raw_vals]
        else:
            norm_vals = [max(0.0, min(1.0, v)) for v in raw_vals]
        st = basic_stats(norm_vals)
        sat_pct = 100.0 * sum(1 for u in norm_vals if u >= sat_thr) / len(norm_vals)
        per_motor[k] = {
            "mean": st["mean"],
            "p95": st["p95"],
            "max": st["max"],
            "saturation_pct": _round_clean(sat_pct, 3),
        }
        means.append(st["mean"])
        if sat_pct >= max_sat_pct:
            max_sat_pct = sat_pct
            sat_worst_motor = k

    mean_spread = (max(means) - min(means)) if len(means) >= 2 else 0.0
    status = "PASS"

    if max_sat_pct > sat_fail_pct:
        status = "FAIL"
        diagnostics.append(_diag(
            "HIGH", "motors", "FAIL", "MOTOR_SATURATION_FAIL",
            f"Motor '{sat_worst_motor}' saturated (>= {sat_thr:.2f}) for {max_sat_pct:.1f}% of samples (> {sat_fail_pct:.1f}%).",
            "Reduce AUW/payload, verify thrust-to-weight margin, or check prop/battery voltage sag.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    elif max_sat_pct > sat_caut_pct:
        status = _max_severity(status, "CAUTION")
        diagnostics.append(_diag(
            "MEDIUM", "motors", "CAUTION", "MOTOR_SATURATION_CAUTION",
            f"Motor '{sat_worst_motor}' saturated (>= {sat_thr:.2f}) for {max_sat_pct:.1f}% of samples (> {sat_caut_pct:.1f}%).",
            "Monitor attitude control headroom in wind gusts and aggressive climbs.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    if mean_spread > spread_fail:
        status = "FAIL"
        diagnostics.append(_diag(
            "HIGH", "motors", "FAIL", "MOTOR_ASYMMETRY_FAIL",
            f"Mean motor output spread is {mean_spread:.3f} (> {spread_fail:.2f}).",
            "Check severe CG offset, twisted motor mount/arm, failing ESC/motor, or mismatched prop pitch.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))
    elif mean_spread > spread_caut:
        status = _max_severity(status, "CAUTION")
        diagnostics.append(_diag(
            "MEDIUM", "motors", "CAUTION", "MOTOR_ASYMMETRY_CAUTION",
            f"Mean motor output spread is {mean_spread:.3f} (> {spread_caut:.2f}).",
            "Inspect CG balance, motor alignment, and yaw torque trim.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    return {
        "status": status,
        "scale_detected": scale_detected,
        "pwm_bounds_us": [pwm_min, pwm_max] if scale_detected == "pwm" else None,
        "per_motor": per_motor,
        "max_saturation_pct": _round_clean(max_sat_pct, 3),
        "mean_spread": _round_clean(mean_spread, 4),
    }


def _analyze_gnss(
    log: ParsedFlightLog,
    opts: dict[str, Any],
    diagnostics: list[dict[str, str]],
) -> dict[str, Any]:
    gnss_cs = log.subsystems.get("gnss")
    if gnss_cs is None:
        return {"status": "NOT_PRESENT"}

    hdop_vals = gnss_cs.columns.get("hdop")
    if hdop_vals is None and "hdop" in gnss_cs.sparse_columns:
        hdop_vals = gnss_cs.sparse_columns["hdop"][1]
    nsats_vals = gnss_cs.columns.get("nsats")
    fix_vals = gnss_cs.columns.get("fix_type")
    if hdop_vals is None and nsats_vals is None and fix_vals is None:
        return {"status": "NOT_PRESENT"}

    status = "PASS"
    hdop_p95: float | None = None
    hdop_max: float | None = None
    nsats_min: int | None = None
    fix_loss_count = 0

    if hdop_vals is not None:
        hst = basic_stats(hdop_vals)
        hdop_p95 = hst["p95"]
        hdop_max = hst["max"]
        if hdop_p95 > float(opts["gnss_hdop_p95_fail"]) or hdop_max > float(opts["gnss_hdop_max_fail"]):
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "gnss", "FAIL", "GNSS_HDOP_FAIL",
                f"GNSS HDOP degraded (P95={hdop_p95:.2f}, max={hdop_max:.2f}).",
                "Check sky view, GNSS mast placement, and RFI/desense from VTX/DC-DC/telemetry.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
        elif hdop_p95 > float(opts["gnss_hdop_p95_caution"]):
            status = _max_severity(status, "CAUTION")
            diagnostics.append(_diag(
                "MEDIUM", "gnss", "CAUTION", "GNSS_HDOP_CAUTION",
                f"GNSS HDOP elevated (P95={hdop_p95:.2f} > {float(opts['gnss_hdop_p95_caution']):.2f}).",
                "Verify antenna orientation and check for local multipath or RF noise.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))

    if nsats_vals is not None:
        nsats_min = int(round(min(nsats_vals)))
        if nsats_min < int(opts["gnss_sats_fail"]):
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "gnss", "FAIL", "GNSS_SATS_CRITICAL",
                f"Minimum GNSS satellite count dropped to {nsats_min} (< {int(opts['gnss_sats_fail'])}).",
                "Check GNSS RF front-end, coax cable, and onboard RF interference.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))
        elif nsats_min < int(opts["gnss_sats_caution"]):
            status = _max_severity(status, "CAUTION")
            diagnostics.append(_diag(
                "MEDIUM", "gnss", "CAUTION", "GNSS_SATS_LOW",
                f"Minimum GNSS satellite count dropped to {nsats_min} (< {int(opts['gnss_sats_caution'])}).",
                "Confirm clear sky view and check GNSS signal quality before autonomous flight.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))

    if fix_vals is not None:
        fix_loss_count = sum(1 for v in fix_vals if int(round(v)) < 3)
        if fix_loss_count > 0:
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "gnss", "FAIL", "GNSS_FIX_LOSS",
                f"Lost 3D GNSS fix (fix_type < 3) in {fix_loss_count} sample(s).",
                "Investigate GNSS antenna/cable/power rail and EMI isolation before autonomous missions.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))

    return {
        "status": status,
        "hdop_p95": _round_clean(hdop_p95, 3) if hdop_p95 is not None else None,
        "hdop_max": _round_clean(hdop_max, 3) if hdop_max is not None else None,
        "nsats_min": nsats_min,
        "fix_loss_count": fix_loss_count,
    }


def _analyze_rc(
    log: ParsedFlightLog,
    opts: dict[str, Any],
    diagnostics: list[dict[str, str]],
) -> dict[str, Any]:
    rc_cs = log.subsystems.get("rc")
    if rc_cs is None:
        return {"status": "NOT_PRESENT"}

    rssi_vals = rc_cs.columns.get("rc_rssi")
    fs_vals = rc_cs.columns.get("rc_failsafe")
    if rssi_vals is None and fs_vals is None:
        return {"status": "NOT_PRESENT"}

    status = "PASS"
    failsafe_count = 0
    if fs_vals is not None:
        failsafe_count = sum(1 for v in fs_vals if v > 0.0)
        if failsafe_count > 0:
            status = "FAIL"
            diagnostics.append(_diag(
                "HIGH", "rc", "FAIL", "RC_FAILSAFE_TRIGGERED",
                f"RC failsafe/signal-loss asserted in {failsafe_count} sample(s).",
                "Verify RC link budget (rf_link_calc.py), antenna placement, and diversity reception.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))

    rssi_mode_req = str(opts["rc_rssi_mode"])
    rssi_mode: str | None = None
    rssi_min: float | None = None
    rssi_invalid_count = 0
    if rssi_vals is not None:
        if rssi_mode_req in ("auto", "pct"):
            valid_rssi = [v for v in rssi_vals if v != -1.0]
            rssi_invalid_count = len(rssi_vals) - len(valid_rssi)
        else:
            valid_rssi = rssi_vals

        if rssi_invalid_count > 0:
            diagnostics.append(_diag(
                "INFO", "rc", "PASS", "RC_RSSI_INVALID_SENTINEL",
                f"Ignored {rssi_invalid_count} invalid PX4 RC RSSI sentinel sample(s) (rssi == -1).",
                "Verify RC receiver telemetry RSSI reporting if -1 persists throughout the flight.",
                "docs/roadmap-melhorias.md Phase 6a",
            ))

        if valid_rssi:
            rssi_min = min(valid_rssi)
            if rssi_mode_req == "auto":
                rssi_mode = "dbm" if (statistics.median(valid_rssi) < 0.0 or rssi_min <= -20.0) else "pct"
            else:
                rssi_mode = rssi_mode_req

            if rssi_mode == "dbm":
                c_thr = float(opts["rc_rssi_dbm_caution"])
                f_thr = float(opts["rc_rssi_dbm_fail"])
                unit_lbl = "dBm"
            else:
                c_thr = float(opts["rc_rssi_pct_caution"])
                f_thr = float(opts["rc_rssi_pct_fail"])
                unit_lbl = "%"

            if rssi_min < f_thr:
                status = "FAIL"
                diagnostics.append(_diag(
                    "HIGH", "rc", "FAIL", "RC_RSSI_CRITICAL",
                    f"RC RSSI dropped to {rssi_min:.1f} {unit_lbl} (< {f_thr:.1f} {unit_lbl}).",
                    "Inspect RX antenna routing, carbon occlusion, TX power, and range margin.",
                    "docs/roadmap-melhorias.md Phase 6a",
                ))
            elif rssi_min < c_thr:
                status = _max_severity(status, "CAUTION")
                diagnostics.append(_diag(
                    "MEDIUM", "rc", "CAUTION", "RC_RSSI_LOW",
                    f"RC RSSI dropped to {rssi_min:.1f} {unit_lbl} (< {c_thr:.1f} {unit_lbl}).",
                    "Perform range check and review link margin via rf_link_calc.py.",
                    "docs/roadmap-melhorias.md Phase 6a",
                ))
        elif fs_vals is None:
            return {
                "status": "NOT_PRESENT",
                "reason": "rssi_invalid_only",
                "failsafe_count": 0,
                "rssi_mode": None,
                "rssi_min": None,
                "rssi_invalid_count": rssi_invalid_count,
            }

    return {
        "status": status,
        "failsafe_count": failsafe_count,
        "rssi_mode": rssi_mode,
        "rssi_min": _round_clean(rssi_min, 3) if rssi_min is not None else None,
        "rssi_invalid_count": rssi_invalid_count,
    }


def _build_thresholds_used(opts: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    chemistry = str(opts["chemistry"])
    def_vc_c, def_vc_f = CHEM_CELL_DEFAULTS[chemistry]
    for key, meta in THRESHOLD_CATALOG.items():
        if key == "v_cell_caution_v":
            val = opts["v_cell_caution_v"] if opts.get("v_cell_caution_v") is not None else def_vc_c
        elif key == "v_cell_fail_v":
            val = opts["v_cell_fail_v"] if opts.get("v_cell_fail_v") is not None else def_vc_f
        elif key in opts and opts[key] is not None:
            val = opts[key]
        else:
            val = meta["default"]
        out[key] = {
            "value": val,
            "unit": meta["unit"],
            "formula": meta["formula"],
            "provenance": meta["provenance"],
            "source": meta["source"],
            "override_key": meta["override_key"],
        }
    return out


# ---------------------------------------------------------------------------
# Option resolution & validation
# ---------------------------------------------------------------------------

def _build_and_validate_opts(args: argparse.Namespace, cfg: dict[str, Any]) -> dict[str, Any]:
    raw_esc_tel = _resolve_opt(getattr(args, "has_esc_telemetry", None), cfg, "has_esc_telemetry", False)
    if getattr(args, "has_esc_telemetry", False):
        has_esc_tel = True
    else:
        has_esc_tel = _strict_bool(cfg.get("has_esc_telemetry", False), "has_esc_telemetry") if "has_esc_telemetry" in cfg else _strict_bool(raw_esc_tel, "has_esc_telemetry")
    opts: dict[str, Any] = {
        "fft_size": _strict_int(_resolve_opt(getattr(args, "fft_size", None), cfg, "fft_size", 1024), "fft_size"),
        "max_fft_windows": _strict_int(_resolve_opt(getattr(args, "max_fft_windows", None), cfg, "max_fft_windows", 64), "max_fft_windows"),
        "fft_min_freq_hz": _strict_float(_resolve_opt(getattr(args, "fft_min_freq_hz", None), cfg, "fft_min_freq_hz", 10.0), "fft_min_freq_hz"),
        "fft_min_snr_db": _strict_float(_resolve_opt(getattr(args, "fft_min_snr_db", None), cfg, "fft_min_snr_db", 10.0), "fft_min_snr_db"),
        "fft_caution_snr_db": _strict_float(_resolve_opt(getattr(args, "fft_caution_snr_db", None), cfg, "fft_caution_snr_db", 15.0), "fft_caution_snr_db"),
        "fft_fail_snr_db": _strict_float(_resolve_opt(getattr(args, "fft_fail_snr_db", None), cfg, "fft_fail_snr_db", 25.0), "fft_fail_snr_db"),
        "fft_caution_amp_rads": _strict_float(_resolve_opt(getattr(args, "fft_caution_amp_rads", None), cfg, "fft_caution_amp_rads", 0.25), "fft_caution_amp_rads"),
        "fft_fail_amp_rads": _strict_float(_resolve_opt(getattr(args, "fft_fail_amp_rads", None), cfg, "fft_fail_amp_rads", 0.60), "fft_fail_amp_rads"),
        "harmonic_tol_pct": _strict_float(_resolve_opt(getattr(args, "harmonic_tol_pct", None), cfg, "harmonic_tol_pct", 5.0), "harmonic_tol_pct"),
        "notch_bw_ratio": _strict_float(_resolve_opt(getattr(args, "notch_bw_ratio", None), cfg, "notch_bw_ratio", 0.5), "notch_bw_ratio"),
        "dt_jitter_caution_pct": _strict_float(_resolve_opt(getattr(args, "dt_jitter_caution_pct", None), cfg, "dt_jitter_caution_pct", 5.0), "dt_jitter_caution_pct"),
        "hover_rpm": _resolve_opt(getattr(args, "hover_rpm", None), cfg, "hover_rpm", None),
        "blades": _strict_int(_resolve_opt(getattr(args, "blades", None), cfg, "blades", 2), "blades"),
        "hover_throttle": _resolve_opt(getattr(args, "hover_throttle", None), cfg, "hover_throttle", None),
        "has_esc_telemetry": has_esc_tel,
        "vibe_caution_ms2": _strict_float(_resolve_opt(getattr(args, "vibe_caution_ms2", None), cfg, "vibe_caution_ms2", 15.0), "vibe_caution_ms2"),
        "vibe_fail_ms2": _strict_float(_resolve_opt(getattr(args, "vibe_fail_ms2", None), cfg, "vibe_fail_ms2", 30.0), "vibe_fail_ms2"),
        "accel_clip_g": _strict_float(_resolve_opt(getattr(args, "accel_clip_g", None), cfg, "accel_clip_g", 16.0), "accel_clip_g"),
        "cells_s": _resolve_opt(getattr(args, "cells_s", None), cfg, "cells_s", None),
        "cells_p": _strict_int(_resolve_opt(getattr(args, "cells_p", None), cfg, "cells_p", 1), "cells_p"),
        "chemistry": _strict_str(_resolve_opt(getattr(args, "chemistry", None), cfg, "chemistry", "lipo"), "chemistry"),
        "expected_pack_ir_ohm": _resolve_opt(getattr(args, "expected_pack_ir_ohm", None), cfg, "expected_pack_ir_ohm", None),
        "min_active_curr_a": _strict_float(_resolve_opt(getattr(args, "min_active_curr_a", None), cfg, "min_active_curr_a", 1.0), "min_active_curr_a"),
        "min_current_std_a": _strict_float(_resolve_opt(getattr(args, "min_current_std_a", None), cfg, "min_current_std_a", 0.5), "min_current_std_a"),
        "sag_caution_pct": _strict_float(_resolve_opt(getattr(args, "sag_caution_pct", None), cfg, "sag_caution_pct", 15.0), "sag_caution_pct"),
        "sag_fail_pct": _strict_float(_resolve_opt(getattr(args, "sag_fail_pct", None), cfg, "sag_fail_pct", 25.0), "sag_fail_pct"),
        "v_cell_caution_v": _resolve_opt(getattr(args, "v_cell_caution_v", None), cfg, "v_cell_caution_v", None),
        "v_cell_fail_v": _resolve_opt(getattr(args, "v_cell_fail_v", None), cfg, "v_cell_fail_v", None),
        "ekf_caution_ratio": _strict_float(_resolve_opt(getattr(args, "ekf_caution_ratio", None), cfg, "ekf_caution_ratio", 0.5), "ekf_caution_ratio"),
        "ekf_fail_ratio": _strict_float(_resolve_opt(getattr(args, "ekf_fail_ratio", None), cfg, "ekf_fail_ratio", 1.0), "ekf_fail_ratio"),
        "motor_scale": _strict_str(_resolve_opt(getattr(args, "motor_scale", None), cfg, "motor_scale", "auto"), "motor_scale"),
        "motor_pwm_min": _strict_float(_resolve_opt(getattr(args, "motor_pwm_min", None), cfg, "motor_pwm_min", 1000.0), "motor_pwm_min"),
        "motor_pwm_max": _strict_float(_resolve_opt(getattr(args, "motor_pwm_max", None), cfg, "motor_pwm_max", 2000.0), "motor_pwm_max"),
        "mot_sat_threshold": _strict_float(_resolve_opt(getattr(args, "mot_sat_threshold", None), cfg, "mot_sat_threshold", 0.95), "mot_sat_threshold"),
        "mot_sat_caution_pct": _strict_float(_resolve_opt(getattr(args, "mot_sat_caution_pct", None), cfg, "mot_sat_caution_pct", 2.0), "mot_sat_caution_pct"),
        "mot_sat_fail_pct": _strict_float(_resolve_opt(getattr(args, "mot_sat_fail_pct", None), cfg, "mot_sat_fail_pct", 10.0), "mot_sat_fail_pct"),
        "mot_spread_caution": _strict_float(_resolve_opt(getattr(args, "mot_spread_caution", None), cfg, "mot_spread_caution", 0.12), "mot_spread_caution"),
        "mot_spread_fail": _strict_float(_resolve_opt(getattr(args, "mot_spread_fail", None), cfg, "mot_spread_fail", 0.25), "mot_spread_fail"),
        "gnss_hdop_p95_caution": _strict_float(_resolve_opt(getattr(args, "gnss_hdop_p95_caution", None), cfg, "gnss_hdop_p95_caution", 2.0), "gnss_hdop_p95_caution"),
        "gnss_hdop_p95_fail": _strict_float(_resolve_opt(getattr(args, "gnss_hdop_p95_fail", None), cfg, "gnss_hdop_p95_fail", 3.0), "gnss_hdop_p95_fail"),
        "gnss_hdop_max_fail": _strict_float(_resolve_opt(getattr(args, "gnss_hdop_max_fail", None), cfg, "gnss_hdop_max_fail", 5.0), "gnss_hdop_max_fail"),
        "gnss_sats_caution": _strict_int(_resolve_opt(getattr(args, "gnss_sats_caution", None), cfg, "gnss_sats_caution", 8), "gnss_sats_caution"),
        "gnss_sats_fail": _strict_int(_resolve_opt(getattr(args, "gnss_sats_fail", None), cfg, "gnss_sats_fail", 6), "gnss_sats_fail"),
        "rc_rssi_mode": _strict_str(_resolve_opt(getattr(args, "rc_rssi_mode", None), cfg, "rc_rssi_mode", "auto"), "rc_rssi_mode"),
        "rc_rssi_pct_caution": _strict_float(_resolve_opt(getattr(args, "rc_rssi_pct_caution", None), cfg, "rc_rssi_pct_caution", 40.0), "rc_rssi_pct_caution"),
        "rc_rssi_pct_fail": _strict_float(_resolve_opt(getattr(args, "rc_rssi_pct_fail", None), cfg, "rc_rssi_pct_fail", 20.0), "rc_rssi_pct_fail"),
        "rc_rssi_dbm_caution": _strict_float(_resolve_opt(getattr(args, "rc_rssi_dbm_caution", None), cfg, "rc_rssi_dbm_caution", -95.0), "rc_rssi_dbm_caution"),
        "rc_rssi_dbm_fail": _strict_float(_resolve_opt(getattr(args, "rc_rssi_dbm_fail", None), cfg, "rc_rssi_dbm_fail", -105.0), "rc_rssi_dbm_fail"),
        "max_rows": _strict_int(_resolve_opt(getattr(args, "max_rows", None), cfg, "max_rows", 250_000), "max_rows"),
    }

    # Check finiteness on all floats
    for k, v in opts.items():
        if isinstance(v, float) and not math.isfinite(v):
            raise LogError(f"Option '{k}' must be finite, got {v!r}.")

    if not _is_power_of_two(opts["fft_size"]) or not (MIN_FFT_SIZE <= opts["fft_size"] <= MAX_FFT_SIZE):
        raise LogError(
            f"--fft-size must be a power of 2 in [{MIN_FFT_SIZE}, {MAX_FFT_SIZE}], got {opts['fft_size']}."
        )
    if opts["max_fft_windows"] <= 0:
        raise LogError("--max-fft-windows must be > 0.")
    if opts["blades"] <= 0:
        raise LogError("--blades must be > 0.")
    if opts["chemistry"] not in CHEM_CELL_DEFAULTS:
        raise LogError(f"Invalid chemistry: {opts['chemistry']!r}")
    if opts["cells_s"] is not None:
        opts["cells_s"] = _strict_int(opts["cells_s"], "cells_s")
        if opts["cells_s"] <= 0:
            raise LogError("--cells-s must be > 0.")
    if opts["cells_p"] <= 0:
        raise LogError("--cells-p must be > 0.")
    if opts["hover_rpm"] is not None:
        opts["hover_rpm"] = _strict_float(opts["hover_rpm"], "hover_rpm")
        if opts["hover_rpm"] <= 0.0:
            raise LogError("--hover-rpm must be finite and > 0.")
    if opts["hover_throttle"] is not None:
        opts["hover_throttle"] = _strict_float(opts["hover_throttle"], "hover_throttle")
        if not (0.0 < opts["hover_throttle"] <= 1.0):
            raise LogError("--hover-throttle must be in (0, 1].")
    if opts["expected_pack_ir_ohm"] is not None:
        opts["expected_pack_ir_ohm"] = _strict_float(opts["expected_pack_ir_ohm"], "expected_pack_ir_ohm")
        if opts["expected_pack_ir_ohm"] <= 0.0:
            raise LogError("--expected-pack-ir-ohm must be finite and > 0.")
    if opts["v_cell_caution_v"] is not None:
        opts["v_cell_caution_v"] = _strict_float(opts["v_cell_caution_v"], "v_cell_caution_v")
    if opts["v_cell_fail_v"] is not None:
        opts["v_cell_fail_v"] = _strict_float(opts["v_cell_fail_v"], "v_cell_fail_v")
    if opts["motor_scale"] not in ("auto", "norm", "pwm"):
        raise LogError(f"Invalid motor scale: {opts['motor_scale']!r}")
    if opts["motor_pwm_min"] >= opts["motor_pwm_max"]:
        raise LogError(
            f"--motor-pwm-min ({opts['motor_pwm_min']}) must be < --motor-pwm-max ({opts['motor_pwm_max']})."
        )
    if opts["rc_rssi_mode"] not in ("auto", "pct", "dbm"):
        raise LogError(f"Invalid RC RSSI mode: {opts['rc_rssi_mode']!r}")
    if opts["accel_clip_g"] <= 0.0:
        raise LogError("--accel-clip-g must be > 0.")
    if opts["fft_min_freq_hz"] < 0.0:
        raise LogError("--fft-min-freq-hz must be >= 0.")
    if opts["harmonic_tol_pct"] <= 0.0:
        raise LogError("--harmonic-tol-pct must be > 0.")
    if opts["notch_bw_ratio"] <= 0.0:
        raise LogError("--notch-bw-ratio must be > 0.")
    if opts["dt_jitter_caution_pct"] <= 0.0:
        raise LogError("--dt-jitter-caution-pct must be > 0.")
    if opts["min_current_std_a"] <= 0.0:
        raise LogError("--min-current-std-a must be > 0.")
    if not (0.0 < opts["mot_sat_threshold"] <= 1.0):
        raise LogError("--mot-sat-threshold must be in (0, 1].")

    for nn_key in (
        "vibe_caution_ms2",
        "ekf_caution_ratio",
        "sag_caution_pct",
        "mot_sat_caution_pct",
        "mot_sat_fail_pct",
        "mot_spread_caution",
        "mot_spread_fail",
        "gnss_sats_caution",
        "gnss_sats_fail",
        "min_active_curr_a",
        "fft_min_snr_db",
        "fft_caution_snr_db",
        "fft_fail_snr_db",
        "fft_caution_amp_rads",
        "fft_fail_amp_rads",
        "rc_rssi_pct_caution",
        "rc_rssi_pct_fail",
    ):
        if opts[nn_key] < 0:
            raise LogError(f"Option '{nn_key}' must be >= 0, got {opts[nn_key]}.")
    for pos_key in (
        "vibe_fail_ms2",
        "ekf_fail_ratio",
        "sag_fail_pct",
        "gnss_hdop_p95_caution",
        "gnss_hdop_p95_fail",
        "gnss_hdop_max_fail",
    ):
        if opts[pos_key] <= 0:
            raise LogError(f"Option '{pos_key}' must be > 0, got {opts[pos_key]}.")
    if opts["v_cell_caution_v"] is not None and opts["v_cell_caution_v"] <= 0.0:
        raise LogError("--v-cell-caution-v must be > 0.")
    if opts["v_cell_fail_v"] is not None and opts["v_cell_fail_v"] <= 0.0:
        raise LogError("--v-cell-fail-v must be > 0.")

    # Inverted threshold checks
    for c_key, f_key in (
        ("vibe_caution_ms2", "vibe_fail_ms2"),
        ("ekf_caution_ratio", "ekf_fail_ratio"),
        ("mot_sat_caution_pct", "mot_sat_fail_pct"),
        ("mot_spread_caution", "mot_spread_fail"),
        ("sag_caution_pct", "sag_fail_pct"),
        ("gnss_hdop_p95_caution", "gnss_hdop_p95_fail"),
        ("fft_caution_snr_db", "fft_fail_snr_db"),
        ("fft_caution_amp_rads", "fft_fail_amp_rads"),
    ):
        if opts[c_key] > opts[f_key]:
            raise LogError(f"Inverted thresholds: {c_key} ({opts[c_key]}) > {f_key} ({opts[f_key]}).")

    if opts["gnss_hdop_max_fail"] < opts["gnss_hdop_p95_fail"]:
        raise LogError(
            f"Inverted thresholds: gnss_hdop_max_fail ({opts['gnss_hdop_max_fail']}) < "
            f"gnss_hdop_p95_fail ({opts['gnss_hdop_p95_fail']})."
        )

    if opts["gnss_sats_caution"] < opts["gnss_sats_fail"]:
        raise LogError(
            f"Inverted thresholds: gnss_sats_caution ({opts['gnss_sats_caution']}) < "
            f"gnss_sats_fail ({opts['gnss_sats_fail']})."
        )
    if opts["rc_rssi_pct_caution"] < opts["rc_rssi_pct_fail"]:
        raise LogError(
            f"Inverted thresholds: rc_rssi_pct_caution ({opts['rc_rssi_pct_caution']}) < "
            f"rc_rssi_pct_fail ({opts['rc_rssi_pct_fail']})."
        )
    if opts["rc_rssi_dbm_caution"] < opts["rc_rssi_dbm_fail"]:
        raise LogError(
            f"Inverted thresholds: rc_rssi_dbm_caution ({opts['rc_rssi_dbm_caution']}) < "
            f"rc_rssi_dbm_fail ({opts['rc_rssi_dbm_fail']})."
        )

    def_vc_c, def_vc_f = CHEM_CELL_DEFAULTS[opts["chemistry"]]
    eff_vc_c = float(opts["v_cell_caution_v"]) if opts["v_cell_caution_v"] is not None else def_vc_c
    eff_vc_f = float(opts["v_cell_fail_v"]) if opts["v_cell_fail_v"] is not None else def_vc_f
    if eff_vc_c < eff_vc_f:
        raise LogError(f"Inverted thresholds: v_cell_caution_v ({eff_vc_c}) < v_cell_fail_v ({eff_vc_f}).")
    if opts["v_cell_caution_v"] is not None:
        opts["v_cell_caution_v"] = eff_vc_c
    if opts["v_cell_fail_v"] is not None:
        opts["v_cell_fail_v"] = eff_vc_f

    return opts


# ---------------------------------------------------------------------------
# Subcommand handlers
# ---------------------------------------------------------------------------

def _build_input_summary(log: ParsedFlightLog, alignment: dict[str, Any], include_subsystems: bool = False) -> dict[str, Any]:
    t0 = min(s.time_s[0] for s in log.subsystems.values())
    t1 = max(s.time_s[-1] for s in log.subsystems.values())
    summary: dict[str, Any] = {
        "mode": log.mode,
        "sources": log.sources,
        "time_unit_used": log.time_unit_used,
        "duration_s": _round_clean(t1 - t0, 4),
    }
    if include_subsystems:
        summary["subsystems_present"] = sorted(log.subsystems.keys())
    summary["alignment"] = alignment
    if log.mode in ("px4_ulog", "ardupilot_dataflash"):
        summary["instances_selected"] = dict(log.instances_selected)
        summary["instances_available"] = {k: list(v) for k, v in log.instances_available.items()}
        summary["binary_meta"] = dict(log.binary_meta)
    return summary


def _run_analyze(args: argparse.Namespace) -> dict[str, Any]:
    cfg = _load_config_json(getattr(args, "config", None))
    opts = _build_and_validate_opts(args, cfg)
    log, alignment = _load_flight_log(args, cfg)

    diagnostics: list[dict[str, str]] = []
    if log.binary_meta.get("truncated_eof_salvaged"):
        disc = log.binary_meta.get("truncated_eof_bytes_discarded", 0)
        diagnostics.append(_diag(
            "MEDIUM", "input", "CAUTION", "BINARY_TRUNCATED_EOF_SALVAGED",
            f"Salvaged truncated binary log at EOF (discarded {disc} incomplete trailing byte(s)).",
            "Inspect flight battery brownout, power rail integrity, and SD card health.",
            "Binary decoder --allow-truncated-eof",
        ))
    for w in alignment["warnings"]:
        diagnostics.append(_diag(
            "MEDIUM", "alignment", "CAUTION", "TIME_ALIGNMENT_PARTIAL",
            w, "Export synchronized log segments covering the same flight interval.",
            "docs/roadmap-melhorias.md Phase 6a",
        ))

    subsystems_out: dict[str, Any] = {
        "vibe": _analyze_vibe(log, opts, diagnostics),
        "fft": _analyze_fft(log, opts, diagnostics),
        "battery": _analyze_battery(log, opts, diagnostics),
        "ekf": _analyze_ekf(log, opts, diagnostics),
        "motors": _analyze_motors(log, opts, diagnostics),
        "gnss": _analyze_gnss(log, opts, diagnostics),
        "rc": _analyze_rc(log, opts, diagnostics),
    }

    sub_summary = {k: subsystems_out[k]["status"] for k in SUBSYSTEM_ORDER}
    overall_raw = _max_severity(*sub_summary.values())
    verdict = "PASS" if overall_raw == "NOT_PRESENT" else overall_raw
    if log.binary_meta.get("truncated_eof_salvaged"):
        verdict = _max_severity(verdict, "CAUTION")
    diagnostics.sort(key=lambda d: (PRIORITY_RANK.get(d["priority"], 9), d["subsystem"], d["code"]))

    result = {
        "schema_version": SCHEMA_VERSION,
        "phase_scope": PHASE_SCOPE,
        "verdict": verdict,
        "flight_ready": verdict != "FAIL",
        "input_summary": _build_input_summary(log, alignment, include_subsystems=True),
        "subsystem_summary": sub_summary,
        "subsystems": subsystems_out,
        "diagnostics": diagnostics,
        "thresholds_used": _build_thresholds_used(opts),
    }
    return _clean_zero(result)


def _run_fft(args: argparse.Namespace) -> dict[str, Any]:
    cfg = _load_config_json(getattr(args, "config", None))
    opts = _build_and_validate_opts(args, cfg)
    log, alignment = _load_flight_log(args, cfg)
    cols_override = None
    if getattr(args, "columns", None):
        cols_override = [c.strip().lower() for c in args.columns.split(",") if c.strip()]
        if not cols_override:
            raise LogError("--columns must contain at least one column name.")
    diagnostics: list[dict[str, str]] = []
    if log.binary_meta.get("truncated_eof_salvaged"):
        disc = log.binary_meta.get("truncated_eof_bytes_discarded", 0)
        diagnostics.append(_diag(
            "MEDIUM", "input", "CAUTION", "BINARY_TRUNCATED_EOF_SALVAGED",
            f"Salvaged truncated binary log at EOF (discarded {disc} incomplete trailing byte(s)).",
            "Inspect flight battery brownout, power rail integrity, and SD card health.",
            "Binary decoder --allow-truncated-eof",
        ))
    fft_res = _analyze_fft(log, opts, diagnostics, columns_override=cols_override)
    verdict = "PASS" if fft_res["status"] == "NOT_PRESENT" else fft_res["status"]
    if log.binary_meta.get("truncated_eof_salvaged"):
        verdict = _max_severity(verdict, "CAUTION")
    return _clean_zero({
        "schema_version": SCHEMA_VERSION,
        "phase_scope": PHASE_SCOPE,
        "verdict": verdict,
        "input_summary": _build_input_summary(log, alignment, include_subsystems=False),
        "fft": fft_res,
        "diagnostics": diagnostics,
        "thresholds_used": {
            k: v for k, v in _build_thresholds_used(opts).items()
            if k.startswith(("fft_", "harmonic_", "notch_", "dt_jitter_", "ins_hntch_"))
        },
    })


def _run_battery(args: argparse.Namespace) -> dict[str, Any]:
    cfg = _load_config_json(getattr(args, "config", None))
    opts = _build_and_validate_opts(args, cfg)
    log, alignment = _load_flight_log(args, cfg)
    diagnostics: list[dict[str, str]] = []
    if log.binary_meta.get("truncated_eof_salvaged"):
        disc = log.binary_meta.get("truncated_eof_bytes_discarded", 0)
        diagnostics.append(_diag(
            "MEDIUM", "input", "CAUTION", "BINARY_TRUNCATED_EOF_SALVAGED",
            f"Salvaged truncated binary log at EOF (discarded {disc} incomplete trailing byte(s)).",
            "Inspect flight battery brownout, power rail integrity, and SD card health.",
            "Binary decoder --allow-truncated-eof",
        ))
    bat_res = _analyze_battery(log, opts, diagnostics)
    verdict = "PASS" if bat_res["status"] == "NOT_PRESENT" else bat_res["status"]
    if log.binary_meta.get("truncated_eof_salvaged"):
        verdict = _max_severity(verdict, "CAUTION")
    return _clean_zero({
        "schema_version": SCHEMA_VERSION,
        "phase_scope": PHASE_SCOPE,
        "verdict": verdict,
        "input_summary": _build_input_summary(log, alignment, include_subsystems=False),
        "battery": bat_res,
        "diagnostics": diagnostics,
        "thresholds_used": {
            k: v for k, v in _build_thresholds_used(opts).items()
            if k.startswith(("sag_", "v_cell_", "min_active_", "min_current_"))
        },
    })


def _run_thresholds() -> dict[str, Any]:
    return _clean_zero({
        "schema_version": SCHEMA_VERSION,
        "phase_scope": PHASE_SCOPE,
        "thresholds": THRESHOLD_CATALOG,
    })


def _example_csv_template() -> str:
    lines = [
        "time_s,gyro_x,gyro_y,gyro_z,vibe_x,vibe_y,vibe_z,clip_0,volt,curr,sv,mot_1,mot_2,mot_3,mot_4,hdop,nsats,fix_type,rc_rssi,rc_failsafe"
    ]
    for i in range(16):
        t = i * 0.1
        gx = 0.01 * math.sin(2.0 * math.pi * 1.5 * t)
        gy = 0.01 * math.cos(2.0 * math.pi * 1.5 * t)
        curr = 12.0 + (4.0 if (i % 4) >= 2 else 0.0)
        volt = 24.4 - 0.04 * curr
        lines.append(
            f"{t:.2f},{gx:.5f},{gy:.5f},0.00200,5.2,5.0,5.4,0,{volt:.3f},{curr:.2f},0.15,"
            f"1420,1425,1418,1422,0.9,14,3,96,0"
        )
    return "\n".join(lines)


def _example_override_json() -> dict[str, Any]:
    return {
        "vibe_caution_ms2": 15.0,
        "vibe_fail_ms2": 30.0,
        "accel_clip_g": 16.0,
        "fft_size": 1024,
        "max_fft_windows": 64,
        "fft_caution_snr_db": 15.0,
        "fft_fail_snr_db": 25.0,
        "fft_caution_amp_rads": 0.25,
        "fft_fail_amp_rads": 0.60,
        "notch_bw_ratio": 0.5,
        "blades": 2,
        "chemistry": "lipo",
        "sag_caution_pct": 15.0,
        "sag_fail_pct": 25.0,
        "ekf_caution_ratio": 0.5,
        "ekf_fail_ratio": 1.0,
        "mot_sat_threshold": 0.95,
        "mot_sat_caution_pct": 2.0,
        "mot_sat_fail_pct": 10.0,
        "mot_spread_caution": 0.12,
        "mot_spread_fail": 0.25,
    }


# ---------------------------------------------------------------------------
# Human-readable formatters (no "None", no NaN/Inf, no -0.0)
# ---------------------------------------------------------------------------

def _format_analyze_text(res: dict[str, Any]) -> str:
    inp = res["input_summary"]
    lines = [
        "=== Flight Log Analysis (Phase 6a + 6b: CSV / PX4 ULog / ArduPilot DataFlash) ===",
        f"Verdict      : {res['verdict']} (flight_ready={str(res['flight_ready']).lower()})",
        f"Sources      : {', '.join(inp['sources'])} ({inp['mode']}, duration={_fmt_num(inp['duration_s'], 2)} s, unit={inp['time_unit_used']})",
        "Subsystems   : " + " | ".join(f"{k}={v}" for k, v in res["subsystem_summary"].items()),
    ]
    if inp.get("instances_selected"):
        inst_str = ", ".join(f"{k}={v}" for k, v in sorted(inp["instances_selected"].items()))
        lines.append(f"Instances    : {inst_str}")
    subs = res["subsystems"]
    if subs["vibe"]["status"] != "NOT_PRESENT":
        vb = subs["vibe"]
        lines.append(
            f"VIBE         : {vb['status']} (source={vb['source']}, max_P95={_fmt_num(vb['max_axis_p95_ms2'], 2)} m/s^2, "
            f"max_RMS={_fmt_num(vb['max_axis_rms_ms2'], 2)} m/s^2, clip_delta={vb['clip_delta_total']})"
        )
    if subs["fft"]["status"] != "NOT_PRESENT":
        ff = subs["fft"]
        f1 = ff["fundamental_hz"]["value"]
        lines.append(
            f"FFT          : {ff['status']} (fs={_fmt_num(ff['fs_hz'], 1)} Hz, n_fft={ff['n_fft']}, "
            f"windows={ff['windows_averaged']}, f_1x={_fmt_num(f1, 2)} Hz)"
        )
        nr = ff.get("notch_recommendations")
        if nr:
            ap = nr["ardupilot"]
            px = nr["px4"]
            lines.append(
                f"Notch Rec    : ArduPilot MODE={ap['INS_HNTCH_MODE']} FREQ={_fmt_num(ap['INS_HNTCH_FREQ'], 1)} Hz "
                f"BW={_fmt_num(ap['INS_HNTCH_BW'], 1)} Hz HMNCS={ap['INS_HNTCH_HMNCS']} | "
                f"PX4 NF0_FRQ={_fmt_num(px['IMU_GYRO_NF0_FRQ'], 1)} Hz NF0_BW={_fmt_num(px['IMU_GYRO_NF0_BW'], 1)} Hz"
            )
    if subs["battery"]["status"] != "NOT_PRESENT":
        bt = subs["battery"]
        lines.append(
            f"Battery      : {bt['status']} (Vmin={_fmt_num(bt['v_min_v'], 2)} V, sag={_fmt_num(bt['sag_pct'], 1)}%, "
            f"pack_ir={_fmt_num(bt['pack_ir_ohm'], 4)} ohm, R2={_fmt_num(bt['r_squared'], 3)})"
        )
    if subs["ekf"]["status"] != "NOT_PRESENT":
        ek = subs["ekf"]
        lines.append(f"EKF          : {ek['status']} (fault_flags_nonzero={ek['fault_flags_nonzero_count']})")
    if subs["motors"]["status"] != "NOT_PRESENT":
        mt = subs["motors"]
        lines.append(
            f"Motors       : {mt['status']} (scale={mt['scale_detected']}, max_sat={_fmt_num(mt['max_saturation_pct'], 1)}%, "
            f"spread={_fmt_num(mt['mean_spread'], 3)})"
        )
    if subs["gnss"]["status"] != "NOT_PRESENT":
        gn = subs["gnss"]
        lines.append(
            f"GNSS         : {gn['status']} (hdop_P95={_fmt_num(gn['hdop_p95'], 2)}, "
            f"nsats_min={_fmt_num(gn['nsats_min'], 0)}, fix_loss={gn['fix_loss_count']})"
        )
    if subs["rc"]["status"] != "NOT_PRESENT":
        rc = subs["rc"]
        lines.append(
            f"RC           : {rc['status']} (failsafe={rc['failsafe_count']}, rssi_min={_fmt_num(rc['rssi_min'], 1)})"
        )

    if res["diagnostics"]:
        lines.append("Diagnostics  :")
        for d in res["diagnostics"]:
            lines.append(f"  - [{d['priority']}] {d['subsystem']}/{d['code']}: {d['message']}")
    return "\n".join(lines)


def _format_fft_text(res: dict[str, Any]) -> str:
    ff = res["fft"]
    if ff["status"] == "NOT_PRESENT":
        return (
            f"=== FFT Spectral Analysis ===\n"
            f"Status       : NOT_PRESENT ({ff.get('reason', 'no gyro data')})"
        )
    lines = [
        f"=== FFT Spectral Analysis ({ff['status']}) ===",
        f"Sampling     : fs={_fmt_num(ff['fs_hz'], 1)} Hz | jitter={_fmt_num(ff['dt_jitter_pct'], 2)}% | resampled={str(ff['resampled']).lower()}",
        f"Windowing    : Hann periodic, n_fft={ff['n_fft']}, df={_fmt_num(ff['freq_resolution_hz'], 3)} Hz, windows={ff['windows_averaged']}",
        f"Fundamental  : {_fmt_num(ff['fundamental_hz']['value'], 2)} Hz ({ff['fundamental_hz']['source']})",
    ]
    if ff["dominant_peaks"]:
        lines.append("Top Peaks    :")
        for p in ff["dominant_peaks"][:6]:
            lines.append(
                f"  - {p['axis']} @ {_fmt_num(p['freq_hz'], 2)} Hz [{p['harmonic_label']}] "
                f"amp={_fmt_num(p['amplitude'], 4)} rad/s SNR={_fmt_num(p['snr_db'], 1)} dB"
            )
    nr = ff.get("notch_recommendations")
    if nr:
        ap = nr["ardupilot"]
        px = nr["px4"]
        lines.append(
            f"ArduPilot    : INS_HNTCH_MODE={ap['INS_HNTCH_MODE']} INS_HNTCH_FREQ={_fmt_num(ap['INS_HNTCH_FREQ'], 1)} "
            f"INS_HNTCH_BW={_fmt_num(ap['INS_HNTCH_BW'], 1)} INS_HNTCH_HMNCS={ap['INS_HNTCH_HMNCS']}"
        )
        lines.append(
            f"PX4          : IMU_GYRO_NF0_FRQ={_fmt_num(px['IMU_GYRO_NF0_FRQ'], 1)} "
            f"IMU_GYRO_NF0_BW={_fmt_num(px['IMU_GYRO_NF0_BW'], 1)} IMU_GYRO_DNF_EN={px['IMU_GYRO_DNF_EN']}"
        )
    return "\n".join(lines)


def _format_battery_text(res: dict[str, Any]) -> str:
    bt = res["battery"]
    if bt["status"] == "NOT_PRESENT":
        return "=== Battery Analysis ===\nStatus       : NOT_PRESENT"
    return "\n".join([
        f"=== Battery Analysis ({bt['status']}) ===",
        f"Voltage      : min={_fmt_num(bt['v_min_v'], 3)} V | max={_fmt_num(bt['v_max_v'], 3)} V | sag={_fmt_num(bt['sag_max_v'], 3)} V ({_fmt_num(bt['sag_pct'], 1)}%)",
        f"Per-Cell Min : {_fmt_num(bt['v_per_cell_min_v'], 3)} V (cells_s={_fmt_num(bt['cells_s_used'], 0)}, chem={bt['chemistry']})",
        f"Pack IR      : {_fmt_num(bt['pack_ir_ohm'], 5)} ohm (method={bt['pack_ir_method']}, R2={_fmt_num(bt['r_squared'], 4)}, RMSE={_fmt_num(bt['rmse_mv'], 1)} mV)",
        f"Energy Used  : {_fmt_num(bt['mah_used'], 1)} mAh | {_fmt_num(bt['wh_used'], 3)} Wh",
    ])


def _format_thresholds_text(res: dict[str, Any]) -> str:
    lines = ["=== Flight Log Analyzer Threshold Catalog ==="]
    for k, meta in res["thresholds"].items():
        lines.append(f"  {k}: {meta['default']} {meta['unit']} [{meta['provenance']}]")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Argument parser & entrypoint
# ---------------------------------------------------------------------------

def _add_input_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--log", help="Universal flight log path (.ulg, .bin, or .csv), or '-' for stdin (auto-detected by magic bytes).")
    p.add_argument("--csv", help="Unified normalized CSV path, or '-' for stdin.")
    p.add_argument("--csv-dir", help="Directory containing per-topic CSV files (ulog2csv / DataFlash export).")
    p.add_argument("--imu-csv", help="Per-topic IMU/gyro CSV path.")
    p.add_argument("--vibe-csv", help="Per-topic VIBE CSV path.")
    p.add_argument("--bat-csv", help="Per-topic battery CSV path.")
    p.add_argument("--ekf-csv", help="Per-topic EKF innovations CSV path.")
    p.add_argument("--mot-csv", help="Per-topic motor/actuator outputs CSV path.")
    p.add_argument("--gnss-csv", help="Per-topic GNSS CSV path.")
    p.add_argument("--rc-csv", help="Per-topic RC input CSV path.")
    p.add_argument("--imu-instance", type=int, help="Select IMU/VIBE sensor instance (ULog multi_id or DataFlash I/IMU).")
    p.add_argument("--bat-instance", type=int, help="Select battery instance (ULog multi_id or DataFlash Inst/I).")
    p.add_argument("--ekf-instance", type=int, help="Select EKF core instance (ULog multi_id or DataFlash C).")
    p.add_argument("--gnss-instance", type=int, help="Select GNSS instance (ULog multi_id or DataFlash I).")
    p.add_argument("--config", help="Optional JSON file with threshold/parameter overrides.")
    p.add_argument("--delimiter", help="CSV delimiter character (default: ',').")
    p.add_argument("--time-unit", choices=["auto", "s", "ms", "us"], help="Timestamp column unit (default: auto by name).")
    p.add_argument("--gyro-unit", choices=["rad_s", "deg_s"], help="Gyro unit in CSV (default: rad_s).")
    p.add_argument("--t-start", type=float, help="Relative window start time in seconds.")
    p.add_argument("--t-end", type=float, help="Relative window end time in seconds.")
    p.add_argument("--max-file-mb", type=float, help="Maximum log file size in MB (default: 50).")
    p.add_argument("--max-rows", type=int, help="Maximum data rows per stream (default: 250000).")
    p.add_argument("--allow-truncated-eof", action="store_true", help="Allow salvaging truncated final frame at EOF in .ulg/.bin logs (raises CAUTION).")
    p.add_argument("--json", action="store_true", help="Emit deterministic JSON output.")


def _add_fft_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--fft-size", type=int, help="Requested FFT size (power of 2 in [64, 8192], default: 1024).")
    p.add_argument("--max-fft-windows", type=int, help="Max Welch 50%%-overlap windows averaged (default: 64).")
    p.add_argument("--fft-min-freq-hz", type=float, help="Minimum frequency for peak/noise floor evaluation (Hz).")
    p.add_argument("--fft-min-snr-db", type=float, help="Minimum spectral peak SNR (dB).")
    p.add_argument("--fft-caution-snr-db", type=float, help="FFT CAUTION SNR threshold (dB).")
    p.add_argument("--fft-fail-snr-db", type=float, help="FFT FAIL SNR threshold (dB).")
    p.add_argument("--fft-caution-amp-rads", type=float, help="FFT CAUTION amplitude threshold (rad/s).")
    p.add_argument("--fft-fail-amp-rads", type=float, help="FFT FAIL amplitude threshold (rad/s).")
    p.add_argument("--harmonic-tol-pct", type=float, help="Relative tolerance for harmonic matching (%%).")
    p.add_argument("--notch-bw-ratio", type=float, help="Notch bandwidth ratio relative to INS_HNTCH_FREQ.")
    p.add_argument("--dt-jitter-caution-pct", type=float, help="IMU dt jitter caution threshold (%%).")
    p.add_argument("--hover-rpm", type=float, help="Nominal hover motor RPM if RPM column is absent.")
    p.add_argument("--blades", type=int, help="Propeller blade count (default: 2).")
    p.add_argument("--hover-throttle", type=float, help="Nominal hover throttle in (0, 1].")
    p.add_argument("--has-esc-telemetry", action="store_true", help="Force INS_HNTCH_MODE=3 recommendation.")


def _add_battery_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--cells-s", type=int, help="Battery series cell count (S).")
    p.add_argument("--cells-p", type=int, help="Battery parallel cell count (P, default: 1).")
    p.add_argument("--chemistry", choices=["lipo", "liion", "lihv"], help="Battery chemistry defaults (default: lipo).")
    p.add_argument("--expected-pack-ir-ohm", type=float, help="Expected nominal pack IR in ohm.")
    p.add_argument("--min-active-curr-a", type=float, help="Minimum current for active pack_ir regression (A).")
    p.add_argument("--min-current-std-a", type=float, help="Minimum current std for pack_ir observability (A).")
    p.add_argument("--sag-caution-pct", type=float, help="Relative voltage sag CAUTION threshold (%%).")
    p.add_argument("--sag-fail-pct", type=float, help="Relative voltage sag FAIL threshold (%%).")
    p.add_argument("--v-cell-caution-v", type=float, help="Minimum per-cell CAUTION voltage (V).")
    p.add_argument("--v-cell-fail-v", type=float, help="Minimum per-cell FAIL voltage (V).")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Pure-stdlib UAV flight log analyzer (Phase 6a + 6b: CSV, PX4 ULog .ulg & ArduPilot DataFlash .bin)."
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_an = sub.add_parser("analyze", help="Full multi-subsystem diagnostic analysis of CSV, .ulg, or .bin flight logs.")
    _add_input_args(p_an)
    _add_fft_args(p_an)
    _add_battery_args(p_an)
    p_an.add_argument("--vibe-caution-ms2", type=float, help="VIBE CAUTION threshold (m/s^2, default: 15).")
    p_an.add_argument("--vibe-fail-ms2", type=float, help="VIBE FAIL threshold (m/s^2, default: 30).")
    p_an.add_argument("--accel-clip-g", type=float, help="Raw accelerometer clipping threshold in g (default: 16).")
    p_an.add_argument("--ekf-caution-ratio", type=float, help="EKF innovation ratio CAUTION threshold (default: 0.5).")
    p_an.add_argument("--ekf-fail-ratio", type=float, help="EKF innovation ratio FAIL threshold (default: 1.0).")
    p_an.add_argument("--motor-scale", choices=["auto", "norm", "pwm"], help="Motor output scaling mode (default: auto).")
    p_an.add_argument("--motor-pwm-min", type=float, help="Motor PWM minimum in us (default: 1000).")
    p_an.add_argument("--motor-pwm-max", type=float, help="Motor PWM maximum in us (default: 2000).")
    p_an.add_argument("--mot-sat-threshold", type=float, help="Normalized motor saturation threshold (default: 0.95).")
    p_an.add_argument("--mot-sat-caution-pct", type=float, help="Motor saturation CAUTION %% (default: 2).")
    p_an.add_argument("--mot-sat-fail-pct", type=float, help="Motor saturation FAIL %% (default: 10).")
    p_an.add_argument("--mot-spread-caution", type=float, help="Motor mean asymmetry CAUTION (default: 0.12).")
    p_an.add_argument("--mot-spread-fail", type=float, help="Motor mean asymmetry FAIL (default: 0.25).")
    p_an.add_argument("--gnss-hdop-p95-caution", type=float, help="GNSS HDOP P95 CAUTION threshold.")
    p_an.add_argument("--gnss-hdop-p95-fail", type=float, help="GNSS HDOP P95 FAIL threshold.")
    p_an.add_argument("--gnss-hdop-max-fail", type=float, help="GNSS HDOP max FAIL threshold.")
    p_an.add_argument("--gnss-sats-caution", type=int, help="GNSS minimum satellites CAUTION threshold.")
    p_an.add_argument("--gnss-sats-fail", type=int, help="GNSS minimum satellites FAIL threshold.")
    p_an.add_argument("--rc-rssi-mode", choices=["auto", "pct", "dbm"], help="RC RSSI interpretation mode (default: auto).")
    p_an.add_argument("--rc-rssi-pct-caution", type=float, help="RC RSSI %% CAUTION threshold.")
    p_an.add_argument("--rc-rssi-pct-fail", type=float, help="RC RSSI %% FAIL threshold.")
    p_an.add_argument("--rc-rssi-dbm-caution", type=float, help="RC RSSI dBm CAUTION threshold.")
    p_an.add_argument("--rc-rssi-dbm-fail", type=float, help="RC RSSI dBm FAIL threshold.")

    p_fft = sub.add_parser("fft", help="Focused Welch Hann FFT and notch filter recommendations.")
    _add_input_args(p_fft)
    _add_fft_args(p_fft)
    p_fft.add_argument("--columns", help="Comma-separated IMU columns to analyze (default: gyro_x,gyro_y,gyro_z).")

    p_bat = sub.add_parser("battery", help="Focused battery sag, energy, and pack_ir regression analysis.")
    _add_input_args(p_bat)
    _add_battery_args(p_bat)

    p_thr = sub.add_parser("thresholds", help="Display auditable threshold catalog with provenance and formulas.")
    p_thr.add_argument("--json", action="store_true", help="Emit deterministic JSON output.")

    p_ex = sub.add_parser("example", help="Print override JSON template or minimal valid CSV template.")
    p_ex.add_argument("--csv-template", action="store_true", help="Print a minimal 16-row CSV template.")

    return parser


def _ensure_finite_cli(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise LogError(f"CLI argument '--{key.replace('_', '-')}' must be finite.")


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        _ensure_finite_cli(args)
        if args.cmd == "example":
            if args.csv_template:
                print(_example_csv_template())
            else:
                print(json.dumps(_clean_zero(_example_override_json()), indent=2, allow_nan=False))
            return 0
        if args.cmd == "thresholds":
            res = _run_thresholds()
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print(_format_thresholds_text(res))
            return 0
        if args.cmd == "fft":
            res = _run_fft(args)
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print(_format_fft_text(res))
            return 0
        if args.cmd == "battery":
            res = _run_battery(args)
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print(_format_battery_text(res))
            return 0
        res = _run_analyze(args)
        if args.json:
            print(json.dumps(res, indent=2, allow_nan=False))
        else:
            print(_format_analyze_text(res))
        return 0
    except (
        BinaryDecodeError,
        LogError,
        ValueError,
        OverflowError,
        OSError,
        UnicodeDecodeError,
        json.JSONDecodeError,
        csv.Error,
        struct.error,
    ) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
