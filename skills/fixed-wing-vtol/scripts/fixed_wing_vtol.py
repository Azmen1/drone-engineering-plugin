#!/usr/bin/env python3
"""Pure-stdlib fixed-wing and QuadPlane (Lift+Cruise) sizing & mission analyzer."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

SCHEMA_VERSION = "1.0"
MAX_JSON_BYTES = 10 * 1024 * 1024
G_ACCEL = 9.80665
P0_PA = 101325.0
T0_K = 288.15
LAPSE_K_PER_M = 0.0065
ISA_PRESSURE_EXP = 5.25588
ISA_TEMP_MIN_K = 180.0
R_AIR = 287.058
RHO_SL = 1.225
MU_REF = 1.716e-5
T_REF_SUTH = 273.15
S_SUTH = 110.4

SUPPORTED_ARCHITECTURES_V1 = ("fixed_wing", "quadplane")
RESERVED_ARCHITECTURES_FUTURE = ("tilt_rotor", "tailsitter")
LIFT_ROTOR_STATES = ("stopped_aligned", "stopped_random", "windmilling")
LIFT_ROTOR_LAYOUTS = ("neutral_uncalibrated", "furu_short_boom", "rear_inverted")
CRUISE_SPEED_MODES = ("explicit", "max_range", "min_power", "carson")
RESERVE_MODES = ("fraction", "time")

# Initial parasitic drag delta estimates for lift rotors in cruise (overrideable).
LIFT_ROTOR_STATE_DELTA_CD0: dict[str, dict[str, Any]] = {
    "stopped_aligned": {
        "value": 0.006,
        "physical_range": [0.002, 0.008],
        "reference": "Initial conceptual estimate for stopped blades aligned with freestream; override via delta_cd0_lift_rotors_override.",
    },
    "stopped_random": {
        "value": 0.014,
        "physical_range": [0.008, 0.020],
        "reference": "Initial conceptual estimate for stopped blades in random azimuth; override via delta_cd0_lift_rotors_override.",
    },
    "windmilling": {
        "value": 0.026,
        "physical_range": [0.015, 0.040],
        "reference": "Initial conceptual estimate grounded in windmilling drag/negative thrust phenomenon reported by Mathur & Atkins (arXiv:2301.12316, <50% throttle @ 15 m/s).",
    },
}

PRESETS: dict[str, dict[str, Any]] = {
    "fixed_wing_mapping": {
        "schema_version": SCHEMA_VERSION,
        "name": "Fixed-Wing Mapping Reference (4.0 kg / 2.20 m)",
        "architecture": "fixed_wing",
        "environment": {
            "altitude_m": 0.0,
            "temp_c": None,
            "headwind_ms": 0.0,
        },
        "airframe": {
            "mass_kg": 4.0,
            "wingspan_m": 2.20,
            "wing_area_m2": 0.56,
            "aspect_ratio": None,
            "mac_m": None,
            "avionics_power_w": 15.0,
        },
        "aerodynamics": {
            "cd0_clean": 0.025,
            "oswald_e": 0.80,
            "cl_max": 1.35,
        },
        "stability": {
            "x_cg_m": 0.070,
            "x_np_m": 0.095,
            "empennage": {
                "s_h_m2": 0.095,
                "l_h_m": 0.65,
                "s_v_m2": 0.060,
                "l_v_m": 0.65,
            },
        },
        "cruise_propulsion": {
            "eta_prop": 0.72,
            "eta_motor": 0.85,
            "eta_esc": 0.95,
            "max_elec_power_w": 650.0,
        },
        "battery": {
            "cells_s": 6,
            "v_nom_per_cell_v": 3.6,
            "capacity_mah": 10000.0,
            "dod": 0.85,
            "c_rating_cont": 5.0,
        },
        "quadplane": None,
        "mission": {
            "cruise_speed_mode": "explicit",
            "cruise_speed_ms": 15.0,
            "cruise_time_min": None,
            "target_range_km": None,
            "hover_takeoff_s": 0.0,
            "hover_landing_s": 0.0,
            "transition_fwd_s": 0.0,
            "transition_back_s": 0.0,
            "reserve_mode": "fraction",
            "reserve_fraction": 0.15,
            "reserve_cruise_min": 0.0,
            "reserve_hover_s": 0.0,
        },
    },
    "quadplane_mapping": {
        "schema_version": SCHEMA_VERSION,
        "name": "QuadPlane Mapping Reference (5.75 kg / 2.394 m class, Lift+Cruise v1)",
        "architecture": "quadplane",
        "environment": {
            "altitude_m": 0.0,
            "temp_c": None,
            "headwind_ms": 0.0,
        },
        "airframe": {
            "mass_kg": 5.75,
            "wingspan_m": 2.394,
            "wing_area_m2": 0.62,
            "aspect_ratio": None,
            "mac_m": None,
            "avionics_power_w": 15.0,
        },
        "aerodynamics": {
            "cd0_clean": 0.028,
            "oswald_e": 0.78,
            "cl_max": 1.30,
        },
        "stability": {
            "x_cg_m": 0.075,
            "x_np_m": 0.101,
            "empennage": {
                "s_h_m2": 0.110,
                "l_h_m": 0.68,
                "s_v_m2": 0.072,
                "l_v_m": 0.68,
            },
        },
        "cruise_propulsion": {
            "eta_prop": 0.70,
            "eta_motor": 0.85,
            "eta_esc": 0.95,
            "max_elec_power_w": 850.0,
        },
        "battery": {
            "cells_s": 6,
            "v_nom_per_cell_v": 3.6,
            "capacity_mah": 12000.0,
            "dod": 0.85,
            "c_rating_cont": 5.0,
        },
        "quadplane": {
            "lift_rotors": 4,
            "lift_prop_diameter_m": 0.4064,
            "max_thrust_per_lift_motor_n": 29.42,
            "hover_fm": 0.65,
            "eta_vtol_elec": 0.82,
            "hover_power_elec_override_w": None,
            "transition_power_elec_override_w": None,
            "lift_hover_rpm": 4800.0,
            "delta_cd0_boom": 0.012,
            "lift_rotor_cruise_state": "stopped_aligned",
            "delta_cd0_lift_rotors_override": None,
            "lift_rotor_layout": "neutral_uncalibrated",
            "ld_sensitivity_delta": 4.0,
            "v_trans_ms_override": None,
            "v_trans_factor": 1.25,
            "q_assist_factor": 1.15,
            "transition_hover_power_frac": 0.65,
            "transition_cruise_power_frac": 1.15,
        },
        "mission": {
            "cruise_speed_mode": "explicit",
            "cruise_speed_ms": 17.5,
            "cruise_time_min": None,
            "target_range_km": None,
            "hover_takeoff_s": 45.0,
            "hover_landing_s": 45.0,
            "transition_fwd_s": 15.0,
            "transition_back_s": 15.0,
            "reserve_mode": "fraction",
            "reserve_fraction": 0.15,
            "reserve_cruise_min": 0.0,
            "reserve_hover_s": 0.0,
        },
    },
}


def _deep_copy_json(obj: Any) -> Any:
    return json.loads(json.dumps(obj))


def _reject_json_constant(token: str) -> Any:
    raise ValueError(f"Non-finite JSON constant rejected: {token}")


def _normalize_numbers(obj: Any) -> Any:
    if isinstance(obj, bool) or obj is None or isinstance(obj, (str, int)):
        return obj
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise ValueError(f"Non-finite output value computed: {obj!r}")
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, list):
        return [_normalize_numbers(item) for item in obj]
    if isinstance(obj, dict):
        return {str(k): _normalize_numbers(v) for k, v in obj.items()}
    return obj


def _dump_json(payload: dict[str, Any]) -> str:
    return json.dumps(_normalize_numbers(payload), indent=2, allow_nan=False)


def _is_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val))


def _is_int(val: Any) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


def _as_float(val: Any, name: str) -> float:
    if not _is_number(val):
        raise ValueError(f"{name} must be a finite number, got {val!r}.")
    return float(val)


def _as_pos_float(val: Any, name: str) -> float:
    num = _as_float(val, name)
    if num <= 0.0:
        raise ValueError(f"{name} must be > 0, got {num}.")
    return num


def _as_nonneg_float(val: Any, name: str) -> float:
    num = _as_float(val, name)
    if num < 0.0:
        raise ValueError(f"{name} must be >= 0, got {num}.")
    return num


def _as_unit_float(val: Any, name: str, allow_zero: bool = False) -> float:
    num = _as_float(val, name)
    if allow_zero:
        if not (0.0 <= num <= 1.0):
            raise ValueError(f"{name} must be in [0, 1], got {num}.")
    else:
        if not (0.0 < num <= 1.0):
            raise ValueError(f"{name} must be in (0, 1], got {num}.")
    return num


def _as_pos_int(val: Any, name: str) -> int:
    if not _is_int(val) or val <= 0:
        raise ValueError(f"{name} must be a positive integer, got {val!r}.")
    return int(val)


def _as_dict(val: Any, name: str) -> dict[str, Any]:
    if not isinstance(val, dict):
        raise ValueError(f"{name} must be a JSON object.")
    return val


def _ensure_finite_args(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise ValueError(f"CLI argument --{key.replace('_', '-')} must be finite, got {val!r}.")


def _validate_architecture(arch: Any) -> str:
    if not isinstance(arch, str) or not arch.strip():
        raise ValueError(f"architecture must be a non-empty string, got {arch!r}.")
    arch_clean = arch.strip()
    if arch_clean in RESERVED_ARCHITECTURES_FUTURE:
        raise ValueError(
            f"Architecture '{arch_clean}' is reserved in the v1 schema for a future release; "
            "v1 supports only 'fixed_wing' and 'quadplane'."
        )
    if arch_clean not in SUPPORTED_ARCHITECTURES_V1:
        raise ValueError(
            f"Unsupported architecture '{arch_clean}'; v1 supports 'fixed_wing' and 'quadplane'."
        )
    return arch_clean


def _load_config_from_path(path_str: str) -> dict[str, Any]:
    if path_str == "-":
        buf = getattr(sys.stdin, "buffer", None)
        if buf is not None:
            raw_bytes = buf.read(MAX_JSON_BYTES + 1)
            if len(raw_bytes) > MAX_JSON_BYTES:
                raise ValueError(f"JSON input exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
            raw = raw_bytes.decode("utf-8")
        else:
            raw = sys.stdin.read(MAX_JSON_BYTES + 1)
            if len(raw.encode("utf-8")) > MAX_JSON_BYTES:
                raise ValueError(f"JSON input exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
    else:
        cfg_path = Path(path_str)
        if not cfg_path.is_file():
            raise ValueError(f"Config file not found: {path_str}")
        if cfg_path.stat().st_size > MAX_JSON_BYTES:
            raise ValueError(f"JSON file '{path_str}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
        with cfg_path.open("rb") as f:
            raw_bytes = f.read(MAX_JSON_BYTES + 1)
        if len(raw_bytes) > MAX_JSON_BYTES:
            raise ValueError(f"JSON file '{path_str}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
        raw = raw_bytes.decode("utf-8")
    data = json.loads(raw, parse_constant=_reject_json_constant)
    if not isinstance(data, dict):
        raise ValueError("Configuration JSON root must be an object.")
    return data


def _load_base_config(args: argparse.Namespace) -> dict[str, Any]:
    if args.preset is not None and args.config is not None:
        raise ValueError("Specify either --preset or --config, not both.")
    if args.config is not None:
        return _load_config_from_path(args.config)
    preset_name = args.preset if args.preset is not None else "quadplane_mapping"
    if preset_name not in PRESETS:
        raise ValueError(f"Unknown preset '{preset_name}'.")
    return _deep_copy_json(PRESETS[preset_name])


def _apply_common_overrides(cfg: dict[str, Any], args: argparse.Namespace, is_compare: bool = False) -> None:
    if not is_compare and getattr(args, "architecture", None) is not None:
        arch = _validate_architecture(args.architecture)
        cfg["architecture"] = arch
        if arch == "quadplane" and cfg.get("quadplane") is None:
            cfg["quadplane"] = _deep_copy_json(PRESETS["quadplane_mapping"]["quadplane"])

    if "environment" in cfg and cfg["environment"] is None:
        cfg["environment"] = {}
    env = cfg.setdefault("environment", {})
    if not isinstance(env, dict):
        raise ValueError("environment must be a JSON object.")
    if getattr(args, "altitude_m", None) is not None:
        env["altitude_m"] = args.altitude_m
    if getattr(args, "temp_c", None) is not None:
        env["temp_c"] = args.temp_c
    if getattr(args, "headwind_ms", None) is not None:
        env["headwind_ms"] = args.headwind_ms

    af = cfg.setdefault("airframe", {})
    if not isinstance(af, dict):
        raise ValueError("airframe must be a JSON object.")
    if getattr(args, "mass_kg", None) is not None:
        af["mass_kg"] = args.mass_kg
    if getattr(args, "wingspan_m", None) is not None:
        af["wingspan_m"] = args.wingspan_m
    if getattr(args, "wing_area_m2", None) is not None:
        af["wing_area_m2"] = args.wing_area_m2
    if getattr(args, "aspect_ratio", None) is not None:
        af["aspect_ratio"] = args.aspect_ratio
    if getattr(args, "mac_m", None) is not None:
        af["mac_m"] = args.mac_m

    aero = cfg.setdefault("aerodynamics", {})
    if not isinstance(aero, dict):
        raise ValueError("aerodynamics must be a JSON object.")
    if getattr(args, "cd0_clean", None) is not None:
        aero["cd0_clean"] = args.cd0_clean
    if getattr(args, "oswald_e", None) is not None:
        aero["oswald_e"] = args.oswald_e
    if getattr(args, "cl_max", None) is not None:
        aero["cl_max"] = args.cl_max

    if getattr(args, "x_cg_m", None) is not None or getattr(args, "x_np_m", None) is not None:
        stab = cfg.get("stability")
        if stab is None:
            stab = {}
            cfg["stability"] = stab
        if not isinstance(stab, dict):
            raise ValueError("stability must be a JSON object.")
        if getattr(args, "x_cg_m", None) is not None:
            stab["x_cg_m"] = args.x_cg_m
        if getattr(args, "x_np_m", None) is not None:
            stab["x_np_m"] = args.x_np_m

    qp_override_keys = (
        "delta_cd0_boom",
        "delta_cd0_lift_rotors",
        "lift_rotor_state",
        "lift_rotor_layout",
        "ld_sensitivity_delta",
    )
    has_qp_ov = any(getattr(args, k, None) is not None for k in qp_override_keys)
    if has_qp_ov:
        if cfg.get("quadplane") is None:
            if is_compare or cfg.get("architecture") == "quadplane":
                cfg["quadplane"] = _deep_copy_json(PRESETS["quadplane_mapping"]["quadplane"])
        if isinstance(cfg.get("quadplane"), dict):
            qp = cfg["quadplane"]
            if getattr(args, "delta_cd0_boom", None) is not None:
                qp["delta_cd0_boom"] = args.delta_cd0_boom
            if getattr(args, "delta_cd0_lift_rotors", None) is not None:
                qp["delta_cd0_lift_rotors_override"] = args.delta_cd0_lift_rotors
            if getattr(args, "lift_rotor_state", None) is not None:
                qp["lift_rotor_cruise_state"] = args.lift_rotor_state
                if getattr(args, "delta_cd0_lift_rotors", None) is None:
                    qp["delta_cd0_lift_rotors_override"] = None
            if getattr(args, "lift_rotor_layout", None) is not None:
                qp["lift_rotor_layout"] = args.lift_rotor_layout
            if getattr(args, "ld_sensitivity_delta", None) is not None:
                qp["ld_sensitivity_delta"] = args.ld_sensitivity_delta

    mission = cfg.setdefault("mission", {})
    if not isinstance(mission, dict):
        raise ValueError("mission must be a JSON object.")
    if getattr(args, "cruise_mode", None) is not None:
        mission["cruise_speed_mode"] = args.cruise_mode
    if getattr(args, "cruise_speed_ms", None) is not None:
        mission["cruise_speed_ms"] = args.cruise_speed_ms
        if getattr(args, "cruise_mode", None) is None:
            mission["cruise_speed_mode"] = "explicit"
    if getattr(args, "hover_time_s", None) is not None:
        total_h = _as_nonneg_float(args.hover_time_s, "--hover-time-s")
        mission["hover_takeoff_s"] = total_h / 2.0
        mission["hover_landing_s"] = total_h / 2.0
    if getattr(args, "transition_time_s", None) is not None:
        total_t = _as_nonneg_float(args.transition_time_s, "--transition-time-s")
        mission["transition_fwd_s"] = total_t / 2.0
        mission["transition_back_s"] = total_t / 2.0
    if getattr(args, "cruise_time_min", None) is not None and getattr(args, "target_range_km", None) is not None:
        raise ValueError("Specify at most one of --cruise-time-min or --target-range-km, not both.")
    if getattr(args, "cruise_time_min", None) is not None:
        mission["cruise_time_min"] = args.cruise_time_min
        mission["target_range_km"] = None
    if getattr(args, "target_range_km", None) is not None:
        mission["target_range_km"] = args.target_range_km
        mission["cruise_time_min"] = None
    if getattr(args, "reserve_fraction", None) is not None:
        mission["reserve_mode"] = "fraction"
        mission["reserve_fraction"] = args.reserve_fraction


def _resolve_wing_geometry(af: dict[str, Any]) -> tuple[float, float, float, float]:
    b_raw = af.get("wingspan_m")
    s_raw = af.get("wing_area_m2")
    ar_raw = af.get("aspect_ratio")

    b = _as_pos_float(b_raw, "airframe.wingspan_m") if b_raw is not None else None
    s = _as_pos_float(s_raw, "airframe.wing_area_m2") if s_raw is not None else None
    ar = _as_pos_float(ar_raw, "airframe.aspect_ratio") if ar_raw is not None else None

    count = sum(v is not None for v in (b, s, ar))
    if count < 2:
        raise ValueError("Provide at least two of airframe.wingspan_m, airframe.wing_area_m2, airframe.aspect_ratio.")
    if b is not None and s is not None and ar is not None:
        ar_calc = (b * b) / s
        if abs(ar_calc - ar) / ar > 1e-3:
            raise ValueError(
                f"Inconsistent wing geometry: wingspan_m^2 / wing_area_m2 = {ar_calc:.4f} != aspect_ratio {ar:.4f}."
            )
    elif b is not None and s is not None:
        ar = (b * b) / s
    elif b is not None and ar is not None:
        s = (b * b) / ar
    elif s is not None and ar is not None:
        b = math.sqrt(ar * s)

    assert b is not None and s is not None and ar is not None
    mac_raw = af.get("mac_m")
    mac_m = _as_pos_float(mac_raw, "airframe.mac_m") if mac_raw is not None else (s / b)
    return b, s, ar, mac_m


VALID_TEMP_MODES = ("local_oat_c", "sea_level_isa_ref")


def _compute_isa(
    altitude_m: float,
    temp_c: float | None = None,
    *,
    temp_c_mode: str = "local_oat_c",
) -> dict[str, Any]:
    """Compute ISA troposphere properties.

    - temp_c_mode="local_oat_c" (default): temp_c is local OAT (deg C); when None,
      uses standard ISA local temperature 15.0 - 0.0065 * h.
    - temp_c_mode="sea_level_isa_ref" (legacy opt-in): temp_c is sea-level reference
      temperature (deg C) and applies -0.0065 K/m lapse rate.
    """
    if temp_c_mode not in VALID_TEMP_MODES:
        raise ValueError(f"environment.temp_c_mode must be one of {VALID_TEMP_MODES}, got {temp_c_mode!r}.")
    if not (-500.0 <= altitude_m <= 11000.0):
        raise ValueError(f"environment.altitude_m must be in [-500, 11000] m, got {altitude_m}.")
    if temp_c is not None and not (-60.0 <= temp_c <= 60.0):
        raise ValueError(f"environment.temp_c must be in [-60, 60] C, got {temp_c}.")
    t_isa_c = 15.0 - LAPSE_K_PER_M * altitude_m
    if temp_c_mode == "local_oat_c":
        t_local_raw = t_isa_c if temp_c is None else float(temp_c)
        temp_k = max(ISA_TEMP_MIN_K, 273.15 + t_local_raw)
    else:
        t_sl_c = 15.0 if temp_c is None else float(temp_c)
        temp_k = max(ISA_TEMP_MIN_K, (273.15 + t_sl_c) - LAPSE_K_PER_M * altitude_m)
    base = 1.0 - (LAPSE_K_PER_M * altitude_m) / T0_K
    if base <= 0.0:
        raise ValueError(f"Invalid ISA base for altitude_m={altitude_m}.")
    pressure_pa = P0_PA * (base ** ISA_PRESSURE_EXP)
    rho_kg_m3 = pressure_pa / (R_AIR * temp_k)
    mu_pa_s = MU_REF * ((temp_k / T_REF_SUTH) ** 1.5) * ((T_REF_SUTH + S_SUTH) / (temp_k + S_SUTH))
    temp_local_c = temp_k - 273.15
    isa_deviation_c = temp_local_c - t_isa_c
    return {
        "altitude_m": altitude_m,
        "temp_c": temp_c,
        "temp_local_c": temp_local_c,
        "isa_deviation_c": isa_deviation_c,
        "temp_c_convention": temp_c_mode,
        "pressure_pa": pressure_pa,
        "rho_kg_m3": rho_kg_m3,
        "mu_pa_s": mu_pa_s,
    }


def _build_polar_point(
    v_air_ms: float,
    weight_n: float,
    rho: float,
    wing_area_m2: float,
    mac_m: float,
    mu_pa_s: float,
    cd0_eff: float,
    induced_k: float,
    v_stall_ms: float,
    eta_cruise_total: float,
    avionics_power_w: float,
    headwind_ms: float,
    cl_max: float,
    is_quadplane: bool,
    delta_ld: float,
) -> dict[str, Any]:
    q_dyn = 0.5 * rho * v_air_ms * v_air_ms
    q_s = q_dyn * wing_area_m2
    if not (math.isfinite(q_s) and q_s > 0.0):
        raise ValueError("Dynamic pressure * wing area underflowed/overflowed.")
    cl = weight_n / q_s
    cd = cd0_eff + induced_k * cl * cl
    if not (math.isfinite(cl) and math.isfinite(cd) and cd > 0.0):
        raise ValueError("Polar CL/CD out of finite positive range.")
    ld = cl / cd
    drag_n = q_s * cd
    p_aero_w = drag_n * v_air_ms
    p_prop_elec_w = p_aero_w / eta_cruise_total
    p_elec_total_w = p_prop_elec_w + avionics_power_w
    if not (math.isfinite(v_stall_ms) and v_stall_ms > 0.0):
        raise ValueError("v_stall_ms must be finite and > 0.")
    stall_margin_ratio = v_air_ms / v_stall_ms
    groundspeed_ms = max(0.0, v_air_ms - headwind_ms)
    reynolds = rho * v_air_ms * mac_m / mu_pa_s

    row: dict[str, Any] = {
        "airspeed_ms": v_air_ms,
        "groundspeed_ms": groundspeed_ms,
        "cl": cl,
        "cd": cd,
        "ld": ld,
        "drag_n": drag_n,
        "p_aero_w": p_aero_w,
        "p_prop_elec_w": p_prop_elec_w,
        "p_elec_total_w": p_elec_total_w,
        "stall_margin_ratio": stall_margin_ratio,
        "stall_exceeded": (cl > cl_max) or (v_air_ms < v_stall_ms),
        "reynolds": reynolds,
    }
    if is_quadplane:
        ld_pess = max(1.0, ld - delta_ld)
        ld_opt = ld + delta_ld
        p_elec_pess_w = (weight_n * v_air_ms) / (ld_pess * eta_cruise_total) + avionics_power_w
        p_elec_opt_w = (weight_n * v_air_ms) / (ld_opt * eta_cruise_total) + avionics_power_w
        row["ld_pessimistic"] = ld_pess
        row["ld_optimistic"] = ld_opt
        row["p_elec_total_pessimistic_w"] = p_elec_pess_w
        row["p_elec_total_optimistic_w"] = p_elec_opt_w
    return row


def _validate_and_analyze(cfg: dict[str, Any]) -> dict[str, Any]:
    arch = _validate_architecture(cfg.get("architecture"))
    is_qp = arch == "quadplane"

    env_raw = cfg.get("environment")
    env_cfg = _as_dict({} if env_raw is None else env_raw, "environment")
    altitude_m = _as_float(env_cfg.get("altitude_m", 0.0), "environment.altitude_m")
    raw_temp = env_cfg.get("temp_c")
    temp_c = _as_float(raw_temp, "environment.temp_c") if raw_temp is not None else None
    temp_c_mode = str(env_cfg.get("temp_c_mode") or "local_oat_c")
    headwind_ms = _as_nonneg_float(env_cfg.get("headwind_ms", 0.0), "environment.headwind_ms")
    isa = _compute_isa(altitude_m, temp_c, temp_c_mode=temp_c_mode)
    rho = isa["rho_kg_m3"]
    mu = isa["mu_pa_s"]

    af = _as_dict(cfg.get("airframe"), "airframe")
    mass_kg = _as_pos_float(af.get("mass_kg"), "airframe.mass_kg")
    avionics_power_w = _as_nonneg_float(af.get("avionics_power_w", 0.0), "airframe.avionics_power_w")
    wingspan_m, wing_area_m2, aspect_ratio, mac_m = _resolve_wing_geometry(af)
    weight_n = mass_kg * G_ACCEL
    wing_loading_n_m2 = weight_n / wing_area_m2
    wing_loading_kg_m2 = mass_kg / wing_area_m2
    wing_loading_g_dm2 = 10.0 * wing_loading_kg_m2

    aero_cfg = _as_dict(cfg.get("aerodynamics"), "aerodynamics")
    cd0_clean = _as_pos_float(aero_cfg.get("cd0_clean"), "aerodynamics.cd0_clean")
    oswald_e = _as_unit_float(aero_cfg.get("oswald_e"), "aerodynamics.oswald_e", allow_zero=False)
    cl_max = _as_pos_float(aero_cfg.get("cl_max"), "aerodynamics.cl_max")

    prop_cfg = _as_dict(cfg.get("cruise_propulsion"), "cruise_propulsion")
    eta_prop = _as_unit_float(prop_cfg.get("eta_prop"), "cruise_propulsion.eta_prop", allow_zero=False)
    eta_motor = _as_unit_float(prop_cfg.get("eta_motor"), "cruise_propulsion.eta_motor", allow_zero=False)
    eta_esc = _as_unit_float(prop_cfg.get("eta_esc"), "cruise_propulsion.eta_esc", allow_zero=False)
    max_elec_power_w = _as_pos_float(prop_cfg.get("max_elec_power_w"), "cruise_propulsion.max_elec_power_w")
    eta_cruise_total = eta_prop * eta_motor * eta_esc

    bat_cfg = _as_dict(cfg.get("battery"), "battery")
    cells_s = _as_pos_int(bat_cfg.get("cells_s"), "battery.cells_s")
    v_nom_cell_v = _as_pos_float(bat_cfg.get("v_nom_per_cell_v"), "battery.v_nom_per_cell_v")
    capacity_mah = _as_pos_float(bat_cfg.get("capacity_mah"), "battery.capacity_mah")
    dod = _as_unit_float(bat_cfg.get("dod"), "battery.dod", allow_zero=False)
    c_rating_raw = bat_cfg.get("c_rating_cont")
    c_rating_cont = _as_pos_float(c_rating_raw, "battery.c_rating_cont") if c_rating_raw is not None else None

    mission_cfg = _as_dict(cfg.get("mission"), "mission")
    cruise_speed_mode = mission_cfg.get("cruise_speed_mode", "explicit")
    if cruise_speed_mode not in CRUISE_SPEED_MODES:
        raise ValueError(f"mission.cruise_speed_mode must be one of {CRUISE_SPEED_MODES}, got {cruise_speed_mode!r}.")
    cruise_speed_raw = mission_cfg.get("cruise_speed_ms")
    explicit_cruise_speed_ms = (
        _as_pos_float(cruise_speed_raw, "mission.cruise_speed_ms") if cruise_speed_raw is not None else None
    )
    if cruise_speed_mode == "explicit" and explicit_cruise_speed_ms is None:
        raise ValueError("mission.cruise_speed_ms is required when cruise_speed_mode is 'explicit'.")

    cruise_time_raw = mission_cfg.get("cruise_time_min")
    target_range_raw = mission_cfg.get("target_range_km")
    if cruise_time_raw is not None and target_range_raw is not None:
        raise ValueError("Specify at most one of cruise_time_min or target_range_km, not both.")
    cruise_time_min_in = (
        _as_nonneg_float(cruise_time_raw, "mission.cruise_time_min") if cruise_time_raw is not None else None
    )
    target_range_km_in = (
        _as_nonneg_float(target_range_raw, "mission.target_range_km") if target_range_raw is not None else None
    )

    hover_takeoff_s = _as_nonneg_float(mission_cfg.get("hover_takeoff_s", 0.0), "mission.hover_takeoff_s")
    hover_landing_s = _as_nonneg_float(mission_cfg.get("hover_landing_s", 0.0), "mission.hover_landing_s")
    transition_fwd_s = _as_nonneg_float(mission_cfg.get("transition_fwd_s", 0.0), "mission.transition_fwd_s")
    transition_back_s = _as_nonneg_float(mission_cfg.get("transition_back_s", 0.0), "mission.transition_back_s")

    reserve_mode = mission_cfg.get("reserve_mode", "fraction")
    if reserve_mode not in RESERVE_MODES:
        raise ValueError(f"mission.reserve_mode must be one of {RESERVE_MODES}, got {reserve_mode!r}.")
    reserve_fraction = _as_float(mission_cfg.get("reserve_fraction", 0.15), "mission.reserve_fraction")
    if not (0.0 <= reserve_fraction < 1.0):
        raise ValueError(f"mission.reserve_fraction must be in [0, 1), got {reserve_fraction}.")
    reserve_cruise_min = _as_nonneg_float(mission_cfg.get("reserve_cruise_min", 0.0), "mission.reserve_cruise_min")
    reserve_hover_s = _as_nonneg_float(mission_cfg.get("reserve_hover_s", 0.0), "mission.reserve_hover_s")

    # QuadPlane configuration validation
    qp_cfg: dict[str, Any] | None = None
    delta_cd0_boom = 0.0
    delta_cd0_lift_rotors = 0.0
    delta_cd0_lift_rotors_origin = "not_applicable_fixed_wing"
    lift_rotor_state = "not_applicable"
    lift_rotor_layout = "not_applicable"
    delta_ld = 0.0

    if is_qp:
        if cfg.get("quadplane") is None:
            raise ValueError("quadplane configuration block is required when architecture is 'quadplane'.")
        qp_cfg = _as_dict(cfg.get("quadplane"), "quadplane")
        lift_rotors = _as_pos_int(qp_cfg.get("lift_rotors"), "quadplane.lift_rotors")
        lift_prop_diameter_m = _as_pos_float(qp_cfg.get("lift_prop_diameter_m"), "quadplane.lift_prop_diameter_m")
        max_thrust_per_lift_motor_n = _as_pos_float(
            qp_cfg.get("max_thrust_per_lift_motor_n"), "quadplane.max_thrust_per_lift_motor_n"
        )
        hover_fm = _as_unit_float(qp_cfg.get("hover_fm"), "quadplane.hover_fm", allow_zero=False)
        eta_vtol_elec = _as_unit_float(qp_cfg.get("eta_vtol_elec"), "quadplane.eta_vtol_elec", allow_zero=False)
        hover_power_override = (
            _as_pos_float(qp_cfg["hover_power_elec_override_w"], "quadplane.hover_power_elec_override_w")
            if qp_cfg.get("hover_power_elec_override_w") is not None
            else None
        )
        trans_power_override = (
            _as_pos_float(qp_cfg["transition_power_elec_override_w"], "quadplane.transition_power_elec_override_w")
            if qp_cfg.get("transition_power_elec_override_w") is not None
            else None
        )
        if hover_power_override is not None and hover_power_override < avionics_power_w:
            raise ValueError(
                f"quadplane.hover_power_elec_override_w ({hover_power_override}) must be >= "
                f"airframe.avionics_power_w ({avionics_power_w}) because it represents total electrical power."
            )
        if trans_power_override is not None and trans_power_override < avionics_power_w:
            raise ValueError(
                f"quadplane.transition_power_elec_override_w ({trans_power_override}) must be >= "
                f"airframe.avionics_power_w ({avionics_power_w}) because it represents total electrical power."
            )
        lift_hover_rpm = (
            _as_pos_float(qp_cfg["lift_hover_rpm"], "quadplane.lift_hover_rpm")
            if qp_cfg.get("lift_hover_rpm") is not None
            else None
        )
        delta_cd0_boom = _as_nonneg_float(qp_cfg.get("delta_cd0_boom", 0.012), "quadplane.delta_cd0_boom")
        lift_rotor_state = qp_cfg.get("lift_rotor_cruise_state", "stopped_aligned")
        if lift_rotor_state not in LIFT_ROTOR_STATES:
            raise ValueError(
                f"quadplane.lift_rotor_cruise_state must be one of {LIFT_ROTOR_STATES}, got {lift_rotor_state!r}."
            )
        rot_ov_raw = qp_cfg.get("delta_cd0_lift_rotors_override")
        if rot_ov_raw is not None:
            delta_cd0_lift_rotors = _as_nonneg_float(rot_ov_raw, "quadplane.delta_cd0_lift_rotors_override")
            delta_cd0_lift_rotors_origin = "explicit_override"
        else:
            delta_cd0_lift_rotors = LIFT_ROTOR_STATE_DELTA_CD0[lift_rotor_state]["value"]
            delta_cd0_lift_rotors_origin = f"initial_estimate_{lift_rotor_state}"

        lift_rotor_layout = qp_cfg.get("lift_rotor_layout", "neutral_uncalibrated")
        if lift_rotor_layout not in LIFT_ROTOR_LAYOUTS:
            raise ValueError(
                f"quadplane.lift_rotor_layout must be one of {LIFT_ROTOR_LAYOUTS}, got {lift_rotor_layout!r}."
            )
        delta_ld = _as_nonneg_float(qp_cfg.get("ld_sensitivity_delta", 4.0), "quadplane.ld_sensitivity_delta")
        v_trans_override = (
            _as_pos_float(qp_cfg["v_trans_ms_override"], "quadplane.v_trans_ms_override")
            if qp_cfg.get("v_trans_ms_override") is not None
            else None
        )
        v_trans_factor = _as_float(qp_cfg.get("v_trans_factor", 1.25), "quadplane.v_trans_factor")
        if v_trans_factor <= 1.0:
            raise ValueError(f"quadplane.v_trans_factor must be > 1.0, got {v_trans_factor}.")
        q_assist_factor = _as_float(qp_cfg.get("q_assist_factor", 1.15), "quadplane.q_assist_factor")
        if q_assist_factor <= 1.0:
            raise ValueError(f"quadplane.q_assist_factor must be > 1.0, got {q_assist_factor}.")
        f_hover_trans = _as_nonneg_float(
            qp_cfg.get("transition_hover_power_frac", 0.65), "quadplane.transition_hover_power_frac"
        )
        f_cruise_trans = _as_nonneg_float(
            qp_cfg.get("transition_cruise_power_frac", 1.15), "quadplane.transition_cruise_power_frac"
        )

    # Stability & empennage validation
    stab_cfg = cfg.get("stability")
    sm_frac: float | None = None
    sm_pct: float | None = None
    sm_status = "not_provided"
    v_ht: float | None = None
    v_vt: float | None = None
    empennage_status = "not_provided"

    warnings: list[str] = []
    failures: list[str] = []
    operational_notes: list[str] = []

    if stab_cfg is not None:
        stab_dict = _as_dict(stab_cfg, "stability")
        x_cg_raw = stab_dict.get("x_cg_m")
        x_np_raw = stab_dict.get("x_np_m")
        if (x_cg_raw is None) ^ (x_np_raw is None):
            raise ValueError("Provide both stability.x_cg_m and stability.x_np_m together.")
        if x_cg_raw is not None and x_np_raw is not None:
            x_cg_m = _as_float(x_cg_raw, "stability.x_cg_m")
            x_np_m = _as_float(x_np_raw, "stability.x_np_m")
            sm_frac = (x_np_m - x_cg_m) / mac_m
            sm_pct = 100.0 * sm_frac
            if sm_pct <= 0.0:
                sm_status = "UNSTABLE"
                failures.append(f"Static margin SM={_fmt_f(sm_pct, 2)}% <= 0% (longitudinally unstable; move CG forward or NP aft).")
            elif sm_pct < 5.0:
                sm_status = "CRITICAL_LOW"
                warnings.append(f"Static margin SM={_fmt_f(sm_pct, 2)}% < 5% (critically low; target 8-12%).")
            elif sm_pct < 8.0:
                sm_status = "LOW"
                warnings.append(f"Static margin SM={_fmt_f(sm_pct, 2)}% below 8-12% target band.")
            elif sm_pct <= 12.0:
                sm_status = "OPTIMAL"
            elif sm_pct <= 20.0:
                sm_status = "HIGH"
                warnings.append(f"Static margin SM={_fmt_f(sm_pct, 2)}% above 8-12% target band (higher trim drag).")
            else:
                sm_status = "EXCESSIVE"
                warnings.append(f"Static margin SM={_fmt_f(sm_pct, 2)}% > 20% (excessive stability / elevator trim demand).")

        emp_raw = stab_dict.get("empennage")
        if emp_raw is not None:
            emp = _as_dict(emp_raw, "stability.empennage")
            s_h = _as_pos_float(emp.get("s_h_m2"), "stability.empennage.s_h_m2")
            l_h = _as_pos_float(emp.get("l_h_m"), "stability.empennage.l_h_m")
            s_v = _as_pos_float(emp.get("s_v_m2"), "stability.empennage.s_v_m2")
            l_v = _as_pos_float(emp.get("l_v_m"), "stability.empennage.l_v_m")
            v_ht = (s_h * l_h) / (wing_area_m2 * mac_m)
            v_vt = (s_v * l_v) / (wing_area_m2 * wingspan_m)
            emp_issues: list[str] = []
            if not (0.35 <= v_ht <= 0.50):
                emp_issues.append(f"V_ht={v_ht:.3f} outside [0.35, 0.50]")
            if not (0.02 <= v_vt <= 0.05):
                emp_issues.append(f"V_vt={v_vt:.3f} outside [0.02, 0.05]")
            if emp_issues:
                empennage_status = "OUT_OF_RANGE"
                warnings.append("Empennage tail volume warning: " + "; ".join(emp_issues) + ".")
            else:
                empennage_status = "OPTIMAL"

    # Parabolic drag polar (unrestricted analytical optima preserved for FW1)
    k_denom = math.pi * oswald_e * aspect_ratio
    if not (math.isfinite(k_denom) and k_denom > 0.0):
        raise ValueError("oswald_e * aspect_ratio underflowed/overflowed.")
    induced_k = 1.0 / k_denom
    if not (math.isfinite(induced_k) and induced_k > 0.0):
        raise ValueError("Computed induced drag factor k underflowed/overflowed.")
    cd0_eff = cd0_clean + delta_cd0_boom + delta_cd0_lift_rotors

    stall_denom = rho * wing_area_m2 * cl_max
    if not (math.isfinite(stall_denom) and stall_denom > 0.0):
        raise ValueError("Stall speed denominator underflowed/overflowed.")
    v_stall_ms = math.sqrt((2.0 * weight_n) / stall_denom)
    if not (math.isfinite(v_stall_ms) and v_stall_ms > 0.0):
        raise ValueError("Computed v_stall_ms is non-positive or non-finite.")

    cl_range = math.sqrt(cd0_eff / induced_k)
    cd_range = 2.0 * cd0_eff
    ld_max = cl_range / cd_range
    v_ld_max_ms = math.sqrt((2.0 * weight_n) / (rho * wing_area_m2 * cl_range))
    max_range_stall_limited = cl_range > cl_max

    cl_endurance = math.sqrt((3.0 * cd0_eff) / induced_k)
    cd_endurance = 4.0 * cd0_eff
    cl32_cd_max = (cl_endurance ** 1.5) / cd_endurance
    ld_endurance = cl_endurance / cd_endurance
    v_min_power_ms = math.sqrt((2.0 * weight_n) / (rho * wing_area_m2 * cl_endurance))
    min_power_stall_limited = cl_endurance > cl_max

    v_carson_ms = (3.0 ** 0.25) * v_ld_max_ms
    cl_carson = cl_range / math.sqrt(3.0)
    ld_carson = (math.sqrt(3.0) / 2.0) * ld_max

    ratio_ldmax_to_minpwr = v_ld_max_ms / v_min_power_ms
    ratio_carson_to_ldmax = v_carson_ms / v_ld_max_ms

    if min_power_stall_limited:
        operational_notes.append(
            f"Unrestricted min-power optimum CL={cl_endurance:.3f} exceeds CL_max={cl_max:.3f} "
            f"(V_min_power={v_min_power_ms:.2f} m/s < V_stall={v_stall_ms:.2f} m/s); "
            "practical minimum-power cruise is stall-limited."
        )
    if max_range_stall_limited:
        operational_notes.append(
            f"Unrestricted max-range optimum CL={cl_range:.3f} exceeds CL_max={cl_max:.3f} "
            f"(V_L/D_max={v_ld_max_ms:.2f} m/s < V_stall={v_stall_ms:.2f} m/s); "
            "practical max-range cruise is stall-limited."
        )

    # Cruise operating point
    if cruise_speed_mode == "explicit":
        assert explicit_cruise_speed_ms is not None
        v_cruise = explicit_cruise_speed_ms
    elif cruise_speed_mode == "max_range":
        v_cruise = v_ld_max_ms
    elif cruise_speed_mode == "min_power":
        v_cruise = v_min_power_ms
    else:
        v_cruise = v_carson_ms

    q_cruise = 0.5 * rho * v_cruise * v_cruise
    q_s_cruise = q_cruise * wing_area_m2
    if not (math.isfinite(q_s_cruise) and q_s_cruise > 0.0):
        raise ValueError("Cruise dynamic pressure * wing area underflowed/overflowed.")
    cl_cruise = weight_n / q_s_cruise
    cd_cruise = cd0_eff + induced_k * cl_cruise * cl_cruise
    if not (math.isfinite(cl_cruise) and math.isfinite(cd_cruise) and cd_cruise > 0.0):
        raise ValueError("Cruise CL/CD out of finite positive range.")
    ld_cruise = cl_cruise / cd_cruise
    drag_cruise_n = q_s_cruise * cd_cruise
    p_aero_cruise_w = drag_cruise_n * v_cruise
    p_prop_elec_cruise_w = p_aero_cruise_w / eta_cruise_total
    p_elec_total_cruise_w = p_prop_elec_cruise_w + avionics_power_w
    stall_margin_ratio = v_cruise / v_stall_ms
    stall_margin_pct = (stall_margin_ratio - 1.0) * 100.0
    groundspeed_ms = max(0.0, v_cruise - headwind_ms)
    reynolds_cruise = rho * v_cruise * mac_m / mu
    reynolds_stall = rho * v_stall_ms * mac_m / mu
    low_reynolds_warning = (reynolds_cruise < 1e5) or (reynolds_stall < 1e5)

    # Stall safety checks
    if cl_cruise > cl_max or stall_margin_ratio < 1.15:
        failures.append(
            f"Cruise stall margin insufficient: V_cruise={v_cruise:.2f} m/s "
            f"({stall_margin_ratio:.2f}x V_stall={v_stall_ms:.2f} m/s, CL={cl_cruise:.3f} vs CL_max={cl_max:.3f}; requires >= 1.15x and CL <= CL_max)."
        )
    elif stall_margin_ratio < 1.25:
        warnings.append(
            f"Cruise stall margin tight: V_cruise={v_cruise:.2f} m/s ({stall_margin_ratio:.2f}x V_stall; recommended >= 1.25x)."
        )

    if low_reynolds_warning:
        warnings.append(
            f"Low Reynolds number detected (Re_cruise={reynolds_cruise:.0f}, Re_stall={reynolds_stall:.0f} < 100000): "
            "typical CL_max/CD0 estimates have reduced validity (Westcott arXiv:2609.07665 tested Re=52k-377k)."
        )

    if headwind_ms >= v_cruise:
        warnings.append(
            f"Headwind ({headwind_ms:.2f} m/s) >= cruise airspeed ({v_cruise:.2f} m/s): groundspeed is 0 m/s and range is 0 km."
        )

    # Cruise power & ROC (strictly propulsion power, excluding avionics)
    p_aero_avail_w = max_elec_power_w * eta_cruise_total
    excess_aero_power_w = p_aero_avail_w - p_aero_cruise_w
    est_climb_rate_ms = excess_aero_power_w / weight_n
    power_margin_ratio = max_elec_power_w / p_prop_elec_cruise_w
    cruise_power_sufficient = p_prop_elec_cruise_w <= max_elec_power_w
    if not cruise_power_sufficient:
        failures.append(
            f"Cruise propulsion power insufficient: required {p_prop_elec_cruise_w:.1f} W > max {max_elec_power_w:.1f} W."
        )
    elif power_margin_ratio < 1.35 or est_climb_rate_ms < 1.5:
        warnings.append(
            f"Cruise power/climb margin low: margin={power_margin_ratio:.2f}x (target >= 1.35x), "
            f"est ROC={est_climb_rate_ms:.2f} m/s (target >= 1.5 m/s)."
        )

    # Pack energy & phase powers
    pack_v_nom_v = cells_s * v_nom_cell_v
    cap_ah = capacity_mah / 1000.0
    pack_energy_nominal_wh = pack_v_nom_v * cap_ah
    pack_energy_usable_wh = pack_energy_nominal_wh * dod

    p_elec_hover_w = 0.0
    p_elec_trans_w = 0.0
    v_trans_ms: float | None = None
    q_assist_ms: float | None = None
    quadplane_out: dict[str, Any] = {"applicable": False}

    # Precompute reserve energy nominal & pessimistic (for time-based reserve mode)
    reserve_wh_pess: float | None = None

    if is_qp and qp_cfg is not None:
        total_disk_area_m2 = lift_rotors * math.pi * ((lift_prop_diameter_m / 2.0) ** 2)
        if not (math.isfinite(total_disk_area_m2) and total_disk_area_m2 > 0.0):
            raise ValueError("QuadPlane lift_prop_diameter_m underflowed/overflowed total disk area.")
        disk_loading_g_dm2 = (mass_kg * 1000.0) / (total_disk_area_m2 * 100.0)
        twr_hover = (lift_rotors * max_thrust_per_lift_motor_n * (rho / RHO_SL)) / weight_n
        p_ideal_hover_w = (weight_n ** 1.5) / math.sqrt(2.0 * rho * total_disk_area_m2)
        if hover_power_override is not None:
            p_elec_hover_w = hover_power_override
            hover_power_origin = "explicit_override"
        else:
            p_elec_hover_w = p_ideal_hover_w / (hover_fm * eta_vtol_elec) + avionics_power_w
            hover_power_origin = "actuator_disk_model"

        if trans_power_override is not None:
            p_elec_trans_w = trans_power_override
            trans_power_origin = "explicit_override"
        else:
            p_elec_trans_w = (
                f_hover_trans * (p_elec_hover_w - avionics_power_w)
                + f_cruise_trans * p_prop_elec_cruise_w
                + avionics_power_w
            )
            trans_power_origin = "blended_hover_cruise_estimate"

        v_trans_ms = v_trans_override if v_trans_override is not None else (v_trans_factor * v_stall_ms)
        q_assist_ms = q_assist_factor * v_stall_ms

        if q_assist_ms >= v_cruise or q_assist_ms > v_trans_ms:
            failures.append(
                f"QuadPlane Q_ASSIST_SPEED={q_assist_ms:.2f} m/s invalid "
                f"(must be < V_cruise={v_cruise:.2f} m/s and <= V_trans={v_trans_ms:.2f} m/s)."
            )

        if twr_hover < 1.50:
            failures.append(f"QuadPlane hover TWR={twr_hover:.2f} < 1.50 (insufficient vertical margin).")
        elif twr_hover < 1.80:
            warnings.append(f"QuadPlane hover TWR={twr_hover:.2f} in [1.50, 1.80) (target >= 1.80).")

        trans_ratio = v_trans_ms / v_stall_ms
        if trans_ratio <= 1.10 or v_trans_ms > v_cruise:
            failures.append(
                f"Transition airspeed V_trans={v_trans_ms:.2f} m/s invalid "
                f"({trans_ratio:.2f}x V_stall vs V_cruise={v_cruise:.2f} m/s; require 1.10*V_stall < V_trans <= V_cruise)."
            )
        elif trans_ratio < 1.20:
            warnings.append(
                f"Transition airspeed margin tight: V_trans={v_trans_ms:.2f} m/s ({trans_ratio:.2f}x V_stall; recommended >= 1.20x)."
            )

        advance_ratio_j_trans: float | None = None
        j_trans_in_critical_band: bool | None = None
        if lift_hover_rpm is not None:
            advance_ratio_j_trans = v_trans_ms / ((lift_hover_rpm / 60.0) * lift_prop_diameter_m)
            j_trans_in_critical_band = 0.0 <= advance_ratio_j_trans <= 0.25

        # +/- delta_ld sensitivity band (Westcott et al. arXiv:2609.07665)
        ld_pess_raw = ld_cruise - delta_ld
        ld_pess_clamped = ld_pess_raw < 1.0
        ld_pess = max(1.0, ld_pess_raw)
        ld_opt = ld_cruise + delta_ld

        p_prop_elec_pess_w = (weight_n * v_cruise) / (ld_pess * eta_cruise_total)
        p_elec_pess_w = p_prop_elec_pess_w + avionics_power_w
        p_prop_elec_opt_w = (weight_n * v_cruise) / (ld_opt * eta_cruise_total)
        p_elec_opt_w = p_prop_elec_opt_w + avionics_power_w
        cruise_power_sufficient_pess = p_prop_elec_pess_w <= max_elec_power_w

        t_hover_s = hover_takeoff_s + hover_landing_s
        t_trans_s = transition_fwd_s + transition_back_s
        hover_wh_tmp = p_elec_hover_w * (t_hover_s / 3600.0)
        trans_wh_tmp = p_elec_trans_w * (t_trans_s / 3600.0)
        if reserve_mode == "fraction":
            res_nom_tmp = reserve_fraction * pack_energy_usable_wh
            res_pess_tmp = res_nom_tmp
            res_opt_tmp = res_nom_tmp
        else:
            res_nom_tmp = p_elec_total_cruise_w * (reserve_cruise_min / 60.0) + p_elec_hover_w * (reserve_hover_s / 3600.0)
            res_pess_tmp = p_elec_pess_w * (reserve_cruise_min / 60.0) + p_elec_hover_w * (reserve_hover_s / 3600.0)
            res_opt_tmp = p_elec_opt_w * (reserve_cruise_min / 60.0) + p_elec_hover_w * (reserve_hover_s / 3600.0)
        reserve_wh_pess = res_pess_tmp

        avail_pess_wh = pack_energy_usable_wh - hover_wh_tmp - trans_wh_tmp - res_pess_tmp
        avail_opt_wh = pack_energy_usable_wh - hover_wh_tmp - trans_wh_tmp - res_opt_tmp
        avail_nom_wh = pack_energy_usable_wh - hover_wh_tmp - trans_wh_tmp - res_nom_tmp

        max_t_pess_min = max(0.0, (avail_pess_wh / p_elec_pess_w) * 60.0)
        max_t_nom_min = max(0.0, (avail_nom_wh / p_elec_total_cruise_w) * 60.0)
        max_t_opt_min = max(0.0, (avail_opt_wh / p_elec_opt_w) * 60.0)

        max_r_pess_km = (groundspeed_ms * max_t_pess_min * 60.0) / 1000.0
        max_r_nom_km = (groundspeed_ms * max_t_nom_min * 60.0) / 1000.0
        max_r_opt_km = (groundspeed_ms * max_t_opt_min * 60.0) / 1000.0

        # Check mission feasibility under pessimistic L/D
        if cruise_time_min_in is not None:
            pess_cruise_wh = p_elec_pess_w * (cruise_time_min_in / 60.0)
            mission_feasible_pess = (hover_wh_tmp + trans_wh_tmp + pess_cruise_wh + res_pess_tmp) <= (
                pack_energy_usable_wh + 1e-9
            )
        elif target_range_km_in is not None:
            if target_range_km_in > 0.0 and groundspeed_ms <= 0.0:
                mission_feasible_pess = False
            elif target_range_km_in == 0.0:
                mission_feasible_pess = (hover_wh_tmp + trans_wh_tmp + res_pess_tmp) <= (pack_energy_usable_wh + 1e-9)
            else:
                req_t_min = (target_range_km_in * 1000.0 / groundspeed_ms) / 60.0
                pess_cruise_wh = p_elec_pess_w * (req_t_min / 60.0)
                mission_feasible_pess = (hover_wh_tmp + trans_wh_tmp + pess_cruise_wh + res_pess_tmp) <= (
                    pack_energy_usable_wh + 1e-9
                )
        else:
            mission_feasible_pess = avail_pess_wh >= -1e-9

        if ld_pess_clamped:
            warnings.append(
                f"Pessimistic L/D sensitivity clamped to 1.0 (raw {ld_pess_raw:.2f} = {ld_cruise:.2f} - {delta_ld:.2f})."
            )
        if not cruise_power_sufficient_pess:
            warnings.append(
                f"Cruise power marginal under pessimistic L/D={ld_pess:.2f}: "
                f"requires {p_prop_elec_pess_w:.1f} W > max {max_elec_power_w:.1f} W (Westcott arXiv:2609.07665)."
            )
        if not mission_feasible_pess and not (target_range_km_in is not None and target_range_km_in > 0.0 and groundspeed_ms <= 0.0):
            warnings.append(
                f"Mission energy infeasible under pessimistic L/D={ld_pess:.2f} band (Westcott arXiv:2609.07665)."
            )

        if lift_rotor_state == "windmilling":
            warnings.append(
                "QuadPlane lift rotors in windmilling state: elevated drag and potential negative thrust "
                "(Mathur & Atkins arXiv:2301.12316 observed windmilling below ~50% throttle at 15 m/s)."
            )
        if lift_rotor_layout == "furu_short_boom":
            warnings.append(
                "FURU short-boom layout selected: front/rear upright interaction increases L/D during J in [0, 0.25] "
                "but elevates cyclic super-vortex structural loads (Westcott et al. arXiv:2609.07665)."
            )
        elif lift_rotor_layout == "rear_inverted":
            warnings.append(
                "Rear-inverted lift-rotor layout selected: expect up to ~-4 L/D transition penalty in J in [0, 0.25] "
                "(Westcott et al. arXiv:2609.07665)."
            )

        operational_notes.append(
            "QuadPlane transition sweeps through J in [0, 0.25] where axial rotor orientation can shift L/D by "
            "roughly +/-4 units (Westcott et al. arXiv:2609.07665) and crossflow lift rotors produce pitch-up moments "
            "(Mathur & Atkins arXiv:2301.12316)."
        )

        quadplane_out = {
            "applicable": True,
            "lift_rotors": lift_rotors,
            "lift_prop_diameter_m": lift_prop_diameter_m,
            "total_disk_area_m2": total_disk_area_m2,
            "disk_loading_g_dm2": disk_loading_g_dm2,
            "twr_hover": twr_hover,
            "p_ideal_hover_w": p_ideal_hover_w,
            "p_elec_hover_w": p_elec_hover_w,
            "hover_power_origin": hover_power_origin,
            "p_elec_transition_w": p_elec_trans_w,
            "transition_power_origin": trans_power_origin,
            "v_trans_ms": v_trans_ms,
            "v_trans_stall_ratio": trans_ratio,
            "q_assist_speed_ms": q_assist_ms,
            "lift_rotor_cruise_state": lift_rotor_state,
            "lift_rotor_layout": lift_rotor_layout,
            "delta_cd0_boom": delta_cd0_boom,
            "delta_cd0_lift_rotors": delta_cd0_lift_rotors,
            "delta_cd0_lift_rotors_origin": delta_cd0_lift_rotors_origin,
            "advance_ratio_j_trans": advance_ratio_j_trans,
            "j_trans_in_critical_westcott_band": j_trans_in_critical_band,
            "transition_crosses_westcott_j_0_025_band": True,
            "ld_sensitivity_band": {
                "delta_ld": delta_ld,
                "reference": "arXiv:2609.07665",
                "ld_pessimistic": ld_pess,
                "ld_nominal": ld_cruise,
                "ld_optimistic": ld_opt,
                "ld_pessimistic_clamped": ld_pess_clamped,
                "p_elec_cruise_pessimistic_w": p_elec_pess_w,
                "p_elec_cruise_nominal_w": p_elec_total_cruise_w,
                "p_elec_cruise_optimistic_w": p_elec_opt_w,
                "max_cruise_time_min_pessimistic": max_t_pess_min,
                "max_cruise_time_min_nominal": max_t_nom_min,
                "max_cruise_time_min_optimistic": max_t_opt_min,
                "max_range_km_pessimistic": max_r_pess_km,
                "max_range_km_nominal": max_r_nom_km,
                "max_range_km_optimistic": max_r_opt_km,
                "cruise_power_sufficient_pessimistic": cruise_power_sufficient_pess,
                "mission_energy_feasible_pessimistic": mission_feasible_pess,
                "reserve_wh_pessimistic": reserve_wh_pess,
            },
        }
    else:
        t_hover_s = 0.0
        t_trans_s = 0.0

    # Exact 4-phase energy budget conservation (unrounded floats for < 1e-6 fidelity)
    hover_wh = p_elec_hover_w * (t_hover_s / 3600.0)
    transition_wh = p_elec_trans_w * (t_trans_s / 3600.0)
    if reserve_mode == "fraction":
        reserve_wh = reserve_fraction * pack_energy_usable_wh
    else:
        reserve_wh = (
            p_elec_total_cruise_w * (reserve_cruise_min / 60.0)
            + (p_elec_hover_w * (reserve_hover_s / 3600.0) if is_qp else 0.0)
        )

    max_cruise_energy_avail_wh = pack_energy_usable_wh - hover_wh - transition_wh - reserve_wh
    max_cruise_time_min = max(0.0, (max_cruise_energy_avail_wh / p_elec_total_cruise_w) * 60.0)
    max_range_km = (groundspeed_ms * max_cruise_time_min * 60.0) / 1000.0

    headwind_target_range_impossible = False
    if cruise_time_min_in is not None:
        planned_cruise_time_min = cruise_time_min_in
        cruise_wh = p_elec_total_cruise_w * (planned_cruise_time_min / 60.0)
        planned_range_km = (groundspeed_ms * planned_cruise_time_min * 60.0) / 1000.0
    elif target_range_km_in is not None:
        if target_range_km_in > 0.0 and groundspeed_ms <= 0.0:
            # Explicit micro-detail: fix cruise_wh = 0.0 and planned_cruise_time_min = 0.0
            cruise_wh = 0.0
            planned_cruise_time_min = 0.0
            planned_range_km = 0.0
            headwind_target_range_impossible = True
            failures.append(
                f"Cannot achieve target_range_km={target_range_km_in:.2f} km when "
                f"headwind_ms={headwind_ms:.2f} m/s >= cruise airspeed={v_cruise:.2f} m/s (groundspeed=0 m/s)."
            )
        elif target_range_km_in == 0.0:
            cruise_wh = 0.0
            planned_cruise_time_min = 0.0
            planned_range_km = 0.0
        else:
            planned_cruise_time_min = (target_range_km_in * 1000.0 / groundspeed_ms) / 60.0
            cruise_wh = p_elec_total_cruise_w * (planned_cruise_time_min / 60.0)
            planned_range_km = target_range_km_in
    else:
        cruise_wh = max(0.0, max_cruise_energy_avail_wh)
        planned_cruise_time_min = max_cruise_time_min
        planned_range_km = max_range_km

    mission_total_wh = hover_wh + transition_wh + cruise_wh + reserve_wh
    energy_margin_wh = pack_energy_usable_wh - mission_total_wh
    mission_energy_feasible = (energy_margin_wh >= -1e-9) and (not headwind_target_range_impossible)
    if energy_margin_wh < -1e-9:
        failures.append(
            f"Mission energy exceeds usable pack: required {mission_total_wh:.2f} Wh > usable {pack_energy_usable_wh:.2f} Wh "
            f"(deficit {-energy_margin_wh:.2f} Wh)."
        )

    if mission_total_wh > 0.0:
        phases_pct = {
            "hover_pct": (hover_wh / mission_total_wh) * 100.0,
            "transition_pct": (transition_wh / mission_total_wh) * 100.0,
            "cruise_pct": (cruise_wh / mission_total_wh) * 100.0,
            "reserve_pct": (reserve_wh / mission_total_wh) * 100.0,
        }
    else:
        phases_pct = {"hover_pct": 0.0, "transition_pct": 0.0, "cruise_pct": 0.0, "reserve_pct": 0.0}

    # Battery currents and active c_rating_cont verification
    i_cruise_a = p_elec_total_cruise_w / pack_v_nom_v
    i_hover_a = p_elec_hover_w / pack_v_nom_v
    i_trans_a = p_elec_trans_w / pack_v_nom_v
    c_cruise = i_cruise_a / cap_ah
    c_hover = i_hover_a / cap_ah
    c_trans = i_trans_a / cap_ah

    i_cont_max_a: float | None = None
    margin_cont_pct: float | None = None
    c_rating_status = "not_specified"

    if c_rating_cont is not None:
        i_cont_max_a = cap_ah * c_rating_cont
        i_sustained_peak_a = max(i_cruise_a, i_hover_a)
        margin_cont_pct = ((i_cont_max_a - i_sustained_peak_a) / i_cont_max_a) * 100.0
        if i_hover_a > i_cont_max_a or i_cruise_a > i_cont_max_a:
            c_rating_status = "FAIL"
            failures.append(
                f"Battery continuous current limit exceeded: I_cruise={i_cruise_a:.2f} A, "
                f"I_hover={i_hover_a:.2f} A vs I_cont_max={i_cont_max_a:.2f} A ({c_rating_cont:.2f}C)."
            )
        elif i_trans_a > i_cont_max_a:
            c_rating_status = "CAUTION"
            warnings.append(
                f"Transition current I_trans={i_trans_a:.2f} A exceeds continuous battery rating "
                f"I_cont_max={i_cont_max_a:.2f} A ({c_rating_cont:.2f}C); verify burst rating and thermal rise."
            )
        elif margin_cont_pct < 15.0:
            c_rating_status = "CAUTION"
            warnings.append(
                f"Battery continuous current margin low: {margin_cont_pct:.1f}% < 15.0% "
                f"(peak sustained {i_sustained_peak_a:.2f} A vs limit {i_cont_max_a:.2f} A)."
            )
        else:
            c_rating_status = "PASS"

    # Autopilot parameters (PX4 m/s & ArduPlane 4.x m/s in EAS/CAS)
    eas_factor = math.sqrt(rho / RHO_SL)
    px4_params: dict[str, Any] = {
        "FW_AIRSPD_STALL": round(v_stall_ms * eas_factor, 2),
        "FW_AIRSPD_MIN": round(1.15 * v_stall_ms * eas_factor, 2),
        "FW_AIRSPD_TRIM": round(v_cruise * eas_factor, 2),
        "FW_AIRSPD_MAX": round(max(1.35 * v_carson_ms, 1.20 * v_cruise) * eas_factor, 2),
    }
    ardu_params: dict[str, Any] = {
        "AIRSPEED_MIN": round(1.15 * v_stall_ms * eas_factor, 2),
        "AIRSPEED_CRUISE": round(v_cruise * eas_factor, 2),
    }
    autopilot_notes = [
        f"All autopilot airspeed parameters are converted to EAS/CAS m/s (TAS * sqrt(rho/rho_0) = {eas_factor:.4f}).",
        "ArduPlane 4.x AIRSPEED_MIN and AIRSPEED_CRUISE are in m/s EAS/CAS (legacy TRIM_ARSPD_CM was in cm/s).",
        "PX4 FW_AIRSPD_* and VT_ARSP_* parameters are in m/s EAS/CAS; validate with a calibrated airspeed sensor before flight.",
        "Keep safety checks enabled (never set ARMING_CHECK != 1 or non-zero CBRK_* for flight).",
    ]
    if is_qp and v_trans_ms is not None and q_assist_ms is not None:
        vt_blend = min(v_trans_ms, max(1.15 * v_stall_ms, 0.85 * v_trans_ms))
        px4_params["VT_ARSP_TRANS"] = round(v_trans_ms * eas_factor, 2)
        px4_params["VT_ARSP_BLEND"] = round(vt_blend * eas_factor, 2)
        t_fwd_eff = max(5.0, transition_fwd_s)
        q_transition_ms = int(round(min(5.0, max(3.0, 0.5 * transition_fwd_s)) * 1000.0))
        ardu_params["Q_ENABLE"] = 1
        ardu_params["Q_ASSIST_SPEED"] = round(q_assist_ms * eas_factor, 2)
        ardu_params["Q_TRANSITION_MS"] = q_transition_ms
        ardu_params["Q_TRANS_FAIL"] = int(max(15, math.ceil(1.5 * t_fwd_eff)))
        autopilot_notes.append(
            "PX4 VT_ARSP_BLEND is bounded in [FW_AIRSPD_MIN, VT_ARSP_TRANS]; ArduPlane Q_TRANSITION_MS is the "
            "post-AIRSPEED_MIN lift-motor ramp-down window (3000-5000 ms, default 5000 ms). Tune transition pitch/throttle "
            "on a calm test day to mitigate pitch-up and windmilling (Mathur & Atkins arXiv:2301.12316)."
        )

    if failures:
        verdict = "REDESIGN"
    elif warnings:
        verdict = "CAUTION"
    else:
        verdict = "PASS"

    assumptions_provenance: dict[str, dict[str, Any]] = {
        "cd0_clean": {
            "value": cd0_clean,
            "origin": "configured_input",
            "physical_range": [0.018, 0.045],
            "reference": "Initial conceptual estimate for small composite UAV wing (not extracted from PDF plots); override via aerodynamics.cd0_clean / --cd0-clean.",
        },
        "oswald_e": {
            "value": oswald_e,
            "origin": "configured_input",
            "physical_range": [0.70, 0.85],
            "reference": "Initial estimate for moderate-AR finite wing (AR 7-11); override via aerodynamics.oswald_e / --oswald-e.",
        },
        "cl_max": {
            "value": cl_max,
            "origin": "configured_input",
            "physical_range": [1.00, 1.60],
            "reference": "Initial unflapped airfoil estimate at Re ~1.5e5-3e5 (flagged when Re < 1e5); override via aerodynamics.cl_max / --cl-max.",
        },
        "eta_prop": {
            "value": eta_prop,
            "origin": "configured_input",
            "physical_range": [0.60, 0.80],
            "reference": "Initial fixed-pitch small-UAV cruise propeller efficiency estimate; override via cruise_propulsion.eta_prop.",
        },
        "eta_motor_esc": {
            "value": eta_motor * eta_esc,
            "origin": "configured_input",
            "physical_range": [0.72, 0.88],
            "reference": "Product of motor (0.78-0.90) and ESC (0.92-0.98) cruise efficiencies; override via cruise_propulsion.eta_motor / eta_esc.",
        },
    }
    if is_qp and qp_cfg is not None:
        state_meta = LIFT_ROTOR_STATE_DELTA_CD0[lift_rotor_state]
        assumptions_provenance["delta_cd0_boom"] = {
            "value": delta_cd0_boom,
            "origin": "configured_input",
            "physical_range": [0.008, 0.025],
            "reference": "Initial QuadPlane boom/nacelle parasitic drag estimate (phenomenon grounded in Mathur & Atkins arXiv:2301.12316); override via --delta-cd0-boom.",
        }
        assumptions_provenance["delta_cd0_lift_rotors"] = {
            "value": delta_cd0_lift_rotors,
            "origin": delta_cd0_lift_rotors_origin,
            "physical_range": state_meta["physical_range"],
            "reference": state_meta["reference"],
        }
        assumptions_provenance["ld_sensitivity_delta"] = {
            "value": delta_ld,
            "origin": "configured_input",
            "physical_range": [0.0, 6.0],
            "reference": "Westcott et al. (arXiv:2609.07665): ~+/-4 L/D variation from rear lift-rotor axial orientation in J in [0, 0.25].",
        }
        assumptions_provenance["hover_fm"] = {
            "value": qp_cfg["hover_fm"],
            "origin": "configured_input",
            "physical_range": [0.55, 0.78],
            "reference": "Actuator-disk figure of merit estimate for 12-20 in vertical lift rotors; override via quadplane.hover_fm or hover_power_elec_override_w.",
        }

    return {
        "schema_version": SCHEMA_VERSION,
        "name": cfg.get("name", f"{arch}_study"),
        "architecture": arch,
        "supported_architectures_v1": list(SUPPORTED_ARCHITECTURES_V1),
        "reserved_architectures_future": list(RESERVED_ARCHITECTURES_FUTURE),
        "verdict": verdict,
        "feasible": verdict != "REDESIGN",
        "environment": {
            **isa,
            "headwind_ms": headwind_ms,
        },
        "geometry": {
            "mass_kg": mass_kg,
            "weight_n": weight_n,
            "wingspan_m": wingspan_m,
            "wing_area_m2": wing_area_m2,
            "aspect_ratio": aspect_ratio,
            "mac_m": mac_m,
            "wing_loading_n_m2": wing_loading_n_m2,
            "wing_loading_kg_m2": wing_loading_kg_m2,
            "wing_loading_g_dm2": wing_loading_g_dm2,
        },
        "aerodynamics": {
            "cd0_clean": cd0_clean,
            "delta_cd0_boom": delta_cd0_boom,
            "delta_cd0_lift_rotors": delta_cd0_lift_rotors,
            "cd0_eff": cd0_eff,
            "oswald_e": oswald_e,
            "induced_k": induced_k,
            "cl_max": cl_max,
            "v_stall_ms": v_stall_ms,
            "cl_range": cl_range,
            "cd_range": cd_range,
            "ld_max": ld_max,
            "v_ld_max_ms": v_ld_max_ms,
            "max_range_stall_limited": max_range_stall_limited,
            "cl_endurance": cl_endurance,
            "cd_endurance": cd_endurance,
            "cl32_cd_max": cl32_cd_max,
            "ld_endurance": ld_endurance,
            "v_min_power_ms": v_min_power_ms,
            "min_power_stall_limited": min_power_stall_limited,
            "cl_carson": cl_carson,
            "ld_carson": ld_carson,
            "v_carson_ms": v_carson_ms,
            "ratio_v_ld_max_to_v_min_power": ratio_ldmax_to_minpwr,
            "ratio_v_carson_to_v_ld_max": ratio_carson_to_ldmax,
            "cruise": {
                "speed_mode": cruise_speed_mode,
                "airspeed_ms": v_cruise,
                "groundspeed_ms": groundspeed_ms,
                "cl": cl_cruise,
                "cd": cd_cruise,
                "ld": ld_cruise,
                "drag_n": drag_cruise_n,
                "p_aero_w": p_aero_cruise_w,
                "p_prop_elec_w": p_prop_elec_cruise_w,
                "p_elec_total_w": p_elec_total_cruise_w,
                "eta_cruise_total": eta_cruise_total,
                "stall_margin_ratio": stall_margin_ratio,
                "stall_margin_pct": stall_margin_pct,
                "reynolds_cruise": reynolds_cruise,
                "reynolds_stall": reynolds_stall,
                "low_reynolds_warning": low_reynolds_warning,
            },
        },
        "stability": {
            "static_margin_frac": sm_frac,
            "static_margin_pct": sm_pct,
            "static_margin_status": sm_status,
            "v_ht": v_ht,
            "v_vt": v_vt,
            "empennage_status": empennage_status,
        },
        "cruise_power_check": {
            "p_prop_elec_req_w": p_prop_elec_cruise_w,
            "p_prop_elec_max_w": max_elec_power_w,
            "p_aero_avail_w": p_aero_avail_w,
            "power_margin_ratio": power_margin_ratio,
            "excess_aero_power_w": excess_aero_power_w,
            "est_climb_rate_ms": est_climb_rate_ms,
            "sufficient": cruise_power_sufficient,
        },
        "quadplane": quadplane_out,
        "energy_budget": {
            "pack_v_nom_v": pack_v_nom_v,
            "pack_energy_nominal_wh": pack_energy_nominal_wh,
            "pack_energy_usable_wh": pack_energy_usable_wh,
            "dod": dod,
            "reserve_mode": reserve_mode,
            "phases_wh": {
                "hover_wh": hover_wh,
                "transition_wh": transition_wh,
                "cruise_wh": cruise_wh,
                "reserve_wh": reserve_wh,
            },
            "phases_pct_of_mission": phases_pct,
            "mission_total_wh": mission_total_wh,
            "energy_margin_wh": energy_margin_wh,
            "mission_energy_feasible": mission_energy_feasible,
            "max_cruise_energy_avail_wh": max_cruise_energy_avail_wh,
            "max_cruise_time_min": max_cruise_time_min,
            "max_range_km": max_range_km,
            "planned_cruise_time_min": planned_cruise_time_min,
            "planned_range_km": planned_range_km,
            "currents_a": {
                "cruise_a": i_cruise_a,
                "hover_a": i_hover_a,
                "transition_a": i_trans_a,
                "max_cont_a": i_cont_max_a,
            },
            "c_rates": {
                "cruise_c": c_cruise,
                "hover_c": c_hover,
                "transition_c": c_trans,
                "limit_cont_c": c_rating_cont,
                "margin_cont_pct": margin_cont_pct,
                "status": c_rating_status,
            },
        },
        "autopilot_params": {
            "airspeed_convention": "EAS_CAS_m_s",
            "tas_to_eas_factor": round(eas_factor, 6),
            "px4": px4_params,
            "ardupilot": ardu_params,
            "notes": autopilot_notes,
        },
        "assumptions_provenance": assumptions_provenance,
        "operational_notes": operational_notes,
        "warnings": warnings,
        "failures": failures,
    }


def run_speed_sweep(
    cfg: dict[str, Any],
    v_min_ms: float | None,
    v_max_ms: float | None,
    step_ms: float,
) -> dict[str, Any]:
    step = _as_pos_float(step_ms, "--step-ms")
    base = _validate_and_analyze(cfg)
    aero = base["aerodynamics"]
    geom = base["geometry"]
    env = base["environment"]
    qp = base["quadplane"]
    is_qp = bool(qp.get("applicable", False))
    delta_ld = qp["ld_sensitivity_band"]["delta_ld"] if is_qp else 0.0
    eta_tot = aero["cruise"]["eta_cruise_total"]
    avionics_w = _as_nonneg_float(cfg["airframe"].get("avionics_power_w", 0.0), "airframe.avionics_power_w")

    v_min = _as_pos_float(v_min_ms, "--v-min-ms") if v_min_ms is not None else max(4.0, 0.9 * aero["v_stall_ms"])
    v_max = _as_pos_float(v_max_ms, "--v-max-ms") if v_max_ms is not None else max(25.0, 1.8 * aero["v_carson_ms"])
    if v_max < v_min:
        raise ValueError(f"v_max_ms ({v_max}) must be >= v_min_ms ({v_min}).")

    rows: list[dict[str, Any]] = []
    v = v_min
    idx = 0
    while v <= v_max + 1e-9:
        if idx > 2000:
            raise ValueError("Speed sweep produced too many rows (> 2000); increase --step-ms.")
        rows.append(
            _build_polar_point(
                v_air_ms=v,
                weight_n=geom["weight_n"],
                rho=env["rho_kg_m3"],
                wing_area_m2=geom["wing_area_m2"],
                mac_m=geom["mac_m"],
                mu_pa_s=env["mu_pa_s"],
                cd0_eff=aero["cd0_eff"],
                induced_k=aero["induced_k"],
                v_stall_ms=aero["v_stall_ms"],
                eta_cruise_total=eta_tot,
                avionics_power_w=avionics_w,
                headwind_ms=env["headwind_ms"],
                cl_max=aero["cl_max"],
                is_quadplane=is_qp,
                delta_ld=delta_ld,
            )
        )
        idx += 1
        v = v_min + idx * step

    best_ld_row = max(rows, key=lambda r: r["ld"])
    min_paero_row = min(rows, key=lambda r: r["p_aero_w"])
    return {
        "schema_version": SCHEMA_VERSION,
        "architecture": base["architecture"],
        "environment": env,
        "reference_speeds_ms": {
            "v_stall_ms": aero["v_stall_ms"],
            "v_min_power_ms": aero["v_min_power_ms"],
            "v_ld_max_ms": aero["v_ld_max_ms"],
            "v_carson_ms": aero["v_carson_ms"],
        },
        "sweep_extrema": {
            "max_ld_row": best_ld_row,
            "min_p_aero_row": min_paero_row,
        },
        "rows": rows,
    }


def run_compare(cfg: dict[str, Any], *, explicit_vtol_times: bool = False) -> dict[str, Any]:
    _validate_architecture(cfg.get("architecture"))
    if "mission" in cfg and not isinstance(cfg["mission"], dict):
        raise ValueError("mission must be a JSON object.")

    fw_cfg = _deep_copy_json(cfg)
    fw_cfg["architecture"] = "fixed_wing"
    fw_cfg["quadplane"] = None
    fw_m = fw_cfg.setdefault("mission", {})
    fw_m["hover_takeoff_s"] = 0.0
    fw_m["hover_landing_s"] = 0.0
    fw_m["transition_fwd_s"] = 0.0
    fw_m["transition_back_s"] = 0.0

    qp_cfg = _deep_copy_json(cfg)
    qp_cfg["architecture"] = "quadplane"
    if qp_cfg.get("quadplane") is None:
        qp_cfg["quadplane"] = _deep_copy_json(PRESETS["quadplane_mapping"]["quadplane"])
    qp_m = qp_cfg.setdefault("mission", {})
    if (
        not explicit_vtol_times
        and cfg.get("architecture") != "quadplane"
        and qp_m.get("hover_takeoff_s", 0.0) == 0.0
        and qp_m.get("hover_landing_s", 0.0) == 0.0
        and qp_m.get("transition_fwd_s", 0.0) == 0.0
        and qp_m.get("transition_back_s", 0.0) == 0.0
    ):
        qp_m["hover_takeoff_s"] = 45.0
        qp_m["hover_landing_s"] = 45.0
        qp_m["transition_fwd_s"] = 15.0
        qp_m["transition_back_s"] = 15.0

    fw_res = _validate_and_analyze(fw_cfg)
    qp_res = _validate_and_analyze(qp_cfg)

    return {
        "schema_version": SCHEMA_VERSION,
        "comparison": "fixed_wing_vs_quadplane_same_mass_wing_pack",
        "fixed_wing": fw_res,
        "quadplane": qp_res,
        "deltas_quadplane_minus_fixed_wing": {
            "cd0_eff": qp_res["aerodynamics"]["cd0_eff"] - fw_res["aerodynamics"]["cd0_eff"],
            "ld_max": qp_res["aerodynamics"]["ld_max"] - fw_res["aerodynamics"]["ld_max"],
            "ld_cruise": qp_res["aerodynamics"]["cruise"]["ld"] - fw_res["aerodynamics"]["cruise"]["ld"],
            "p_elec_total_cruise_w": (
                qp_res["aerodynamics"]["cruise"]["p_elec_total_w"]
                - fw_res["aerodynamics"]["cruise"]["p_elec_total_w"]
            ),
            "hover_wh": (
                qp_res["energy_budget"]["phases_wh"]["hover_wh"]
                - fw_res["energy_budget"]["phases_wh"]["hover_wh"]
            ),
            "transition_wh": (
                qp_res["energy_budget"]["phases_wh"]["transition_wh"]
                - fw_res["energy_budget"]["phases_wh"]["transition_wh"]
            ),
            "max_cruise_time_min": (
                qp_res["energy_budget"]["max_cruise_time_min"]
                - fw_res["energy_budget"]["max_cruise_time_min"]
            ),
            "max_range_km": (
                qp_res["energy_budget"]["max_range_km"] - fw_res["energy_budget"]["max_range_km"]
            ),
        },
    }


def _fmt_f(val: float, digits: int = 2, *, signed: bool = False) -> str:
    v = 0.0 if val == 0.0 else val
    spec = f"+.{digits}f" if signed else f".{digits}f"
    text = f"{v:{spec}}"
    if float(text) == 0.0 and text.startswith("-"):
        return text[1:]
    return text


def _fmt_opt(val: float | None, digits: int = 2, suffix: str = "") -> str:
    if val is None:
        return "n/a"
    return f"{_fmt_f(val, digits)}{suffix}"


def _format_analyze_text(res: dict[str, Any]) -> str:
    g = res["geometry"]
    a = res["aerodynamics"]
    c = a["cruise"]
    s = res["stability"]
    pc = res["cruise_power_check"]
    eb = res["energy_budget"]
    ph = eb["phases_wh"]
    qp = res["quadplane"]
    lines = [
        f"=== Fixed-Wing / VTOL Analysis ({res['architecture']}) — Verdict: {res['verdict']} ===",
        f"Config: {res['name']}",
        f"Env: alt={_fmt_f(res['environment']['altitude_m'], 0)} m | OAT={_fmt_f(res['environment']['temp_local_c'], 1)} C "
        f"(ISA{_fmt_f(res['environment']['isa_deviation_c'], 1, signed=True)} C) | "
        f"rho={res['environment']['rho_kg_m3']:.4f} kg/m3 | headwind={_fmt_f(res['environment']['headwind_ms'], 2)} m/s",
        f"Wing: m={g['mass_kg']:.2f} kg ({g['weight_n']:.2f} N) | b={g['wingspan_m']:.3f} m | "
        f"S={g['wing_area_m2']:.3f} m2 | AR={g['aspect_ratio']:.2f} | W/S={g['wing_loading_n_m2']:.2f} N/m2",
        f"Polar: CD0_eff={a['cd0_eff']:.4f} (clean={a['cd0_clean']:.4f}, boom={a['delta_cd0_boom']:.4f}, "
        f"rotors={a['delta_cd0_lift_rotors']:.4f}) | e={a['oswald_e']:.2f} | (L/D)_max={a['ld_max']:.2f}",
        f"Speeds (m/s): V_stall={a['v_stall_ms']:.2f} | V_min_pwr={a['v_min_power_ms']:.2f} | "
        f"V_L/D_max={a['v_ld_max_ms']:.2f} | V_Carson={a['v_carson_ms']:.2f}",
        f"Cruise: V_air={c['airspeed_ms']:.2f} m/s (V_gnd={c['groundspeed_ms']:.2f} m/s, "
        f"{c['stall_margin_ratio']:.2f}x V_stall) | CL={c['cl']:.3f} | L/D={c['ld']:.2f} | "
        f"Re={c['reynolds_cruise']:.0f}",
        f"Power: P_prop_elec={c['p_prop_elec_w']:.1f} W / {pc['p_prop_elec_max_w']:.1f} W "
        f"(margin={pc['power_margin_ratio']:.2f}x, ROC={_fmt_f(pc['est_climb_rate_ms'], 2)} m/s) | "
        f"P_total={c['p_elec_total_w']:.1f} W",
        f"Stability: SM={_fmt_opt(s['static_margin_pct'], 2, '%')} ({s['static_margin_status']}) | "
        f"V_ht={_fmt_opt(s['v_ht'], 3)} | V_vt={_fmt_opt(s['v_vt'], 3)}",
    ]
    if qp.get("applicable"):
        band = qp["ld_sensitivity_band"]
        lines.extend([
            f"QuadPlane: TWR_hover={qp['twr_hover']:.2f} | P_hover={qp['p_elec_hover_w']:.1f} W | "
            f"P_trans={qp['p_elec_transition_w']:.1f} W | V_trans={qp['v_trans_ms']:.2f} m/s | "
            f"Q_ASSIST={qp['q_assist_speed_ms']:.2f} m/s",
            f"QuadPlane L/D Band (+/-{band['delta_ld']:.1f}): [{band['ld_pessimistic']:.2f}, "
            f"{band['ld_nominal']:.2f}, {band['ld_optimistic']:.2f}] | "
            f"Max Range km=[{band['max_range_km_pessimistic']:.1f}, {band['max_range_km_nominal']:.1f}, "
            f"{band['max_range_km_optimistic']:.1f}]",
        ])
    lines.extend([
        f"Energy (Wh): usable={eb['pack_energy_usable_wh']:.2f} | hover={ph['hover_wh']:.2f} | "
        f"trans={ph['transition_wh']:.2f} | cruise={ph['cruise_wh']:.2f} | reserve={ph['reserve_wh']:.2f} | "
        f"margin={eb['energy_margin_wh']:.2f}",
        f"Mission: max_cruise={eb['max_cruise_time_min']:.1f} min ({eb['max_range_km']:.1f} km) | "
        f"C-rate status={eb['c_rates']['status']} (I_cruise={eb['currents_a']['cruise_a']:.2f} A, "
        f"I_hover={eb['currents_a']['hover_a']:.2f} A)",
    ])
    for f in res["failures"]:
        lines.append(f"[FAIL] {f}")
    for w in res["warnings"]:
        lines.append(f"[WARN] {w}")
    return "\n".join(lines)


def _format_sweep_text(res: dict[str, Any]) -> str:
    rs = res["reference_speeds_ms"]
    lines = [
        f"=== Speed Polar Sweep ({res['architecture']}) ===",
        f"Ref speeds (m/s): V_stall={rs['v_stall_ms']:.2f} | V_min_pwr={rs['v_min_power_ms']:.2f} | "
        f"V_L/D_max={rs['v_ld_max_ms']:.2f} | V_Carson={rs['v_carson_ms']:.2f}",
        "V_air  V_gnd    CL      CD     L/D   P_aero_W  P_elec_W  StallX      Re",
    ]
    for r in res["rows"]:
        lines.append(
            f"{r['airspeed_ms']:5.1f}  {r['groundspeed_ms']:5.1f}  {r['cl']:6.3f}  {r['cd']:6.4f}  "
            f"{r['ld']:6.2f}  {r['p_aero_w']:8.2f}  {r['p_elec_total_w']:8.2f}  "
            f"{r['stall_margin_ratio']:6.2f}  {r['reynolds']:8.0f}"
        )
    return "\n".join(lines)


def _format_compare_text(res: dict[str, Any]) -> str:
    fw = res["fixed_wing"]
    qp = res["quadplane"]
    d = res["deltas_quadplane_minus_fixed_wing"]
    lines = [
        "=== Fixed-Wing vs QuadPlane Paired Comparison (same mass/wing/pack) ===",
        f"Fixed-Wing: CD0_eff={fw['aerodynamics']['cd0_eff']:.4f} | (L/D)_max={fw['aerodynamics']['ld_max']:.2f} | "
        f"P_cruise={fw['aerodynamics']['cruise']['p_elec_total_w']:.1f} W | "
        f"Max={fw['energy_budget']['max_cruise_time_min']:.1f} min ({fw['energy_budget']['max_range_km']:.1f} km)",
        f"QuadPlane:  CD0_eff={qp['aerodynamics']['cd0_eff']:.4f} | (L/D)_max={qp['aerodynamics']['ld_max']:.2f} | "
        f"P_cruise={qp['aerodynamics']['cruise']['p_elec_total_w']:.1f} W | "
        f"Max={qp['energy_budget']['max_cruise_time_min']:.1f} min ({qp['energy_budget']['max_range_km']:.1f} km)",
        f"Deltas (QP - FW): dCD0={_fmt_f(d['cd0_eff'], 4, signed=True)} | d(L/D)_max={_fmt_f(d['ld_max'], 2, signed=True)} | "
        f"dP_cruise={_fmt_f(d['p_elec_total_cruise_w'], 1, signed=True)} W | dE_hover={_fmt_f(d['hover_wh'], 2, signed=True)} Wh | "
        f"dE_trans={_fmt_f(d['transition_wh'], 2, signed=True)} Wh | dTime={_fmt_f(d['max_cruise_time_min'], 1, signed=True)} min | "
        f"dRange={_fmt_f(d['max_range_km'], 1, signed=True)} km",
    ]
    return "\n".join(lines)


def _add_shared_input_args(p: argparse.ArgumentParser, include_arch: bool = True) -> None:
    p.add_argument("--preset", choices=sorted(PRESETS.keys()), default=None)
    p.add_argument("--config", default=None, help="Path to JSON config file or '-' for stdin.")
    if include_arch:
        p.add_argument("--architecture", default=None, help="fixed_wing | quadplane (tilt_rotor, tailsitter reserved).")
    p.add_argument("--mass-kg", type=float, default=None)
    p.add_argument("--wingspan-m", type=float, default=None)
    p.add_argument("--wing-area-m2", type=float, default=None)
    p.add_argument("--aspect-ratio", type=float, default=None)
    p.add_argument("--mac-m", type=float, default=None)
    p.add_argument("--cd0-clean", type=float, default=None)
    p.add_argument("--oswald-e", type=float, default=None)
    p.add_argument("--cl-max", type=float, default=None)
    p.add_argument("--cruise-speed-ms", type=float, default=None)
    p.add_argument("--cruise-mode", choices=CRUISE_SPEED_MODES, default=None)
    p.add_argument("--headwind-ms", type=float, default=None)
    p.add_argument("--altitude-m", type=float, default=None)
    p.add_argument(
        "--temp-c",
        type=float,
        default=None,
        help="Local outside air temperature (OAT) in C; omit/null for standard ISA (15 - 6.5 C/km).",
    )
    p.add_argument("--delta-cd0-boom", type=float, default=None)
    p.add_argument("--delta-cd0-lift-rotors", type=float, default=None)
    p.add_argument("--lift-rotor-state", choices=LIFT_ROTOR_STATES, default=None)
    p.add_argument("--lift-rotor-layout", choices=LIFT_ROTOR_LAYOUTS, default=None)
    p.add_argument("--ld-sensitivity-delta", type=float, default=None)
    p.add_argument("--hover-time-s", type=float, default=None, help="Total hover time (split equally takeoff/landing).")
    p.add_argument("--transition-time-s", type=float, default=None, help="Total transition time (split fwd/back).")
    p.add_argument("--cruise-time-min", type=float, default=None)
    p.add_argument("--target-range-km", type=float, default=None)
    p.add_argument("--reserve-fraction", type=float, default=None)
    p.add_argument("--x-cg-m", type=float, default=None)
    p.add_argument("--x-np-m", type=float, default=None)
    p.add_argument("--json", action="store_true")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Fixed-wing and QuadPlane (Lift+Cruise v1) aerodynamic & mission energy calculator (pure stdlib)."
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_ex = sub.add_parser("example", help="Emit a reference JSON configuration preset.")
    p_ex.add_argument("--preset", choices=sorted(PRESETS.keys()), default="quadplane_mapping")

    p_an = sub.add_parser("analyze", help="Analyze cruise polar, stability, QuadPlane penalties, and 4-phase energy.")
    _add_shared_input_args(p_an, include_arch=True)

    p_sw = sub.add_parser("speed-sweep", help="Sweep airspeed across the parabolic drag polar.")
    _add_shared_input_args(p_sw, include_arch=True)
    p_sw.add_argument("--v-min-ms", type=float, default=None)
    p_sw.add_argument("--v-max-ms", type=float, default=None)
    p_sw.add_argument("--step-ms", type=float, default=1.0)

    p_cp = sub.add_parser("compare", help="Compare fixed_wing vs quadplane on identical mass, wing, and pack.")
    _add_shared_input_args(p_cp, include_arch=False)

    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        _ensure_finite_args(args)
        if args.command == "example":
            print(_dump_json(_deep_copy_json(PRESETS[args.preset])))
            return 0

        cfg = _load_base_config(args)
        _apply_common_overrides(cfg, args, is_compare=(args.command == "compare"))

        if args.command == "analyze":
            res = _normalize_numbers(_validate_and_analyze(cfg))
            print(_dump_json(res) if args.json else _format_analyze_text(res))
            return 0

        if args.command == "speed-sweep":
            res = _normalize_numbers(run_speed_sweep(cfg, args.v_min_ms, args.v_max_ms, args.step_ms))
            print(_dump_json(res) if args.json else _format_sweep_text(res))
            return 0

        if args.command == "compare":
            explicit_vtol = args.hover_time_s is not None or args.transition_time_s is not None
            res = _normalize_numbers(run_compare(cfg, explicit_vtol_times=explicit_vtol))
            print(_dump_json(res) if args.json else _format_compare_text(res))
            return 0

        raise ValueError(f"Unknown command: {args.command}")
    except (
        ValueError,
        OverflowError,
        ZeroDivisionError,
        AttributeError,
        IndexError,
        OSError,
        UnicodeDecodeError,
        RecursionError,
        KeyError,
        TypeError,
        json.JSONDecodeError,
    ) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
