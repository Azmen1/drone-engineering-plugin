#!/usr/bin/env python3
"""Pure-stdlib UAV battery pack (S x P) optimizer and mass/thermal/sag analyzer."""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

G_ACCEL = 9.80665
RHO_SL = 1.225
SCHEMA_VERSION = "1.0"
TEMP_MIN_C = -40.0
TEMP_MAX_C = 60.0
MAX_ALPHA = 0.9

CHEM_DEFAULTS: dict[str, dict[str, float]] = {
    "liion": {
        "v_full_v": 4.20,
        "v_nom_v": 3.60,
        "v_low_v": 3.10,
        "v_crit_v": 2.80,
        "v_abs_min_v": 2.50,
        "max_temp_c": 80.0,
    },
    "lipo": {
        "v_full_v": 4.20,
        "v_nom_v": 3.70,
        "v_low_v": 3.45,
        "v_crit_v": 3.30,
        "v_abs_min_v": 3.00,
        "max_temp_c": 60.0,
    },
    "lihv": {
        "v_full_v": 4.35,
        "v_nom_v": 3.80,
        "v_low_v": 3.50,
        "v_crit_v": 3.35,
        "v_abs_min_v": 3.00,
        "max_temp_c": 60.0,
    },
}

# Piecewise-linear thermal derating anchors: (temp_c, factor)
THERMAL_CAP_ANCHORS: list[tuple[float, float]] = [
    (-40.0, 0.60),
    (-20.0, 0.78),
    (0.0, 0.85),
    (25.0, 1.00),
    (45.0, 1.00),
    (60.0, 1.00),
]
THERMAL_DCIR_ANCHORS: list[tuple[float, float]] = [
    (-40.0, 3.50),
    (-20.0, 2.50),
    (0.0, 1.50),
    (25.0, 1.00),
    (45.0, 0.85),
    (60.0, 0.80),
]

CELL_CATALOG: dict[str, dict[str, Any]] = {
    "p45b": {
        "id": "p45b",
        "name": "Molicel INR-21700-P45B",
        "format": "21700",
        "chemistry": "liion",
        "v_full_v": 4.20,
        "v_nom_v": 3.60,
        "v_low_v": 3.10,
        "v_crit_v": 2.80,
        "v_abs_min_v": 2.50,
        "capacity_mah": 4500.0,
        "mass_g": 70.0,
        "i_cont_max_a": 45.0,
        "i_burst_max_a": None,
        "dcir_mohm_25c": 15.0,
        "max_temp_c": 80.0,
        "gray_box_coeffs": None,
        "data_status": "nominal_reference",
        "provenance": "verified_in_roadmap_benchmarks",
        "source": "Molicel INR-21700-P45B datasheet (verified in roadmap-melhorias.md / 02-Benchmarks-Produtos-Industriais-UAV.md)",
        "notes": "High-power 21700 cell; DCIR ~15 mOhm nominal at 25 C. Verify batch IR before flight.",
    },
    "p50b": {
        "id": "p50b",
        "name": "Molicel INR-21700-P50B",
        "format": "21700",
        "chemistry": "liion",
        "v_full_v": 4.20,
        "v_nom_v": 3.60,
        "v_low_v": 3.10,
        "v_crit_v": 2.80,
        "v_abs_min_v": 2.50,
        "capacity_mah": 5000.0,
        "mass_g": 71.0,
        "i_cont_max_a": 60.0,
        "i_burst_max_a": None,
        "dcir_mohm_25c": 12.8,
        "max_temp_c": 80.0,
        "gray_box_coeffs": None,
        "data_status": "nominal_reference",
        "provenance": "verified_in_roadmap_benchmarks",
        "source": "Molicel INR-21700-P50B datasheet (verified in roadmap-melhorias.md / 02-Benchmarks-Produtos-Industriais-UAV.md; conservative 12.8 mOhm DCIR from 6.5 mOhm ACIR - 12.8 mOhm DCIR range)",
        "notes": "Uses upper conservative 12.8 mOhm DCIR bound (not 6.5 mOhm ACIR). Verify actual pack DCIR.",
    },
    "p42a": {
        "id": "p42a",
        "name": "Molicel INR-21700-P42A",
        "format": "21700",
        "chemistry": "liion",
        "v_full_v": 4.20,
        "v_nom_v": 3.60,
        "v_low_v": 3.10,
        "v_crit_v": 2.80,
        "v_abs_min_v": 2.50,
        "capacity_mah": 4200.0,
        "mass_g": 70.0,
        "i_cont_max_a": 45.0,
        "i_burst_max_a": None,
        "dcir_mohm_25c": 16.0,
        "max_temp_c": 80.0,
        "gray_box_coeffs": None,
        "data_status": "nominal_reference",
        "provenance": "nominal_public_datasheet_reference",
        "source": "Molicel INR-21700-P42A public datasheet (referenced in roadmap-melhorias.md / Modulo-F)",
        "notes": "Nominal reference values; confirm against cell supplier datasheet and measured DCIR.",
    },
    "samsung_50s": {
        "id": "samsung_50s",
        "name": "Samsung INR21700-50S",
        "format": "21700",
        "chemistry": "liion",
        "v_full_v": 4.20,
        "v_nom_v": 3.60,
        "v_low_v": 3.10,
        "v_crit_v": 2.80,
        "v_abs_min_v": 2.50,
        "capacity_mah": 5000.0,
        "mass_g": 72.0,
        "i_cont_max_a": 25.0,
        "i_burst_max_a": 45.0,
        "dcir_mohm_25c": 14.0,
        "max_temp_c": 80.0,
        "gray_box_coeffs": None,
        "data_status": "nominal_reference",
        "provenance": "nominal_public_datasheet_reference",
        "source": "Samsung INR21700-50S public datasheet (referenced in roadmap-melhorias.md / Modulo-F; conservative 25 A cont without thermal cut / 45 A temp-limited)",
        "notes": "25 A continuous without 80 C temperature cutoff; 45 A allowed only with active thermal cutoff.",
    },
    "ampace_jp40": {
        "id": "ampace_jp40",
        "name": "Ampace JP40",
        "format": "21700",
        "chemistry": "liion",
        "v_full_v": 4.20,
        "v_nom_v": 3.60,
        "v_low_v": 3.10,
        "v_crit_v": 2.80,
        "v_abs_min_v": 2.50,
        "capacity_mah": 4000.0,
        "mass_g": 70.0,
        "i_cont_max_a": 60.0,
        "i_burst_max_a": None,
        "dcir_mohm_25c": 7.0,
        "max_temp_c": 80.0,
        "gray_box_coeffs": None,
        "data_status": "nominal_reference",
        "provenance": "nominal_public_datasheet_reference",
        "source": "Ampace JP40 tabless 21700 public datasheet (referenced in roadmap-melhorias.md / Modulo-F)",
        "notes": "Tabless high-drain 21700; nominal reference DCIR. Verify with supplier sheet and bench pulse test.",
    },
    "murata_vtc6": {
        "id": "murata_vtc6",
        "name": "Murata/Sony US18650VTC6",
        "format": "18650",
        "chemistry": "liion",
        "v_full_v": 4.20,
        "v_nom_v": 3.60,
        "v_low_v": 3.10,
        "v_crit_v": 2.80,
        "v_abs_min_v": 2.50,
        "capacity_mah": 3000.0,
        "mass_g": 46.6,
        "i_cont_max_a": 15.0,
        "i_burst_max_a": 30.0,
        "dcir_mohm_25c": 20.0,
        "max_temp_c": 80.0,
        "gray_box_coeffs": None,
        "data_status": "nominal_reference",
        "provenance": "nominal_public_datasheet_reference",
        "source": "Murata/Sony US18650VTC6 public datasheet (referenced in roadmap-melhorias.md / Modulo-F; conservative 15 A cont without thermal cut / 30 A temp-limited)",
        "notes": "15 A continuous without 80 C temperature cutoff; 30 A allowed only with active thermal cutoff.",
    },
}

EXAMPLE_CONFIG: dict[str, Any] = {
    "schema_version": SCHEMA_VERSION,
    "name": "7-inch Endurance Quad Pack Study",
    "airframe": {
        "dry_mass_no_battery_g": 820.0,
        "dry_contingency_pct": 8.0,
        "payload_mass_g": 280.0,
        "structural_mass_fraction": 0.0,
        "avionics_power_w": 12.0,
        "mission_factor": 0.85,
        "max_thrust_total_g": 6600.0,
        "min_twr": 2.0,
        "max_auw_g": None,
        "max_battery_mass_g": None,
        "v_bus_min_v": None,
        "v_bus_max_v": None,
    },
    "propulsion_power": {
        "mode": "reference_hover",
        "hover_power_prop_ref_w": 220.0,
        "ref_auw_g": 1800.0,
        "ref_rho_kg_m3": RHO_SL,
        "peak_power_factor": 2.2,
    },
    "environment": {
        "altitude_m": 0.0,
        "temp_c": None,
    },
    "pack": {
        "cell_ids": ["p45b", "p50b"],
        "custom_cells": [],
        "s_values": [4, 5, 6],
        "p_values": [1, 2, 3],
        "dod": 0.80,
        "pack_overhead_pct": 8.0,
        "interconnect_mohm": 5.0,
        "cell_r_th_c_per_w": 12.0,
        "enforce_peak_cont_limit": True,
    },
    "battery_model": {
        "gray_box": None,
        "thermal_derating_override": None,
    },
}

SYNTHETIC_GRAY_BOX_EXAMPLE: dict[str, Any] = {
    "b0_ohm": 0.012,
    "b1_ohm_per_w": 0.00025,
    "b2_ohm_per_ah": -0.0008,
    "r_min_ohm": 0.005,
    "calibration_source": "SYNTHETIC_EXAMPLE_ONLY_REPLACE_WITH_BENCH_CALIBRATION",
    "calibrated_p_cell_range_w": [5.0, 120.0],
    "calibrated_c_cell_range_ah": [1.5, 5.5],
}

BATTERY_NAME_RE = re.compile(r"(?i)\b(lipo|lihv|li-?ion|battery|batt|pack)\b|\b\d+s\s*\d+\s*mah\b")

_SIM_MODULE: Any = None


def _load_sim_module() -> Any:
    global _SIM_MODULE
    if _SIM_MODULE is not None:
        return _SIM_MODULE
    sim_path = Path(__file__).resolve().parents[2] / "uav-flight-physics-sim" / "scripts" / "uav_physics_sim.py"
    if not sim_path.is_file():
        raise ValueError(f"Could not locate uav_physics_sim.py at {sim_path}")
    spec = importlib.util.spec_from_file_location("uav_physics_sim", sim_path)
    if spec is None or spec.loader is None:
        raise ValueError(f"Failed to create module spec for {sim_path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    _SIM_MODULE = mod
    return mod


def _reject_json_constant(token: str) -> Any:
    raise ValueError(f"Non-finite JSON constant rejected: {token}")


def _is_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val))


def _is_int(val: Any) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


def _as_float(val: Any, name: str) -> float:
    if not _is_number(val):
        raise ValueError(f"{name} must be a finite number, got {val!r}.")
    return float(val)


def _as_pos_int(val: Any, name: str) -> int:
    if not _is_int(val) or val <= 0:
        raise ValueError(f"{name} must be a positive integer, got {val!r}.")
    return int(val)


def _clean_zero(val: float, eps: float = 1e-12) -> float:
    if not math.isfinite(val):
        raise ValueError(f"Non-finite numeric value encountered: {val}")
    return 0.0 if abs(val) < eps else val


def _r(val: float, digits: int = 4) -> float:
    cleaned = _clean_zero(val)
    out = round(cleaned, digits)
    return 0.0 if out == 0.0 else out


def _ensure_finite_json(obj: Any, path: str = "config") -> None:
    if isinstance(obj, float) and not math.isfinite(obj):
        raise ValueError(f"{path} contains non-finite value ({obj}).")
    if isinstance(obj, dict):
        for k, v in obj.items():
            _ensure_finite_json(v, f"{path}.{k}")
    elif isinstance(obj, list):
        for idx, v in enumerate(obj):
            _ensure_finite_json(v, f"{path}[{idx}]")


def _ensure_finite_args(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise ValueError(f"Argument '--{key.replace('_', '-')}' must be a finite number.")


MAX_JSON_BYTES = 10 * 1024 * 1024
MAX_SWEEP_CANDIDATES = 50_000


def _load_json_input(path_arg: str) -> Any:
    if path_arg == "-":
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
        p = Path(path_arg)
        if p.stat().st_size > MAX_JSON_BYTES:
            raise ValueError(f"JSON file '{path_arg}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
        with p.open("rb") as f:
            raw_bytes = f.read(MAX_JSON_BYTES + 1)
        if len(raw_bytes) > MAX_JSON_BYTES:
            raise ValueError(f"JSON file '{path_arg}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
        raw = raw_bytes.decode("utf-8")
    data = json.loads(raw, parse_constant=_reject_json_constant)
    _ensure_finite_json(data)
    return data


def _deep_copy_json(obj: Any) -> Any:
    return json.loads(json.dumps(obj, allow_nan=False))


def _normalize_zero(obj: Any) -> Any:
    if isinstance(obj, bool) or obj is None or isinstance(obj, (str, int)):
        return obj
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise ValueError(f"Non-finite numeric value encountered: {obj}")
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, list):
        return [_normalize_zero(item) for item in obj]
    if isinstance(obj, dict):
        return {k: _normalize_zero(v) for k, v in obj.items()}
    return obj


def _dump_json(obj: Any) -> str:
    return json.dumps(_normalize_zero(obj), indent=2, allow_nan=False)


VALID_TEMP_MODES = ("local_oat_c", "sea_level_isa_ref")


def _resolve_isa(
    altitude_m: float,
    temp_c: float | None = None,
    *,
    temp_c_mode: str = "local_oat_c",
) -> tuple[float, float, float]:
    """Return (rho_kg_m3, temp_local_c, isa_deviation_c) for ISA troposphere.

    - temp_c_mode="local_oat_c" (default): temp_c is local OAT (deg C); when None,
      uses standard ISA local temperature 15.0 - 0.0065 * h.
    - temp_c_mode="sea_level_isa_ref" (legacy opt-in): temp_c is sea-level reference
      temperature (deg C) and applies -0.0065 K/m lapse rate.
    """
    if temp_c_mode not in VALID_TEMP_MODES:
        raise ValueError(f"environment.temp_c_mode must be one of {VALID_TEMP_MODES}, got {temp_c_mode!r}.")
    lapse = 0.0065
    h = max(-500.0, min(11000.0, altitude_m))
    t_isa_c = 15.0 - lapse * h
    if temp_c_mode == "local_oat_c":
        t_local_raw = t_isa_c if temp_c is None else float(temp_c)
        t_h = max(180.0, 273.15 + t_local_raw)
    else:
        t_sl_c = 15.0 if temp_c is None else float(temp_c)
        t_h = max(180.0, (273.15 + t_sl_c) - lapse * h)
    p_h = 101325.0 * ((1.0 - lapse * h / 288.15) ** 5.25588)
    rho = p_h / (287.058 * t_h)
    temp_local_c = t_h - 273.15
    isa_deviation_c = temp_local_c - t_isa_c
    return rho, temp_local_c, isa_deviation_c


def isa_air_density(
    altitude_m: float,
    temp_c: float | None = None,
    *,
    temp_c_mode: str = "local_oat_c",
) -> float:
    """Return ISA troposphere air density (kg/m^3), matching uav_physics_sim.py."""
    rho, _, _ = _resolve_isa(altitude_m, temp_c, temp_c_mode=temp_c_mode)
    return rho


def _interp_piecewise(x: float, anchors: list[tuple[float, float]]) -> float:
    if x <= anchors[0][0]:
        return anchors[0][1]
    if x >= anchors[-1][0]:
        return anchors[-1][1]
    for (x0, y0), (x1, y1) in zip(anchors, anchors[1:]):
        if x0 <= x <= x1:
            if x1 == x0:
                return y0
            t = (x - x0) / (x1 - x0)
            return y0 + t * (y1 - y0)
    return anchors[-1][1]


def _validate_thermal_override(override: Any) -> tuple[float, float] | None:
    if override is None:
        return None
    if not isinstance(override, dict):
        raise ValueError("battery_model.thermal_derating_override must be an object or null.")
    expected_keys = {"capacity_factor", "dcir_multiplier"}
    got_keys = set(override.keys())
    if got_keys != expected_keys:
        raise ValueError(
            "battery_model.thermal_derating_override must contain exactly keys "
            "['capacity_factor', 'dcir_multiplier']."
        )
    cf = _as_float(override["capacity_factor"], "thermal_derating_override.capacity_factor")
    dm = _as_float(override["dcir_multiplier"], "thermal_derating_override.dcir_multiplier")
    if not (0.0 < cf <= 1.0):
        raise ValueError("thermal_derating_override.capacity_factor must be in (0, 1].")
    if dm <= 0.0:
        raise ValueError("thermal_derating_override.dcir_multiplier must be > 0.")
    return cf, dm


def get_thermal_factors(temp_c: float, override: Any = None) -> tuple[float, float, str]:
    if not (TEMP_MIN_C <= temp_c <= TEMP_MAX_C):
        raise ValueError(f"environment.temp_c ({temp_c}) must be within [{TEMP_MIN_C}, {TEMP_MAX_C}] C.")
    ov = _validate_thermal_override(override)
    if ov is not None:
        return ov[0], ov[1], "user_override"
    k_c = _interp_piecewise(temp_c, THERMAL_CAP_ANCHORS)
    k_r = _interp_piecewise(temp_c, THERMAL_DCIR_ANCHORS)
    return k_c, k_r, "piecewise_linear_default"


def _validate_gray_box(gb: Any, label: str = "battery_model.gray_box") -> dict[str, Any] | None:
    if gb is None:
        return None
    if not isinstance(gb, dict):
        raise ValueError(f"{label} must be an object or null.")
    req = ("b0_ohm", "b1_ohm_per_w", "b2_ohm_per_ah", "r_min_ohm")
    missing = [k for k in req if k not in gb]
    if missing:
        raise ValueError(f"{label} missing required fields: {missing}.")
    b0 = _as_float(gb["b0_ohm"], f"{label}.b0_ohm")
    b1 = _as_float(gb["b1_ohm_per_w"], f"{label}.b1_ohm_per_w")
    b2 = _as_float(gb["b2_ohm_per_ah"], f"{label}.b2_ohm_per_ah")
    r_min = _as_float(gb["r_min_ohm"], f"{label}.r_min_ohm")
    if r_min <= 0.0:
        raise ValueError(f"{label}.r_min_ohm must be > 0.")

    out: dict[str, Any] = {
        "b0_ohm": b0,
        "b1_ohm_per_w": b1,
        "b2_ohm_per_ah": b2,
        "r_min_ohm": r_min,
        "calibration_source": str(gb.get("calibration_source", "user_calibrated")),
        "calibrated_p_cell_range_w": None,
        "calibrated_c_cell_range_ah": None,
    }
    if gb.get("calibrated_p_cell_range_w") is not None:
        rng = gb["calibrated_p_cell_range_w"]
        if not isinstance(rng, list) or len(rng) != 2:
            raise ValueError(f"{label}.calibrated_p_cell_range_w must be [lo, hi].")
        lo = _as_float(rng[0], f"{label}.calibrated_p_cell_range_w[0]")
        hi = _as_float(rng[1], f"{label}.calibrated_p_cell_range_w[1]")
        if lo < 0.0 or lo > hi:
            raise ValueError(f"{label}.calibrated_p_cell_range_w must satisfy 0 <= lo <= hi.")
        out["calibrated_p_cell_range_w"] = [lo, hi]
    if gb.get("calibrated_c_cell_range_ah") is not None:
        rng = gb["calibrated_c_cell_range_ah"]
        if not isinstance(rng, list) or len(rng) != 2:
            raise ValueError(f"{label}.calibrated_c_cell_range_ah must be [lo, hi].")
        lo = _as_float(rng[0], f"{label}.calibrated_c_cell_range_ah[0]")
        hi = _as_float(rng[1], f"{label}.calibrated_c_cell_range_ah[1]")
        if lo <= 0.0 or lo > hi:
            raise ValueError(f"{label}.calibrated_c_cell_range_ah must satisfy 0 < lo <= hi.")
        out["calibrated_c_cell_range_ah"] = [lo, hi]
    return out


def _gray_box_from_cli(args: argparse.Namespace) -> dict[str, Any] | None:
    vals = (args.gb_b0, args.gb_b1, args.gb_b2, args.gb_r_min)
    if all(v is None for v in vals):
        return None
    if any(v is None for v in vals):
        raise ValueError(
            "Partial gray-box CLI flags provided; supply all four: "
            "--gb-b0, --gb-b1, --gb-b2, and --gb-r-min."
        )
    return _validate_gray_box(
        {
            "b0_ohm": args.gb_b0,
            "b1_ohm_per_w": args.gb_b1,
            "b2_ohm_per_ah": args.gb_b2,
            "r_min_ohm": args.gb_r_min,
            "calibration_source": "cli_override",
        },
        label="cli.gray_box",
    )


def validate_cell_spec(raw: Any, label: str = "cell") -> dict[str, Any]:
    if not isinstance(raw, dict):
        raise ValueError(f"{label} must be a JSON object.")
    for key in ("id", "name", "chemistry", "source"):
        if not isinstance(raw.get(key), str) or not raw[key].strip():
            raise ValueError(f"{label}.{key} must be a non-empty string.")
    chem = raw["chemistry"].strip().lower()
    if chem not in CHEM_DEFAULTS:
        raise ValueError(f"{label}.chemistry '{chem}' unsupported; use one of {sorted(CHEM_DEFAULTS)}.")
    defs = CHEM_DEFAULTS[chem]

    cap_mah = _as_float(raw.get("capacity_mah"), f"{label}.capacity_mah")
    mass_g = _as_float(raw.get("mass_g"), f"{label}.mass_g")
    i_cont = _as_float(raw.get("i_cont_max_a"), f"{label}.i_cont_max_a")
    dcir_mohm = _as_float(raw.get("dcir_mohm_25c"), f"{label}.dcir_mohm_25c")
    if cap_mah <= 0.0:
        raise ValueError(f"{label}.capacity_mah must be > 0.")
    if mass_g <= 0.0:
        raise ValueError(f"{label}.mass_g must be > 0.")
    if i_cont <= 0.0:
        raise ValueError(f"{label}.i_cont_max_a must be > 0.")
    if dcir_mohm < 0.0:
        raise ValueError(f"{label}.dcir_mohm_25c must be >= 0.")

    i_burst: float | None = None
    if raw.get("i_burst_max_a") is not None:
        i_burst = _as_float(raw["i_burst_max_a"], f"{label}.i_burst_max_a")
        if i_burst < i_cont:
            raise ValueError(f"{label}.i_burst_max_a must be >= i_cont_max_a.")

    v_full = _as_float(raw.get("v_full_v", defs["v_full_v"]), f"{label}.v_full_v")
    v_nom = _as_float(raw.get("v_nom_v", defs["v_nom_v"]), f"{label}.v_nom_v")
    v_low = _as_float(raw.get("v_low_v", defs["v_low_v"]), f"{label}.v_low_v")
    v_crit = _as_float(raw.get("v_crit_v", defs["v_crit_v"]), f"{label}.v_crit_v")
    v_abs_min = _as_float(raw.get("v_abs_min_v", defs["v_abs_min_v"]), f"{label}.v_abs_min_v")
    if not (0.0 < v_abs_min <= v_crit < v_low < v_nom < v_full):
        raise ValueError(
            f"{label} voltage ordering invalid: require 0 < v_abs_min_v <= v_crit_v < v_low_v < v_nom_v < v_full_v."
        )

    max_temp_c = _as_float(raw.get("max_temp_c", defs["max_temp_c"]), f"{label}.max_temp_c")
    if max_temp_c <= TEMP_MIN_C:
        raise ValueError(f"{label}.max_temp_c must be > {TEMP_MIN_C}.")

    gb = _validate_gray_box(raw.get("gray_box_coeffs"), label=f"{label}.gray_box_coeffs")

    return {
        "id": raw["id"].strip().lower(),
        "name": raw["name"].strip(),
        "format": str(raw.get("format", "custom")).strip() or "custom",
        "chemistry": chem,
        "v_full_v": v_full,
        "v_nom_v": v_nom,
        "v_low_v": v_low,
        "v_crit_v": v_crit,
        "v_abs_min_v": v_abs_min,
        "capacity_mah": cap_mah,
        "mass_g": mass_g,
        "i_cont_max_a": i_cont,
        "i_burst_max_a": i_burst,
        "dcir_mohm_25c": dcir_mohm,
        "max_temp_c": max_temp_c,
        "gray_box_coeffs": gb,
        "data_status": str(raw.get("data_status", "user_provided")).strip() or "user_provided",
        "provenance": str(raw.get("provenance", "user_custom_cell")).strip() or "user_custom_cell",
        "source": raw["source"].strip(),
        "notes": str(raw.get("notes", "")).strip(),
    }


def _load_cell_json_file(path_arg: str) -> list[dict[str, Any]]:
    data = _load_json_input(path_arg)
    if isinstance(data, dict):
        return [validate_cell_spec(data, label="cell_json")]
    if isinstance(data, list) and data:
        return [validate_cell_spec(item, label=f"cell_json[{i}]") for i, item in enumerate(data)]
    raise ValueError("--cell-json must contain a cell object or a non-empty list of cell objects.")


def _resolve_cells(
    cell_ids_arg: str | None,
    cell_json_arg: str | None,
    pack_cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    pool: dict[str, dict[str, Any]] = {cid: _deep_copy_json(spec) for cid, spec in CELL_CATALOG.items()}

    custom_list = pack_cfg.get("custom_cells", [])
    if not isinstance(custom_list, list):
        raise ValueError("pack.custom_cells must be a list.")
    for idx, raw in enumerate(custom_list):
        c = validate_cell_spec(raw, label=f"pack.custom_cells[{idx}]")
        pool[c["id"]] = c

    json_cells: list[dict[str, Any]] = []
    if cell_json_arg:
        json_cells = _load_cell_json_file(cell_json_arg)
        for c in json_cells:
            pool[c["id"]] = c

    if cell_ids_arg is not None:
        raw_token = cell_ids_arg.strip().lower()
        if raw_token == "all":
            return [pool[k] for k in sorted(pool.keys())]
        ids = [t.strip().lower() for t in raw_token.split(",") if t.strip()]
        if not ids:
            raise ValueError("--cell must specify one or more cell IDs or 'all'.")
    elif json_cells:
        ids = [c["id"] for c in json_cells]
    else:
        cfg_ids = pack_cfg.get("cell_ids", ["p45b", "p50b"])
        if not isinstance(cfg_ids, list) or not cfg_ids:
            raise ValueError("pack.cell_ids must be a non-empty list.")
        ids = [str(t).strip().lower() for t in cfg_ids]

    selected: list[dict[str, Any]] = []
    seen: set[str] = set()
    for cid in ids:
        if cid not in pool:
            raise ValueError(f"Unknown cell id '{cid}'. Available: {sorted(pool.keys())}.")
        if cid not in seen:
            selected.append(pool[cid])
            seen.add(cid)
    return selected


def _import_uav_sim_config(
    path_arg: str,
    battery_component_name: str | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    sim_cfg = _load_json_input(path_arg)
    if not isinstance(sim_cfg, dict):
        raise ValueError("--uav-sim-config root must be a JSON object.")

    sim = _load_sim_module()
    trim = sim.solve_static_trim(sim_cfg)
    if not trim.get("feasible", False):
        raise ValueError(f"Imported uav_physics_sim config is not trim-feasible: {trim.get('reason')}")

    components = sim_cfg.get("components", [])
    if not isinstance(components, list) or not components:
        raise ValueError("uav_physics_sim config has no components[] list to separate battery mass.")

    if battery_component_name is not None:
        target = battery_component_name.strip()
        matches = [i for i, c in enumerate(components) if str(c.get("name", "")).strip() == target]
        if len(matches) != 1:
            raise ValueError(
                f"Expected exactly 1 component matching --battery-component-name '{target}', "
                f"found {len(matches)}."
            )
    else:
        matches = [
            i
            for i, c in enumerate(components)
            if BATTERY_NAME_RE.search(str(c.get("name", "")))
        ]
        if len(matches) != 1:
            names = [str(c.get("name", "?")) for c in components]
            raise ValueError(
                f"Could not uniquely identify battery component in uav_physics_sim components[] "
                f"(found {len(matches)} matches among {names}). Pass --battery-component-name <exact_name>."
            )

    bat_idx = matches[0]
    bat_comp = components[bat_idx]
    bat_name = str(bat_comp.get("name", "?"))
    bat_mass_g = _as_float(bat_comp.get("mass_g"), f"components[{bat_idx}].mass_g")
    dry_no_bat_g = sum(
        _as_float(c.get("mass_g"), f"components[{i}].mass_g")
        for i, c in enumerate(components)
        if i != bat_idx
    )

    pl_raw = sim_cfg.get("payload")
    if pl_raw is not None and not isinstance(pl_raw, dict):
        raise ValueError("uav_sim.payload must be a JSON object.")
    payload_g = _as_float((pl_raw or {}).get("mass_g", 0.0), "payload.mass_g")
    av_w = _as_float(sim_cfg.get("avionics_power_w", 12.0), "avionics_power_w")
    env_raw = sim_cfg.get("environment")
    if env_raw is not None and not isinstance(env_raw, dict):
        raise ValueError("uav_sim.environment must be a JSON object.")
    env = env_raw or {}
    alt_m = _as_float(env.get("altitude_m", 0.0), "environment.altitude_m")
    raw_temp = env.get("temp_c")
    temp_c = _as_float(raw_temp, "environment.temp_c") if raw_temp is not None else None
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    ref_rho = _as_float(trim["environment"]["rho_kg_m3"], "trim.environment.rho_kg_m3")
    ref_temp_local = _as_float(trim["environment"]["temp_local_c"], "trim.environment.temp_local_c")
    ref_auw_g = _as_float(trim["mass"]["auw_g"], "trim.mass.auw_g")
    hover_prop_ref_w = sum(float(rr["p_elec_w"]) for rr in trim["rotors"])
    active_rotors = int(trim["summary"]["active_rotors"])
    raw_t_max_per_motor_g = _as_float(sim_cfg["propeller"]["max_thrust_g"], "propeller.max_thrust_g")
    t_max_sl_total_g = active_rotors * raw_t_max_per_motor_g

    cfg = _deep_copy_json(EXAMPLE_CONFIG)
    cfg["name"] = f"{sim_cfg.get('name', 'UAV')} (from uav_physics_sim)"
    cfg["airframe"].update(
        {
            "dry_mass_no_battery_g": dry_no_bat_g,
            "dry_contingency_pct": 0.0,
            "payload_mass_g": payload_g,
            "structural_mass_fraction": 0.0,
            "avionics_power_w": av_w,
            "max_thrust_total_g": t_max_sl_total_g * (ref_rho / RHO_SL),
            "max_thrust_total_sl_g": t_max_sl_total_g,
        }
    )
    cfg["propulsion_power"] = {
        "mode": "reference_hover",
        "hover_power_prop_ref_w": hover_prop_ref_w,
        "ref_auw_g": ref_auw_g,
        "ref_rho_kg_m3": ref_rho,
        "peak_power_factor": 2.2,
    }
    cfg["environment"] = {
        "altitude_m": alt_m,
        "temp_c": temp_c,
        "temp_c_mode": temp_c_mode,
    }
    sim_bat_raw = sim_cfg.get("battery")
    if sim_bat_raw is not None and not isinstance(sim_bat_raw, dict):
        raise ValueError("uav_sim.battery must be a JSON object.")
    sim_bat = sim_bat_raw or {}
    if sim_bat.get("dod") is not None:
        cfg["pack"]["dod"] = _as_float(sim_bat["dod"], "uav_sim.battery.dod")
    if _is_int(sim_bat.get("cells_s")) and sim_bat["cells_s"] > 0:
        cfg["pack"]["s_values"] = [int(sim_bat["cells_s"])]

    meta = {
        "excluded_battery_component": bat_name,
        "excluded_battery_mass_g": _r(bat_mass_g, 2),
        "dry_mass_no_battery_g": _r(dry_no_bat_g, 2),
        "payload_mass_g": _r(payload_g, 2),
        "ref_auw_g": _r(ref_auw_g, 2),
        "hover_power_prop_ref_w": _r(hover_prop_ref_w, 2),
        "ref_rho_kg_m3": _r(ref_rho, 4),
        "source_altitude_m": _r(alt_m, 2),
        "source_temp_c": _r(ref_temp_local, 2),
        "active_rotors": active_rotors,
    }
    return cfg, meta


def _validate_base_config(cfg: Any) -> dict[str, Any]:
    if not isinstance(cfg, dict):
        raise ValueError("Config root must be a JSON object.")

    af = cfg.get("airframe")
    if not isinstance(af, dict):
        raise ValueError("config.airframe must be an object.")
    dry_base = _as_float(af.get("dry_mass_no_battery_g"), "airframe.dry_mass_no_battery_g")
    cont_pct = _as_float(af.get("dry_contingency_pct", 0.0), "airframe.dry_contingency_pct")
    payload_g = _as_float(af.get("payload_mass_g", 0.0), "airframe.payload_mass_g")
    alpha = _as_float(af.get("structural_mass_fraction", 0.0), "airframe.structural_mass_fraction")
    av_w = _as_float(af.get("avionics_power_w", 0.0), "airframe.avionics_power_w")
    mission_factor = _as_float(af.get("mission_factor", 0.85), "airframe.mission_factor")

    if dry_base < 0.0:
        raise ValueError("airframe.dry_mass_no_battery_g must be >= 0.")
    if cont_pct < 0.0:
        raise ValueError("airframe.dry_contingency_pct must be >= 0.")
    if payload_g < 0.0:
        raise ValueError("airframe.payload_mass_g must be >= 0.")
    if not (0.0 <= alpha < MAX_ALPHA):
        raise ValueError(f"airframe.structural_mass_fraction must be in [0, {MAX_ALPHA}).")
    if av_w < 0.0:
        raise ValueError("airframe.avionics_power_w must be >= 0.")
    if not (0.0 < mission_factor <= 1.0):
        raise ValueError("airframe.mission_factor must be in (0, 1].")

    min_twr = _as_float(af.get("min_twr", 2.0), "airframe.min_twr")
    if min_twr <= 0.0:
        raise ValueError("airframe.min_twr must be > 0.")

    def opt_pos_float(d: dict[str, Any], key: str, prefix: str) -> float | None:
        v = d.get(key)
        if v is None:
            return None
        fv = _as_float(v, f"{prefix}.{key}")
        if fv <= 0.0:
            raise ValueError(f"{prefix}.{key} must be > 0.")
        return fv

    max_thrust_total_g = opt_pos_float(af, "max_thrust_total_g", "airframe")
    max_thrust_total_sl_g = opt_pos_float(af, "max_thrust_total_sl_g", "airframe")
    max_auw_g = opt_pos_float(af, "max_auw_g", "airframe")
    max_bat_g = opt_pos_float(af, "max_battery_mass_g", "airframe")
    v_bus_min_v = opt_pos_float(af, "v_bus_min_v", "airframe")
    v_bus_max_v = opt_pos_float(af, "v_bus_max_v", "airframe")
    if v_bus_min_v is not None and v_bus_max_v is not None and v_bus_min_v >= v_bus_max_v:
        raise ValueError("airframe.v_bus_min_v must be < v_bus_max_v.")

    pp = cfg.get("propulsion_power")
    if not isinstance(pp, dict):
        raise ValueError("config.propulsion_power must be an object.")
    mode = str(pp.get("mode", "reference_hover")).strip().lower()
    peak_factor = _as_float(pp.get("peak_power_factor", 2.2), "propulsion_power.peak_power_factor")
    if peak_factor < 1.0:
        raise ValueError("propulsion_power.peak_power_factor must be >= 1.0.")

    pp_norm: dict[str, Any] = {"mode": mode, "peak_power_factor": peak_factor}
    if mode == "reference_hover":
        p_ref = _as_float(pp.get("hover_power_prop_ref_w"), "propulsion_power.hover_power_prop_ref_w")
        m_ref = _as_float(pp.get("ref_auw_g"), "propulsion_power.ref_auw_g")
        rho_ref = _as_float(pp.get("ref_rho_kg_m3", RHO_SL), "propulsion_power.ref_rho_kg_m3")
        if p_ref <= 0.0:
            raise ValueError("propulsion_power.hover_power_prop_ref_w must be > 0.")
        if m_ref <= 0.0:
            raise ValueError("propulsion_power.ref_auw_g must be > 0.")
        if rho_ref <= 0.0:
            raise ValueError("propulsion_power.ref_rho_kg_m3 must be > 0.")
        pp_norm.update(
            {
                "hover_power_prop_ref_w": p_ref,
                "ref_auw_g": m_ref,
                "ref_rho_kg_m3": rho_ref,
            }
        )
    elif mode == "momentum_disk":
        rotors = _as_pos_int(pp.get("rotors"), "propulsion_power.rotors")
        prop_d_in = _as_float(pp.get("prop_diameter_in"), "propulsion_power.prop_diameter_in")
        coaxial_raw = pp.get("coaxial", False)
        if not isinstance(coaxial_raw, bool):
            raise ValueError(f"propulsion_power.coaxial must be a boolean, got {coaxial_raw!r}.")
        coaxial = coaxial_raw
        eta = _as_float(pp.get("prop_efficiency", 0.65), "propulsion_power.prop_efficiency")
        if prop_d_in <= 0.0:
            raise ValueError("propulsion_power.prop_diameter_in must be > 0.")
        if not (0.0 < eta <= 1.0):
            raise ValueError("propulsion_power.prop_efficiency must be in (0, 1].")
        pp_norm.update(
            {
                "rotors": rotors,
                "prop_diameter_in": prop_d_in,
                "coaxial": coaxial,
                "prop_efficiency": eta,
            }
        )
    else:
        raise ValueError(f"Unsupported propulsion_power.mode '{mode}'. Use 'reference_hover' or 'momentum_disk'.")

    env = cfg.get("environment") or {}
    if not isinstance(env, dict):
        raise ValueError("config.environment must be an object.")
    alt_m = _as_float(env.get("altitude_m", 0.0), "environment.altitude_m")
    raw_temp = env.get("temp_c")
    temp_c = _as_float(raw_temp, "environment.temp_c") if raw_temp is not None else None
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    if temp_c_mode not in VALID_TEMP_MODES:
        raise ValueError(f"environment.temp_c_mode must be one of {VALID_TEMP_MODES}, got {temp_c_mode!r}.")
    if temp_c is not None and not (TEMP_MIN_C <= temp_c <= TEMP_MAX_C):
        raise ValueError(f"environment.temp_c ({temp_c}) must be within [{TEMP_MIN_C}, {TEMP_MAX_C}] C.")
    _, temp_local_c, _ = _resolve_isa(alt_m, temp_c, temp_c_mode=temp_c_mode)
    if not (TEMP_MIN_C <= temp_local_c <= TEMP_MAX_C):
        raise ValueError(
            f"Resolved local OAT ({temp_local_c:.2f} C) must be within [{TEMP_MIN_C}, {TEMP_MAX_C}] C."
        )

    pack_raw = cfg.get("pack")
    if pack_raw is not None and not isinstance(pack_raw, dict):
        raise ValueError("config.pack must be an object.")
    pack = pack_raw or {}
    dod = _as_float(pack.get("dod", 0.80), "pack.dod")
    overhead_pct = _as_float(pack.get("pack_overhead_pct", 8.0), "pack.pack_overhead_pct")
    interconnect_mohm = _as_float(pack.get("interconnect_mohm", 5.0), "pack.interconnect_mohm")
    r_th = _as_float(pack.get("cell_r_th_c_per_w", 12.0), "pack.cell_r_th_c_per_w")
    enforce_peak_cont = pack.get("enforce_peak_cont_limit", True)
    if not isinstance(enforce_peak_cont, bool):
        raise ValueError("pack.enforce_peak_cont_limit must be a boolean.")
    if not (0.0 < dod <= 1.0):
        raise ValueError("pack.dod must be in (0, 1].")
    if overhead_pct < 0.0:
        raise ValueError("pack.pack_overhead_pct must be >= 0.")
    if interconnect_mohm < 0.0:
        raise ValueError("pack.interconnect_mohm must be >= 0.")
    if r_th < 0.0:
        raise ValueError("pack.cell_r_th_c_per_w must be >= 0.")

    s_raw = pack.get("s_values", [4, 5, 6])
    p_raw = pack.get("p_values", [1, 2, 3])
    if not isinstance(s_raw, list) or not s_raw:
        raise ValueError("pack.s_values must be a non-empty list of positive integers.")
    if not isinstance(p_raw, list) or not p_raw:
        raise ValueError("pack.p_values must be a non-empty list of positive integers.")
    s_values = sorted({_as_pos_int(v, f"pack.s_values[{i}]") for i, v in enumerate(s_raw)})
    p_values = sorted({_as_pos_int(v, f"pack.p_values[{i}]") for i, v in enumerate(p_raw)})
    if s_values[-1] > MAX_PACK_CELLS or p_values[-1] > MAX_PACK_CELLS:
        raise ValueError(f"Pack S/P cell counts must be <= {MAX_PACK_CELLS}.")
    if len(s_values) * len(p_values) > MAX_SP_COMBINATIONS:
        raise ValueError(f"S x P sweep exceeds limit ({MAX_SP_COMBINATIONS} combinations).")

    bm_raw = cfg.get("battery_model")
    if bm_raw is not None and not isinstance(bm_raw, dict):
        raise ValueError("config.battery_model must be an object.")
    bm = bm_raw or {}
    gray_box = _validate_gray_box(bm.get("gray_box"), label="battery_model.gray_box")
    therm_ov = bm.get("thermal_derating_override")
    _validate_thermal_override(therm_ov)

    return {
        "name": str(cfg.get("name", "Battery Pack Study")),
        "airframe": {
            "dry_mass_no_battery_g": dry_base,
            "dry_contingency_pct": cont_pct,
            "payload_mass_g": payload_g,
            "structural_mass_fraction": alpha,
            "avionics_power_w": av_w,
            "mission_factor": mission_factor,
            "max_thrust_total_g": max_thrust_total_g,
            "max_thrust_total_sl_g": max_thrust_total_sl_g,
            "min_twr": min_twr,
            "max_auw_g": max_auw_g,
            "max_battery_mass_g": max_bat_g,
            "v_bus_min_v": v_bus_min_v,
            "v_bus_max_v": v_bus_max_v,
        },
        "propulsion_power": pp_norm,
        "environment": {
            "altitude_m": alt_m,
            "temp_c": temp_c,
            "temp_c_mode": temp_c_mode,
        },
        "pack": {
            "cell_ids": pack.get("cell_ids", ["p45b", "p50b"]),
            "custom_cells": pack.get("custom_cells", []),
            "s_values": s_values,
            "p_values": p_values,
            "dod": dod,
            "pack_overhead_pct": overhead_pct,
            "interconnect_mohm": interconnect_mohm,
            "cell_r_th_c_per_w": r_th,
            "enforce_peak_cont_limit": enforce_peak_cont,
        },
        "battery_model": {
            "gray_box": gray_box,
            "thermal_derating_override": therm_ov,
        },
    }


MAX_PACK_CELLS = 64
MAX_SP_COMBINATIONS = 2048
MAX_TRADEOFF_STEPS = 10_000


def _compute_prop_hover_power_w(auw_g: float, rho: float, pp: dict[str, Any]) -> float:
    if pp["mode"] == "reference_hover":
        p_out = pp["hover_power_prop_ref_w"] * ((auw_g / pp["ref_auw_g"]) ** 1.5) * math.sqrt(pp["ref_rho_kg_m3"] / rho)
        if not (math.isfinite(p_out) and p_out > 0.0):
            raise ValueError("Computed hover power underflowed/overflowed.")
        return p_out
    swept_disks = (pp["rotors"] / 2.0) if (pp["coaxial"] and pp["rotors"] >= 2) else float(pp["rotors"])
    a_disk_m2 = swept_disks * math.pi * ((pp["prop_diameter_in"] * 0.0254) / 2.0) ** 2
    denom = pp["prop_efficiency"] * math.sqrt(2.0 * rho * a_disk_m2)
    if not (math.isfinite(a_disk_m2) and a_disk_m2 > 0.0 and math.isfinite(denom) and denom > 0.0):
        raise ValueError("Propeller disk area underflowed/overflowed denominator.")
    auw_kg = auw_g / 1000.0
    p_out = ((auw_kg * G_ACCEL) ** 1.5) / denom
    if not (math.isfinite(p_out) and p_out > 0.0):
        raise ValueError("Computed hover power underflowed/overflowed.")
    return p_out


def _solve_bus_load(v_oc: float, r_pack: float, p_load: float) -> dict[str, Any]:
    if p_load <= 0.0:
        return {
            "collapsed": False,
            "i_a": 0.0,
            "v_sag_v": 0.0,
            "v_load_v": v_oc,
            "p_loss_w": 0.0,
            "p_max_transfer_w": None,
        }
    if r_pack == 0.0:
        i_load = p_load / v_oc
        return {
            "collapsed": False,
            "i_a": i_load,
            "v_sag_v": 0.0,
            "v_load_v": v_oc,
            "p_loss_w": 0.0,
            "p_max_transfer_w": None,
        }
    p_max_tx = (v_oc * v_oc) / (4.0 * r_pack)
    disc = v_oc * v_oc - 4.0 * r_pack * p_load
    if disc < 0.0:
        return {
            "collapsed": True,
            "i_a": None,
            "v_sag_v": None,
            "v_load_v": 0.0,
            "p_loss_w": None,
            "p_max_transfer_w": p_max_tx,
        }
    sqrt_disc = math.sqrt(disc)
    i_load = (2.0 * p_load) / (v_oc + sqrt_disc)
    v_sag = i_load * r_pack
    v_load = 0.5 * (v_oc + sqrt_disc)
    p_loss = i_load * i_load * r_pack
    return {
        "collapsed": False,
        "i_a": i_load,
        "v_sag_v": v_sag,
        "v_load_v": v_load,
        "p_loss_w": p_loss,
        "p_max_transfer_w": p_max_tx,
    }


def _compute_cell_r_25c(
    cell: dict[str, Any],
    p_cell_w: float,
    gb: dict[str, Any] | None,
) -> tuple[float, bool, list[str]]:
    if gb is None:
        return cell["dcir_mohm_25c"] / 1000.0, False, []
    c_cell_ah = cell["capacity_mah"] / 1000.0
    raw = gb["b0_ohm"] + gb["b1_ohm_per_w"] * p_cell_w + gb["b2_ohm_per_ah"] * c_cell_ah
    clamped = raw < gb["r_min_ohm"]
    r_val = max(raw, gb["r_min_ohm"])
    notes: list[str] = []
    if gb.get("calibrated_p_cell_range_w") is not None:
        lo, hi = gb["calibrated_p_cell_range_w"]
        if not (lo <= p_cell_w <= hi):
            notes.append(
                f"Gray-box cell power {p_cell_w:.1f} W is outside calibrated range [{lo:.1f}, {hi:.1f}] W."
            )
    if gb.get("calibrated_c_cell_range_ah") is not None:
        lo, hi = gb["calibrated_c_cell_range_ah"]
        if not (lo <= c_cell_ah <= hi):
            notes.append(
                f"Gray-box cell capacity {c_cell_ah:.2f} Ah is outside calibrated range [{lo:.2f}, {hi:.2f}] Ah."
            )
    return r_val, clamped, notes


def _resolve_measured_dcir_override(
    args: argparse.Namespace,
    cfg: dict[str, Any],
) -> tuple[float | None, dict[str, Any] | None, str | None, bool]:
    cell_dcir_arg = getattr(args, "cell_dcir_mohm", None)
    from_log_arg = getattr(args, "from_log_json", None)
    log_temp_c_arg = getattr(args, "log_temp_c", None)

    stdin_count = sum(
        1 for x in (getattr(args, "config", None), getattr(args, "uav_sim_config", None), from_log_arg)
        if x == "-"
    )
    if stdin_count > 1:
        raise ValueError("Only one input flag may read from stdin ('-').")

    if log_temp_c_arg is not None and cell_dcir_arg is None and from_log_arg is None:
        raise ValueError("--log-temp-c requires --from-log-json or --cell-dcir-mohm.")

    if cell_dcir_arg is None and from_log_arg is None:
        return None, None, None, False
    if cell_dcir_arg is not None and from_log_arg is not None:
        raise ValueError("Provide either --cell-dcir-mohm or --from-log-json, not both.")
    if any(v is not None for v in (args.gb_b0, args.gb_b1, args.gb_b2, args.gb_r_min)):
        raise ValueError("Cannot combine --cell-dcir-mohm/--from-log-json with --gb-* gray-box flags.")
    if cfg.get("battery_model", {}).get("gray_box") is not None:
        raise ValueError("Cannot combine --cell-dcir-mohm/--from-log-json with config battery_model.gray_box.")

    log_temp_c: float | None = None
    k_r_log: float | None = None
    if log_temp_c_arg is not None:
        log_temp_c = _as_float(log_temp_c_arg, "--log-temp-c")
        if not (TEMP_MIN_C <= log_temp_c <= TEMP_MAX_C):
            raise ValueError(f"--log-temp-c ({log_temp_c}) must be within [{TEMP_MIN_C}, {TEMP_MAX_C}] C.")
        _, k_r_log, _ = get_thermal_factors(log_temp_c, None)

    if cell_dcir_arg is not None:
        dcir_val = _as_float(cell_dcir_arg, "--cell-dcir-mohm")
        if dcir_val <= 0.0:
            raise ValueError("--cell-dcir-mohm must be > 0.")
        if k_r_log is not None and log_temp_c is not None:
            dcir_25c = dcir_val / k_r_log
            note = (
                f"Using CLI measured cell DCIR ({_fmt_f(dcir_val, 3)} mOhm @ {_fmt_f(log_temp_c, 1)} C, "
                f"normalized to {_fmt_f(dcir_25c, 3)} mOhm @ 25 C via k_R={k_r_log:.3f})."
            )
            return dcir_25c, None, note, False
        note = (
            f"Using CLI measured cell DCIR override ({_fmt_f(dcir_val, 3)} mOhm); "
            "confirm it reflects the target cell temperature (nominal catalog DCIR is referenced to 25 C)."
        )
        return dcir_val, None, note, False

    raw_log = _load_json_input(from_log_arg)
    if not isinstance(raw_log, dict):
        raise ValueError("--from-log-json root must be a JSON object.")

    bat_block: Any = raw_log.get("battery")
    if bat_block is None and isinstance(raw_log.get("subsystems"), dict):
        bat_block = raw_log["subsystems"].get("battery")
    if not isinstance(bat_block, dict):
        raise ValueError("--from-log-json must contain a 'battery' or 'subsystems.battery' object from log_analyzer.py.")

    compat = bat_block.get("battery_opt_compat")
    if not isinstance(compat, dict):
        raise ValueError("--from-log-json battery block is missing 'battery_opt_compat' object.")

    src_field: str | None = None
    dcir_mohm: float | None = None
    if compat.get("dcir_mohm_25c") is not None:
        src_field = "dcir_mohm_25c"
        dcir_mohm = _as_float(compat["dcir_mohm_25c"], "battery_opt_compat.dcir_mohm_25c")
    elif compat.get("cell_dcir_est_mohm") is not None:
        src_field = "cell_dcir_est_mohm"
        dcir_mohm = _as_float(compat["cell_dcir_est_mohm"], "battery_opt_compat.cell_dcir_est_mohm")
    elif compat.get("cell_r_ohm") is not None:
        src_field = "cell_r_ohm"
        dcir_mohm = _as_float(compat["cell_r_ohm"], "battery_opt_compat.cell_r_ohm") * 1000.0

    if dcir_mohm is None:
        raise ValueError(
            "--from-log-json has no cell DCIR in battery_opt_compat "
            "(ensure log_analyzer.py ran with --cells-s and estimated pack_ir_ohm > 0)."
        )
    if not math.isfinite(dcir_mohm) or dcir_mohm <= 0.0:
        raise ValueError(f"--from-log-json {src_field} must be > 0, got {dcir_mohm!r}.")

    raw_s = compat.get("cells_s") if compat.get("cells_s") is not None else compat.get("cells_s_used")
    raw_p = compat.get("parallel_p") if compat.get("parallel_p") is not None else compat.get("cells_p_used")
    raw_pack_ir = compat.get("pack_ir_ohm")
    src_s = _as_pos_int(raw_s, "battery_opt_compat.cells_s") if raw_s is not None else None
    src_p = _as_pos_int(raw_p, "battery_opt_compat.parallel_p") if raw_p is not None else None
    src_pack_ir = _as_float(raw_pack_ir, "battery_opt_compat.pack_ir_ohm") if raw_pack_ir is not None else None

    interconnect_zeroed = False
    if getattr(args, "interconnect_mohm", None) is None and log_temp_c is None:
        cfg["pack"]["interconnect_mohm"] = 0.0
        interconnect_zeroed = True

    if k_r_log is not None and log_temp_c is not None:
        dcir_used = dcir_mohm / k_r_log
        dcir_is_effective = False
        note = (
            f"Using flight-log measured cell DCIR ({_fmt_f(dcir_mohm, 3)} mOhm @ {_fmt_f(log_temp_c, 1)} C, "
            f"normalized to {_fmt_f(dcir_used, 3)} mOhm @ 25 C via k_R={k_r_log:.3f})."
        )
    else:
        dcir_used = dcir_mohm
        dcir_is_effective = True
        ic_msg = " interconnect_mohm zeroed to avoid double counting pack_ir." if interconnect_zeroed else ""
        note = (
            f"Using flight-log measured effective cell DCIR ({_fmt_f(dcir_mohm, 3)} mOhm via battery_opt_compat.{src_field}); "
            f"thermal k_R NOT re-applied (pass --log-temp-c to normalize to 25 C).{ic_msg}"
        )

    meta = {
        "source_path": from_log_arg,
        "source_field": src_field,
        "source_cells_s": src_s,
        "source_parallel_p": src_p,
        "source_pack_ir_ohm": _r(src_pack_ir, 6) if src_pack_ir is not None else None,
        "dcir_mohm_measured": _r(dcir_mohm, 3),
        "dcir_mohm_used": _r(dcir_used, 3),
        "log_temp_c": _r(log_temp_c, 2) if log_temp_c is not None else None,
        "dcir_normalized_to_25c": k_r_log is not None,
        "interconnect_mohm_zeroed": interconnect_zeroed,
    }
    return dcir_used, meta, note, dcir_is_effective


def evaluate_candidate(
    cfg: dict[str, Any],
    cell: dict[str, Any],
    cells_s: int,
    parallel_p: int,
    gb_override: dict[str, Any] | None = None,
    dcir_note: str | None = None,
    dcir_is_effective: bool = False,
) -> dict[str, Any]:
    af = cfg["airframe"]
    pp = cfg["propulsion_power"]
    env = cfg["environment"]
    pack_cfg = cfg["pack"]
    bm = cfg["battery_model"]
    if cells_s > MAX_PACK_CELLS or parallel_p > MAX_PACK_CELLS:
        raise ValueError(f"Pack S/P cell counts must be <= {MAX_PACK_CELLS}.")

    alt_m = env["altitude_m"]
    temp_c = env.get("temp_c")
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho, temp_local_c, isa_deviation_c = _resolve_isa(alt_m, temp_c, temp_c_mode=temp_c_mode)
    k_c, k_r, thermal_source = get_thermal_factors(temp_local_c, bm["thermal_derating_override"])

    alpha = af["structural_mass_fraction"]
    m_empty_g = af["dry_mass_no_battery_g"] * (1.0 + af["dry_contingency_pct"] / 100.0) + af["payload_mass_g"]
    cells_total_mass_g = cells_s * parallel_p * cell["mass_g"]
    pack_mass_g = cells_total_mass_g * (1.0 + pack_cfg["pack_overhead_pct"] / 100.0)
    auw_g = (m_empty_g + pack_mass_g) / (1.0 - alpha)
    coupled_struct_g = alpha * auw_g
    auw_kg = auw_g / 1000.0
    chi = pack_mass_g / auw_g

    max_thrust_eval_g: float | None = None
    if af.get("max_thrust_total_sl_g") is not None:
        max_thrust_eval_g = af["max_thrust_total_sl_g"] * (rho / RHO_SL)
    elif af.get("max_thrust_total_g") is not None:
        max_thrust_eval_g = af["max_thrust_total_g"] * (rho / RHO_SL)
    twr: float | None = (max_thrust_eval_g / auw_g) if max_thrust_eval_g is not None else None

    p_prop_hover_w = _compute_prop_hover_power_w(auw_g, rho, pp)
    p_hover_load_w = p_prop_hover_w + af["avionics_power_w"]
    p_peak_load_w = pp["peak_power_factor"] * p_prop_hover_w + af["avionics_power_w"]

    gb_active = gb_override if gb_override is not None else (
        bm["gray_box"] if bm["gray_box"] is not None else cell.get("gray_box_coeffs")
    )
    model_mode = "gray_box_2109_04741" if gb_active is not None else "dcir_fixed"

    n_cells = cells_s * parallel_p
    p_cell_hover_w = p_hover_load_w / n_cells
    p_cell_peak_w = p_peak_load_w / n_cells

    r_cell_h_25c, clamped_h, gb_notes_h = _compute_cell_r_25c(cell, p_cell_hover_w, gb_active)
    r_cell_p_25c, clamped_p, gb_notes_p = _compute_cell_r_25c(cell, p_cell_peak_w, gb_active)

    r_cell_h_eff = r_cell_h_25c if dcir_is_effective else (r_cell_h_25c * k_r)
    r_cell_p_eff = r_cell_p_25c if dcir_is_effective else (r_cell_p_25c * k_r)
    interconnect_ohm = pack_cfg["interconnect_mohm"] / 1000.0
    r_pack_hover_ohm = (cells_s / parallel_p) * r_cell_h_eff + interconnect_ohm
    r_pack_peak_ohm = (cells_s / parallel_p) * r_cell_p_eff + interconnect_ohm

    v_full_v = cells_s * cell["v_full_v"]
    v_oc_nom_v = cells_s * cell["v_nom_v"]
    v_oc_low_v = cells_s * cell["v_low_v"]
    v_crit_pack_v = cells_s * cell["v_crit_v"]

    h_nom = _solve_bus_load(v_oc_nom_v, r_pack_hover_ohm, p_hover_load_w)
    h_low = _solve_bus_load(v_oc_low_v, r_pack_hover_ohm, p_hover_load_w)
    pk_nom = _solve_bus_load(v_oc_nom_v, r_pack_peak_ohm, p_peak_load_w)

    cap_cell_ah = cell["capacity_mah"] / 1000.0
    cap_pack_nom_mah = parallel_p * cell["capacity_mah"]
    cap_pack_nom_ah = parallel_p * cap_cell_ah
    cap_pack_eff_ah = cap_pack_nom_ah * k_c
    cap_pack_eff_mah = cap_pack_eff_ah * 1000.0

    dod = pack_cfg["dod"]
    dod_eff = dod * k_c
    usable_chem_wh = v_oc_nom_v * cap_pack_eff_ah * dod

    rejection_reasons: list[str] = []
    warnings: list[str] = []
    if dcir_note:
        warnings.append(dcir_note)

    if gb_active is not None:
        if clamped_h:
            warnings.append(
                f"Gray-box R0 clamped to r_min={gb_active['r_min_ohm']:.6f} ohm at hover ({p_cell_hover_w:.1f} W/cell)."
            )
        if clamped_p:
            warnings.append(
                f"Gray-box R0 clamped to r_min={gb_active['r_min_ohm']:.6f} ohm at peak ({p_cell_peak_w:.1f} W/cell)."
            )
        seen_gb: set[str] = set()
        for note in [*gb_notes_h, *gb_notes_p]:
            if note not in seen_gb:
                warnings.append(note)
                seen_gb.add(note)

    if temp_local_c < 0.0:
        warnings.append(
            f"Cold ambient ({_fmt_f(temp_local_c, 1)} C): thermal derating applied (k_C={k_c:.3f}, k_R={k_r:.3f})."
        )
    elif temp_local_c > 40.0:
        warnings.append(
            f"Hot ambient ({_fmt_f(temp_local_c, 1)} C): reduced thermal headroom to cell limit ({_fmt_f(cell['max_temp_c'], 1)} C)."
        )

    i_hover_nom_a: float | None = h_nom["i_a"]
    i_hover_cell_a: float | None = (i_hover_nom_a / parallel_p) if i_hover_nom_a is not None else None
    c_rate_hover: float | None = (i_hover_cell_a / cap_cell_ah) if i_hover_cell_a is not None else None
    v_sag_hover_nom_v: float | None = h_nom["v_sag_v"]
    v_load_hover_nom_v: float = h_nom["v_load_v"]
    v_load_hover_nom_cell_v: float = v_load_hover_nom_v / cells_s
    p_loss_hover_w: float | None = h_nom["p_loss_w"]

    i_hover_low_a: float | None = h_low["i_a"]
    v_sag_hover_low_v: float | None = h_low["v_sag_v"]
    v_load_hover_low_v: float = h_low["v_load_v"]
    v_load_hover_low_cell_v: float = v_load_hover_low_v / cells_s

    i_peak_nom_a: float | None = pk_nom["i_a"]
    i_peak_cell_a: float | None = (i_peak_nom_a / parallel_p) if i_peak_nom_a is not None else None
    c_rate_peak: float | None = (i_peak_cell_a / cap_cell_ah) if i_peak_cell_a is not None else None
    v_sag_peak_nom_v: float | None = pk_nom["v_sag_v"]
    v_load_peak_nom_v: float = pk_nom["v_load_v"]
    v_load_peak_nom_cell_v: float = v_load_peak_nom_v / cells_s
    p_loss_peak_w: float | None = pk_nom["p_loss_w"]

    p_loss_cell_hover_w: float | None = None
    est_temp_rise_c: float | None = None
    est_cell_temp_c: float | None = None

    if h_nom["collapsed"]:
        rejection_reasons.append(
            f"Hover (nominal OCV) voltage collapse: P_hover={p_hover_load_w:.1f} W exceeds "
            f"max transfer {h_nom['p_max_transfer_w']:.1f} W at R_pack={r_pack_hover_ohm:.4f} ohm."
        )
    else:
        assert i_hover_cell_a is not None and p_loss_hover_w is not None
        p_loss_cell_hover_w = (i_hover_cell_a ** 2) * r_cell_h_eff
        est_temp_rise_c = p_loss_cell_hover_w * pack_cfg["cell_r_th_c_per_w"]
        est_cell_temp_c = temp_local_c + est_temp_rise_c
        if v_load_hover_nom_cell_v < cell["v_crit_v"]:
            rejection_reasons.append(
                f"Hover (nominal SoC) sagged voltage {v_load_hover_nom_cell_v:.3f} V/cell < cutoff {cell['v_crit_v']:.2f} V/cell."
            )
        elif v_load_hover_nom_cell_v < cell["v_crit_v"] + 0.15:
            warnings.append(
                f"Low voltage margin at hover nominal SoC ({v_load_hover_nom_cell_v:.3f} V/cell vs {cell['v_crit_v']:.2f} V/cell cutoff)."
            )
        if i_hover_cell_a > cell["i_cont_max_a"]:
            rejection_reasons.append(
                f"Hover cell current {i_hover_cell_a:.2f} A exceeds continuous rating {cell['i_cont_max_a']:.2f} A."
            )
        if est_cell_temp_c > cell["max_temp_c"]:
            rejection_reasons.append(
                f"Estimated steady hover cell temp {est_cell_temp_c:.1f} C exceeds limit {cell['max_temp_c']:.1f} C "
                f"(P_loss_cell={p_loss_cell_hover_w:.2f} W)."
            )
        elif est_cell_temp_c > cell["max_temp_c"] - 15.0:
            warnings.append(
                f"Low thermal headroom: estimated hover cell temp {est_cell_temp_c:.1f} C (limit {cell['max_temp_c']:.1f} C)."
            )
        if not (math.isfinite(p_hover_load_w) and p_hover_load_w > 0.0):
            raise ValueError("Hover load power underflowed/overflowed.")
        if p_loss_hover_w / p_hover_load_w > 0.10:
            warnings.append(
                f"High internal I^2*R hover loss ({(p_loss_hover_w / p_hover_load_w) * 100.0:.1f}% of hover load)."
            )

    if h_low["collapsed"]:
        rejection_reasons.append(
            f"Hover (low SoC OCV) voltage collapse: P_hover={p_hover_load_w:.1f} W exceeds "
            f"max transfer {h_low['p_max_transfer_w']:.1f} W at R_pack={r_pack_hover_ohm:.4f} ohm."
        )
    else:
        assert i_hover_low_a is not None
        i_hover_low_cell_a = i_hover_low_a / parallel_p
        p_loss_cell_low_w = (i_hover_low_cell_a ** 2) * r_cell_h_eff
        est_cell_temp_low_c = temp_local_c + p_loss_cell_low_w * pack_cfg["cell_r_th_c_per_w"]
        if v_load_hover_low_cell_v < cell["v_crit_v"]:
            rejection_reasons.append(
                f"Hover (low SoC) sagged voltage {v_load_hover_low_cell_v:.3f} V/cell < cutoff {cell['v_crit_v']:.2f} V/cell."
            )
        elif v_load_hover_low_cell_v < cell["v_crit_v"] + 0.15:
            warnings.append(
                f"Low voltage margin at hover low SoC ({v_load_hover_low_cell_v:.3f} V/cell vs {cell['v_crit_v']:.2f} V/cell cutoff)."
            )
        if i_hover_low_cell_a > cell["i_cont_max_a"]:
            rejection_reasons.append(
                f"Hover (low SoC) cell current {i_hover_low_cell_a:.2f} A exceeds continuous rating {cell['i_cont_max_a']:.2f} A."
            )
        if est_cell_temp_low_c > cell["max_temp_c"]:
            rejection_reasons.append(
                f"Estimated hover (low SoC) cell temp {est_cell_temp_low_c:.1f} C exceeds limit {cell['max_temp_c']:.1f} C "
                f"(P_loss_cell={p_loss_cell_low_w:.2f} W)."
            )

    if pk_nom["collapsed"]:
        rejection_reasons.append(
            f"Peak (nominal OCV) voltage collapse: P_peak={p_peak_load_w:.1f} W exceeds "
            f"max transfer {pk_nom['p_max_transfer_w']:.1f} W at R_pack_peak={r_pack_peak_ohm:.4f} ohm."
        )
    else:
        assert i_peak_cell_a is not None
        if v_load_peak_nom_cell_v < cell["v_crit_v"]:
            rejection_reasons.append(
                f"Peak sagged voltage {v_load_peak_nom_cell_v:.3f} V/cell < cutoff {cell['v_crit_v']:.2f} V/cell."
            )
        elif v_load_peak_nom_cell_v < cell["v_crit_v"] + 0.15:
            warnings.append(
                f"Low voltage margin at peak load ({v_load_peak_nom_cell_v:.3f} V/cell vs {cell['v_crit_v']:.2f} V/cell cutoff)."
            )

        enforce_cont = pack_cfg["enforce_peak_cont_limit"]
        if enforce_cont:
            i_pk_lim = cell["i_cont_max_a"]
            lim_label = "continuous"
        elif cell.get("i_burst_max_a") is not None:
            i_pk_lim = float(cell["i_burst_max_a"])
            lim_label = "burst"
        else:
            i_pk_lim = cell["i_cont_max_a"]
            lim_label = "continuous"

        if i_peak_cell_a > i_pk_lim:
            rejection_reasons.append(
                f"Peak cell current {i_peak_cell_a:.2f} A exceeds {lim_label} rating {i_pk_lim:.2f} A."
            )
        if i_peak_cell_a / cell["i_cont_max_a"] > 0.80:
            warnings.append(
                f"Peak cell current is {(i_peak_cell_a / cell['i_cont_max_a']) * 100.0:.0f}% of continuous rating; "
                "high current transients accelerate LLI/LAM degradation (qualitative note, arXiv:2603.12791)."
            )

    if twr is not None and twr < af["min_twr"]:
        rejection_reasons.append(f"TWR {twr:.2f}:1 is below required min_twr {af['min_twr']:.2f}:1.")
    if af["max_auw_g"] is not None and auw_g > af["max_auw_g"]:
        rejection_reasons.append(f"AUW {auw_g:.1f} g exceeds max_auw_g {af['max_auw_g']:.1f} g.")
    if af["max_battery_mass_g"] is not None and pack_mass_g > af["max_battery_mass_g"]:
        rejection_reasons.append(
            f"Pack mass {pack_mass_g:.1f} g exceeds max_battery_mass_g {af['max_battery_mass_g']:.1f} g."
        )
    if af["v_bus_max_v"] is not None and v_full_v > af["v_bus_max_v"]:
        rejection_reasons.append(
            f"Full-charge voltage {v_full_v:.2f} V exceeds v_bus_max_v {af['v_bus_max_v']:.2f} V."
        )
    if af["v_bus_min_v"] is not None:
        if v_oc_nom_v < af["v_bus_min_v"]:
            rejection_reasons.append(
                f"Nominal pack voltage {v_oc_nom_v:.2f} V is below v_bus_min_v {af['v_bus_min_v']:.2f} V."
            )
        elif not h_nom["collapsed"] and v_load_hover_nom_v < af["v_bus_min_v"]:
            rejection_reasons.append(
                f"Hover (nominal SoC) sagged voltage {v_load_hover_nom_v:.2f} V is below v_bus_min_v {af['v_bus_min_v']:.2f} V."
            )
        elif not h_low["collapsed"] and v_load_hover_low_v < af["v_bus_min_v"]:
            rejection_reasons.append(
                f"Hover (low SoC) sagged voltage {v_load_hover_low_v:.2f} V is below v_bus_min_v {af['v_bus_min_v']:.2f} V."
            )

    if not h_nom["collapsed"]:
        delivered_wh = v_load_hover_nom_v * cap_pack_eff_ah * dod
        pack_eff_hover_pct = (v_load_hover_nom_v / v_oc_nom_v) * 100.0
        hover_time_min = (delivered_wh / p_hover_load_w) * 60.0
        mixed_mission_time_min = hover_time_min * af["mission_factor"]
    else:
        delivered_wh = 0.0
        pack_eff_hover_pct = 0.0
        hover_time_min = 0.0
        mixed_mission_time_min = 0.0

    feasible = len(rejection_reasons) == 0
    verdict = "INFEASIBLE" if not feasible else ("CAUTION" if warnings else "PASS")

    if not (math.isfinite(cap_cell_ah) and cap_cell_ah > 0.0):
        raise ValueError("Cell capacity_mah underflowed cap_cell_ah to zero.")
    c_rating_cont = cell["i_cont_max_a"] / cap_cell_ah
    c_rating_burst = (
        (float(cell["i_burst_max_a"]) / cap_cell_ah)
        if (cell.get("i_burst_max_a") is not None and float(cell["i_burst_max_a"]) >= cell["i_cont_max_a"])
        else c_rating_cont
    )
    if abs(k_c - 1.0) < 1e-9:
        thermal_dod_note = (
            f"dod equals nominal dod ({dod:.4f}) because k_C(T)=1.000 at reference temperature {_fmt_f(temp_local_c, 1)} C."
        )
    else:
        thermal_dod_note = (
            f"dod ({dod_eff:.4f}) is thermally scaled by k_C(T)={k_c:.4f} (nominal dod={dod:.4f}); "
            "capacity_mah remains nominal pack capacity so continuous current rating (cap_ah * c_rating_cont) is preserved."
        )

    def _opt_r(v: float | None, digits: int = 4) -> float | None:
        return None if v is None else _r(v, digits)

    return {
        "pack_id": f"{cell['id']}_{cells_s}s{parallel_p}p",
        "cell_id": cell["id"],
        "cell_name": cell["name"],
        "format": cell["format"],
        "chemistry": cell["chemistry"],
        "cells_s": cells_s,
        "parallel_p": parallel_p,
        "data_status": cell["data_status"],
        "provenance": cell["provenance"],
        "cell_source": cell["source"],
        "model_mode": model_mode,
        "cell_mass_g": _r(cell["mass_g"], 2),
        "cells_total_mass_g": _r(cells_total_mass_g, 2),
        "pack_mass_g": _r(pack_mass_g, 2),
        "coupled_structural_mass_g": _r(coupled_struct_g, 2),
        "auw_g": _r(auw_g, 2),
        "auw_kg": _r(auw_kg, 4),
        "battery_mass_fraction_chi": _r(chi, 6),
        "twr": _opt_r(twr, 3),
        "v_full_v": _r(v_full_v, 3),
        "v_oc_nom_v": _r(v_oc_nom_v, 3),
        "v_oc_low_v": _r(v_oc_low_v, 3),
        "v_crit_pack_v": _r(v_crit_pack_v, 3),
        "capacity_nom_mah": _r(cap_pack_nom_mah, 1),
        "capacity_eff_mah": _r(cap_pack_eff_mah, 1),
        "r_cell_25c_ohm": _r(r_cell_h_25c, 6),
        "r_cell_eff_ohm": _r(r_cell_h_eff, 6),
        "r_cell_hover_25c_ohm": _r(r_cell_h_25c, 6),
        "r_cell_hover_eff_ohm": _r(r_cell_h_eff, 6),
        "r_cell_peak_25c_ohm": _r(r_cell_p_25c, 6),
        "r_cell_peak_eff_ohm": _r(r_cell_p_eff, 6),
        "r_pack_ohm": _r(r_pack_hover_ohm, 6),
        "r_pack_hover_ohm": _r(r_pack_hover_ohm, 6),
        "r_pack_peak_ohm": _r(r_pack_peak_ohm, 6),
        "gray_box_clamped_hover": clamped_h,
        "gray_box_clamped_peak": clamped_p,
        "gray_box_clamped_to_r_min": clamped_h or clamped_p,
        "p_hover_load_w": _r(p_hover_load_w, 3),
        "p_cell_hover_w": _r(p_cell_hover_w, 3),
        "i_hover_nom_a": _opt_r(i_hover_nom_a, 4),
        "i_hover_cell_a": _opt_r(i_hover_cell_a, 4),
        "c_rate_hover": _opt_r(c_rate_hover, 3),
        "v_sag_hover_nom_v": _opt_r(v_sag_hover_nom_v, 4),
        "v_load_hover_nom_v": _r(v_load_hover_nom_v, 4),
        "v_load_hover_nom_per_cell_v": _r(v_load_hover_nom_cell_v, 4),
        "p_loss_hover_w": _opt_r(p_loss_hover_w, 4),
        "p_loss_cell_hover_w": _opt_r(p_loss_cell_hover_w, 4),
        "i_hover_low_a": _opt_r(i_hover_low_a, 4),
        "v_sag_hover_low_v": _opt_r(v_sag_hover_low_v, 4),
        "v_load_hover_low_v": _r(v_load_hover_low_v, 4),
        "v_load_hover_low_per_cell_v": _r(v_load_hover_low_cell_v, 4),
        "p_peak_load_w": _r(p_peak_load_w, 3),
        "p_cell_peak_w": _r(p_cell_peak_w, 3),
        "i_peak_nom_a": _opt_r(i_peak_nom_a, 4),
        "i_peak_cell_a": _opt_r(i_peak_cell_a, 4),
        "c_rate_peak": _opt_r(c_rate_peak, 3),
        "v_sag_peak_nom_v": _opt_r(v_sag_peak_nom_v, 4),
        "v_load_peak_nom_v": _r(v_load_peak_nom_v, 4),
        "v_load_peak_nom_per_cell_v": _r(v_load_peak_nom_cell_v, 4),
        "p_loss_peak_w": _opt_r(p_loss_peak_w, 4),
        "est_cell_temp_rise_c": _opt_r(est_temp_rise_c, 2),
        "est_cell_temp_c": _opt_r(est_cell_temp_c, 2),
        "cell_max_temp_c": _r(cell["max_temp_c"], 1),
        "thermal_model_note": (
            f"Thermal factors ({thermal_source}): k_C={k_c:.4f}, k_R={k_r:.4f} at T_amb={_fmt_f(temp_local_c, 1)} C; "
            f"steady-state cell rise uses R_th={pack_cfg['cell_r_th_c_per_w']:.1f} C/W."
        ),
        "usable_chem_wh": _r(usable_chem_wh, 3),
        "delivered_wh": _r(delivered_wh, 3),
        "pack_efficiency_hover_pct": _r(pack_eff_hover_pct, 2),
        "hover_time_min": _r(hover_time_min, 3),
        "mixed_mission_time_min": _r(mixed_mission_time_min, 3),
        "feasible": feasible,
        "verdict": verdict,
        "rejection_reasons": rejection_reasons,
        "warnings": warnings,
        "compat_battery_blocks": {
            "battery_mass_g": _r(pack_mass_g, 2),
            "thermal_dod_note": thermal_dod_note,
            "uav_physics_sim": {
                "chemistry": cell["chemistry"],
                "cells_s": cells_s,
                "capacity_mah": _r(cap_pack_nom_mah, 1),
                "pack_ir_ohm": _r(r_pack_hover_ohm, 6),
                "c_rating_cont": _r(c_rating_cont, 3),
                "c_rating_burst": _r(c_rating_burst, 3),
                "dod": _r(dod_eff, 6),
            },
            "powertrain_calc": {
                "chemistry": cell["chemistry"],
                "cells_s": cells_s,
                "capacity_mah": _r(cap_pack_nom_mah, 1),
                "pack_ir_ohm": _r(r_pack_hover_ohm, 6),
                "c_rating_cont": _r(c_rating_cont, 3),
                "c_rating_burst": _r(c_rating_burst, 3),
                "dod": _r(dod_eff, 6),
            },
            "fixed_wing_vtol": {
                "cells_s": cells_s,
                "v_nom_per_cell_v": _r(cell["v_nom_v"], 4),
                "capacity_mah": _r(cap_pack_nom_mah, 1),
                "dod": _r(dod_eff, 6),
                "c_rating_cont": _r(c_rating_cont, 3),
            },
        },
    }


def _mass_fraction_summary(cfg: dict[str, Any]) -> dict[str, Any]:
    af = cfg["airframe"]
    alpha = af["structural_mass_fraction"]
    m_empty_g = af["dry_mass_no_battery_g"] * (1.0 + af["dry_contingency_pct"] / 100.0) + af["payload_mass_g"]
    return {
        "structural_mass_fraction_alpha": _r(alpha, 4),
        "chi_analytic_opt": _r((2.0 / 3.0) * (1.0 - alpha), 6),
        "chi_knee_50pct_elasticity": _r((1.0 / 3.0) * (1.0 - alpha), 6),
        "fixed_non_battery_mass_g": _r(m_empty_g, 2),
    }


def _rank_key(cand: dict[str, Any], objective: str) -> tuple[Any, ...]:
    if objective == "endurance":
        return (-cand["hover_time_min"], cand["pack_mass_g"], cand["r_pack_hover_ohm"], cand["pack_id"])
    if objective == "min_mass":
        return (cand["pack_mass_g"], -cand["hover_time_min"], cand["r_pack_hover_ohm"], cand["pack_id"])
    if objective == "min_sag":
        sag = cand["v_sag_hover_nom_v"] if cand["v_sag_hover_nom_v"] is not None else 1e9
        return (sag, -cand["hover_time_min"], cand["pack_mass_g"], cand["pack_id"])
    if objective == "specific_endurance":
        spec = cand["hover_time_min"] / max(cand["pack_mass_g"], 1e-6)
        return (-spec, -cand["hover_time_min"], cand["pack_mass_g"], cand["pack_id"])
    raise ValueError(f"Unsupported objective '{objective}'.")


def run_sweep(
    cfg: dict[str, Any],
    cells: list[dict[str, Any]],
    objective: str = "endurance",
    gb_override: dict[str, Any] | None = None,
    imported_meta: dict[str, Any] | None = None,
    imported_log_meta: dict[str, Any] | None = None,
    dcir_note: str | None = None,
    dcir_is_effective: bool = False,
) -> dict[str, Any]:
    env = cfg["environment"]
    pack_cfg = cfg["pack"]
    total_candidates = len(cells) * len(pack_cfg["s_values"]) * len(pack_cfg["p_values"])
    if total_candidates > MAX_SWEEP_CANDIDATES:
        raise ValueError(
            f"Sweep exceeds maximum allowed total candidates ({total_candidates} > {MAX_SWEEP_CANDIDATES})."
        )
    temp_c = env.get("temp_c")
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho, temp_local_c, isa_deviation_c = _resolve_isa(env["altitude_m"], temp_c, temp_c_mode=temp_c_mode)
    k_c, k_r, thermal_source = get_thermal_factors(temp_local_c, cfg["battery_model"]["thermal_derating_override"])

    feasible: list[dict[str, Any]] = []
    rejected: list[dict[str, Any]] = []
    modes: set[str] = set()
    for cell in cells:
        for s in pack_cfg["s_values"]:
            for p in pack_cfg["p_values"]:
                cand = evaluate_candidate(
                    cfg, cell, s, p, gb_override=gb_override, dcir_note=dcir_note, dcir_is_effective=dcir_is_effective
                )
                modes.add(cand["model_mode"])
                if cand["feasible"]:
                    feasible.append(cand)
                else:
                    rejected.append(cand)

    feasible.sort(key=lambda c: _rank_key(c, objective))
    rejected.sort(key=lambda c: (c["cell_id"], c["cells_s"], c["parallel_p"]))
    best = feasible[0] if feasible else None

    model_mode = next(iter(modes)) if len(modes) == 1 else "mixed"
    out: dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "name": cfg["name"],
        "model_mode": model_mode,
        "environment": {
            "altitude_m": _r(env["altitude_m"], 2),
            "temp_c": _r(temp_c, 2) if temp_c is not None else None,
            "temp_local_c": _r(temp_local_c, 2),
            "isa_deviation_c": _r(isa_deviation_c, 2),
            "temp_c_convention": temp_c_mode,
            "rho_kg_m3": _r(rho, 4),
            "thermal_capacity_factor": _r(k_c, 4),
            "thermal_dcir_multiplier": _r(k_r, 4),
            "thermal_source": thermal_source,
        },
        "mass_fraction_analysis": _mass_fraction_summary(cfg),
        "summary": {
            "evaluated_count": len(feasible) + len(rejected),
            "feasible_count": len(feasible),
            "rejected_count": len(rejected),
            "objective": objective,
            "best_pack_id": best["pack_id"] if best is not None else None,
        },
        "best_pack": best,
        "feasible_candidates": feasible,
        "rejected_candidates": rejected,
    }
    if imported_meta is not None:
        out["imported_uav_sim"] = imported_meta
    if imported_log_meta is not None:
        out["imported_flight_log"] = imported_log_meta
    return out


def run_evaluate(
    cfg: dict[str, Any],
    cell: dict[str, Any],
    cells_s: int,
    parallel_p: int,
    gb_override: dict[str, Any] | None = None,
    imported_meta: dict[str, Any] | None = None,
    imported_log_meta: dict[str, Any] | None = None,
    dcir_note: str | None = None,
    dcir_is_effective: bool = False,
) -> dict[str, Any]:
    env = cfg["environment"]
    temp_c = env.get("temp_c")
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho, temp_local_c, isa_deviation_c = _resolve_isa(env["altitude_m"], temp_c, temp_c_mode=temp_c_mode)
    k_c, k_r, thermal_source = get_thermal_factors(temp_local_c, cfg["battery_model"]["thermal_derating_override"])
    cand = evaluate_candidate(
        cfg, cell, cells_s, parallel_p, gb_override=gb_override, dcir_note=dcir_note, dcir_is_effective=dcir_is_effective
    )
    out: dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "name": cfg["name"],
        "model_mode": cand["model_mode"],
        "environment": {
            "altitude_m": _r(env["altitude_m"], 2),
            "temp_c": _r(temp_c, 2) if temp_c is not None else None,
            "temp_local_c": _r(temp_local_c, 2),
            "isa_deviation_c": _r(isa_deviation_c, 2),
            "temp_c_convention": temp_c_mode,
            "rho_kg_m3": _r(rho, 4),
            "thermal_capacity_factor": _r(k_c, 4),
            "thermal_dcir_multiplier": _r(k_r, 4),
            "thermal_source": thermal_source,
        },
        "mass_fraction_analysis": _mass_fraction_summary(cfg),
        "candidate": cand,
    }
    if imported_meta is not None:
        out["imported_uav_sim"] = imported_meta
    if imported_log_meta is not None:
        out["imported_flight_log"] = imported_log_meta
    return out


def run_mass_tradeoff(
    cfg: dict[str, Any],
    cell: dict[str, Any],
    chi_min: float,
    chi_max: float,
    steps: int,
    ideal_no_sag: bool = False,
) -> dict[str, Any]:
    af = cfg["airframe"]
    pp = cfg["propulsion_power"]
    env = cfg["environment"]
    pack_cfg = cfg["pack"]
    alpha = af["structural_mass_fraction"]
    if not (0.0 <= alpha < MAX_ALPHA):
        raise ValueError(f"structural_mass_fraction must be in [0, {MAX_ALPHA}).")
    max_chi = 1.0 - alpha
    if not (0.0 < chi_min < chi_max < max_chi):
        raise ValueError(
            f"chi range must satisfy 0 < chi_min ({chi_min}) < chi_max ({chi_max}) < 1 - alpha ({max_chi:.4f})."
        )
    if not _is_int(steps) or steps < 3 or steps > MAX_TRADEOFF_STEPS:
        raise ValueError(f"--steps must be an integer in [3, {MAX_TRADEOFF_STEPS}].")

    m_empty_g = af["dry_mass_no_battery_g"] * (1.0 + af["dry_contingency_pct"] / 100.0) + af["payload_mass_g"]
    if m_empty_g <= 0.0:
        raise ValueError("Fixed non-battery mass (dry + contingency + payload) must be > 0 for mass-tradeoff.")

    temp_c = env.get("temp_c")
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho, temp_local_c, isa_deviation_c = _resolve_isa(env["altitude_m"], temp_c, temp_c_mode=temp_c_mode)
    k_c, k_r, thermal_source = get_thermal_factors(temp_local_c, cfg["battery_model"]["thermal_derating_override"])

    overhead_factor = 1.0 + pack_cfg["pack_overhead_pct"] / 100.0
    m_cell_eff_kg = (cell["mass_g"] / 1000.0) * overhead_factor
    cap_cell_ah = cell["capacity_mah"] / 1000.0
    dod = pack_cfg["dod"]
    e_spec_eff_wh_per_kg = (cell["v_nom_v"] * cap_cell_ah * k_c * dod) / m_cell_eff_kg
    r_cell_eff_ohm = 0.0 if ideal_no_sag else (cell["dcir_mohm_25c"] / 1000.0) * k_r

    def eval_chi(chi: float) -> dict[str, Any]:
        auw_g = m_empty_g / (1.0 - alpha - chi)
        pack_mass_g = chi * auw_g
        struct_mass_g = alpha * auw_g
        p_prop_w = _compute_prop_hover_power_w(auw_g, rho, pp)
        p_total_w = p_prop_w + af["avionics_power_w"]
        usable_wh = e_spec_eff_wh_per_kg * (pack_mass_g / 1000.0)
        t_ideal_min = (usable_wh / p_total_w) * 60.0

        n_cells_eq = (pack_mass_g / 1000.0) / m_cell_eff_kg
        p_cell_w = p_total_w / n_cells_eq
        sol = _solve_bus_load(cell["v_nom_v"], r_cell_eff_ohm, p_cell_w)
        if sol["collapsed"]:
            t_min = 0.0
            v_cell_load = 0.0
        else:
            v_cell_load = sol["v_load_v"]
            t_min = t_ideal_min * (v_cell_load / cell["v_nom_v"])
        eps_analytic = 1.0 - 1.5 * (chi / (1.0 - alpha))
        return {
            "chi": _r(chi, 6),
            "auw_g": _r(auw_g, 2),
            "pack_mass_g": _r(pack_mass_g, 2),
            "coupled_structural_mass_g": _r(struct_mass_g, 2),
            "n_cells_equiv": _r(n_cells_eq, 3),
            "p_hover_total_w": _r(p_total_w, 3),
            "usable_wh": _r(usable_wh, 3),
            "v_cell_load_v": _r(v_cell_load, 4),
            "hover_time_ideal_min": _r(t_ideal_min, 4),
            "hover_time_min": _r(t_min, 4),
            "analytic_elasticity_ideal": _r(eps_analytic, 6),
            "numerical_elasticity": None,
        }

    step_dx = (chi_max - chi_min) / float(steps - 1)
    rows = [eval_chi(chi_min + i * step_dx) for i in range(steps)]

    # Central-difference numerical elasticity d(ln t) / d(ln m_bat)
    for i in range(1, len(rows) - 1):
        t0, t2 = rows[i - 1]["hover_time_min"], rows[i + 1]["hover_time_min"]
        m0, m2 = rows[i - 1]["pack_mass_g"], rows[i + 1]["pack_mass_g"]
        if t0 > 0.0 and t2 > 0.0 and m0 > 0.0 and m2 > 0.0 and m2 != m0:
            rows[i]["numerical_elasticity"] = _r(
                (math.log(t2) - math.log(t0)) / (math.log(m2) - math.log(m0)),
                6,
            )

    best_row = max(rows, key=lambda r: r["hover_time_min"])
    chi_analytic = (2.0 / 3.0) * (1.0 - alpha)
    chi_knee = (1.0 / 3.0) * (1.0 - alpha)

    sens: dict[str, Any] = {}
    for label, delta in (("minus_10pct", -0.10), ("at_analytic_opt", 0.0), ("plus_10pct", 0.10)):
        c_val = chi_analytic + delta
        if 0.0 < c_val < max_chi:
            sens[label] = eval_chi(c_val)

    return {
        "schema_version": SCHEMA_VERSION,
        "name": cfg["name"],
        "cell_id": cell["id"],
        "cell_name": cell["name"],
        "provenance": cell["provenance"],
        "ideal_no_sag": ideal_no_sag,
        "environment": {
            "altitude_m": _r(env["altitude_m"], 2),
            "temp_c": _r(temp_c, 2) if temp_c is not None else None,
            "temp_local_c": _r(temp_local_c, 2),
            "isa_deviation_c": _r(isa_deviation_c, 2),
            "temp_c_convention": temp_c_mode,
            "rho_kg_m3": _r(rho, 4),
            "thermal_capacity_factor": _r(k_c, 4),
            "thermal_dcir_multiplier": _r(k_r, 4),
            "thermal_source": thermal_source,
        },
        "mass_fraction_analysis": {
            "structural_mass_fraction_alpha": _r(alpha, 4),
            "chi_analytic_opt": _r(chi_analytic, 6),
            "chi_knee_50pct_elasticity": _r(chi_knee, 6),
            "fixed_non_battery_mass_g": _r(m_empty_g, 2),
            "specific_energy_eff_wh_per_kg": _r(e_spec_eff_wh_per_kg, 2),
        },
        "numerical_optimum": {
            "chi": best_row["chi"],
            "hover_time_min": best_row["hover_time_min"],
            "pack_mass_g": best_row["pack_mass_g"],
            "auw_g": best_row["auw_g"],
        },
        "sensitivity_around_opt": sens,
        "rows": rows,
    }


def _fmt_f(val: float, digits: int = 2) -> str:
    v = 0.0 if val == 0.0 else val
    text = f"{v:.{digits}f}"
    if float(text) == 0.0 and text.startswith("-"):
        return text[1:]
    return text


def _fmt_num(val: float | None, digits: int = 2, suffix: str = "") -> str:
    if val is None:
        return "N/A"
    return f"{_fmt_f(val, digits)}{suffix}"


def _format_catalog_text(cells: list[dict[str, Any]]) -> str:
    lines = ["=== Battery Cell Catalog (nominal reference data) ==="]
    for c in cells:
        burst_str = f" / {c['i_burst_max_a']:.0f} A temp-lim" if c["i_burst_max_a"] is not None else ""
        lines.append(
            f"- {c['id']:12s} | {c['name']} ({c['format']}, {c['chemistry'].upper()}) | "
            f"{c['capacity_mah']:.0f} mAh | {c['mass_g']:.1f} g | "
            f"I_cont={c['i_cont_max_a']:.0f} A{burst_str} | DCIR={c['dcir_mohm_25c']:.1f} mOhm | "
            f"T_max={c['max_temp_c']:.0f} C | {c['provenance']}"
        )
    return "\n".join(lines)


def _format_candidate_lines(c: dict[str, Any]) -> list[str]:
    mode_lbl = "Gray-Box (arXiv:2109.04741)" if c["model_mode"] == "gray_box_2109_04741" else "DCIR Fixed"
    twr_str = _fmt_num(c["twr"], 2, ":1") if c["twr"] is not None else "N/A"
    lines = [
        f"Pack: {c['pack_id']} ({c['cell_name']}, {c['cells_s']}S{c['parallel_p']}P, {c['chemistry'].upper()}) | Mode: {mode_lbl}",
        f"Verdict: {c['verdict']} | Provenance: {c['provenance']}",
        f"Mass     : Pack={c['pack_mass_g']:.1f} g | AUW={c['auw_g']:.1f} g | chi={c['battery_mass_fraction_chi']*100:.1f}% | TWR={twr_str}",
        f"Voltage  : V_nom={c['v_oc_nom_v']:.2f} V | Hover Load={c['v_load_hover_nom_v']:.2f} V ({c['v_load_hover_nom_per_cell_v']:.3f} V/cell) | "
        f"Sag={_fmt_num(c['v_sag_hover_nom_v'], 3, ' V')} | Peak Load={c['v_load_peak_nom_v']:.2f} V",
        f"Resist.  : R_pack_hover={c['r_pack_hover_ohm']*1000:.2f} mOhm | R_pack_peak={c['r_pack_peak_ohm']*1000:.2f} mOhm",
        f"Current  : Hover={_fmt_num(c['i_hover_nom_a'], 2, ' A')} ({_fmt_num(c['i_hover_cell_a'], 2, ' A/cell')}) | "
        f"Peak={_fmt_num(c['i_peak_nom_a'], 2, ' A')} ({_fmt_num(c['i_peak_cell_a'], 2, ' A/cell')}) | "
        f"P_loss_hover={_fmt_num(c['p_loss_hover_w'], 2, ' W')}",
        f"Thermal  : Est. cell temp={_fmt_num(c['est_cell_temp_c'], 1, ' C')} (limit {c['cell_max_temp_c']:.1f} C)",
        f"Endurance: Hover={c['hover_time_min']:.2f} min | Mixed={c['mixed_mission_time_min']:.2f} min | "
        f"Delivered={c['delivered_wh']:.2f} Wh ({c['pack_efficiency_hover_pct']:.1f}%)",
    ]
    if c["rejection_reasons"]:
        lines.append("Rejections:")
        for r in c["rejection_reasons"]:
            lines.append(f"  - {r}")
    if c["warnings"]:
        lines.append("Warnings:")
        for w in c["warnings"]:
            lines.append(f"  - {w}")
    return lines


def _format_sweep_text(res: dict[str, Any]) -> str:
    env = res["environment"]
    s = res["summary"]
    mf = res["mass_fraction_analysis"]
    mode_lbl = "Gray-Box (arXiv:2109.04741)" if res["model_mode"] == "gray_box_2109_04741" else (
        "DCIR Fixed" if res["model_mode"] == "dcir_fixed" else "Mixed"
    )
    lines = [
        f"=== Battery Pack S x P Sweep: {res['name']} ===",
        f"Mode: {mode_lbl} | Objective: {s['objective']} | OAT: {_fmt_f(env['temp_local_c'], 1)} C (k_C={env['thermal_capacity_factor']:.3f}, k_R={env['thermal_dcir_multiplier']:.3f}) | rho={env['rho_kg_m3']:.4f} kg/m3",
        f"Evaluated: {s['evaluated_count']} | Feasible: {s['feasible_count']} | Rejected: {s['rejected_count']} | "
        f"chi*_analytic(alpha={mf['structural_mass_fraction_alpha']:.2f})={mf['chi_analytic_opt']*100:.1f}% | knee={mf['chi_knee_50pct_elasticity']*100:.1f}%",
        "",
    ]
    if res["best_pack"] is not None:
        lines.append("--- Best Pack ---")
        lines.extend(_format_candidate_lines(res["best_pack"]))
    else:
        lines.append("No feasible pack found under the active constraints.")
    return "\n".join(lines)


def _format_evaluate_text(res: dict[str, Any]) -> str:
    env = res["environment"]
    lines = [
        f"=== Battery Pack Evaluation: {res['name']} ===",
        f"OAT: {_fmt_f(env['temp_local_c'], 1)} C (k_C={env['thermal_capacity_factor']:.3f}, k_R={env['thermal_dcir_multiplier']:.3f}) | rho={env['rho_kg_m3']:.4f} kg/m3",
        "",
    ]
    lines.extend(_format_candidate_lines(res["candidate"]))
    return "\n".join(lines)


def _format_tradeoff_text(res: dict[str, Any]) -> str:
    mf = res["mass_fraction_analysis"]
    opt = res["numerical_optimum"]
    env = res["environment"]
    lines = [
        f"=== Mass Fraction Tradeoff: {res['name']} ({res['cell_name']}) ===",
        f"OAT: {_fmt_f(env['temp_local_c'], 1)} C (k_C={env['thermal_capacity_factor']:.3f}, k_R={env['thermal_dcir_multiplier']:.3f}) | "
        f"alpha={mf['structural_mass_fraction_alpha']:.2f} | ideal_no_sag={res['ideal_no_sag']}",
        f"Analytic opt chi* = {mf['chi_analytic_opt']*100:.2f}% | 50%-elasticity knee = {mf['chi_knee_50pct_elasticity']*100:.2f}%",
        f"Numerical opt     = chi {opt['chi']*100:.2f}% | t_hover = {opt['hover_time_min']:.2f} min | "
        f"pack = {opt['pack_mass_g']:.1f} g | AUW = {opt['auw_g']:.1f} g",
    ]
    return "\n".join(lines)


def _add_gray_box_cli_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--gb-b0", type=float, default=None, help="Gray-box b0 (ohm) [arXiv:2109.04741].")
    p.add_argument("--gb-b1", type=float, default=None, help="Gray-box b1 (ohm/W) [arXiv:2109.04741].")
    p.add_argument("--gb-b2", type=float, default=None, help="Gray-box b2 (ohm/Ah) [arXiv:2109.04741].")
    p.add_argument("--gb-r-min", type=float, default=None, help="Gray-box floor R_min (ohm) > 0.")


def _add_measured_dcir_cli_args(p: argparse.ArgumentParser) -> None:
    p.add_argument(
        "--cell-dcir-mohm",
        type=float,
        default=None,
        help="Override cell DCIR (mOhm, > 0) in dcir_fixed mode (e.g. from bench or flight log).",
    )
    p.add_argument(
        "--from-log-json",
        default=None,
        help="Path to log_analyzer.py analyze|battery --json output (or '-') to import measured cell DCIR.",
    )
    p.add_argument(
        "--log-temp-c",
        type=float,
        default=None,
        help="Optional flight ambient temperature (C) during the log used to normalize measured DCIR to 25 C.",
    )


def _add_common_source_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--config", help="Path to battery_opt JSON config, or '-' for stdin.")
    p.add_argument("--uav-sim-config", help="Path to uav_physics_sim JSON config, or '-' for stdin.")
    p.add_argument("--battery-component-name", help="Exact component name of the battery to exclude from --uav-sim-config.")
    p.add_argument("--cell-json", help="Path to custom cell JSON file (object or list).")
    p.add_argument(
        "--temp-c",
        type=float,
        default=None,
        help="Local outside air temperature (OAT, C); omit/null for standard ISA (15 - 6.5 C/km).",
    )
    p.add_argument("--dod", type=float, default=None, help="Nominal Depth of Discharge override in (0, 1].")
    p.add_argument("--structural-mass-fraction", type=float, default=None, help="Coupled structural mass fraction alpha in [0, 0.9).")
    p.add_argument("--json", action="store_true", help="Output deterministic JSON (allow_nan=False).")


def _build_base_cfg_from_args(args: argparse.Namespace) -> tuple[dict[str, Any], dict[str, Any] | None]:
    if args.config and args.uav_sim_config:
        raise ValueError("Provide either --config or --uav-sim-config, not both.")
    imported_meta: dict[str, Any] | None = None
    if args.uav_sim_config:
        raw_cfg, imported_meta = _import_uav_sim_config(
            args.uav_sim_config,
            battery_component_name=args.battery_component_name,
        )
    elif args.config:
        raw_cfg = _load_json_input(args.config)
    else:
        raw_cfg = _deep_copy_json(EXAMPLE_CONFIG)

    cfg = _validate_base_config(raw_cfg)
    if args.temp_c is not None:
        cfg["environment"]["temp_c"] = _as_float(args.temp_c, "--temp-c")
        if not (TEMP_MIN_C <= cfg["environment"]["temp_c"] <= TEMP_MAX_C):
            raise ValueError(f"--temp-c ({cfg['environment']['temp_c']}) must be within [{TEMP_MIN_C}, {TEMP_MAX_C}] C.")
    if args.dod is not None:
        dod = _as_float(args.dod, "--dod")
        if not (0.0 < dod <= 1.0):
            raise ValueError("--dod must be in (0, 1].")
        cfg["pack"]["dod"] = dod
    if args.structural_mass_fraction is not None:
        alpha = _as_float(args.structural_mass_fraction, "--structural-mass-fraction")
        if not (0.0 <= alpha < MAX_ALPHA):
            raise ValueError(f"--structural-mass-fraction must be in [0, {MAX_ALPHA}).")
        cfg["airframe"]["structural_mass_fraction"] = alpha
    return cfg, imported_meta


def _apply_mass_power_overrides(cfg: dict[str, Any], args: argparse.Namespace) -> None:
    if getattr(args, "dry_mass_g", None) is not None:
        val = _as_float(args.dry_mass_g, "--dry-mass-g")
        if val < 0.0:
            raise ValueError("--dry-mass-g must be >= 0.")
        cfg["airframe"]["dry_mass_no_battery_g"] = val
    if getattr(args, "payload_mass_g", None) is not None:
        val = _as_float(args.payload_mass_g, "--payload-mass-g")
        if val < 0.0:
            raise ValueError("--payload-mass-g must be >= 0.")
        cfg["airframe"]["payload_mass_g"] = val
    if getattr(args, "avionics_power_w", None) is not None:
        val = _as_float(args.avionics_power_w, "--avionics-power-w")
        if val < 0.0:
            raise ValueError("--avionics-power-w must be >= 0.")
        cfg["airframe"]["avionics_power_w"] = val
    if getattr(args, "hover_power_ref_w", None) is not None:
        val = _as_float(args.hover_power_ref_w, "--hover-power-ref-w")
        if val <= 0.0:
            raise ValueError("--hover-power-ref-w must be > 0.")
        if cfg["propulsion_power"]["mode"] != "reference_hover":
            if getattr(args, "ref_mass_g", None) is None:
                raise ValueError(
                    "--ref-mass-g is required when switching from momentum_disk to reference_hover via --hover-power-ref-w."
                )
            ref_mass_val = _as_float(args.ref_mass_g, "--ref-mass-g")
            if ref_mass_val <= 0.0:
                raise ValueError("--ref-mass-g must be > 0.")
            cfg["propulsion_power"] = {
                "mode": "reference_hover",
                "hover_power_prop_ref_w": val,
                "ref_auw_g": ref_mass_val,
                "ref_rho_kg_m3": RHO_SL,
                "peak_power_factor": cfg["propulsion_power"]["peak_power_factor"],
            }
        else:
            cfg["propulsion_power"]["hover_power_prop_ref_w"] = val
    if getattr(args, "ref_mass_g", None) is not None:
        val = _as_float(args.ref_mass_g, "--ref-mass-g")
        if val <= 0.0:
            raise ValueError("--ref-mass-g must be > 0.")
        if cfg["propulsion_power"]["mode"] != "reference_hover":
            raise ValueError("--ref-mass-g is only valid for propulsion_power.mode='reference_hover'.")
        cfg["propulsion_power"]["ref_auw_g"] = val
    if getattr(args, "peak_power_factor", None) is not None:
        val = _as_float(args.peak_power_factor, "--peak-power-factor")
        if val < 1.0:
            raise ValueError("--peak-power-factor must be >= 1.0.")
        cfg["propulsion_power"]["peak_power_factor"] = val
    if getattr(args, "interconnect_mohm", None) is not None:
        val = _as_float(args.interconnect_mohm, "--interconnect-mohm")
        if val < 0.0:
            raise ValueError("--interconnect-mohm must be >= 0.")
        cfg["pack"]["interconnect_mohm"] = val
    if getattr(args, "pack_overhead_pct", None) is not None:
        val = _as_float(args.pack_overhead_pct, "--pack-overhead-pct")
        if val < 0.0:
            raise ValueError("--pack-overhead-pct must be >= 0.")
        cfg["pack"]["pack_overhead_pct"] = val
    if getattr(args, "cell_r_th_c_per_w", None) is not None:
        val = _as_float(args.cell_r_th_c_per_w, "--cell-r-th-c-per-w")
        if val < 0.0:
            raise ValueError("--cell-r-th-c-per-w must be >= 0.")
        cfg["pack"]["cell_r_th_c_per_w"] = val


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Pure-stdlib UAV battery pack (S x P) optimizer, thermal derating, and optional gray-box (arXiv:2109.04741) tool."
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_cat = sub.add_parser("catalog", help="List built-in reference cells with units and provenance.")
    p_cat.add_argument("--json", action="store_true", help="Output JSON.")

    p_ex = sub.add_parser("example", help="Print example JSON configuration for sweep/evaluate.")
    p_ex.add_argument(
        "--with-gray-box-example",
        action="store_true",
        help="Include a clearly labeled SYNTHETIC gray-box coefficient block.",
    )

    p_sw = sub.add_parser("sweep", help="Sweep S x P configurations across one or more cells.")
    _add_common_source_args(p_sw)
    _add_gray_box_cli_args(p_sw)
    _add_measured_dcir_cli_args(p_sw)
    p_sw.add_argument("--cell", default=None, help="Comma-separated cell IDs (e.g. p45b,p50b) or 'all'.")
    p_sw.add_argument("--s-min", type=int, default=None, help="Minimum series count S.")
    p_sw.add_argument("--s-max", type=int, default=None, help="Maximum series count S.")
    p_sw.add_argument("--p-min", type=int, default=None, help="Minimum parallel count P.")
    p_sw.add_argument("--p-max", type=int, default=None, help="Maximum parallel count P.")
    p_sw.add_argument(
        "--objective",
        choices=("endurance", "min_mass", "min_sag", "specific_endurance"),
        default="endurance",
        help="Ranking objective for feasible packs.",
    )

    p_ev = sub.add_parser("evaluate", help="Evaluate a single explicit S x P pack configuration.")
    _add_common_source_args(p_ev)
    _add_gray_box_cli_args(p_ev)
    _add_measured_dcir_cli_args(p_ev)
    p_ev.add_argument("--cell", default=None, help="Cell ID from catalog or custom cell list.")
    p_ev.add_argument("--cells-s", type=int, default=None, help="Series cell count S (inherits --uav-sim-config cells_s when omitted, else 6).")
    p_ev.add_argument("--parallel-p", type=int, default=1, help="Parallel cell count P.")
    p_ev.add_argument("--dry-mass-g", type=float, default=None)
    p_ev.add_argument("--payload-mass-g", type=float, default=None)
    p_ev.add_argument("--hover-power-ref-w", type=float, default=None)
    p_ev.add_argument("--ref-mass-g", type=float, default=None)
    p_ev.add_argument("--avionics-power-w", type=float, default=None)
    p_ev.add_argument("--peak-power-factor", type=float, default=None)
    p_ev.add_argument("--interconnect-mohm", type=float, default=None)
    p_ev.add_argument("--pack-overhead-pct", type=float, default=None)
    p_ev.add_argument("--cell-r-th-c-per-w", type=float, default=None)

    p_mt = sub.add_parser("mass-tradeoff", help="Continuous battery mass fraction chi vs endurance analysis.")
    _add_common_source_args(p_mt)
    p_mt.add_argument("--cell", default=None, help="Cell ID from catalog or custom cell list (default p45b).")
    p_mt.add_argument("--dry-mass-g", type=float, default=None)
    p_mt.add_argument("--payload-mass-g", type=float, default=None)
    p_mt.add_argument("--hover-power-ref-w", type=float, default=None)
    p_mt.add_argument("--ref-mass-g", type=float, default=None)
    p_mt.add_argument("--avionics-power-w", type=float, default=None)
    p_mt.add_argument("--pack-overhead-pct", type=float, default=None)
    p_mt.add_argument("--chi-min", type=float, default=0.05)
    p_mt.add_argument("--chi-max", type=float, default=None)
    p_mt.add_argument("--steps", type=int, default=61)
    p_mt.add_argument("--ideal-no-sag", action="store_true", help="Disable ohmic IR loss for pure P ~ m^(3/2) curve.")

    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        _ensure_finite_args(args)
        stdin_flags = [
            flag
            for flag, val in (
                ("--config", getattr(args, "config", None)),
                ("--uav-sim-config", getattr(args, "uav_sim_config", None)),
                ("--cell-json", getattr(args, "cell_json", None)),
                ("--from-log-json", getattr(args, "from_log_json", None)),
            )
            if val == "-"
        ]
        if len(stdin_flags) > 1:
            raise ValueError(
                f"Only one input flag may read from stdin ('-'); got {', '.join(stdin_flags)}."
            )

        if args.command == "catalog":
            cells = [CELL_CATALOG[k] for k in sorted(CELL_CATALOG.keys())]
            if args.json:
                print(_dump_json({"schema_version": SCHEMA_VERSION, "cells": cells}))
            else:
                print(_format_catalog_text(cells))
            return 0

        if args.command == "example":
            ex = _deep_copy_json(EXAMPLE_CONFIG)
            if args.with_gray_box_example:
                ex["battery_model"]["gray_box"] = _deep_copy_json(SYNTHETIC_GRAY_BOX_EXAMPLE)
            print(_dump_json(ex))
            return 0

        if args.command == "sweep":
            cfg, imported_meta = _build_base_cfg_from_args(args)
            if (args.s_min is not None) ^ (args.s_max is not None):
                raise ValueError("Provide both --s-min and --s-max together.")
            if args.s_min is not None and args.s_max is not None:
                if args.s_min <= 0 or args.s_max < args.s_min or args.s_max > MAX_PACK_CELLS:
                    raise ValueError(f"Invalid S range: s_min={args.s_min}, s_max={args.s_max} (max {MAX_PACK_CELLS}).")
                cfg["pack"]["s_values"] = list(range(args.s_min, args.s_max + 1))

            if (args.p_min is not None) ^ (args.p_max is not None):
                raise ValueError("Provide both --p-min and --p-max together.")
            if args.p_min is not None and args.p_max is not None:
                if args.p_min <= 0 or args.p_max < args.p_min or args.p_max > MAX_PACK_CELLS:
                    raise ValueError(f"Invalid P range: p_min={args.p_min}, p_max={args.p_max} (max {MAX_PACK_CELLS}).")
                cfg["pack"]["p_values"] = list(range(args.p_min, args.p_max + 1))
            if len(cfg["pack"]["s_values"]) * len(cfg["pack"]["p_values"]) > MAX_SP_COMBINATIONS:
                raise ValueError(f"S x P sweep exceeds limit ({MAX_SP_COMBINATIONS} combinations).")

            gb_ov = _gray_box_from_cli(args)
            dcir_ov, log_meta, dcir_note, dcir_is_eff = _resolve_measured_dcir_override(args, cfg)
            cells = _resolve_cells(args.cell, args.cell_json, cfg["pack"])
            if dcir_ov is not None:
                if len(cells) > 1:
                    raise ValueError(
                        "Cannot apply --from-log-json/--cell-dcir-mohm across multiple cells; specify a single --cell <id>."
                    )
                for c in cells:
                    if c.get("gray_box_coeffs") is not None:
                        raise ValueError(
                            f"Cannot combine --from-log-json/--cell-dcir-mohm with cell '{c['id']}' that defines gray_box_coeffs."
                        )
                cells = [{**c, "dcir_mohm_25c": dcir_ov} for c in cells]
            res = run_sweep(
                cfg,
                cells,
                objective=args.objective,
                gb_override=gb_ov,
                imported_meta=imported_meta,
                imported_log_meta=log_meta,
                dcir_note=dcir_note,
                dcir_is_effective=dcir_is_eff,
            )
            _ensure_finite_json(res, "result")
            print(_dump_json(res) if args.json else _format_sweep_text(res))
            return 0

        if args.command == "evaluate":
            cfg, imported_meta = _build_base_cfg_from_args(args)
            _apply_mass_power_overrides(cfg, args)
            if args.cells_s is None:
                raw_s = cfg["pack"]["s_values"][0] if (imported_meta is not None and cfg["pack"]["s_values"]) else 6
            else:
                raw_s = args.cells_s
            s_val = _as_pos_int(raw_s, "--cells-s")
            p_val = _as_pos_int(args.parallel_p, "--parallel-p")
            if s_val > MAX_PACK_CELLS or p_val > MAX_PACK_CELLS:
                raise ValueError(f"Pack S/P cell counts must be <= {MAX_PACK_CELLS}.")
            gb_ov = _gray_box_from_cli(args)
            dcir_ov, log_meta, dcir_note, dcir_is_eff = _resolve_measured_dcir_override(args, cfg)
            cell_arg = args.cell if args.cell is not None else (None if args.cell_json else "p45b")
            cells = _resolve_cells(cell_arg, args.cell_json, cfg["pack"])
            if len(cells) != 1:
                raise ValueError("evaluate requires exactly one cell.")
            if dcir_ov is not None and cells[0].get("gray_box_coeffs") is not None:
                raise ValueError(
                    f"Cannot combine --from-log-json/--cell-dcir-mohm with cell '{cells[0]['id']}' that defines gray_box_coeffs."
                )
            eval_cell = {**cells[0], "dcir_mohm_25c": dcir_ov} if dcir_ov is not None else cells[0]
            res = run_evaluate(
                cfg,
                eval_cell,
                s_val,
                p_val,
                gb_override=gb_ov,
                imported_meta=imported_meta,
                imported_log_meta=log_meta,
                dcir_note=dcir_note,
                dcir_is_effective=dcir_is_eff,
            )
            _ensure_finite_json(res, "result")
            print(_dump_json(res) if args.json else _format_evaluate_text(res))
            return 0

        if args.command == "mass-tradeoff":
            cfg, _ = _build_base_cfg_from_args(args)
            _apply_mass_power_overrides(cfg, args)
            alpha = cfg["airframe"]["structural_mass_fraction"]
            chi_max = args.chi_max if args.chi_max is not None else min(0.85, (1.0 - alpha) - 0.02)
            cell_arg = args.cell if args.cell is not None else (None if args.cell_json else "p45b")
            cells = _resolve_cells(cell_arg, args.cell_json, cfg["pack"])
            if len(cells) != 1:
                raise ValueError("mass-tradeoff requires exactly one cell.")
            res = run_mass_tradeoff(
                cfg,
                cells[0],
                chi_min=args.chi_min,
                chi_max=chi_max,
                steps=args.steps,
                ideal_no_sag=args.ideal_no_sag,
            )
            _ensure_finite_json(res, "result")
            print(_dump_json(res) if args.json else _format_tradeoff_text(res))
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
