#!/usr/bin/env python3
"""Deterministic UAV powertrain, mass budget, and endurance calculator."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

MAX_JSON_BYTES = 10 * 1024 * 1024

EXAMPLE_CONFIG: dict[str, Any] = {
    "name": "7-inch Endurance Mapping Quad",
    "rotors": 4,
    "coaxial": False,
    "dry_mass_no_battery_g": 820.0,
    "dry_contingency_pct": 8.0,
    "payload_mass_g": 280.0,
    "battery_mass_g": 620.0,
    "avionics_power_w": 12.0,
    "mission_factor": 0.85,
    "battery": {
        "chemistry": "lipo",
        "cells_s": 6,
        "capacity_mah": 4500.0,
        "c_rating_cont": 35.0,
        "c_rating_burst": 60.0,
        "dod": 0.80,
    },
    "motor": {
        "kv": 1300.0,
        "max_thrust_g": 1650.0,
        "max_current_a": 36.0,
        "hover_power_w": 55.0,
    },
    "propeller": {
        "diameter_in": 7.0,
        "pitch_in": 4.0,
        "blades": 2,
    },
    "esc": {
        "continuous_a": 45.0,
        "burst_a": 55.0,
    },
}

G_ACCEL = 9.80665
RHO_SL = 1.225

CELL_NOMINAL_V = {"lipo": 3.7, "lihv": 3.8, "liion": 3.6}
CELL_MAX_V = {"lipo": 4.2, "lihv": 4.35, "liion": 4.2}
CELL_CRIT_V = {"lipo": 3.30, "lihv": 3.35, "liion": 2.80}

WIRE_TABLE = [
    (22, 7.0, 52.96),
    (20, 14.0, 33.31),
    (18, 22.0, 20.95),
    (16, 35.0, 13.17),
    (14, 55.0, 8.29),
    (12, 80.0, 5.21),
    (10, 120.0, 3.28),
    (8, 170.0, 2.06),
]

CONNECTOR_TABLE = [
    ("XT30", 30.0, 45.0),
    ("XT60", 60.0, 90.0),
    ("XT90 / XT90-S", 90.0, 120.0),
    ("AS150", 150.0, 200.0),
]


VALID_TEMP_MODES = ("local_oat_c", "sea_level_isa_ref")


def _resolve_isa(
    altitude_m: float,
    temp_c: float | None = None,
    *,
    temp_c_mode: str = "local_oat_c",
) -> tuple[float, float, float, float]:
    """Return (rho_kg_m3, a_sound_ms, temp_local_c, isa_deviation_c) for ISA troposphere.

    Convention:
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
    a_sound = math.sqrt(1.4 * 287.058 * t_h)
    temp_local_c = t_h - 273.15
    isa_deviation_c = temp_local_c - t_isa_c
    return rho, a_sound, temp_local_c, isa_deviation_c


def isa_atmosphere(
    altitude_m: float,
    temp_c: float | None = None,
    *,
    temp_c_mode: str = "local_oat_c",
) -> tuple[float, float]:
    """Return (air_density_kg_m3, speed_of_sound_ms) for ISA troposphere."""
    rho, a_sound, _, _ = _resolve_isa(altitude_m, temp_c, temp_c_mode=temp_c_mode)
    return rho, a_sound


def _solve_bus_load(v_oc: float, r_pack: float, p_load: float) -> dict[str, Any]:
    """Solve R_pack * I^2 - V_oc * I + P_load = 0 using Citardauq formula."""
    if p_load <= 0.0:
        return {"collapsed": False, "i_a": 0.0, "v_sag_v": 0.0, "v_load_v": v_oc, "p_loss_w": 0.0, "p_max_transfer_w": None}
    if r_pack <= 0.0:
        return {"collapsed": False, "i_a": p_load / v_oc, "v_sag_v": 0.0, "v_load_v": v_oc, "p_loss_w": 0.0, "p_max_transfer_w": None}
    p_max_tx = (v_oc * v_oc) / (4.0 * r_pack)
    disc = v_oc * v_oc - 4.0 * r_pack * p_load
    if disc < 0.0:
        return {"collapsed": True, "i_a": None, "v_sag_v": None, "v_load_v": 0.0, "p_loss_w": None, "p_max_transfer_w": p_max_tx}
    sqrt_disc = math.sqrt(disc)
    i_load = (2.0 * p_load) / (v_oc + sqrt_disc)
    v_sag = i_load * r_pack
    v_load = 0.5 * (v_oc + sqrt_disc)
    p_loss = i_load * i_load * r_pack
    return {"collapsed": False, "i_a": i_load, "v_sag_v": v_sag, "v_load_v": v_load, "p_loss_w": p_loss, "p_max_transfer_w": p_max_tx}


def recommend_awg(current_a: float) -> str:
    for awg, ampacity, _ in WIRE_TABLE:
        if current_a <= ampacity:
            return f"{awg} AWG"
    return "Dual 8 AWG or busbar"


def wire_resistance_mohm_per_m(current_a: float) -> float:
    for _, ampacity, mohm_m in WIRE_TABLE:
        if current_a <= ampacity:
            return mohm_m
    return 1.03  # approx dual 8 AWG


def recommend_connector(cont_a: float, burst_a: float) -> str:
    for name, c_lim, b_lim in CONNECTOR_TABLE:
        if cont_a <= c_lim and burst_a <= b_lim:
            return name
    return "AS150 or parallel XT90"


def _require_dict(val: Any, label: str) -> dict[str, Any]:
    if not isinstance(val, dict):
        raise ValueError(f"{label} must be a JSON object.")
    return val


def _as_num(val: Any, label: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{label} must be a finite number (not bool/str), got {val!r}.")
    fval = float(val)
    if not math.isfinite(fval):
        raise ValueError(f"{label} must be finite, got {val!r}.")
    return fval


def _as_int(val: Any, label: str) -> int:
    if isinstance(val, bool) or not isinstance(val, int):
        raise ValueError(f"{label} must be an integer (not bool/float/str), got {val!r}.")
    return val


def _normalize_zero(obj: Any) -> Any:
    if isinstance(obj, bool) or obj is None or isinstance(obj, (str, int)):
        return obj
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise ValueError(f"Non-finite output value computed: {obj!r}")
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, list):
        return [_normalize_zero(item) for item in obj]
    if isinstance(obj, dict):
        return {k: _normalize_zero(v) for k, v in obj.items()}
    return obj


def _ensure_finite_json(obj: Any, path: str = "config") -> None:
    if isinstance(obj, float) and not math.isfinite(obj):
        raise ValueError(f"{path} contains non-finite value ({obj}).")
    if isinstance(obj, dict):
        for k, v in obj.items():
            _ensure_finite_json(v, f"{path}.{k}")
    elif isinstance(obj, list):
        for idx, v in enumerate(obj):
            _ensure_finite_json(v, f"{path}[{idx}]")


def evaluate_powertrain(cfg: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(cfg, dict):
        raise ValueError("Config root must be a JSON object.")
    _ensure_finite_json(cfg)
    rotors = _as_int(cfg["rotors"], "rotors")
    if rotors <= 0:
        raise ValueError("rotors must be > 0")

    coaxial_raw = cfg.get("coaxial", False)
    if not isinstance(coaxial_raw, bool):
        raise ValueError("coaxial must be a boolean.")
    coaxial = coaxial_raw
    coax_factor = 0.85 if coaxial else 1.0

    dry_base = _as_num(cfg["dry_mass_no_battery_g"], "dry_mass_no_battery_g")
    contingency_pct = _as_num(cfg.get("dry_contingency_pct", 8.0), "dry_contingency_pct")
    payload_g = _as_num(cfg.get("payload_mass_g", 0.0), "payload_mass_g")
    battery_g = _as_num(cfg["battery_mass_g"], "battery_mass_g")
    if dry_base < 0.0 or contingency_pct < 0.0 or payload_g < 0.0 or battery_g <= 0.0:
        raise ValueError("Masses/contingency must be non-negative and battery_mass_g must be > 0.")
    dry_with_margin = dry_base * (1.0 + contingency_pct / 100.0)
    auw_g = dry_with_margin + payload_g + battery_g
    if auw_g <= 0:
        raise ValueError("AUW must be > 0")
    auw_kg = auw_g / 1000.0

    env_raw = cfg.get("environment")
    env = _require_dict({} if env_raw is None else env_raw, "environment")
    alt_m = _as_num(env.get("altitude_m", 0.0), "environment.altitude_m")
    raw_temp = env.get("temp_c")
    temp_c = _as_num(raw_temp, "environment.temp_c") if raw_temp is not None else None
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho, a_sound, temp_local_c, isa_deviation_c = _resolve_isa(alt_m, temp_c, temp_c_mode=temp_c_mode)
    rho_ratio = rho / RHO_SL

    bat = _require_dict(cfg.get("battery"), "battery")
    chem = str(bat.get("chemistry", "lipo")).lower()
    if chem not in CELL_NOMINAL_V:
        raise ValueError(f"Unsupported battery chemistry '{chem}'. Use lipo, lihv, or liion.")
    cells_s = _as_int(bat["cells_s"], "battery.cells_s")
    cap_mah = _as_num(bat["capacity_mah"], "battery.capacity_mah")
    c_cont = _as_num(bat["c_rating_cont"], "battery.c_rating_cont")
    c_burst = _as_num(bat.get("c_rating_burst", c_cont * 1.5), "battery.c_rating_burst")
    dod = _as_num(bat.get("dod", 0.80), "battery.dod")
    pack_ir_ohm = _as_num(bat["pack_ir_ohm"], "battery.pack_ir_ohm") if bat.get("pack_ir_ohm") is not None else None
    if cells_s <= 0 or cap_mah <= 0.0 or c_cont <= 0.0 or c_burst <= 0.0:
        raise ValueError("battery cells_s, capacity_mah, c_rating_cont, and c_rating_burst must be > 0.")
    if c_burst < c_cont:
        raise ValueError("battery.c_rating_burst must be >= c_rating_cont.")
    if pack_ir_ohm is not None and pack_ir_ohm < 0.0:
        raise ValueError("battery.pack_ir_ohm must be >= 0.")
    if not (0.0 < dod <= 1.0):
        raise ValueError("battery.dod must be in (0, 1]")

    v_nom = cells_s * CELL_NOMINAL_V[chem]
    v_max = cells_s * CELL_MAX_V[chem]
    usable_wh = v_nom * (cap_mah / 1000.0) * dod

    motor = _require_dict(cfg["motor"], "motor")
    kv = _as_num(motor["kv"], "motor.kv")
    raw_t_max_g = _as_num(motor["max_thrust_g"], "motor.max_thrust_g")
    i_max_motor_a = _as_num(motor["max_current_a"], "motor.max_current_a")
    if kv <= 0.0 or raw_t_max_g <= 0.0 or i_max_motor_a <= 0.0:
        raise ValueError("motor kv, max_thrust_g, and max_current_a must be > 0.")
    t_max_motor_g = raw_t_max_g * rho_ratio

    t_max_total_g = rotors * t_max_motor_g * coax_factor
    t_hover_motor_g = auw_g / (rotors * coax_factor)
    twr = t_max_total_g / auw_g
    motor_out_twr = ((rotors - 1) * t_max_motor_g * coax_factor / auw_g) if rotors >= 6 else None
    hover_load_ratio = t_hover_motor_g / t_max_motor_g
    hover_throttle_est_pct = (hover_load_ratio ** 0.65) * 100.0

    estimated_hover_power = False
    if "hover_power_w" in motor and motor["hover_power_w"] is not None:
        raw_hp = _as_num(motor["hover_power_w"], "motor.hover_power_w")
        if raw_hp <= 0.0:
            raise ValueError("motor.hover_power_w must be > 0.")
        p_motor_hover_w = raw_hp / math.sqrt(rho_ratio)
    elif "hover_current_a" in motor and motor["hover_current_a"] is not None:
        raw_hc = _as_num(motor["hover_current_a"], "motor.hover_current_a")
        if raw_hc <= 0.0:
            raise ValueError("motor.hover_current_a must be > 0.")
        p_motor_hover_w = (raw_hc * v_nom) / math.sqrt(rho_ratio)
    else:
        p_motor_hover_w = (v_nom * i_max_motor_a * rho_ratio) * (hover_load_ratio ** 1.5)
        estimated_hover_power = True
    if p_motor_hover_w <= 0.0:
        raise ValueError("Hover motor power must be > 0.")

    p_avionics_w = _as_num(cfg.get("avionics_power_w", 10.0), "avionics_power_w")
    if p_avionics_w < 0.0:
        raise ValueError("avionics_power_w must be >= 0.")
    p_hover_total_w = (rotors * p_motor_hover_w) + p_avionics_w
    if p_hover_total_w <= 0.0:
        raise ValueError("Total hover power must be > 0.")
    i_hover_total_a = p_hover_total_w / v_nom

    mission_factor = _as_num(cfg.get("mission_factor", 0.85), "mission_factor")
    if not (0.0 < mission_factor <= 1.0):
        raise ValueError("mission_factor must be in (0, 1].")
    t_hover_min = (usable_wh / p_hover_total_w) * 60.0
    t_mission_min = t_hover_min * mission_factor

    i_avionics_peak_a = _as_num(cfg.get("avionics_peak_a", p_avionics_w / v_nom), "avionics_peak_a")
    if i_avionics_peak_a < 0.0:
        raise ValueError("avionics_peak_a must be >= 0.")
    i_peak_total_a = (rotors * i_max_motor_a) + i_avionics_peak_a

    cap_ah = cap_mah / 1000.0
    bat_cont_a = cap_ah * c_cont
    bat_burst_a = cap_ah * c_burst

    h_sol: dict[str, Any] | None = None
    pk_sol: dict[str, Any] | None = None
    v_hover_sag_v: float | None = None
    v_peak_sag_v: float | None = None
    if pack_ir_ohm is not None:
        h_sol = _solve_bus_load(v_nom, pack_ir_ohm, p_hover_total_w)
        if h_sol["collapsed"]:
            v_hover_sag_v = 0.0
            t_hover_min = 0.0
            t_mission_min = 0.0
        else:
            v_hover_sag_v = float(h_sol["v_load_v"])
            i_hover_total_a = float(h_sol["i_a"])
            t_hover_min = ((v_hover_sag_v * cap_ah * dod) / p_hover_total_w) * 60.0
            t_mission_min = t_hover_min * mission_factor
        p_peak_total_w = i_peak_total_a * v_nom
        pk_sol = _solve_bus_load(v_nom, pack_ir_ohm, p_peak_total_w)
        v_peak_sag_v = 0.0 if pk_sol["collapsed"] else float(pk_sol["v_load_v"])

    wire_sizing_a = max(i_hover_total_a * 1.25, i_peak_total_a * 0.65)
    rec_wire = recommend_awg(wire_sizing_a)
    wiring = _require_dict(cfg.get("wiring", {}), "wiring")
    lead_len_m = _as_num(wiring.get("main_lead_length_m", 0.25), "wiring.main_lead_length_m")
    if lead_len_m < 0.0:
        raise ValueError("wiring.main_lead_length_m must be >= 0.")
    wire_r_ohm = (wire_resistance_mohm_per_m(wire_sizing_a) / 1000.0) * (2.0 * lead_len_m)
    wire_v_drop_hover_v = i_hover_total_a * wire_r_ohm
    wire_v_drop_peak_v = i_peak_total_a * wire_r_ohm
    wire_v_drop_peak_pct = (wire_v_drop_peak_v / v_nom) * 100.0
    wire_loss_hover_w = (i_hover_total_a**2) * wire_r_ohm
    wire_loss_peak_w = (i_peak_total_a**2) * wire_r_ohm

    esc = _require_dict(cfg["esc"], "esc")
    esc_cont_a = _as_num(esc["continuous_a"], "esc.continuous_a")
    esc_burst_a = _as_num(esc.get("burst_a", esc_cont_a * 1.25), "esc.burst_a")
    if esc_cont_a <= 0.0 or esc_burst_a <= 0.0:
        raise ValueError("esc continuous_a and burst_a must be > 0.")
    if esc_burst_a < esc_cont_a:
        raise ValueError("esc.burst_a must be >= continuous_a.")
    esc_margin_pct = ((esc_cont_a - i_max_motor_a) / i_max_motor_a) * 100.0

    prop = _require_dict(cfg["propeller"], "propeller")
    d_in = _as_num(prop["diameter_in"], "propeller.diameter_in")
    if d_in <= 0.0:
        raise ValueError("propeller.diameter_in must be > 0.")
    d_m = d_in * 0.0254
    d_dm = d_in * 0.254
    swept_disks = (rotors / 2.0) if (coaxial and rotors >= 2) else float(rotors)
    disk_loading_g_dm2 = auw_g / (swept_disks * math.pi * ((d_dm / 2.0) ** 2))
    max_rpm = _as_num(prop.get("max_rpm", v_nom * kv * 0.80), "propeller.max_rpm")
    if max_rpm <= 0.0:
        raise ValueError("propeller.max_rpm must be > 0.")
    tip_speed_ms = math.pi * d_m * (max_rpm / 60.0)
    tip_mach = tip_speed_ms / a_sound

    warnings: list[str] = []
    critical = False

    if estimated_hover_power:
        warnings.append("Hover motor power was estimated from thrust ratio^1.5; validate with thrust-stand data.")
    if twr < 1.8:
        critical = True
        warnings.append(f"TWR {twr:.2f}:1 is critically low (< 1.8:1); unsafe control margin.")
    elif twr < 2.0:
        warnings.append(f"TWR {twr:.2f}:1 is below 2.0:1 minimum recommended for multirotors.")
    if motor_out_twr is not None and motor_out_twr < 1.0:
        critical = True
        warnings.append(f"Motor-out TWR ({motor_out_twr:.2f}:1) < 1.0:1; cannot sustain hover on single-motor failure.")
    elif motor_out_twr is not None and motor_out_twr < 1.5:
        warnings.append(f"Motor-out TWR ({motor_out_twr:.2f}:1) is below 1.5:1 safe engine-out redundancy margin.")
    if hover_throttle_est_pct > 55.0:
        warnings.append(f"Estimated hover throttle {hover_throttle_est_pct:.1f}% > 55%; poor authority/thermal headroom.")
    if i_hover_total_a > bat_cont_a:
        critical = True
        warnings.append(f"Hover current {i_hover_total_a:.1f} A exceeds battery continuous rating {bat_cont_a:.1f} A.")
    if i_peak_total_a > bat_burst_a:
        critical = True
        warnings.append(f"Peak current {i_peak_total_a:.1f} A exceeds battery burst rating {bat_burst_a:.1f} A.")
    elif i_peak_total_a > bat_cont_a:
        warnings.append(f"Peak current {i_peak_total_a:.1f} A exceeds continuous battery rating ({bat_cont_a:.1f} A); expect voltage sag.")
    if h_sol is not None and h_sol["collapsed"]:
        critical = True
        warnings.append(
            f"Hover battery voltage collapse: P_hover={p_hover_total_w:.1f} W exceeds max transfer "
            f"{h_sol['p_max_transfer_w']:.1f} W at R_pack={pack_ir_ohm:.3f} ohm."
        )
    if pk_sol is not None and pk_sol["collapsed"]:
        critical = True
        warnings.append(
            f"Peak battery voltage collapse: P_peak={i_peak_total_a * v_nom:.1f} W exceeds max transfer "
            f"{pk_sol['p_max_transfer_w']:.1f} W at R_pack={pack_ir_ohm:.3f} ohm."
        )
    if v_hover_sag_v is not None and (v_hover_sag_v / cells_s) < CELL_CRIT_V[chem]:
        critical = True
        warnings.append(
            f"Hover sagged cell voltage ({v_hover_sag_v / cells_s:.2f} V/cell) drops below critical cutoff ({CELL_CRIT_V[chem]:.2f} V/cell)."
        )
    if v_peak_sag_v is not None and (v_peak_sag_v / cells_s) < CELL_CRIT_V[chem]:
        critical = True
        warnings.append(
            f"Peak sagged cell voltage ({v_peak_sag_v / cells_s:.2f} V/cell) drops below critical cutoff ({CELL_CRIT_V[chem]:.2f} V/cell)."
        )
    if i_max_motor_a > esc_burst_a:
        critical = True
        warnings.append(f"Motor max current {i_max_motor_a:.1f} A exceeds ESC burst {esc_burst_a:.1f} A.")
    elif i_max_motor_a > esc_cont_a:
        warnings.append(f"Motor max current {i_max_motor_a:.1f} A exceeds ESC continuous {esc_cont_a:.1f} A (within burst {esc_burst_a:.1f} A).")
    elif esc_margin_pct < 20.0:
        warnings.append(f"ESC continuous margin is only {esc_margin_pct:.1f}% (< 20% recommended).")
    if wire_v_drop_peak_pct > 5.0:
        warnings.append(f"Main lead peak voltage drop ({wire_v_drop_peak_pct:.1f}%) exceeds 5% target; upsize wire or shorten leads.")
    if tip_mach > 0.70:
        warnings.append(f"Propeller tip speed {tip_speed_ms:.1f} m/s (Mach {tip_mach:.2f}) > 0.70; high noise and drag losses.")

    verdict = "REDESIGN" if critical else ("CAUTION" if warnings else "PASS")

    electrical_out: dict[str, Any] = {
        "chemistry": chem,
        "cells_s": cells_s,
        "v_nom_v": round(v_nom, 2),
        "v_max_v": round(v_max, 2),
        "usable_wh": round(usable_wh, 2),
        "hover_power_w": round(p_hover_total_w, 1),
        "hover_current_a": round(i_hover_total_a, 2),
        "peak_current_a": round(i_peak_total_a, 2),
        "battery_cont_a": round(bat_cont_a, 1),
        "battery_burst_a": round(bat_burst_a, 1),
        "esc_cont_margin_pct": round(esc_margin_pct, 1),
        "esc_burst_a": round(esc_burst_a, 1),
        "recommended_main_wire": rec_wire,
        "recommended_connector": recommend_connector(i_hover_total_a * 1.25, i_peak_total_a),
        "main_lead_length_m": round(lead_len_m, 3),
        "wire_v_drop_hover_v": round(wire_v_drop_hover_v, 3),
        "wire_v_drop_peak_v": round(wire_v_drop_peak_v, 3),
        "wire_v_drop_pct": round(wire_v_drop_peak_pct, 2),
        "wire_loss_hover_w": round(wire_loss_hover_w, 2),
        "wire_loss_peak_w": round(wire_loss_peak_w, 2),
    }
    if v_hover_sag_v is not None and v_peak_sag_v is not None:
        electrical_out["v_hover_sag_v"] = round(v_hover_sag_v, 2)
        electrical_out["v_peak_sag_v"] = round(v_peak_sag_v, 2)

    propulsion_out: dict[str, Any] = {
        "rotors": rotors,
        "coaxial_penalty_applied": coaxial,
        "hover_thrust_per_motor_g": round(t_hover_motor_g, 1),
        "max_thrust_total_g": round(t_max_total_g, 1),
        "twr": round(twr, 2),
        "hover_throttle_est_pct": round(hover_throttle_est_pct, 1),
        "disk_loading_g_dm2": round(disk_loading_g_dm2, 2),
        "tip_speed_ms": round(tip_speed_ms, 1),
        "tip_mach": round(tip_mach, 3),
    }
    if motor_out_twr is not None:
        propulsion_out["motor_out_twr"] = round(motor_out_twr, 2)

    return {
        "name": cfg.get("name", "Unnamed UAV"),
        "verdict": verdict,
        "environment": {
            "altitude_m": alt_m,
            "temp_c": temp_c,
            "temp_local_c": round(temp_local_c, 2),
            "isa_deviation_c": round(isa_deviation_c, 2),
            "temp_c_convention": temp_c_mode,
            "rho_kg_m3": round(rho, 4),
            "speed_of_sound_ms": round(a_sound, 2),
        },
        "mass": {
            "dry_base_g": round(dry_base, 1),
            "dry_with_contingency_g": round(dry_with_margin, 1),
            "payload_g": round(payload_g, 1),
            "battery_g": round(battery_g, 1),
            "auw_g": round(auw_g, 1),
            "auw_kg": round(auw_kg, 3),
            "weight_n": round(auw_kg * G_ACCEL, 2),
        },
        "propulsion": propulsion_out,
        "electrical": electrical_out,
        "endurance": {
            "hover_time_min": round(t_hover_min, 1),
            "mixed_mission_time_min": round(t_mission_min, 1),
            "mission_factor": mission_factor,
        },
        "warnings": warnings,
    }


def format_report(res: dict[str, Any]) -> str:
    env = res["environment"]
    m = res["mass"]
    p = res["propulsion"]
    e = res["electrical"]
    t = res["endurance"]
    mo_str = f" | Motor-Out TWR = {p['motor_out_twr']}:1" if "motor_out_twr" in p else ""
    sag_str = (
        f" | Sag = {e['v_hover_sag_v']} V hover / {e['v_peak_sag_v']} V peak"
        if "v_hover_sag_v" in e
        else ""
    )
    lines = [
        f"=== Powertrain Budget: {res['name']} ===",
        f"Verdict: {res['verdict']}",
        "",
        f"Environment   : Alt = {env['altitude_m']} m | OAT = {env['temp_local_c']} C (ISA{env['isa_deviation_c']:+.1f} C) | rho = {env['rho_kg_m3']} kg/m3 | a = {env['speed_of_sound_ms']} m/s",
        f"Mass & Weight : AUW = {m['auw_g']} g ({m['auw_kg']} kg, {m['weight_n']} N) "
        f"[Dry+Margin={m['dry_with_contingency_g']} g, Payload={m['payload_g']} g, Battery={m['battery_g']} g]",
        f"Propulsion    : TWR = {p['twr']}:1{mo_str} | Hover/Motor = {p['hover_thrust_per_motor_g']} g | "
        f"Disk Load = {p['disk_loading_g_dm2']} g/dm2 | Est. Hover Throttle = {p['hover_throttle_est_pct']}% | "
        f"Tip = {p['tip_speed_ms']} m/s (M {p['tip_mach']})",
        f"Electrical    : {e['cells_s']}S {e['chemistry'].upper()} ({e['v_nom_v']} V nom, {e['usable_wh']} Wh usable){sag_str} | "
        f"Hover = {e['hover_power_w']} W ({e['hover_current_a']} A) | Peak = {e['peak_current_a']} A",
        f"Margins       : Bat Cont/Burst = {e['battery_cont_a']}/{e['battery_burst_a']} A | "
        f"ESC Margin = {e['esc_cont_margin_pct']}% | Wire = {e['recommended_main_wire']} | Conn = {e['recommended_connector']}",
        f"Wiring        : Lead = {e['main_lead_length_m']} m | Wire Drop = {e['wire_v_drop_pct']}% peak "
        f"({e['wire_v_drop_peak_v']} V) | Loss = {e['wire_loss_hover_w']} W hover / {e['wire_loss_peak_w']} W peak",
        f"Endurance     : Hover = {t['hover_time_min']} min | Mixed Mission ({t['mission_factor']}x) = {t['mixed_mission_time_min']} min",
    ]
    if res["warnings"]:
        lines.append("")
        lines.append("Warnings:")
        for w in res["warnings"]:
            lines.append(f"  - {w}")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="UAV powertrain, mass budget, and endurance calculator.")
    parser.add_argument("--config", help="Path to JSON config file, or '-' for stdin.")
    parser.add_argument("--example", action="store_true", help="Print an example JSON configuration and exit.")
    parser.add_argument("--json", action="store_true", help="Output result as JSON.")
    args = parser.parse_args()

    if args.example:
        print(json.dumps(EXAMPLE_CONFIG, indent=2, allow_nan=False))
        return 0

    if not args.config:
        parser.error("Provide --config <file.json|-> or --example")

    try:
        def _reject_json_constant(tok: str) -> Any:
            raise ValueError(f"Non-finite JSON constant rejected: {tok}")

        if args.config == "-":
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
            p = Path(args.config)
            if p.stat().st_size > MAX_JSON_BYTES:
                raise ValueError(f"JSON file '{args.config}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
            with p.open("rb") as f:
                raw_bytes = f.read(MAX_JSON_BYTES + 1)
            if len(raw_bytes) > MAX_JSON_BYTES:
                raise ValueError(f"JSON file '{args.config}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
            raw = raw_bytes.decode("utf-8")
        cfg = json.loads(raw, parse_constant=_reject_json_constant)
        _ensure_finite_json(cfg)
        res = _normalize_zero(evaluate_powertrain(cfg))
        _ensure_finite_json(res, "result")
        if args.json:
            print(json.dumps(res, indent=2, allow_nan=False))
        else:
            print(format_report(res))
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
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
