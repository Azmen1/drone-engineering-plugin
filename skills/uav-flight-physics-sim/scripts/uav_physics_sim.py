#!/usr/bin/env python3
"""Pure-stdlib UAV flight-physics, aerodynamics, wake-interference, and 6-DOF simulator."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path
from typing import Any

G_ACCEL = 9.80665
RHO_SL = 1.225
MAX_JSON_BYTES = 10 * 1024 * 1024

CELL_SPECS = {
    "lipo": (3.70, 3.45, 4.20),
    "lihv": (3.80, 3.50, 4.35),
    "liion": (3.60, 3.10, 4.20),
}
CELL_CRIT_V = {"lipo": 3.30, "lihv": 3.35, "liion": 2.80}


def make_quad_preset() -> dict[str, Any]:
    return {
        "name": "7-inch 6S X-Quad (Mapping/Inspection)",
        "environment": {"altitude_m": 100.0, "temp_c": None},
        "airframe": {
            "wheelbase_mm": 310.0,
            "cd_area_front_m2": 0.022,
            "cd_area_side_m2": 0.024,
            "cd_area_top_m2": 0.042,
            "arm_blockage_factor": 0.03,
        },
        "payload": {
            "name": "Camera + Gimbal Payload",
            "mass_g": 280.0,
            "x_mm": 55.0,
            "y_mm": 0.0,
            "z_mm": 22.0,
            "dims_mm": [65.0, 58.0, 52.0],
            "cd_area_front_m2": 0.006,
            "cd_area_top_m2": 0.008,
        },
        "components": [
            {"name": "Carbon Frame + Arms", "mass_g": 310.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0, "dims_mm": [220.0, 220.0, 12.0]},
            {"name": "Motor+Prop M1_FR", "mass_g": 60.0, "x_mm": 110.0, "y_mm": 110.0, "z_mm": -14.0, "radius_mm": 14.0, "height_mm": 28.0},
            {"name": "Motor+Prop M2_RL", "mass_g": 60.0, "x_mm": -110.0, "y_mm": -110.0, "z_mm": -14.0, "radius_mm": 14.0, "height_mm": 28.0},
            {"name": "Motor+Prop M3_FL", "mass_g": 60.0, "x_mm": 110.0, "y_mm": -110.0, "z_mm": -14.0, "radius_mm": 14.0, "height_mm": 28.0},
            {"name": "Motor+Prop M4_RR", "mass_g": 60.0, "x_mm": -110.0, "y_mm": 110.0, "z_mm": -14.0, "radius_mm": 14.0, "height_mm": 28.0},
            {"name": "FC + 4in1 ESC + GNSS", "mass_g": 85.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": -10.0, "dims_mm": [45.0, 45.0, 25.0]},
            {"name": "6S 4500mAh LiPo", "mass_g": 620.0, "x_mm": -24.0, "y_mm": 0.0, "z_mm": -24.0, "dims_mm": [140.0, 45.0, 40.0]},
            {"name": "Wiring + Fasteners", "mass_g": 65.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0, "dims_mm": [120.0, 120.0, 15.0]},
        ],
        "rotors": [
            {"id": "M1_FR", "x_mm": 110.0, "y_mm": 110.0, "z_mm": -18.0, "spin": 1, "enabled": True},
            {"id": "M2_RL", "x_mm": -110.0, "y_mm": -110.0, "z_mm": -18.0, "spin": 1, "enabled": True},
            {"id": "M3_FL", "x_mm": 110.0, "y_mm": -110.0, "z_mm": -18.0, "spin": -1, "enabled": True},
            {"id": "M4_RR", "x_mm": -110.0, "y_mm": 110.0, "z_mm": -18.0, "spin": -1, "enabled": True},
        ],
        "propeller": {
            "diameter_in": 7.0,
            "pitch_in": 4.0,
            "blades": 2,
            "solidity": 0.085,
            "cd0": 0.015,
            "kappa_ind": 1.15,
            "max_thrust_g": 1650.0,
            "max_rpm": 21500.0,
        },
        "motor": {
            "kv": 1300.0,
            "r_ohm": 0.075,
            "i0_a": 0.75,
            "max_current_a": 36.0,
            "max_torque_nm": 0.42,
            "tau_s": 0.030,
        },
        "esc": {"efficiency": 0.94, "continuous_a": 45.0, "max_duty": 0.95},
        "battery": {
            "chemistry": "lipo",
            "cells_s": 6,
            "capacity_mah": 4500.0,
            "pack_ir_ohm": 0.024,
            "c_rating_cont": 35.0,
            "dod": 0.80,
        },
        "avionics_power_w": 12.0,
    }


def make_hex_preset() -> dict[str, Any]:
    cfg = make_quad_preset()
    cfg["name"] = "Heavy-Lift 6S Hexacopter (Redundant)"
    cfg["airframe"]["wheelbase_mm"] = 580.0
    cfg["airframe"]["cd_area_front_m2"] = 0.036
    cfg["airframe"]["cd_area_side_m2"] = 0.036
    cfg["airframe"]["cd_area_top_m2"] = 0.075
    cfg["components"] = [
        {"name": "Hex Frame + Arms", "mass_g": 680.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0, "dims_mm": [480.0, 480.0, 22.0]},
        {"name": "Avionics + Telemetry", "mass_g": 130.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": -12.0, "dims_mm": [80.0, 60.0, 30.0]},
        {"name": "6S 8000mAh LiPo", "mass_g": 980.0, "x_mm": -18.0, "y_mm": 0.0, "z_mm": -28.0, "dims_mm": [165.0, 65.0, 48.0]},
    ]
    cfg["payload"]["mass_g"] = 450.0
    cfg["payload"]["x_mm"] = 38.0
    radius_mm = 290.0
    rotors = []
    for idx in range(6):
        ang = math.radians(idx * 60.0)
        mx_mm = round(radius_mm * math.cos(ang), 2)
        my_mm = round(radius_mm * math.sin(ang), 2)
        rotors.append({
            "id": f"M{idx + 1}",
            "x_mm": mx_mm,
            "y_mm": my_mm,
            "z_mm": -18.0,
            "spin": -1 if idx % 2 == 0 else 1,
            "enabled": True,
        })
        cfg["components"].append({"name": f"Motor+Prop M{idx + 1}", "mass_g": 70.0, "x_mm": mx_mm, "y_mm": my_mm, "z_mm": -16.0, "radius_mm": 18.0, "height_mm": 32.0})
    cfg["rotors"] = rotors
    cfg["propeller"].update({"diameter_in": 10.0, "pitch_in": 4.5, "max_thrust_g": 2100.0, "max_rpm": 14500.0})
    cfg["motor"].update({"kv": 850.0, "r_ohm": 0.065, "max_current_a": 38.0, "max_torque_nm": 0.68})
    cfg["battery"].update({"capacity_mah": 8000.0, "pack_ir_ohm": 0.018, "c_rating_cont": 25.0})
    return cfg


def make_coax_preset() -> dict[str, Any]:
    cfg = make_quad_preset()
    cfg["name"] = "Coaxial X8 Heavy Quad"
    cfg["airframe"]["wheelbase_mm"] = 440.0
    cfg["airframe"]["cd_area_front_m2"] = 0.032
    cfg["airframe"]["cd_area_side_m2"] = 0.032
    cfg["airframe"]["cd_area_top_m2"] = 0.055
    cfg["components"] = [
        {"name": "X8 Frame + Arms", "mass_g": 540.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0, "dims_mm": [320.0, 320.0, 20.0]},
        {"name": "Avionics + PDB", "mass_g": 120.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": -12.0, "dims_mm": [75.0, 55.0, 28.0]},
        {"name": "6S 8000mAh LiPo", "mass_g": 980.0, "x_mm": -15.0, "y_mm": 0.0, "z_mm": -28.0, "dims_mm": [165.0, 65.0, 48.0]},
    ]
    cfg["payload"]["mass_g"] = 600.0
    cfg["payload"]["x_mm"] = 25.0
    base = [
        ("U_FR", 155.0, 155.0, -35.0, 1),
        ("U_RL", -155.0, -155.0, -35.0, 1),
        ("U_FL", 155.0, -155.0, -35.0, -1),
        ("U_RR", -155.0, 155.0, -35.0, -1),
        ("L_FR", 155.0, 155.0, 35.0, -1),
        ("L_RL", -155.0, -155.0, 35.0, -1),
        ("L_FL", 155.0, -155.0, 35.0, 1),
        ("L_RR", -155.0, 155.0, 35.0, 1),
    ]
    cfg["rotors"] = [
        {"id": rid, "x_mm": x, "y_mm": y, "z_mm": z, "spin": s, "enabled": True}
        for rid, x, y, z, s in base
    ]
    for rid, x, y, z, _ in base:
        cfg["components"].append({"name": f"Motor+Prop {rid}", "mass_g": 60.0, "x_mm": x, "y_mm": y, "z_mm": z, "radius_mm": 16.0, "height_mm": 28.0})
    cfg["propeller"].update({"diameter_in": 9.0, "pitch_in": 4.5, "max_thrust_g": 1800.0, "max_rpm": 16500.0})
    cfg["motor"].update({"kv": 950.0, "r_ohm": 0.070, "max_current_a": 35.0, "max_torque_nm": 0.55})
    cfg["battery"].update({"capacity_mah": 8000.0, "pack_ir_ohm": 0.018, "c_rating_cont": 25.0})
    return cfg


def get_preset(name: str) -> dict[str, Any]:
    if name == "quad":
        return make_quad_preset()
    if name == "hex":
        return make_hex_preset()
    if name == "coax":
        return make_coax_preset()
    raise ValueError(f"Unknown preset '{name}'")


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


def isa_air_density(
    altitude_m: float,
    temp_c: float | None = None,
    *,
    temp_c_mode: str = "local_oat_c",
) -> float:
    """Return ISA troposphere air density (kg/m^3)."""
    rho, _, _, _ = _resolve_isa(altitude_m, temp_c, temp_c_mode=temp_c_mode)
    return rho


def speed_of_sound(
    altitude_m: float,
    temp_c: float | None = None,
    *,
    temp_c_mode: str = "local_oat_c",
) -> float:
    """Return ISA troposphere speed of sound (m/s)."""
    _, a_sound, _, _ = _resolve_isa(altitude_m, temp_c, temp_c_mode=temp_c_mode)
    return a_sound


def _solve_bus_voltage(v_oc: float, r_pack: float, p_load: float) -> tuple[float, float, bool]:
    """Solve R_pack * I^2 - V_oc * I + P_load = 0 via Citardauq formula.

    Returns (v_bus_v, i_bat_a, collapsed).
    """
    if p_load <= 0.0:
        return (v_oc, 0.0, False)
    if r_pack <= 0.0:
        return (v_oc, p_load / v_oc, False)
    disc = v_oc * v_oc - 4.0 * r_pack * p_load
    if disc < 0.0:
        return (0.0, 0.0, True)
    sqrt_disc = math.sqrt(disc)
    i_bat = (2.0 * p_load) / (v_oc + sqrt_disc)
    v_bus = 0.5 * (v_oc + sqrt_disc)
    return (v_bus, i_bat, False)


def _self_inertia_kg_m2(comp: dict[str, Any], m_kg: float) -> tuple[float, float, float]:
    """Compute local self-inertia (Ixx, Iyy, Izz) using optional dims_mm or radius_mm/height_mm."""
    if "dims_mm" in comp and comp["dims_mm"] is not None:
        dims = comp["dims_mm"]
        if not isinstance(dims, (list, tuple)) or len(dims) != 3:
            raise ValueError(f"Component '{comp.get('name', '?')}' dims_mm must have exactly 3 values [lx, ly, lz].")
        lx, ly, lz = (float(v) / 1000.0 for v in dims)
        if lx < 0.0 or ly < 0.0 or lz < 0.0:
            raise ValueError(f"Component '{comp.get('name', '?')}' dims_mm values must be >= 0.")
        return (
            m_kg * (ly * ly + lz * lz) / 12.0,
            m_kg * (lx * lx + lz * lz) / 12.0,
            m_kg * (lx * lx + ly * ly) / 12.0,
        )
    if "radius_mm" in comp and comp["radius_mm"] is not None:
        r = float(comp["radius_mm"]) / 1000.0
        h = float(comp.get("height_mm", 0.0)) / 1000.0
        if r < 0.0 or h < 0.0:
            raise ValueError(f"Component '{comp.get('name', '?')}' radius_mm/height_mm must be >= 0.")
        ixy = m_kg * (3.0 * r * r + h * h) / 12.0
        iz = 0.5 * m_kg * r * r
        return (ixy, ixy, iz)
    return (0.0, 0.0, 0.0)


def _opt_num(d: dict[str, Any], key: str, default: float) -> float:
    val = d.get(key)
    return default if val is None else float(val)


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


def _fmt_f(val: float, digits: int = 2) -> str:
    v = 0.0 if val == 0.0 else val
    text = f"{v:.{digits}f}"
    if float(text) == 0.0 and text.startswith("-"):
        return text[1:]
    return text


def compute_mass_properties(
    cfg: dict[str, Any],
    payload_g_override: float | None = None,
    payload_x_override: float | None = None,
    payload_y_override: float | None = None,
) -> dict[str, Any]:
    items = list(cfg.get("components") or [])
    for c in items:
        if float(c["mass_g"]) < 0.0:
            raise ValueError(f"Component '{c.get('name', '?')}' mass_g must be >= 0.")

    pl = dict(cfg.get("payload") or {})
    pl_mass = float(payload_g_override if payload_g_override is not None else _opt_num(pl, "mass_g", 0.0))
    if pl_mass < 0.0:
        raise ValueError("Payload mass_g must be >= 0.")
    if pl_mass > 0.0:
        pl_item: dict[str, Any] = {
            "name": pl.get("name", "Payload"),
            "mass_g": pl_mass,
            "x_mm": float(payload_x_override if payload_x_override is not None else _opt_num(pl, "x_mm", 0.0)),
            "y_mm": float(payload_y_override if payload_y_override is not None else _opt_num(pl, "y_mm", 0.0)),
            "z_mm": _opt_num(pl, "z_mm", 0.0),
        }
        if "dims_mm" in pl and pl["dims_mm"] is not None:
            pl_item["dims_mm"] = pl["dims_mm"]
        if "radius_mm" in pl and pl["radius_mm"] is not None:
            pl_item["radius_mm"] = pl["radius_mm"]
            pl_item["height_mm"] = _opt_num(pl, "height_mm", 0.0)
        items.append(pl_item)

    total_g = sum(float(c["mass_g"]) for c in items)
    if total_g < 1e-9:
        raise ValueError("Total mass must be >= 1e-9 g.")

    cg_x = sum(float(c["mass_g"]) * float(c["x_mm"]) for c in items) / total_g
    cg_y = sum(float(c["mass_g"]) * float(c["y_mm"]) for c in items) / total_g
    cg_z = sum(float(c["mass_g"]) * float(c["z_mm"]) for c in items) / total_g

    ixx = iyy = izz = 0.0
    for c in items:
        m_kg = float(c["mass_g"]) / 1000.0
        dx = (float(c["x_mm"]) - cg_x) / 1000.0
        dy = (float(c["y_mm"]) - cg_y) / 1000.0
        dz = (float(c["z_mm"]) - cg_z) / 1000.0
        sx, sy, sz = _self_inertia_kg_m2(c, m_kg)
        ixx += sx + m_kg * (dy * dy + dz * dz)
        iyy += sy + m_kg * (dx * dx + dz * dz)
        izz += sz + m_kg * (dx * dx + dy * dy)

    # Minimum rotational inertia floor so point-mass tables remain numerically physical
    ixx = max(ixx, 1e-4)
    iyy = max(iyy, 1e-4)
    izz = max(izz, 1.5e-4)

    xy_off_mm = math.hypot(cg_x, cg_y)
    wb_mm = _opt_num(cfg.get("airframe") or {}, "wheelbase_mm", 300.0)
    raw_auw_kg = total_g / 1000.0
    return {
        "auw_g": round(total_g, 2) if total_g >= 1.0 else total_g,
        "auw_kg": round(raw_auw_kg, 6) if total_g >= 1.0 else raw_auw_kg,
        "payload_g": round(pl_mass, 2),
        "cg_mm": {"x": round(cg_x, 2), "y": round(cg_y, 2), "z": round(cg_z, 2)},
        "xy_offset_mm": round(xy_off_mm, 2),
        "xy_offset_pct_wb": round((xy_off_mm / wb_mm) * 100.0, 2) if wb_mm > 0 else 0.0,
        "inertia_kg_m2": {"Ixx": round(ixx, 6), "Iyy": round(iyy, 6), "Izz": round(izz, 6)},
    }


def circle_overlap_fraction(d: float, r: float) -> float:
    if d >= 2.0 * r:
        return 0.0
    if d <= 1e-9:
        return 1.0
    cos_a = max(-1.0, min(1.0, d / (2.0 * r)))
    area_inter = 2.0 * (r**2) * math.acos(cos_a) - 0.5 * d * math.sqrt(max(0.0, 4.0 * r * r - d * d))
    return max(0.0, min(1.0, area_inter / (math.pi * r * r)))


def compute_wake_interference(
    rotors: list[dict[str, Any]],
    prop_diam_m: float,
    v_air_body: tuple[float, float, float],
    v_i_ref: float,
    arm_blockage: float,
) -> dict[str, Any]:
    r_prop = prop_diam_m / 2.0
    n = len(rotors)
    kappas = [1.0 + max(0.0, arm_blockage) for _ in rotors]
    min_tip_gap_ratio = float("inf")
    coaxial_pairs = 0
    skewed_impingements = 0
    overlap_collisions: list[str] = []

    vx, vy, vz = v_air_body
    v_xy = math.hypot(vx, vy)
    # Relative wind flowing past body moves upstream->downstream along -v_air_body?
    # Note: v_air_body is aircraft airspeed vector in body frame, so free stream blows along -v_air_body.
    wake_dir_x = (-vx / v_xy) if v_xy > 0.25 else 0.0
    wake_dir_y = (-vy / v_xy) if v_xy > 0.25 else 0.0
    v_down = max(v_i_ref + max(0.0, vz), 0.8)
    skew_tan = v_xy / v_down  # tan(chi)

    for i in range(n):
        ri = rotors[i]
        xi, yi, zi = ri["x_mm"] / 1000.0, ri["y_mm"] / 1000.0, ri["z_mm"] / 1000.0
        for j in range(n):
            if i == j:
                continue
            rj = rotors[j]
            xj, yj, zj = rj["x_mm"] / 1000.0, rj["y_mm"] / 1000.0, rj["z_mm"] / 1000.0
            d_xy = math.hypot(xi - xj, yi - yj)
            dz = abs(zi - zj)

            # 1. Coplanar lateral tip clearance (exclude coaxial pairs stacked vertically)
            is_coax_pair = (dz >= 0.05 * prop_diam_m) and (d_xy < prop_diam_m) and (circle_overlap_fraction(d_xy, r_prop) > 0.05)
            if (not is_coax_pair) and dz < 0.25 * prop_diam_m:
                tip_gap_ratio = (d_xy - prop_diam_m) / prop_diam_m
                min_tip_gap_ratio = min(min_tip_gap_ratio, tip_gap_ratio)
                if tip_gap_ratio < 0.0 and dz < 0.08 * prop_diam_m:
                    if i < j:
                        overlap_collisions.append(f"{ri['id']} overlaps {rj['id']} (s/D={tip_gap_ratio:.2f})")
                elif tip_gap_ratio < 0.30:
                    closeness = 1.0 - max(0.0, tip_gap_ratio) / 0.30
                    kappas[i] += 0.14 * (closeness ** 1.5)

            # 2. Coaxial upper -> lower wake impingement (FRD: +z is DOWN, so j is above i if zj < zi)
            if zj < zi - 0.05 * prop_diam_m and d_xy < prop_diam_m:
                ov = circle_overlap_fraction(d_xy, r_prop)
                if ov > 0.05:
                    coaxial_pairs += 1
                    z_ratio = (zi - zj) / prop_diam_m
                    kappas[i] += ov * (0.28 + 0.12 * math.exp(-z_ratio / 0.5))
                    kappas[j] += ov * 0.03  # mild upstream suction coupling

            # 3. Skewed wake impingement in forward flight / crosswind (j upstream of i)
            if v_xy > 0.5:
                dx_ij = xi - xj
                dy_ij = yi - yj
                proj = dx_ij * wake_dir_x + dy_ij * wake_dir_y
                if proj > 0.20 * prop_diam_m:
                    perp = abs(dx_ij * (-wake_dir_y) + dy_ij * wake_dir_x)
                    # Wake drops vertically by proj / skew_tan; if rotor i is near wake plane, penalize
                    dz_wake_offset = abs((zi - zj) - proj / max(skew_tan, 0.25))
                    if perp < prop_diam_m and dz_wake_offset < 0.85 * prop_diam_m:
                        ov_lat = circle_overlap_fraction(perp, r_prop)
                        decay = math.exp(-proj / (3.0 * prop_diam_m))
                        vert_w = 1.0 - (dz_wake_offset / (0.85 * prop_diam_m))
                        pen = 0.14 * ov_lat * decay * vert_w * min(1.0, v_xy / 8.0)
                        if pen > 0.005:
                            kappas[i] += pen
                            skewed_impingements += 1

    if min_tip_gap_ratio == float("inf"):
        min_tip_gap_ratio = 1.0

    return {
        "per_rotor_kappa": [round(k, 4) for k in kappas],
        "mean_kappa": round(sum(kappas) / len(kappas), 4) if kappas else 1.0,
        "max_kappa": round(max(kappas), 4) if kappas else 1.0,
        "min_tip_clearance_s_over_d": round(min_tip_gap_ratio, 3),
        "coaxial_pairs": coaxial_pairs,
        "skewed_wake_interactions": skewed_impingements,
        "overlap_collisions": overlap_collisions,
    }


def solve_glauert_vi(v_h: float, v_air: float, alpha_rad: float) -> float:
    if alpha_rad < -1e-9:
        raise ValueError(
            f"Negative disk angle of attack alpha_rad={alpha_rad:.4f} enters descent/VRS/autorotation regime "
            "outside Glauert normal-working-state model."
        )
    alpha_eff = 0.0 if alpha_rad < 0.0 else alpha_rad
    if v_h <= 1e-6:
        return 0.0
    if v_air <= 1e-3:
        return v_h
    sin_a = math.sin(alpha_eff)
    v_i = v_h
    vh4 = v_h**4
    v2 = v_air**2
    for _ in range(30):
        f = (v_i**4) + 2.0 * (v_i**3) * v_air * sin_a + (v_i**2) * v2 - vh4
        df = 4.0 * (v_i**3) + 6.0 * (v_i**2) * v_air * sin_a + 2.0 * v_i * v2
        if abs(df) < 1e-9:
            break
        step = f / df
        v_i_next = max(0.05 * v_h, v_i - 0.8 * step)
        if abs(v_i_next - v_i) < 1e-5:
            v_i = v_i_next
            break
        v_i = v_i_next
    return v_i


def rotor_aero_and_motor(
    thrust_n: float,
    rho: float,
    cfg: dict[str, Any],
    kappa_wake: float,
    v_air: float,
    alpha_rad: float,
    v_par: float,
    v_bus_nom: float,
    v_bus_low: float,
    a_sound: float = 340.3,
) -> dict[str, Any]:
    prop = cfg["propeller"]
    mot = cfg["motor"]
    esc = cfg["esc"]

    diam_m = float(prop["diameter_in"]) * 0.0254
    radius_m = diam_m / 2.0
    area = math.pi * radius_m * radius_m
    solidity = float(prop.get("solidity", 0.085))
    cd0 = float(prop.get("cd0", 0.015))
    kappa_ind = float(prop.get("kappa_ind", 1.15))

    t_max_sl_n = (float(prop["max_thrust_g"]) / 1000.0) * G_ACCEL
    omega_max = float(prop["max_rpm"]) * (2.0 * math.pi / 60.0)
    kt_denom = RHO_SL * (omega_max**2) * (diam_m**4)
    if not (math.isfinite(kt_denom) and kt_denom > 0.0 and math.isfinite(area) and area > 0.0):
        raise ValueError("Propeller diameter_in or max_rpm underflowed/overflowed thrust coefficient denominator.")
    k_t = t_max_sl_n / kt_denom
    if not (math.isfinite(k_t) and k_t > 0.0):
        raise ValueError("Computed thrust coefficient k_t is non-positive or non-finite.")

    thrust_n = max(0.0, thrust_n)
    omega = math.sqrt(thrust_n / (k_t * rho * (diam_m**4))) if thrust_n > 0.0 else 0.0
    rpm = omega * 60.0 / (2.0 * math.pi)
    v_tip = omega * radius_m
    tip_mach = v_tip / max(1.0, a_sound)

    if alpha_rad < -1e-9:
        raise ValueError(
            f"Negative disk angle of attack alpha_rad={alpha_rad:.4f} enters descent/VRS/autorotation regime "
            "outside Glauert normal-working-state model."
        )
    alpha_eff = 0.0 if alpha_rad < 0.0 else alpha_rad
    v_h = math.sqrt(thrust_n / (2.0 * rho * area)) if thrust_n > 0.0 else 0.0
    v_i = solve_glauert_vi(v_h, v_air, alpha_eff)
    mu = (v_par / v_tip) if v_tip > 1.0 else 0.0

    p_ind = kappa_ind * kappa_wake * thrust_n * v_i
    p_axial = thrust_n * max(0.0, v_air * math.sin(alpha_eff))
    p_prof = rho * area * (v_tip**3) * (solidity * cd0 / 8.0) * (1.0 + 4.65 * (mu**2))
    p_shaft = p_ind + p_axial + p_prof
    torque_nm = (p_shaft / omega) if omega > 1.0 else 0.0

    kv = float(mot["kv"])
    r_m = float(mot["r_ohm"])
    i0 = float(mot["i0_a"])
    kt_mot = 60.0 / (2.0 * math.pi * kv)

    current_a = (torque_nm / kt_mot) + (i0 if thrust_n > 0.0 else 0.0)
    v_req = (rpm / kv) + current_a * r_m
    esc_eff = float(esc.get("efficiency", 0.94))
    p_elec_w = (v_req * current_a) / esc_eff if thrust_n > 0.0 else 0.0

    max_duty = float(esc.get("max_duty", 0.95))
    v_avail_nom = v_bus_nom * max_duty
    v_avail_low = v_bus_low * max_duty
    throttle_pct = (v_req / v_avail_nom) * 100.0 if v_avail_nom > 0 else 999.0
    motor_eff_pct = (p_shaft / (v_req * current_a)) * 100.0 if (v_req * current_a) > 1e-3 else 0.0

    return {
        "thrust_n": thrust_n,
        "thrust_g": round((thrust_n / G_ACCEL) * 1000.0, 1),
        "rpm": round(rpm, 0),
        "tip_mach": round(tip_mach, 3),
        "v_i_ms": round(v_i, 2),
        "p_axial_w": round(p_axial, 2),
        "p_shaft_w": round(p_shaft, 2),
        "torque_nm": round(torque_nm, 4),
        "current_a": round(current_a, 2),
        "v_req_v": round(v_req, 2),
        "p_elec_w": round(p_elec_w, 2),
        "throttle_pct": round(throttle_pct, 1),
        "motor_eff_pct": round(motor_eff_pct, 1),
        "voltage_margin_nom_v": round(v_avail_nom - v_req, 2),
        "voltage_margin_low_soc_v": round(v_avail_low - v_req, 2),
        "kappa_wake": kappa_wake,
    }


def solve_linear_system(a: list[list[float]], b: list[float]) -> list[float] | None:
    """Solve Ax = b using Gaussian elimination with partial pivoting (4x4)."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-11:
            return None
        m[col], m[piv] = m[piv], m[col]
        div = m[col][col]
        for j in range(col, n + 1):
            m[col][j] /= div
        for r in range(n):
            if r != col and abs(m[r][col]) > 1e-14:
                factor = m[r][col]
                for j in range(col, n + 1):
                    m[r][j] -= factor * m[col][j]
    return [m[i][n] for i in range(n)]


def allocate_min_norm(
    active_rotors: list[dict[str, Any]],
    cg_mm: dict[str, float],
    c_tau: float | list[float],
    u_req: list[float],
) -> tuple[list[float] | None, str | None]:
    """Compute T = B^T (B B^T)^-1 u_req in FRD using scalar or per-rotor c_tau."""
    m = len(active_rotors)
    if m < 4:
        return None, f"Only {m} active rotors (< 4 required for 4-DOF thrust/roll/pitch/yaw trim)."

    c_tau_vec = [float(c) for c in c_tau] if isinstance(c_tau, (list, tuple)) else [float(c_tau)] * m
    if len(c_tau_vec) != m:
        raise ValueError("Length of per-rotor c_tau list must match active rotor count.")

    b_mat: list[list[float]] = [[], [], [], []]
    for idx, r in enumerate(active_rotors):
        rx = (float(r["x_mm"]) - cg_mm["x"]) / 1000.0
        ry = (float(r["y_mm"]) - cg_mm["y"]) / 1000.0
        spin = float(r["spin"])
        b_mat[0].append(1.0)
        b_mat[1].append(-ry)
        b_mat[2].append(rx)
        b_mat[3].append(spin * c_tau_vec[idx])

    bbt = [[sum(b_mat[i][k] * b_mat[j][k] for k in range(m)) for j in range(4)] for i in range(4)]
    lam = solve_linear_system(bbt, u_req)
    if lam is None:
        return None, "Control allocation matrix is singular (uncontrollable yaw/roll/pitch coupling)."

    thrusts = [sum(b_mat[i][k] * lam[i] for i in range(4)) for k in range(m)]
    if any(t < -1e-3 for t in thrusts):
        return None, "Required CG/moment trim demands negative (reverse) thrust on one or more rotors."
    return [max(0.0, t) for t in thrusts], None


def _ensure_finite_args(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise ValueError(f"Argument '{key}' must be a finite number.")
        if isinstance(val, list):
            for item in val:
                if isinstance(item, float) and not math.isfinite(item):
                    raise ValueError(f"Argument '{key}' must contain only finite numbers.")


def _ensure_finite_json(obj: Any, path: str = "config") -> None:
    if isinstance(obj, float) and not math.isfinite(obj):
        raise ValueError(f"{path} contains non-finite value ({obj}).")
    if isinstance(obj, dict):
        for k, v in obj.items():
            _ensure_finite_json(v, f"{path}.{k}")
    elif isinstance(obj, list):
        for idx, v in enumerate(obj):
            _ensure_finite_json(v, f"{path}[{idx}]")


MAX_SWEEP_STEPS = 10_000
MAX_SIM_STEPS = 200_000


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


def validate_cfg(cfg: dict[str, Any]) -> None:
    """Validate propulsion, electrical, rotor topology, and airframe parameters."""
    if not isinstance(cfg, dict):
        raise ValueError("Config root must be a JSON object.")
    _ensure_finite_json(cfg)

    rotors = cfg.get("rotors")
    if not isinstance(rotors, list) or len(rotors) == 0:
        raise ValueError("rotors must be a non-empty list.")
    seen_ids: set[str] = set()
    for idx, r in enumerate(rotors):
        if not isinstance(r, dict):
            raise ValueError(f"rotors[{idx}] must be a JSON object.")
        rid = str(r.get("id", "")).strip()
        if not rid:
            raise ValueError(f"rotors[{idx}].id must be a non-empty string.")
        if rid in seen_ids:
            raise ValueError(f"Duplicate rotor id '{rid}'.")
        seen_ids.add(rid)
        _as_num(r["x_mm"], f"rotors[{idx}].x_mm")
        _as_num(r["y_mm"], f"rotors[{idx}].y_mm")
        _as_num(r["z_mm"], f"rotors[{idx}].z_mm")
        if "enabled" in r and not isinstance(r["enabled"], bool):
            raise ValueError(f"rotors[{idx}].enabled must be a boolean.")
        spin = r.get("spin")
        if spin not in (-1, 1) or isinstance(spin, bool):
            raise ValueError(f"rotors[{idx}] ('{rid}') spin must be -1 or 1.")

    if "components" in cfg and cfg["components"] is not None:
        if not isinstance(cfg["components"], list):
            raise ValueError("components must be a list.")
        for idx, c in enumerate(cfg["components"]):
            if not isinstance(c, dict):
                raise ValueError(f"components[{idx}] must be a JSON object.")
            _as_num(c["mass_g"], f"components[{idx}].mass_g")
            _as_num(c["x_mm"], f"components[{idx}].x_mm")
            _as_num(c["y_mm"], f"components[{idx}].y_mm")
            _as_num(c["z_mm"], f"components[{idx}].z_mm")

    if "environment" in cfg and cfg["environment"] is not None:
        env = _require_dict(cfg["environment"], "environment")
        if env.get("altitude_m") is not None:
            _as_num(env["altitude_m"], "environment.altitude_m")
        if env.get("temp_c") is not None:
            _as_num(env["temp_c"], "environment.temp_c")
        if env.get("temp_c_mode") is not None and env.get("temp_c_mode") not in VALID_TEMP_MODES:
            raise ValueError(f"environment.temp_c_mode must be one of {VALID_TEMP_MODES}, got {env['temp_c_mode']!r}.")

    if "payload" in cfg and cfg["payload"] is not None:
        pl = _require_dict(cfg["payload"], "payload")
        if pl.get("mass_g") is not None and _as_num(pl["mass_g"], "payload.mass_g") < 0.0:
            raise ValueError("payload.mass_g must be >= 0.")
        if pl.get("cd_area_front_m2") is not None and _as_num(pl["cd_area_front_m2"], "payload.cd_area_front_m2") < 0.0:
            raise ValueError("payload.cd_area_front_m2 must be >= 0.")
        if pl.get("cd_area_top_m2") is not None and _as_num(pl["cd_area_top_m2"], "payload.cd_area_top_m2") < 0.0:
            raise ValueError("payload.cd_area_top_m2 must be >= 0.")

    prop = _require_dict(cfg["propeller"], "propeller")
    if _as_num(prop["diameter_in"], "propeller.diameter_in") <= 0.0:
        raise ValueError("propeller.diameter_in must be > 0.")
    if _as_num(prop["max_thrust_g"], "propeller.max_thrust_g") <= 0.0:
        raise ValueError("propeller.max_thrust_g must be > 0.")
    if _as_num(prop["max_rpm"], "propeller.max_rpm") <= 0.0:
        raise ValueError("propeller.max_rpm must be > 0.")
    if _as_num(prop.get("solidity", 0.085), "propeller.solidity") <= 0.0:
        raise ValueError("propeller.solidity must be > 0.")
    if _as_num(prop.get("cd0", 0.015), "propeller.cd0") < 0.0:
        raise ValueError("propeller.cd0 must be >= 0.")
    if _as_num(prop.get("kappa_ind", 1.15), "propeller.kappa_ind") < 1.0:
        raise ValueError("propeller.kappa_ind must be >= 1.0.")

    mot = _require_dict(cfg["motor"], "motor")
    if _as_num(mot["kv"], "motor.kv") <= 0.0:
        raise ValueError("motor.kv must be > 0.")
    if _as_num(mot["r_ohm"], "motor.r_ohm") < 0.0:
        raise ValueError("motor.r_ohm must be >= 0.")
    if _as_num(mot["i0_a"], "motor.i0_a") < 0.0:
        raise ValueError("motor.i0_a must be >= 0.")
    if _as_num(mot["max_current_a"], "motor.max_current_a") <= 0.0:
        raise ValueError("motor.max_current_a must be > 0.")
    if mot.get("max_torque_nm") is not None and _as_num(mot["max_torque_nm"], "motor.max_torque_nm") <= 0.0:
        raise ValueError("motor.max_torque_nm must be > 0.")
    if mot.get("tau_s") is not None and _as_num(mot["tau_s"], "motor.tau_s") <= 0.0:
        raise ValueError("motor.tau_s must be > 0.")

    esc = _require_dict(cfg["esc"], "esc")
    esc_eff = _as_num(esc.get("efficiency", 0.94), "esc.efficiency")
    if not (0.0 < esc_eff <= 1.0):
        raise ValueError("esc.efficiency must be in (0, 1].")
    if _as_num(esc["continuous_a"], "esc.continuous_a") <= 0.0:
        raise ValueError("esc.continuous_a must be > 0.")
    max_duty = _as_num(esc.get("max_duty", 0.95), "esc.max_duty")
    if not (0.0 < max_duty <= 1.0):
        raise ValueError("esc.max_duty must be in (0, 1].")

    bat = _require_dict(cfg["battery"], "battery")
    if _as_int(bat["cells_s"], "battery.cells_s") <= 0:
        raise ValueError("battery.cells_s must be > 0.")
    if _as_num(bat["capacity_mah"], "battery.capacity_mah") <= 0.0:
        raise ValueError("battery.capacity_mah must be > 0.")
    if _as_num(bat.get("pack_ir_ohm", 0.02), "battery.pack_ir_ohm") < 0.0:
        raise ValueError("battery.pack_ir_ohm must be >= 0.")
    dod = _as_num(bat.get("dod", 0.80), "battery.dod")
    if not (0.0 < dod <= 1.0):
        raise ValueError("battery.dod must be in (0, 1].")
    if bat.get("c_rating_cont") is not None and _as_num(bat["c_rating_cont"], "battery.c_rating_cont") <= 0.0:
        raise ValueError("battery.c_rating_cont must be > 0.")
    if bat.get("c_rating_burst") is not None and _as_num(bat["c_rating_burst"], "battery.c_rating_burst") <= 0.0:
        raise ValueError("battery.c_rating_burst must be > 0.")

    af_raw = cfg.get("airframe")
    af = _require_dict({} if af_raw is None else af_raw, "airframe")
    if af.get("wheelbase_mm") is not None and _as_num(af["wheelbase_mm"], "airframe.wheelbase_mm") <= 0.0:
        raise ValueError("airframe.wheelbase_mm must be > 0.")
    if _as_num(af.get("arm_blockage_factor", 0.03), "airframe.arm_blockage_factor") < 0.0:
        raise ValueError("airframe.arm_blockage_factor must be >= 0.")
    for cd_key in ("cd_area_front_m2", "cd_area_side_m2", "cd_area_top_m2"):
        if af.get(cd_key) is not None and _as_num(af[cd_key], f"airframe.{cd_key}") < 0.0:
            raise ValueError(f"airframe.{cd_key} must be >= 0.")
    if _as_num(cfg.get("avionics_power_w", 12.0), "avionics_power_w") < 0.0:
        raise ValueError("avionics_power_w must be >= 0.")


def solve_static_trim(
    cfg: dict[str, Any],
    airspeed_ms: float | None = None,
    wind_ms: float = 0.0,
    wind_dir_deg: float = 0.0,
    altitude_m: float | None = None,
    payload_g: float | None = None,
    payload_x_mm: float | None = None,
    payload_y_mm: float | None = None,
    fail_rotor: str | None = None,
    groundspeed_ms: float | None = None,
) -> dict[str, Any]:
    validate_cfg(cfg)
    env = cfg.get("environment") or {}
    alt = float(altitude_m if altitude_m is not None else _opt_num(env, "altitude_m", 0.0))
    temp_c = env.get("temp_c")
    temp_c_f = None if temp_c is None else float(temp_c)
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho, a_sound, temp_local_c, isa_deviation_c = _resolve_isa(alt, temp_c_f, temp_c_mode=temp_c_mode)
    env_out = {
        "altitude_m": alt,
        "temp_c": temp_c_f,
        "temp_local_c": round(temp_local_c, 2),
        "isa_deviation_c": round(isa_deviation_c, 2),
        "temp_c_convention": temp_c_mode,
        "rho_kg_m3": round(rho, 4),
        "speed_of_sound_ms": round(a_sound, 2),
    }

    mass_props = compute_mass_properties(cfg, payload_g, payload_x_mm, payload_y_mm)
    weight_n = mass_props["auw_kg"] * G_ACCEL

    active_rotors = []
    for r in cfg["rotors"]:
        if not r.get("enabled", True):
            continue
        if fail_rotor and r["id"] == fail_rotor:
            continue
        active_rotors.append(dict(r))

    if fail_rotor and len(active_rotors) == len([r for r in cfg["rotors"] if r.get("enabled", True)]):
        raise ValueError(f"Rotor id '{fail_rotor}' not found among enabled rotors.")

    if len(active_rotors) == 0:
        return {
            "name": cfg.get("name", "UAV"),
            "feasible": False,
            "verdict": "INFEASIBLE",
            "reason": "No active rotors enabled.",
            "mass": mass_props,
            "environment": env_out,
            "aero": {"groundspeed_ms": 0.0, "airspeed_ms": 0.0, "wind_ms": round(wind_ms, 2), "air_rel_ms": 0.0, "drag_n": 0.0, "tilt_deg": 0.0},
            "wake_interference": compute_wake_interference([], 0.1, (0.0, 0.0, 0.0), 1.0, 0.0),
            "rotors": [],
            "warnings": ["No active rotors enabled."],
        }

    # Air-relative ground+wind velocity vector in NED horizontal plane.
    # wind_dir_deg = 0 -> headwind blowing toward -X (from North), increasing relative airspeed along +X.
    if wind_ms < 0.0:
        raise ValueError("wind_ms must be >= 0.")
    if airspeed_ms is not None and groundspeed_ms is not None:
        raise ValueError("Specify at most one of airspeed_ms or groundspeed_ms, not both.")
    w_rad = math.radians(wind_dir_deg)
    if airspeed_ms is not None:
        if airspeed_ms < 0.0:
            raise ValueError("airspeed_ms must be >= 0.")
        vx_air = float(airspeed_ms)
        vy_air = 0.0
        v_air_xy = abs(vx_air)
        v_gnd = math.hypot(vx_air - wind_ms * math.cos(w_rad), -wind_ms * math.sin(w_rad))
    else:
        v_gnd = float(groundspeed_ms) if groundspeed_ms is not None else 0.0
        vx_air = v_gnd + wind_ms * math.cos(w_rad)
        vy_air = wind_ms * math.sin(w_rad)
        v_air_xy = math.hypot(vx_air, vy_air)

    af = cfg.get("airframe") or {}
    pl = cfg.get("payload") or {}
    cda_f = _opt_num(af, "cd_area_front_m2", 0.02) + (_opt_num(pl, "cd_area_front_m2", 0.0) if mass_props["payload_g"] > 0 else 0.0)
    cda_s = _opt_num(af, "cd_area_side_m2", 0.02) + (_opt_num(pl, "cd_area_front_m2", 0.0) if mass_props["payload_g"] > 0 else 0.0)
    cda_t = _opt_num(af, "cd_area_top_m2", 0.04) + (_opt_num(pl, "cd_area_top_m2", 0.0) if mass_props["payload_g"] > 0 else 0.0)

    # Fixed-point trim iteration for tilt and parasitic drag
    pitch_rad = 0.0
    roll_rad = 0.0
    drag_n = 0.0
    t_total_req = weight_n
    for _ in range(8):
        sin_tilt = min(0.95, drag_n / max(t_total_req, 1.0))
        tilt_rad = math.asin(sin_tilt)
        # Effective drag area blends frontal/side quadratically (ellipsoidal) with top area as drone pitches into wind
        cda_horiz = (
            (cda_f * (vx_air * vx_air) + cda_s * (vy_air * vy_air)) / (v_air_xy * v_air_xy)
            if v_air_xy > 1e-6
            else cda_f
        )
        cda_eff = cda_horiz * math.cos(tilt_rad) + cda_t * abs(math.sin(tilt_rad))
        drag_n = 0.5 * rho * cda_eff * (v_air_xy**2)
        t_total_req = math.hypot(weight_n, drag_n)
        if v_air_xy > 1e-6:
            d_x = drag_n * (vx_air / v_air_xy)
            d_y = drag_n * (vy_air / v_air_xy)
            pitch_rad = -math.atan2(d_x, weight_n)
            roll_rad = math.atan2(d_y, math.hypot(weight_n, d_x))
        else:
            pitch_rad = 0.0
            roll_rad = 0.0

    tilt_deg = math.degrees(math.atan2(drag_n, weight_n))
    # Air velocity in body FRD frame via exact ZYX Euler rotation
    rot_trim = euler_zyx_to_rot(roll_rad, pitch_rad, 0.0)
    v_rel_b = mat_t_vec(rot_trim, (vx_air, vy_air, 0.0))
    v_par = math.hypot(v_rel_b[0], v_rel_b[1])
    v_perp = max(0.0, -v_rel_b[2])  # downward flow through tilted rotor disk
    alpha_rad = math.radians(tilt_deg)
    v_air_body = (v_rel_b[0], v_rel_b[1], v_perp)

    diam_m = float(cfg["propeller"]["diameter_in"]) * 0.0254
    area_disk = math.pi * (diam_m / 2.0) ** 2
    t_nom_each = t_total_req / max(1, len(active_rotors))
    v_h_ref = math.sqrt(t_nom_each / (2.0 * rho * area_disk)) if t_nom_each > 0 else 1.0
    v_i_ref = solve_glauert_vi(v_h_ref, v_air_xy, alpha_rad)

    wake = compute_wake_interference(
        active_rotors,
        diam_m,
        v_air_body,
        v_i_ref,
        float(af.get("arm_blockage_factor", 0.03)),
    )

    bat = cfg["battery"]
    chem = str(bat.get("chemistry", "lipo")).lower()
    if chem not in CELL_SPECS:
        raise ValueError(f"Unsupported battery chemistry '{chem}'. Use lipo, lihv, or liion.")
    v_cell_nom, v_cell_low, _ = CELL_SPECS[chem]
    cells_s = int(bat["cells_s"])
    pack_ir = float(bat.get("pack_ir_ohm", 0.02))
    v_oc_nom = cells_s * v_cell_nom
    v_oc_low = cells_s * v_cell_low

    # Reference torque-to-thrust ratio at nominal thrust
    ref_aero = rotor_aero_and_motor(
        t_nom_each, rho, cfg, wake["mean_kappa"], v_air_xy, alpha_rad, v_par, v_oc_nom, v_oc_low, a_sound
    )
    c_tau_ref = (ref_aero["torque_nm"] / t_nom_each) if t_nom_each > 1e-6 else 0.015
    c_tau_list = [c_tau_ref] * len(active_rotors)

    # Coupled outer fixed-point loop: per-rotor c_tau_i (yaw balance under coaxial/asymmetric wake) + closed-form Citardauq bus sag
    v_bus_nom = v_oc_nom
    v_bus_low = v_oc_low
    nom_collapsed = False
    low_collapsed = False
    i_tot = 0.0
    rotor_rows: list[dict[str, Any]] = []
    thrusts_n: list[float] | None = None
    alloc_err: str | None = None
    p_av_w = float(cfg.get("avionics_power_w", 12.0))

    for _ in range(6):
        thrusts_n, alloc_err = allocate_min_norm(active_rotors, mass_props["cg_mm"], c_tau_list, [t_total_req, 0.0, 0.0, 0.0])
        if thrusts_n is None:
            break
        rotor_rows = []
        new_c_tau: list[float] = []
        for idx, r in enumerate(active_rotors):
            res = rotor_aero_and_motor(
                thrusts_n[idx],
                rho,
                cfg,
                wake["per_rotor_kappa"][idx],
                v_air_xy,
                alpha_rad,
                v_par,
                v_bus_nom,
                v_bus_low,
                a_sound,
            )
            res["id"] = r["id"]
            res["spin"] = r["spin"]
            rotor_rows.append(res)
            if thrusts_n[idx] > 1e-3:
                new_c_tau.append(max(1e-4, res["torque_nm"] / thrusts_n[idx]))
            else:
                new_c_tau.append(c_tau_list[idx])
        c_tau_list = new_c_tau
        p_tot_w = sum(rr["p_elec_w"] for rr in rotor_rows) + p_av_w
        v_bus_nom, i_tot, nom_collapsed = _solve_bus_voltage(v_oc_nom, pack_ir, p_tot_w)
        v_bus_low, _, low_collapsed = _solve_bus_voltage(v_oc_low, pack_ir, p_tot_w)

    if thrusts_n is None:
        return {
            "name": cfg.get("name", "UAV"),
            "feasible": False,
            "verdict": "INFEASIBLE",
            "reason": alloc_err,
            "mass": mass_props,
            "environment": env_out,
            "aero": {
                "groundspeed_ms": round(v_gnd, 2),
                "airspeed_ms": round(v_air_xy, 2),
                "wind_ms": round(wind_ms, 2),
                "air_rel_ms": round(v_air_xy, 2),
                "drag_n": round(drag_n, 2),
                "tilt_deg": round(tilt_deg, 1),
            },
            "wake_interference": wake,
            "rotors": [],
            "warnings": [alloc_err or "Trim infeasible"],
        }

    # Final pass so every rotor's voltage margins and throttle match the converged bus voltages exactly
    rotor_rows = []
    for idx, r in enumerate(active_rotors):
        res = rotor_aero_and_motor(
            thrusts_n[idx],
            rho,
            cfg,
            wake["per_rotor_kappa"][idx],
            v_air_xy,
            alpha_rad,
            v_par,
            v_bus_nom,
            v_bus_low,
            a_sound,
        )
        res["id"] = r["id"]
        res["spin"] = r["spin"]
        rotor_rows.append(res)

    p_elec_tot = sum(rr["p_elec_w"] for rr in rotor_rows) + p_av_w
    v_bus_nom, i_tot, nom_collapsed = _solve_bus_voltage(v_oc_nom, pack_ir, p_elec_tot)
    v_bus_low, _, low_collapsed = _solve_bus_voltage(v_oc_low, pack_ir, p_elec_tot)
    if nom_collapsed:
        v_bus_nom = 0.0
        i_tot = 0.0
    if low_collapsed:
        v_bus_low = 0.0
    pack_ir_loss_w = 0.0 if nom_collapsed else (i_tot**2) * pack_ir
    cap_ah = float(bat["capacity_mah"]) / 1000.0
    bat_c_cont = _opt_num(bat, "c_rating_cont", 999.0)
    bat_c_burst = _opt_num(bat, "c_rating_burst", bat_c_cont * 1.5)
    bat_cont_a = cap_ah * bat_c_cont
    bat_burst_a = cap_ah * bat_c_burst
    usable_wh = v_bus_nom * cap_ah * float(bat.get("dod", 0.80))
    flight_time_min = 0.0 if (nom_collapsed or p_elec_tot <= 0.0) else (usable_wh / p_elec_tot) * 60.0

    t_max_per_rotor_n = (float(cfg["propeller"]["max_thrust_g"]) / 1000.0) * G_ACCEL * (rho / RHO_SL)
    max_loaded_n = max(rr["thrust_n"] for rr in rotor_rows)
    twr_effective = (len(active_rotors) * t_max_per_rotor_n) / weight_n
    peak_throttle = max(rr["throttle_pct"] for rr in rotor_rows)
    peak_torque = max(rr["torque_nm"] for rr in rotor_rows)
    peak_current = max(rr["current_a"] for rr in rotor_rows)
    peak_rpm = max(rr["rpm"] for rr in rotor_rows)
    peak_tip_mach = max(rr["tip_mach"] for rr in rotor_rows)
    min_v_margin_nom = min(rr["voltage_margin_nom_v"] for rr in rotor_rows)
    min_v_margin_low = min(rr["voltage_margin_low_soc_v"] for rr in rotor_rows)
    net_yaw_nm = sum(rr["spin"] * rr["torque_nm"] for rr in rotor_rows)

    warnings: list[str] = []
    critical = False
    if wake["overlap_collisions"]:
        critical = True
        warnings.extend(wake["overlap_collisions"])
    if max_loaded_n > t_max_per_rotor_n:
        critical = True
        warnings.append(f"Peak rotor thrust ({max_loaded_n/G_ACCEL*1000:.0f} g) exceeds air-density-adjusted max ({t_max_per_rotor_n/G_ACCEL*1000:.0f} g).")
    max_rpm_lim = float(cfg["propeller"].get("max_rpm", 1e9))
    if peak_rpm > max_rpm_lim * 1.001:
        critical = True
        warnings.append(f"Peak rotor RPM ({peak_rpm:.0f}) exceeds propeller max RPM ({max_rpm_lim:.0f}).")
    if nom_collapsed:
        critical = True
        p_max_nom = (v_oc_nom * v_oc_nom) / (4.0 * pack_ir) if pack_ir > 0.0 else 0.0
        warnings.append(
            f"Battery voltage collapse at nominal SoC: P_elec={p_elec_tot:.1f} W exceeds max transfer "
            f"P_max={p_max_nom:.1f} W at R_pack={pack_ir:.4f} ohm."
        )
    elif v_bus_nom <= 0.5 * v_oc_nom:
        critical = True
        warnings.append(f"Battery voltage collapse ({v_bus_nom:.2f} V <= 50% of {v_oc_nom:.2f} V open-circuit).")
    elif (v_bus_nom / cells_s) < CELL_CRIT_V[chem]:
        critical = True
        warnings.append(
            f"Sagged bus voltage {v_bus_nom:.2f} V ({v_bus_nom / cells_s:.2f} V/cell) is below critical cutoff ({CELL_CRIT_V[chem]:.2f} V/cell)."
        )
    if low_collapsed:
        p_max_low = (v_oc_low * v_oc_low) / (4.0 * pack_ir) if pack_ir > 0.0 else 0.0
        warnings.append(
            f"Battery voltage collapse at low SoC: P_elec={p_elec_tot:.1f} W exceeds max transfer "
            f"P_max={p_max_low:.1f} W at R_pack={pack_ir:.4f} ohm."
        )
    if min_v_margin_nom < 0:
        critical = True
        warnings.append(f"Motor voltage saturation at nominal bus ({min_v_margin_nom:.2f} V margin).")
    elif min_v_margin_low < 0:
        warnings.append(f"Motor reaches voltage saturation at low SoC ({min_v_margin_low:.2f} V margin).")
    mot_max_i = float(cfg["motor"].get("max_current_a", 999.0))
    if peak_current > mot_max_i:
        critical = True
        warnings.append(f"Peak motor current ({peak_current:.1f} A) exceeds motor max ({mot_max_i:.1f} A).")
    if peak_current > float(cfg["esc"]["continuous_a"]):
        critical = True
        warnings.append(f"Peak motor current ({peak_current:.1f} A) exceeds ESC continuous ({cfg['esc']['continuous_a']} A).")
    if i_tot > bat_burst_a:
        critical = True
        warnings.append(f"Total battery current ({i_tot:.1f} A) exceeds battery burst rating ({bat_burst_a:.1f} A).")
    elif i_tot > bat_cont_a:
        critical = True
        warnings.append(f"Total battery current ({i_tot:.1f} A) exceeds battery continuous rating ({bat_cont_a:.1f} A).")
    mot_max_torque = _opt_num(cfg["motor"], "max_torque_nm", 999.0)
    if peak_torque > mot_max_torque:
        critical = True
        warnings.append(f"Peak motor torque ({peak_torque:.3f} N·m) exceeds motor max ({mot_max_torque} N·m).")
    if abs(net_yaw_nm) > 0.01:
        warnings.append(f"Unbalanced residual yaw torque ({_fmt_f(net_yaw_nm, 4)} N·m > 0.01 N·m).")
    if peak_tip_mach > 0.70:
        warnings.append(f"Propeller tip Mach ({peak_tip_mach:.3f}) exceeds 0.70 compressibility/noise limit.")
    if any(rr["thrust_n"] < 1e-3 for rr in rotor_rows):
        warnings.append("One or more rotors trimmed near 0 N (reduced yaw/attitude control authority).")
    if mass_props["xy_offset_pct_wb"] > 3.0:
        warnings.append(f"CG offset {mass_props['xy_offset_pct_wb']:.1f}% of wheelbase (> 3% target).")
    if wake["min_tip_clearance_s_over_d"] < 0.10:
        warnings.append(f"Tight lateral rotor tip clearance s/D={wake['min_tip_clearance_s_over_d']:.2f} (< 0.10).")
    if peak_throttle > 75.0:
        warnings.append(f"Max-loaded rotor throttle is {peak_throttle:.1f}% (> 75% leaves low maneuver headroom).")

    verdict = "REDESIGN" if critical else ("CAUTION" if warnings else "PASS")

    return {
        "name": cfg.get("name", "UAV"),
        "feasible": True,
        "verdict": verdict,
        "mass": mass_props,
        "environment": env_out,
        "aero": {
            "groundspeed_ms": round(v_gnd, 2),
            "airspeed_ms": round(v_air_xy, 2),
            "wind_ms": round(wind_ms, 2),
            "air_rel_ms": round(v_air_xy, 2),
            "drag_n": round(drag_n, 2),
            "pitch_deg": round(math.degrees(pitch_rad), 1),
            "roll_deg": round(math.degrees(roll_rad), 1),
            "tilt_deg": round(tilt_deg, 1),
        },
        "wake_interference": wake,
        "summary": {
            "active_rotors": len(active_rotors),
            "twr_effective": round(twr_effective, 2),
            "total_thrust_n": round(sum(rr["thrust_n"] for rr in rotor_rows), 2),
            "max_rotor_throttle_pct": round(peak_throttle, 1),
            "peak_motor_torque_nm": round(peak_torque, 4),
            "peak_motor_current_a": round(peak_current, 2),
            "peak_rpm": round(peak_rpm, 0),
            "peak_tip_mach": round(peak_tip_mach, 3),
            "net_yaw_torque_nm": round(net_yaw_nm, 5),
            "v_bus_nom_sag_v": round(v_bus_nom, 2),
            "v_bus_low_sag_v": round(v_bus_low, 2),
            "min_voltage_margin_nom_v": round(min_v_margin_nom, 2),
            "min_voltage_margin_low_v": round(min_v_margin_low, 2),
            "battery_cont_a": round(bat_cont_a, 1),
            "pack_ir_loss_w": round(pack_ir_loss_w, 2),
            "total_current_a": round(i_tot, 2),
            "total_power_w": round(p_elec_tot, 1),
            "endurance_min": round(flight_time_min, 1),
        },
        "rotors": rotor_rows,
        "warnings": warnings,
    }


def run_payload_sweep(
    cfg: dict[str, Any],
    max_payload_g: float,
    steps: int,
    payload_x_mm: float | None,
    payload_y_mm: float | None,
    altitude_m: float | None,
) -> dict[str, Any]:
    if steps < 1 or steps > MAX_SWEEP_STEPS:
        raise ValueError(f"steps must be in [1, {MAX_SWEEP_STEPS}].")
    if max_payload_g < 0.0:
        raise ValueError("max_payload_g must be >= 0.")
    rows = []
    max_safe_g = 0.0
    for i in range(steps + 1):
        p_g = (max_payload_g * i) / steps
        res = solve_static_trim(
            cfg,
            altitude_m=altitude_m,
            payload_g=p_g,
            payload_x_mm=payload_x_mm,
            payload_y_mm=payload_y_mm,
        )
        if res["feasible"]:
            s = res["summary"]
            row = {
                "payload_g": round(p_g, 1),
                "auw_g": res["mass"]["auw_g"],
                "cg_x_mm": res["mass"]["cg_mm"]["x"],
                "cg_y_mm": res["mass"]["cg_mm"]["y"],
                "twr": s["twr_effective"],
                "max_throttle_pct": s["max_rotor_throttle_pct"],
                "peak_torque_nm": s["peak_motor_torque_nm"],
                "total_power_w": s["total_power_w"],
                "endurance_min": s["endurance_min"],
                "verdict": res["verdict"],
            }
            if res["verdict"] in ("PASS", "CAUTION"):
                max_safe_g = p_g
        else:
            row = {
                "payload_g": round(p_g, 1),
                "auw_g": res["mass"]["auw_g"],
                "cg_x_mm": res["mass"]["cg_mm"]["x"],
                "cg_y_mm": res["mass"]["cg_mm"]["y"],
                "twr": 0.0,
                "max_throttle_pct": 999.0,
                "peak_torque_nm": 0.0,
                "total_power_w": 0.0,
                "endurance_min": 0.0,
                "verdict": "INFEASIBLE",
            }
        rows.append(row)
    return {"name": cfg.get("name", "UAV"), "max_safe_payload_g": round(max_safe_g, 1), "rows": rows}


def run_speed_sweep(
    cfg: dict[str, Any],
    max_speed_ms: float,
    step_ms: float,
    headwind_ms: float,
    altitude_m: float | None,
    payload_g: float | None,
) -> dict[str, Any]:
    if step_ms <= 0.0:
        raise ValueError("step_ms must be > 0.")
    if max_speed_ms < 0.0:
        raise ValueError("max_speed_ms must be >= 0.")
    n_steps_f = max_speed_ms / step_ms
    if not math.isfinite(n_steps_f) or n_steps_f > MAX_SWEEP_STEPS:
        raise ValueError(
            f"Speed sweep requires too many steps (>{MAX_SWEEP_STEPS}); increase --step-ms or reduce --max-speed-ms."
        )
    n_steps = int(math.floor(n_steps_f + 1e-9))
    rows = []
    best_endurance = -1.0
    v_be = 0.0
    max_range_km = 0.0
    v_br = 0.0
    v_max_feasible = 0.0

    for i in range(n_steps + 1):
        v_gnd = i * step_ms
        res = solve_static_trim(
            cfg,
            groundspeed_ms=v_gnd,
            wind_ms=headwind_ms,
            wind_dir_deg=0.0,
            altitude_m=altitude_m,
            payload_g=payload_g,
        )
        v_air_rel = res["aero"]["air_rel_ms"]
        if res["feasible"]:
            s = res["summary"]
            end_min = s["endurance_min"]
            rng_km = v_gnd * (end_min * 60.0) / 1000.0
            if res["verdict"] in ("PASS", "CAUTION"):
                v_max_feasible = v_gnd
                if end_min > best_endurance:
                    best_endurance = end_min
                    v_be = v_gnd
                if rng_km > max_range_km:
                    max_range_km = rng_km
                    v_br = v_gnd
            rows.append({
                "groundspeed_ms": round(v_gnd, 1),
                "air_rel_ms": round(v_air_rel, 1),
                "airspeed_ms": round(v_air_rel, 1),
                "drag_n": res["aero"]["drag_n"],
                "tilt_deg": res["aero"]["tilt_deg"],
                "max_kappa_wake": res["wake_interference"]["max_kappa"],
                "max_throttle_pct": s["max_rotor_throttle_pct"],
                "total_power_w": s["total_power_w"],
                "endurance_min": end_min,
                "range_km": round(rng_km, 2),
                "verdict": res["verdict"],
            })
        else:
            rows.append({
                "groundspeed_ms": round(v_gnd, 1),
                "air_rel_ms": round(v_air_rel, 1),
                "airspeed_ms": round(v_air_rel, 1),
                "drag_n": res["aero"]["drag_n"],
                "tilt_deg": res["aero"]["tilt_deg"],
                "max_kappa_wake": res["wake_interference"]["max_kappa"],
                "max_throttle_pct": 999.0,
                "total_power_w": 0.0,
                "endurance_min": 0.0,
                "range_km": 0.0,
                "verdict": "INFEASIBLE",
            })

    return {
        "name": cfg.get("name", "UAV"),
        "headwind_ms": headwind_ms,
        "v_best_endurance_ms": round(v_be, 1),
        "v_best_range_ms": round(v_br, 1),
        "max_range_km": round(max_range_km, 2),
        "v_max_feasible_ms": round(v_max_feasible, 1),
        "rows": rows,
    }


def euler_zyx_to_rot(phi: float, theta: float, psi: float) -> tuple[tuple[float, float, float], ...]:
    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cs, ss = math.cos(psi), math.sin(psi)
    return (
        (cs * ct, cs * st * sp - ss * cp, cs * st * cp + ss * sp),
        (ss * ct, ss * st * sp + cs * cp, ss * st * cp - cs * sp),
        (-st, ct * sp, ct * cp),
    )


def mat_t_vec(r: tuple[tuple[float, float, float], ...], v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        r[0][0] * v[0] + r[1][0] * v[1] + r[2][0] * v[2],
        r[0][1] * v[0] + r[1][1] * v[1] + r[2][1] * v[2],
        r[0][2] * v[0] + r[1][2] * v[1] + r[2][2] * v[2],
    )


def mat_vec(r: tuple[tuple[float, float, float], ...], v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    )


def _open_safe_output_path(path: Path, force: bool) -> Any:
    if path.is_symlink():
        raise ValueError(f"Refusing to write through symlink destination: {path}")
    if path.exists() and not force:
        raise ValueError(f"Refusing to overwrite existing file without --force: {path}")
    flags = os.O_WRONLY | os.O_CREAT | os.O_NOFOLLOW | (os.O_TRUNC if force else os.O_EXCL)
    try:
        fd = os.open(str(path), flags, 0o644)
    except FileExistsError as exc:
        raise ValueError(f"Refusing to overwrite existing file without --force: {path}") from exc
    except OSError as exc:
        raise ValueError(f"Refusing unsafe output path '{path}': {exc}") from exc
    return os.fdopen(fd, "w", encoding="utf-8", newline="")


def run_6dof_sim(
    cfg: dict[str, Any],
    duration_s: float,
    dt: float,
    gust_ms: float,
    gust_dir_deg: float,
    gust_start_s: float,
    gust_duration_s: float,
    payload_drop_s: float | None,
    csv_path: str | None,
    wind_ms: float = 0.0,
    altitude_m: float | None = None,
    payload_g: float | None = None,
    payload_x_mm: float | None = None,
    payload_y_mm: float | None = None,
    fail_rotor: str | None = None,
    force_csv: bool = False,
) -> dict[str, Any]:
    """RK4 6-DOF rigid-body hover + gust/payload-drop simulation in NED/FRD."""
    if duration_s <= 0.0 or dt <= 0.0:
        raise ValueError("duration_s and dt must be > 0.")
    if dt > duration_s:
        raise ValueError("dt must be <= duration_s.")
    if csv_path:
        csv_dest = Path(csv_path)
        if csv_dest.is_symlink():
            raise ValueError(f"Refusing to write CSV through symlink destination: {csv_dest}")
        if csv_dest.exists() and not force_csv:
            raise ValueError(f"Refusing to overwrite existing CSV without --force: {csv_dest}")
    if wind_ms < 0.0 or gust_ms < 0.0:
        raise ValueError("wind_ms and gust_ms must be >= 0.")
    if gust_start_s < 0.0 or gust_duration_s < 0.0:
        raise ValueError("gust_start_s and gust_duration_s must be >= 0.")
    if payload_drop_s is not None and payload_drop_s < 0.0:
        raise ValueError("payload_drop_s must be >= 0.")
    trim0 = solve_static_trim(
        cfg,
        altitude_m=altitude_m,
        payload_g=payload_g,
        payload_x_mm=payload_x_mm,
        payload_y_mm=payload_y_mm,
        fail_rotor=fail_rotor,
    )
    if not trim0["feasible"]:
        return {
            "name": cfg.get("name", "UAV"),
            "feasible": False,
            "stable": False,
            "reason": trim0.get("reason", "Initial trim infeasible"),
        }
    if duration_s <= 0.0 or dt <= 0.0:
        raise ValueError("duration_s and dt must be > 0.")
    steps_f = duration_s / dt
    if not math.isfinite(steps_f) or steps_f > MAX_SIM_STEPS:
        raise ValueError(f"Simulation exceeds max steps ({MAX_SIM_STEPS}); increase --dt or reduce --duration-s.")

    env = cfg.get("environment") or {}
    alt = float(altitude_m if altitude_m is not None else _opt_num(env, "altitude_m", 0.0))
    temp_c = env.get("temp_c")
    temp_c_f = None if temp_c is None else float(temp_c)
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho, a_sound, _, _ = _resolve_isa(alt, temp_c_f, temp_c_mode=temp_c_mode)

    active_rotors = [
        dict(r)
        for r in cfg["rotors"]
        if r.get("enabled", True) and not (fail_rotor and r["id"] == fail_rotor)
    ]
    m_rot = len(active_rotors)

    af = cfg.get("airframe") or {}
    pl = cfg.get("payload") or {}
    pl_has_mass = trim0["mass"]["payload_g"] > 0.0
    cda_f_base = _opt_num(af, "cd_area_front_m2", 0.02)
    cda_s_base = _opt_num(af, "cd_area_side_m2", 0.02)
    cda_t_base = _opt_num(af, "cd_area_top_m2", 0.04)
    cda_pl_f = _opt_num(pl, "cd_area_front_m2", 0.0) if pl_has_mass else 0.0
    cda_pl_t = _opt_num(pl, "cd_area_top_m2", 0.0) if pl_has_mass else 0.0

    tau_s = max(0.005, _opt_num(cfg["motor"], "tau_s", 0.03))
    t_max_rotor_n = (float(cfg["propeller"]["max_thrust_g"]) / 1000.0) * G_ACCEL * (rho / RHO_SL)
    c_tau_vec = [
        max(1e-4, r["torque_nm"] / max(1e-3, r["thrust_n"]))
        for r in trim0["rotors"]
    ]
    kappa_vec = list(trim0["wake_interference"]["per_rotor_kappa"])

    # Precompute nominal allocation matrix pseudo-inverse B_pinv (M x 4)
    mp0 = trim0["mass"]
    mass_ctrl = mp0["auw_kg"]
    b_mat: list[list[float]] = [[], [], [], []]
    for idx_r, r in enumerate(active_rotors):
        rx = (float(r["x_mm"]) - mp0["cg_mm"]["x"]) / 1000.0
        ry = (float(r["y_mm"]) - mp0["cg_mm"]["y"]) / 1000.0
        b_mat[0].append(1.0)
        b_mat[1].append(-ry)
        b_mat[2].append(rx)
        b_mat[3].append(float(r["spin"]) * c_tau_vec[idx_r])
    bbt = [[sum(b_mat[i][k] * b_mat[j][k] for k in range(m_rot)) for j in range(4)] for i in range(4)]

    # Precompute columns of B^+ = B^T (B B^T)^-1 for prioritized airmode desaturation
    b_pinv_cols: list[list[float]] | None = []
    for axis in range(4):
        e_vec = [1.0 if i == axis else 0.0 for i in range(4)]
        lam_axis = solve_linear_system(bbt, e_vec)
        if lam_axis is None:
            b_pinv_cols = None
            break
        b_pinv_cols.append([sum(b_mat[i][k] * lam_axis[i] for i in range(4)) for k in range(m_rot)])

    def alloc_cmd(u: list[float]) -> list[float]:
        if b_pinv_cols is None:
            return [mass_ctrl * G_ACCEL / m_rot] * m_rot
        t_col = [b_pinv_cols[0][k] * u[0] for k in range(m_rot)]
        t_rp = [b_pinv_cols[1][k] * u[1] + b_pinv_cols[2][k] * u[2] for k in range(m_rot)]
        t_yaw = [b_pinv_cols[3][k] * u[3] for k in range(m_rot)]

        # 1. Prioritize roll/pitch authority (scale down only if span exceeds actuator range)
        rp_span = max(t_rp) - min(t_rp)
        if rp_span > t_max_rotor_n and rp_span > 1e-9:
            scale_rp = t_max_rotor_n / rp_span
            t_rp = [v * scale_rp for v in t_rp]

        # 2. Shift collective thrust along b_pinv_cols[0] to keep roll+pitch unsaturated (airmode)
        t_base = [t_col[k] + t_rp[k] for k in range(m_rot)]
        c_dir = b_pinv_cols[0]
        if all(c > 1e-9 for c in c_dir):
            if min(t_base) < 0.0:
                du_need = max(-t_base[k] / c_dir[k] for k in range(m_rot) if t_base[k] < 0.0)
                du_cap = min((t_max_rotor_n - t_base[k]) / c_dir[k] for k in range(m_rot))
                du = max(0.0, min(du_need, du_cap))
                t_base = [t_base[k] + du * c_dir[k] for k in range(m_rot)]
            if max(t_base) > t_max_rotor_n:
                du_drop = max((t_base[k] - t_max_rotor_n) / c_dir[k] for k in range(m_rot) if t_base[k] > t_max_rotor_n)
                du_floor = min(t_base[k] / c_dir[k] for k in range(m_rot))
                du = max(0.0, min(du_drop, du_floor))
                t_base = [t_base[k] - du * c_dir[k] for k in range(m_rot)]
        else:
            t_min = min(t_base)
            if t_min < 0.0:
                boost = min(-t_min, t_max_rotor_n - max(t_base))
                t_base = [v + max(0.0, boost) for v in t_base]
            t_max = max(t_base)
            if t_max > t_max_rotor_n:
                drop = t_max - t_max_rotor_n
                t_base = [v - drop for v in t_base]

        # 3. Apply largest feasible yaw fraction in [0, 1] without violating [0, t_max_rotor_n]
        alpha_yaw = 1.0
        for k in range(m_rot):
            dy = t_yaw[k]
            if dy > 1e-9:
                alpha_yaw = min(alpha_yaw, (t_max_rotor_n - t_base[k]) / dy)
            elif dy < -1e-9:
                alpha_yaw = min(alpha_yaw, -t_base[k] / dy)
        alpha_yaw = max(0.0, min(1.0, alpha_yaw))
        return [max(0.0, min(t_max_rotor_n, t_base[k] + alpha_yaw * t_yaw[k])) for k in range(m_rot)]

    # State: x, y, z, vx, vy, vz, phi, theta, psi, p, q, r, + T_0..T_{m-1}
    z_ref = -2.0
    t_init = [r["thrust_n"] for r in trim0["rotors"]]
    state = [0.0, 0.0, z_ref, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, *t_init]
    int_ez = 0.0
    int_ex = 0.0
    int_ey = 0.0
    int_phi = 0.0
    int_theta = 0.0

    # Battery model for instantaneous voltage sag & torque/current tracking
    bat = cfg["battery"]
    chem = str(bat.get("chemistry", "lipo")).lower()
    v_oc_nom = int(bat["cells_s"]) * CELL_SPECS[chem][0]
    pack_ir = float(bat.get("pack_ir_ohm", 0.02))
    max_duty = float(cfg["esc"].get("max_duty", 0.95))
    p_av_w = float(cfg.get("avionics_power_w", 12.0))
    v_bus_inst = trim0["summary"]["v_bus_nom_sag_v"]

    # Mass properties before & after optional payload drop
    mp_dropped = compute_mass_properties(cfg, payload_g_override=0.0) if payload_drop_s is not None else mp0
    gust_rad = math.radians(gust_dir_deg)
    w_base = (-wind_ms * math.cos(gust_rad), -wind_ms * math.sin(gust_rad), 0.0)

    max_alt_err = 0.0
    max_xy_drift = 0.0
    max_tilt_deg = 0.0
    peak_thrust_n = 0.0
    peak_torque_nm = 0.0
    peak_current_a = 0.0
    min_v_bus_v = v_bus_inst
    sat_steps = 0
    voltage_sat_steps = 0
    stable = True
    trace_rows: list[list[Any]] = []

    steps = max(1, int(round(duration_s / dt)))
    last_finite_z = z_ref
    for step in range(steps + 1):
        t = step * dt
        dropped = payload_drop_s is not None and t >= payload_drop_s
        mp = mp_dropped if dropped else mp0
        mass_kg = mp["auw_kg"]
        ixx, iyy, izz = mp["inertia_kg_m2"]["Ixx"], mp["inertia_kg_m2"]["Iyy"], mp["inertia_kg_m2"]["Izz"]
        cda_f = cda_f_base + (0.0 if dropped else cda_pl_f)
        cda_s = cda_s_base + (0.0 if dropped else cda_pl_f)
        cda_t = cda_t_base + (0.0 if dropped else cda_pl_t)

        # Wind gust vector in NED (blowing toward -X when dir=0)
        in_gust = gust_start_s <= t <= (gust_start_s + gust_duration_s)
        w_ned = (
            w_base[0] + (-gust_ms * math.cos(gust_rad) if in_gust else 0.0),
            w_base[1] + (-gust_ms * math.sin(gust_rad) if in_gust else 0.0),
            0.0,
        )

        x, y, z, vx, vy, vz, phi, theta, psi, p, q, r = state[:12]
        thrusts = state[12:]

        if any(not math.isfinite(v) for v in state) or abs(z - z_ref) > 30.0 or abs(phi) > 1.35 or abs(theta) > 1.35:
            stable = False
            break
        last_finite_z = z

        max_alt_err = max(max_alt_err, abs(z - z_ref))
        max_xy_drift = max(max_xy_drift, math.hypot(x, y))
        max_tilt_deg = max(max_tilt_deg, math.degrees(math.hypot(phi, theta)))
        peak_thrust_n = max(peak_thrust_n, max(thrusts))

        # Track instantaneous rotor torque, current, electrical power, and battery sag
        rot_inst = euler_zyx_to_rot(phi, theta, psi)
        v_rel_ned_inst = (vx - w_ned[0], vy - w_ned[1], vz - w_ned[2])
        v_rel_body_inst = mat_t_vec(rot_inst, v_rel_ned_inst)
        v_air_inst = math.sqrt(sum(u * u for u in v_rel_body_inst))
        v_par_inst = math.hypot(v_rel_body_inst[0], v_rel_body_inst[1])
        # NED/FRD (+Z Down): downward flow through the tilted disk in pitch-down/climb is -v_rel_body_inst[2]
        alpha_inst = math.atan2(max(0.0, -v_rel_body_inst[2]), max(1e-3, v_par_inst)) if v_air_inst > 1e-3 else 0.0

        p_elec_step = p_av_w
        v_sat_now = False
        for idx_r in range(m_rot):
            ra = rotor_aero_and_motor(
                thrusts[idx_r],
                rho,
                cfg,
                kappa_vec[idx_r],
                v_air_inst,
                alpha_inst,
                v_par_inst,
                v_bus_inst,
                v_bus_inst,
                a_sound,
            )
            peak_torque_nm = max(peak_torque_nm, ra["torque_nm"])
            peak_current_a = max(peak_current_a, ra["current_a"])
            p_elec_step += ra["p_elec_w"]
            if ra["v_req_v"] > v_bus_inst * max_duty:
                v_sat_now = True
        v_bus_inst, _, step_collapsed = _solve_bus_voltage(v_oc_nom, pack_ir, p_elec_step)
        if step_collapsed:
            v_sat_now = True
        min_v_bus_v = min(min_v_bus_v, v_bus_inst)
        if v_sat_now:
            voltage_sat_steps += 1

        # Cascaded PID controller with anti-windup integral trim
        ez = z_ref - z
        int_ez = max(-5.0, min(5.0, int_ez + ez * dt))
        az_cmd = 7.5 * ez - 4.2 * vz + 2.8 * int_ez
        t_tot_cmd = max(
            0.15 * mass_ctrl * G_ACCEL,
            mass_ctrl * (G_ACCEL - az_cmd) / max(0.5, math.cos(phi) * math.cos(theta)),
        )

        ex = 0.0 - x
        ey = 0.0 - y
        int_ex = max(-3.0, min(3.0, int_ex + ex * dt))
        int_ey = max(-3.0, min(3.0, int_ey + ey * dt))
        ax_cmd = 1.8 * ex - 2.4 * vx + 0.45 * int_ex
        ay_cmd = 1.8 * ey - 2.4 * vy + 0.45 * int_ey
        cs, ss = math.cos(psi), math.sin(psi)
        ax_h = cs * ax_cmd + ss * ay_cmd
        ay_h = -ss * ax_cmd + cs * ay_cmd
        theta_cmd = max(-0.55, min(0.55, -ax_h / G_ACCEL))
        phi_cmd = max(-0.55, min(0.55, ay_h / G_ACCEL))
        psi_err = math.atan2(math.sin(0.0 - psi), math.cos(0.0 - psi))

        e_phi = phi_cmd - phi
        e_theta = theta_cmd - theta
        int_phi = max(-2.5, min(2.5, int_phi + e_phi * dt))
        int_theta = max(-2.5, min(2.5, int_theta + e_theta * dt))

        tau_x = ixx * (90.0 * e_phi - 18.0 * p + 100.0 * int_phi)
        tau_y = iyy * (90.0 * e_theta - 18.0 * q + 100.0 * int_theta)
        tau_z = izz * (20.0 * psi_err - 8.5 * r)

        t_cmds = alloc_cmd([t_tot_cmd, tau_x, tau_y, tau_z])
        if any(tc >= t_max_rotor_n * 0.999 for tc in t_cmds):
            sat_steps += 1

        if csv_path and (step % max(1, int(round(0.02 / dt))) == 0):
            trace_rows.append([
                0.0 if v == 0.0 else v
                for v in (
                    round(t, 3), round(x, 3), round(y, 3), round(-z, 3),
                    round(math.degrees(phi), 2), round(math.degrees(theta), 2), round(math.degrees(psi), 2),
                    round(max(thrusts), 2), round(v_bus_inst, 2),
                )
            ])

        if step == steps:
            break

        def deriv(s_vec: list[float]) -> list[float]:
            _, _, _, vx_, vy_, vz_, ph, th, ps, pp, qq, rr = s_vec[:12]
            th_vec = s_vec[12:]
            rot = euler_zyx_to_rot(ph, th, ps)
            v_rel_ned = (vx_ - w_ned[0], vy_ - w_ned[1], vz_ - w_ned[2])
            v_rel_body = mat_t_vec(rot, v_rel_ned)
            v_mag = math.sqrt(sum(u * u for u in v_rel_body))
            f_drag_b = (
                -0.5 * rho * cda_f * v_mag * v_rel_body[0],
                -0.5 * rho * cda_s * v_mag * v_rel_body[1],
                -0.5 * rho * cda_t * v_mag * v_rel_body[2],
            )
            t_sum = sum(th_vec)
            f_body = (f_drag_b[0], f_drag_b[1], f_drag_b[2] - t_sum)
            f_ned = mat_vec(rot, f_body)
            ax = f_ned[0] / mass_kg
            ay = f_ned[1] / mass_kg
            az = G_ACCEL + f_ned[2] / mass_kg

            mx = my = mz = 0.0
            for idx_r, r_def in enumerate(active_rotors):
                rx = (float(r_def["x_mm"]) - mp["cg_mm"]["x"]) / 1000.0
                ry = (float(r_def["y_mm"]) - mp["cg_mm"]["y"]) / 1000.0
                t_i = th_vec[idx_r]
                mx += -ry * t_i
                my += rx * t_i
                mz += float(r_def["spin"]) * c_tau_vec[idx_r] * t_i

            # Linear aerodynamic rotational damping
            mx -= 0.02 * pp
            my -= 0.02 * qq
            mz -= 0.03 * rr

            dp = (mx - (izz - iyy) * qq * rr) / ixx
            dq = (my - (ixx - izz) * pp * rr) / iyy
            dr = (mz - (iyy - ixx) * pp * qq) / izz

            cp, sp = math.cos(ph), math.sin(ph)
            ct = max(0.2, math.cos(th))
            tt = math.sin(th) / ct
            dphi = pp + (qq * sp + rr * cp) * tt
            dtheta = qq * cp - rr * sp
            dpsi = (qq * sp + rr * cp) / ct
            d_th = [(t_cmds[idx_r] - th_vec[idx_r]) / tau_s for idx_r in range(m_rot)]
            return [vx_, vy_, vz_, ax, ay, az, dphi, dtheta, dpsi, dp, dq, dr, *d_th]

        k1 = deriv(state)
        k2 = deriv([state[i] + 0.5 * dt * k1[i] for i in range(len(state))])
        k3 = deriv([state[i] + 0.5 * dt * k2[i] for i in range(len(state))])
        k4 = deriv([state[i] + dt * k3[i] for i in range(len(state))])
        state = [state[i] + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) for i in range(len(state))]

    if csv_path and trace_rows:
        with _open_safe_output_path(Path(csv_path), force_csv) as cf:
            writer = csv.writer(cf)
            writer.writerow(["t_s", "x_m", "y_m", "alt_m", "roll_deg", "pitch_deg", "yaw_deg", "peak_thrust_n", "v_bus_v"])
            writer.writerows(trace_rows)

    return {
        "name": cfg.get("name", "UAV"),
        "feasible": True,
        "stable": stable,
        "duration_s": duration_s,
        "gust_ms": gust_ms,
        "payload_drop_s": payload_drop_s,
        "max_alt_error_m": round(max_alt_err, 3),
        "max_xy_drift_m": round(max_xy_drift, 3),
        "max_tilt_deg": round(max_tilt_deg, 2),
        "peak_rotor_thrust_g": round((peak_thrust_n / G_ACCEL) * 1000.0, 1),
        "peak_motor_torque_nm": round(peak_torque_nm, 4),
        "peak_motor_current_a": round(peak_current_a, 2),
        "min_v_bus_v": round(min_v_bus_v, 2),
        "saturation_steps": sat_steps,
        "voltage_sat_steps": voltage_sat_steps,
        "final_alt_m": round(-(state[2] if math.isfinite(state[2]) else last_finite_z), 3),
    }


def _reject_json_constant(token: str) -> Any:
    raise ValueError(f"Non-finite JSON constant rejected: {token}")


def _read_bounded_json_text(config_arg: str) -> str:
    if config_arg == "-":
        buf = getattr(sys.stdin, "buffer", None)
        if buf is not None:
            raw_bytes = buf.read(MAX_JSON_BYTES + 1)
            if len(raw_bytes) > MAX_JSON_BYTES:
                raise ValueError(f"JSON input exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
            return raw_bytes.decode("utf-8")
        raw = sys.stdin.read(MAX_JSON_BYTES + 1)
        if len(raw.encode("utf-8")) > MAX_JSON_BYTES:
            raise ValueError(f"JSON input exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
        return raw
    p = Path(config_arg)
    if p.stat().st_size > MAX_JSON_BYTES:
        raise ValueError(f"JSON file '{config_arg}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
    with p.open("rb") as f:
        raw_bytes = f.read(MAX_JSON_BYTES + 1)
    if len(raw_bytes) > MAX_JSON_BYTES:
        raise ValueError(f"JSON file '{config_arg}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
    return raw_bytes.decode("utf-8")


def load_cfg(config_arg: str | None, preset: str) -> dict[str, Any]:
    if not config_arg:
        return get_preset(preset)
    raw = _read_bounded_json_text(config_arg)
    return json.loads(raw, parse_constant=_reject_json_constant)


def print_trim_report(res: dict[str, Any]) -> None:
    m = res["mass"]
    e = res["environment"]
    a = res["aero"]
    w = res["wake_interference"]
    print(f"=== Static Trim & Wake Report: {res['name']} ===")
    print(f"Verdict: {res['verdict']} (feasible={res['feasible']})")
    print(f"Mass/CG : AUW={m['auw_g']} g ({m['auw_kg']} kg, Payload={m['payload_g']} g) | "
          f"CG=({m['cg_mm']['x']}, {m['cg_mm']['y']}, {m['cg_mm']['z']}) mm | Offset={m['xy_offset_mm']} mm ({m['xy_offset_pct_wb']}% WB)")
    print(f"MoI     : Ixx={m['inertia_kg_m2']['Ixx']}, Iyy={m['inertia_kg_m2']['Iyy']}, Izz={m['inertia_kg_m2']['Izz']} kg·m2")
    print(f"Air/Drag: Alt={e['altitude_m']} m, rho={e['rho_kg_m3']} kg/m3 | RelAir={a['air_rel_ms']} m/s | Drag={a['drag_n']} N | Tilt={a['tilt_deg']} deg")
    print(f"Wake    : MeanKappa={w['mean_kappa']} | MaxKappa={w['max_kappa']} | MinTipGap s/D={w['min_tip_clearance_s_over_d']} | CoaxPairs={w['coaxial_pairs']} | Skewed={w['skewed_wake_interactions']}")
    if not res["feasible"]:
        print(f"Reason  : {res.get('reason')}")
        return
    s = res["summary"]
    print(f"Power   : TWR={s['twr_effective']}:1 | MaxThrottle={s['max_rotor_throttle_pct']}% | PeakTorque={s['peak_motor_torque_nm']} N·m | "
          f"Total={s['total_power_w']} W ({s['total_current_a']} A) | Endurance={s['endurance_min']} min")
    print(f"Bus Sag : Nom={s['v_bus_nom_sag_v']} V (min margin {s['min_voltage_margin_nom_v']} V) | LowSoC={s['v_bus_low_sag_v']} V (min margin {s['min_voltage_margin_low_v']} V)")
    print("\nRotor      Thrust(g)     RPM  Torque(Nm)  Curr(A)   Vreq(V)  Thr(%)  Eff(%)  Kappa")
    for r in res["rotors"]:
        print(f"{r['id']:<9} {r['thrust_g']:>10.1f} {r['rpm']:>7.0f} {r['torque_nm']:>11.4f} {r['current_a']:>8.2f} {r['v_req_v']:>9.2f} {r['throttle_pct']:>7.1f} {r['motor_eff_pct']:>7.1f} {r['kappa_wake']:>6.3f}")
    if res["warnings"]:
        print("\nWarnings:")
        for msg in res["warnings"]:
            print(f"  - {msg}")


def main() -> int:
    parser = argparse.ArgumentParser(description="UAV aerodynamics, CG/wake interference, torque, and 6-DOF simulator.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_ex = sub.add_parser("example", help="Print an example UAV JSON config.")
    p_ex.add_argument("--preset", choices=["quad", "hex", "coax"], default="quad")

    def add_common(p: argparse.ArgumentParser) -> None:
        p.add_argument("--config", help="Path to JSON config file, or '-' for stdin.")
        p.add_argument("--preset", choices=["quad", "hex", "coax"], default="quad")
        p.add_argument("--json", action="store_true")

    p_tr = sub.add_parser("trim", help="Solve static trim, CG/wake interference, and motor torque/voltage margins.")
    add_common(p_tr)
    spd_grp = p_tr.add_mutually_exclusive_group()
    spd_grp.add_argument("--groundspeed-ms", type=float, default=None)
    spd_grp.add_argument("--airspeed-ms", type=float, default=None)
    p_tr.add_argument("--wind-ms", type=float, default=0.0)
    p_tr.add_argument("--wind-dir-deg", type=float, default=0.0)
    p_tr.add_argument("--altitude-m", type=float)
    p_tr.add_argument("--payload-g", type=float)
    p_tr.add_argument("--payload-x-mm", type=float)
    p_tr.add_argument("--payload-y-mm", type=float)
    p_tr.add_argument("--fail-rotor")

    p_ps = sub.add_parser("payload-sweep", help="Sweep payload mass and determine max safe payload.")
    add_common(p_ps)
    p_ps.add_argument("--max-payload-g", type=float, default=1200.0)
    p_ps.add_argument("--steps", type=int, default=8)
    p_ps.add_argument("--payload-x-mm", type=float)
    p_ps.add_argument("--payload-y-mm", type=float)
    p_ps.add_argument("--altitude-m", type=float)

    p_ss = sub.add_parser("speed-sweep", help="Sweep forward groundspeed (vs headwind) for drag, tilt, wake, endurance, and range.")
    add_common(p_ss)
    p_ss.add_argument("--max-speed-ms", type=float, default=24.0)
    p_ss.add_argument("--step-ms", type=float, default=2.0)
    p_ss.add_argument("--headwind-ms", type=float, default=0.0)
    p_ss.add_argument("--altitude-m", type=float)
    p_ss.add_argument("--payload-g", type=float)

    p_sim = sub.add_parser("sim", help="Run 6-DOF rigid-body RK4 hover + gust/payload-drop simulation.")
    add_common(p_sim)
    p_sim.add_argument("--duration-s", type=float, default=8.0)
    p_sim.add_argument("--dt", type=float, default=0.005)
    p_sim.add_argument("--gust-ms", type=float, default=6.0)
    p_sim.add_argument("--gust-dir-deg", type=float, default=0.0)
    p_sim.add_argument("--gust-start-s", type=float, default=2.0)
    p_sim.add_argument("--gust-duration-s", type=float, default=2.0)
    p_sim.add_argument("--payload-drop-s", type=float)
    p_sim.add_argument("--wind-ms", type=float, default=0.0)
    p_sim.add_argument("--altitude-m", type=float)
    p_sim.add_argument("--payload-g", type=float)
    p_sim.add_argument("--payload-x-mm", type=float)
    p_sim.add_argument("--payload-y-mm", type=float)
    p_sim.add_argument("--fail-rotor")
    p_sim.add_argument("--csv")
    p_sim.add_argument("--force", action="store_true", help="Allow overwriting an existing --csv file (never follows symlinks).")

    args = parser.parse_args()

    if args.cmd == "example":
        print(json.dumps(get_preset(args.preset), indent=2, allow_nan=False))
        return 0

    try:
        _ensure_finite_args(args)
        cfg = load_cfg(args.config, args.preset)
        _ensure_finite_json(cfg)
        if args.cmd == "trim":
            res = _normalize_zero(solve_static_trim(
                cfg,
                airspeed_ms=args.airspeed_ms,
                wind_ms=args.wind_ms,
                wind_dir_deg=args.wind_dir_deg,
                altitude_m=args.altitude_m,
                payload_g=args.payload_g,
                payload_x_mm=args.payload_x_mm,
                payload_y_mm=args.payload_y_mm,
                fail_rotor=args.fail_rotor,
                groundspeed_ms=args.groundspeed_ms,
            ))
            _ensure_finite_json(res, "result")
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print_trim_report(res)
            return 0

        if args.cmd == "payload-sweep":
            res = _normalize_zero(run_payload_sweep(cfg, args.max_payload_g, args.steps, args.payload_x_mm, args.payload_y_mm, args.altitude_m))
            _ensure_finite_json(res, "result")
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print(f"=== Payload Sweep: {res['name']} (Max Safe Payload = {res['max_safe_payload_g']} g) ===")
                print("Payload(g)   AUW(g)  CG_X(mm)   TWR  MaxThr(%)  PeakTrq(Nm)  Power(W)  Endur(m)  Verdict")
                for r in res["rows"]:
                    print(f"{r['payload_g']:>10.1f} {r['auw_g']:>8.1f} {r['cg_x_mm']:>9.2f} {r['twr']:>5.2f} {r['max_throttle_pct']:>10.1f} {r['peak_torque_nm']:>12.4f} {r['total_power_w']:>9.1f} {r['endurance_min']:>9.1f}  {r['verdict']}")
            return 0

        if args.cmd == "speed-sweep":
            res = _normalize_zero(run_speed_sweep(cfg, args.max_speed_ms, args.step_ms, args.headwind_ms, args.altitude_m, args.payload_g))
            _ensure_finite_json(res, "result")
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print(f"=== Speed Polar: {res['name']} ===")
                print(f"V_best_endurance={res['v_best_endurance_ms']} m/s | V_best_range={res['v_best_range_ms']} m/s (Max Range={res['max_range_km']} km) | V_max={res['v_max_feasible_ms']} m/s")
                print("V_gnd(m/s)  V_air(m/s)  Drag(N)  Tilt(deg)  MaxKappa  MaxThr(%)  Power(W)  Endur(m)  Range(km)  Verdict")
                for r in res["rows"]:
                    print(f"{r['groundspeed_ms']:>10.1f} {r['air_rel_ms']:>11.1f} {r['drag_n']:>8.2f} {r['tilt_deg']:>10.1f} {r['max_kappa_wake']:>9.3f} {r['max_throttle_pct']:>10.1f} {r['total_power_w']:>9.1f} {r['endurance_min']:>9.1f} {r['range_km']:>10.2f}  {r['verdict']}")
            return 0

        res = _normalize_zero(run_6dof_sim(
            cfg,
            duration_s=args.duration_s,
            dt=args.dt,
            gust_ms=args.gust_ms,
            gust_dir_deg=args.gust_dir_deg,
            gust_start_s=args.gust_start_s,
            gust_duration_s=args.gust_duration_s,
            payload_drop_s=args.payload_drop_s,
            csv_path=args.csv,
            wind_ms=args.wind_ms,
            altitude_m=args.altitude_m,
            payload_g=args.payload_g,
            payload_x_mm=args.payload_x_mm,
            payload_y_mm=args.payload_y_mm,
            fail_rotor=args.fail_rotor,
            force_csv=args.force,
        ))
        _ensure_finite_json(res, "result")
        if args.json:
            print(json.dumps(res, indent=2, allow_nan=False))
        else:
            print(f"=== 6-DOF Simulation: {res['name']} ===")
            for k, v in res.items():
                if k != "name":
                    print(f"{k}: {v}")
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
