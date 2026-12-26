#!/usr/bin/env python3
"""UAV Center of Gravity (CG), Moments of Inertia (MoI), and arm bending/resonance calculator."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

MAX_JSON_BYTES = 10 * 1024 * 1024

# Right-handed FRD body frame (+X Forward, +Y Right, +Z Down)
EXAMPLE_COMPONENTS = [
    {"name": "Frame + Arms", "mass_g": 320.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0, "dims_mm": [220.0, 220.0, 12.0]},
    {"name": "Motor+Prop M1_FR", "mass_g": 60.0, "x_mm": 106.0, "y_mm": 106.0, "z_mm": -18.0, "radius_mm": 14.0, "height_mm": 28.0},
    {"name": "Motor+Prop M2_RL", "mass_g": 60.0, "x_mm": -106.0, "y_mm": -106.0, "z_mm": -18.0, "radius_mm": 14.0, "height_mm": 28.0},
    {"name": "Motor+Prop M3_FL", "mass_g": 60.0, "x_mm": 106.0, "y_mm": -106.0, "z_mm": -18.0, "radius_mm": 14.0, "height_mm": 28.0},
    {"name": "Motor+Prop M4_RR", "mass_g": 60.0, "x_mm": -106.0, "y_mm": 106.0, "z_mm": -18.0, "radius_mm": 14.0, "height_mm": 28.0},
    {"name": "FC + ESC Stack", "mass_g": 45.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": -12.0, "dims_mm": [36.0, 36.0, 18.0]},
    {"name": "6S Battery", "mass_g": 520.0, "x_mm": -10.0, "y_mm": 0.0, "z_mm": -32.0, "dims_mm": [135.0, 44.0, 38.0]},
    {"name": "Front Camera/Gimbal", "mass_g": 160.0, "x_mm": 75.0, "y_mm": 0.0, "z_mm": 18.0, "dims_mm": [55.0, 50.0, 45.0]},
]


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


def _self_inertia_kg_m2(comp: dict[str, Any], m_kg: float) -> tuple[float, float, float, bool]:
    """Compute local self-inertia (Ixx, Iyy, Izz) using optional dims_mm or radius_mm/height_mm."""
    cname = comp.get("name", "?")
    if "dims_mm" in comp and comp["dims_mm"] is not None:
        dims = comp["dims_mm"]
        if not isinstance(dims, (list, tuple)) or len(dims) != 3:
            raise ValueError(f"Component '{cname}' dims_mm must have exactly 3 values [lx, ly, lz].")
        lx, ly, lz = (_as_num(v, f"Component '{cname}' dims_mm") / 1000.0 for v in dims)
        if lx < 0.0 or ly < 0.0 or lz < 0.0:
            raise ValueError(f"Component '{cname}' dims_mm values must be >= 0.")
        return (
            m_kg * (ly * ly + lz * lz) / 12.0,
            m_kg * (lx * lx + lz * lz) / 12.0,
            m_kg * (lx * lx + ly * ly) / 12.0,
            True,
        )
    if "radius_mm" in comp and comp["radius_mm"] is not None:
        r = _as_num(comp["radius_mm"], f"Component '{cname}' radius_mm") / 1000.0
        h = _as_num(comp.get("height_mm", 0.0), f"Component '{cname}' height_mm") / 1000.0
        if r < 0.0 or h < 0.0:
            raise ValueError(f"Component '{cname}' radius_mm/height_mm must be >= 0.")
        ixy = m_kg * (3.0 * r * r + h * h) / 12.0
        iz = 0.5 * m_kg * r * r
        return (ixy, ixy, iz, True)
    return (0.0, 0.0, 0.0, False)


def compute_cg(components: list[dict[str, Any]], wheelbase_mm: float | None = None) -> dict[str, Any]:
    if not isinstance(components, list) or not components:
        raise ValueError("Component list must be a non-empty JSON array.")
    if wheelbase_mm is not None:
        wheelbase_mm = _as_num(wheelbase_mm, "wheelbase_mm")
        if wheelbase_mm <= 0.0:
            raise ValueError("wheelbase_mm must be > 0")
    parsed: list[tuple[dict[str, Any], float, float, float, float]] = []
    for c in components:
        if not isinstance(c, dict):
            raise ValueError("Every component entry must be a JSON object.")
        cname = c.get("name", "?")
        m_g = _as_num(c["mass_g"], f"Component '{cname}' mass_g")
        if m_g < 0.0:
            raise ValueError(f"Component '{cname}' mass_g must be >= 0")
        x_mm = _as_num(c["x_mm"], f"Component '{cname}' x_mm")
        y_mm = _as_num(c["y_mm"], f"Component '{cname}' y_mm")
        z_mm = _as_num(c["z_mm"], f"Component '{cname}' z_mm")
        parsed.append((c, m_g, x_mm, y_mm, z_mm))

    total_mass_g = sum(m_g for _, m_g, _, _, _ in parsed)
    if total_mass_g <= 0:
        raise ValueError("Total mass must be > 0")

    cg_x = sum(m_g * x_mm for _, m_g, x_mm, _, _ in parsed) / total_mass_g
    cg_y = sum(m_g * y_mm for _, m_g, _, y_mm, _ in parsed) / total_mass_g
    cg_z = sum(m_g * z_mm for _, m_g, _, _, z_mm in parsed) / total_mass_g

    ixx = iyy = izz = 0.0
    central_point_mass_g = 0.0
    for c, m_g, x_mm, y_mm, z_mm in parsed:
        m_kg = m_g / 1000.0
        dx = (x_mm - cg_x) / 1000.0
        dy = (y_mm - cg_y) / 1000.0
        dz = (z_mm - cg_z) / 1000.0
        sx, sy, sz, has_self = _self_inertia_kg_m2(c, m_kg)
        ixx += sx + m_kg * (dy * dy + dz * dz)
        iyy += sy + m_kg * (dx * dx + dz * dz)
        izz += sz + m_kg * (dx * dx + dy * dy)
        if not has_self and math.hypot(x_mm, y_mm) < 15.0:
            central_point_mass_g += m_g

    xy_offset_mm = math.hypot(cg_x, cg_y)
    warnings: list[str] = []
    offset_pct = None
    if wheelbase_mm and wheelbase_mm > 0:
        offset_pct = (xy_offset_mm / wheelbase_mm) * 100.0
        if offset_pct > 3.0:
            warnings.append(f"Lateral/longitudinal CG offset is {offset_pct:.2f}% of wheelbase (> 3.0% target).")
    if central_point_mass_g > 0.5 * total_mass_g:
        warnings.append(
            "Over 50% of mass is near (0,0) without dims_mm/radius_mm; MoI may be underestimated."
        )

    return {
        "coordinate_frame": "FRD",
        "component_count": len(components),
        "total_mass_g": round(total_mass_g, 2),
        "cg_mm": {"x": round(cg_x, 2), "y": round(cg_y, 2), "z": round(cg_z, 2)},
        "xy_offset_mm": round(xy_offset_mm, 2),
        "xy_offset_pct_wheelbase": round(offset_pct, 2) if offset_pct is not None else None,
        "inertia_kg_m2": {"Ixx": round(ixx, 6), "Iyy": round(iyy, 6), "Izz": round(izz, 6)},
        "warnings": warnings,
    }


def compute_arm(
    length_mm: float,
    thrust_max_g: float,
    load_factor: float,
    section: str,
    od_mm: float | None,
    id_mm: float,
    width_mm: float | None,
    height_mm: float | None,
    e_gpa: float,
    strength_mpa: float,
    tip_mass_g: float,
    density_gcc: float,
    max_rpm: float | None,
    blades: int,
    hover_rpm: float | None = None,
    motor_torque_nm: float | None = None,
    arm_torsion_nm: float | None = None,
    shear_strength_mpa: float | None = None,
) -> dict[str, Any]:
    length_mm = _as_num(length_mm, "length_mm")
    thrust_max_g = _as_num(thrust_max_g, "thrust_max_g")
    load_factor = _as_num(load_factor, "load_factor")
    if section not in ("tube", "rect"):
        raise ValueError(f"Unsupported section '{section}'")
    if od_mm is not None:
        od_mm = _as_num(od_mm, "od_mm")
    id_mm = _as_num(id_mm, "id_mm")
    if width_mm is not None:
        width_mm = _as_num(width_mm, "width_mm")
    if height_mm is not None:
        height_mm = _as_num(height_mm, "height_mm")
    e_gpa = _as_num(e_gpa, "e_gpa")
    strength_mpa = _as_num(strength_mpa, "strength_mpa")
    tip_mass_g = _as_num(tip_mass_g, "tip_mass_g")
    density_gcc = _as_num(density_gcc, "density_gcc")
    if max_rpm is not None:
        max_rpm = _as_num(max_rpm, "max_rpm")
    blades = _as_int(blades, "blades")
    if hover_rpm is not None:
        hover_rpm = _as_num(hover_rpm, "hover_rpm")
    if motor_torque_nm is not None:
        motor_torque_nm = _as_num(motor_torque_nm, "motor_torque_nm")
    if arm_torsion_nm is not None:
        arm_torsion_nm = _as_num(arm_torsion_nm, "arm_torsion_nm")
    if shear_strength_mpa is not None:
        shear_strength_mpa = _as_num(shear_strength_mpa, "shear_strength_mpa")

    if length_mm <= 0 or thrust_max_g <= 0 or load_factor <= 0 or e_gpa <= 0 or strength_mpa <= 0:
        raise ValueError("Dimensions, loads, modulus, and strength must be > 0")
    if blades < 1:
        raise ValueError("blades must be >= 1")
    if tip_mass_g < 0.0:
        raise ValueError("tip_mass_g must be >= 0")
    if density_gcc <= 0.0:
        raise ValueError("density_gcc must be > 0")
    if hover_rpm is not None and hover_rpm <= 0.0:
        raise ValueError("hover_rpm must be > 0")
    if max_rpm is not None and max_rpm <= 0.0:
        raise ValueError("max_rpm must be > 0")
    if hover_rpm is not None and max_rpm is not None and hover_rpm > max_rpm:
        raise ValueError("hover_rpm must be <= max_rpm")
    if shear_strength_mpa is not None and (not math.isfinite(shear_strength_mpa) or shear_strength_mpa <= 0.0):
        raise ValueError("shear_strength_mpa must be finite and > 0")

    l_m = length_mm / 1000.0
    e_pa = e_gpa * 1e9
    motor_torque_val = float(motor_torque_nm) if motor_torque_nm is not None else 0.0
    torsion_val = float(arm_torsion_nm) if arm_torsion_nm is not None else 0.0
    if not math.isfinite(motor_torque_val) or motor_torque_val < 0.0:
        raise ValueError("motor_torque_nm must be finite and >= 0")
    if not math.isfinite(torsion_val) or torsion_val < 0.0:
        raise ValueError("arm_torsion_nm must be finite and >= 0")

    t_design_nm = torsion_val * load_factor
    m_horiz_nm = motor_torque_val * load_factor

    if section == "tube":
        if od_mm is None or od_mm <= 0:
            raise ValueError("--od-mm must be > 0 for tube section")
        if id_mm < 0 or id_mm >= od_mm:
            raise ValueError("--id-mm must satisfy 0 <= id_mm < od_mm")
        r_o = (od_mm / 1000.0) / 2.0
        r_i = (id_mm / 1000.0) / 2.0
        area_m2 = math.pi * (r_o**2 - r_i**2)
        inertia_m4 = (math.pi / 4.0) * (r_o**4 - r_i**4)
        inertia_horiz_m4 = inertia_m4
        j_polar_m4 = 2.0 * inertia_m4
        if not (math.isfinite(inertia_m4) and inertia_m4 > 0.0 and math.isfinite(j_polar_m4) and j_polar_m4 > 0.0):
            raise ValueError("Tube section geometry underflowed/overflowed second moment of area.")
        c_m = r_o
        c_horiz_m = r_o
        tau_mpa = ((t_design_nm * r_o / j_polar_m4) / 1e6) if t_design_nm > 0.0 else 0.0
    elif section == "rect":
        if width_mm is None or height_mm is None or width_mm <= 0 or height_mm <= 0:
            raise ValueError("--width-mm and --height-mm must be > 0 for rect section")
        b_m = width_mm / 1000.0
        h_m = height_mm / 1000.0
        area_m2 = b_m * h_m
        inertia_m4 = (b_m * (h_m**3)) / 12.0
        inertia_horiz_m4 = (h_m * (b_m**3)) / 12.0
        if not (math.isfinite(inertia_m4) and inertia_m4 > 0.0 and math.isfinite(inertia_horiz_m4) and inertia_horiz_m4 > 0.0):
            raise ValueError("Rectangular section geometry underflowed/overflowed second moment of area.")
        c_m = h_m / 2.0
        c_horiz_m = b_m / 2.0
        a_long, b_short = max(b_m, h_m), min(b_m, h_m)
        # Saint-Venant max torsional shear stress for solid rectangular section
        if t_design_nm > 0.0:
            ratio = b_short / a_long
            c1 = 1.0 / (3.0 + 1.8 * ratio)
            denom_t = c1 * a_long * (b_short**2)
            if not (math.isfinite(denom_t) and denom_t > 0.0):
                raise ValueError("Rectangular section geometry underflowed/overflowed torsional modulus.")
            tau_mpa = (t_design_nm / denom_t) / 1e6
        else:
            tau_mpa = 0.0
    else:
        raise ValueError(f"Unsupported section '{section}'")

    f_1x_n = (thrust_max_g / 1000.0) * 9.80665
    f_design_n = f_1x_n * load_factor
    moment_nm = f_design_n * l_m
    sigma_vert_mpa = (moment_nm * c_m / inertia_m4) / 1e6
    sigma_horiz_mpa = ((m_horiz_nm * c_horiz_m / inertia_horiz_m4) / 1e6) if m_horiz_nm > 0.0 else 0.0
    if section == "tube":
        stress_mpa = math.hypot(sigma_vert_mpa, sigma_horiz_mpa)
    else:
        stress_mpa = sigma_vert_mpa + sigma_horiz_mpa
    if not (math.isfinite(stress_mpa) and stress_mpa > 0.0):
        raise ValueError("Computed bending stress is non-positive or non-finite.")
    safety_factor = strength_mpa / stress_mpa
    static_1x_deflection_mm = ((f_1x_n * (l_m**3)) / (3.0 * e_pa * inertia_m4)) * 1000.0
    tip_deflection_mm = ((f_design_n * (l_m**3)) / (3.0 * e_pa * inertia_m4)) * 1000.0

    von_mises_mpa = math.sqrt((stress_mpa**2) + 3.0 * (tau_mpa**2))
    if not (math.isfinite(von_mises_mpa) and von_mises_mpa > 0.0):
        raise ValueError("Computed von Mises stress is non-positive or non-finite.")
    safety_factor_vm = strength_mpa / von_mises_mpa
    safety_factor_shear = (shear_strength_mpa / tau_mpa) if (shear_strength_mpa is not None and tau_mpa > 0.0) else None

    # Rayleigh-Ritz 1st bending frequency of cantilever beam with tip mass
    m_beam_kg = area_m2 * l_m * (density_gcc * 1000.0)
    m_eff_kg = (tip_mass_g / 1000.0) + 0.2357 * m_beam_kg
    if not (math.isfinite(m_eff_kg) and m_eff_kg > 0.0):
        raise ValueError("Effective beam mass underflowed/overflowed.")
    k_beam = (3.0 * e_pa * inertia_m4) / (l_m**3)
    fn_hz = (1.0 / (2.0 * math.pi)) * math.sqrt(k_beam / m_eff_kg)

    warnings: list[str] = []
    tube_meta: dict[str, float] = {}
    if section == "tube" and id_mm > 0.0 and od_mm is not None:
        t_wall_mm = (od_mm - id_mm) / 2.0
        d_over_t = od_mm / t_wall_mm
        tube_meta = {"wall_thickness_mm": round(t_wall_mm, 2), "d_over_t": round(d_over_t, 1)}
        if d_over_t > 30.0:
            warnings.append(
                f"Thin-wall tube D/t={d_over_t:.1f} (> 30); local crushing/buckling risk at clamps (use internal plugs/sleeves)."
            )
    if safety_factor < 2.0:
        warnings.append(f"Safety factor {safety_factor:.2f} < 2.0 recommended minimum.")
    if torsion_val > 0.0:
        warnings.append(
            "von Mises criterion assumes isotropic ductile material and is not conservative for anisotropic CFRP/composite arms; "
            "verify torsional shear against composite shear allowable (--shear-strength-mpa) or Tsai-Wu criteria."
        )
        if safety_factor_vm < 2.0:
            warnings.append(f"Combined bending+torsion von Mises SF {safety_factor_vm:.2f} < 2.0 recommended minimum.")
        if safety_factor_shear is not None and safety_factor_shear < 2.0:
            warnings.append(f"Torsional shear SF {safety_factor_shear:.2f} < 2.0 recommended minimum.")
    if tip_deflection_mm > 0.03 * length_mm:
        warnings.append(f"Peak tip deflection {tip_deflection_mm:.2f} mm exceeds 3% of arm length.")

    excitation: dict[str, Any] = {}
    check_points: list[tuple[str, float]] = []
    if hover_rpm and hover_rpm > 0:
        f_1x_h = hover_rpm / 60.0
        f_bpf_h = blades * f_1x_h
        excitation["hover_motor_1x_hz"] = round(f_1x_h, 1)
        excitation["hover_blade_pass_hz"] = round(f_bpf_h, 1)
        check_points.extend([("hover motor 1x", f_1x_h), ("hover blade-pass", f_bpf_h)])
    if max_rpm and max_rpm > 0:
        f_1x_m = max_rpm / 60.0
        f_bpf_m = blades * f_1x_m
        excitation["motor_1x_hz"] = round(f_1x_m, 1)
        excitation["blade_pass_hz"] = round(f_bpf_m, 1)
        check_points.extend([("max motor 1x", f_1x_m), ("max blade-pass", f_bpf_m)])

    for label, f_exc in check_points:
        if abs(fn_hz - f_exc) / f_exc < 0.20:
            warnings.append(
                f"Arm 1st mode ({fn_hz:.1f} Hz) is within 20% of {label} frequency ({f_exc:.1f} Hz)."
            )

    if hover_rpm and max_rpm and 0 < hover_rpm < max_rpm:
        f_1x_h, f_1x_m = hover_rpm / 60.0, max_rpm / 60.0
        if f_1x_h <= fn_hz <= f_1x_m:
            warnings.append(
                f"Arm 1st mode ({fn_hz:.1f} Hz) lies inside motor 1x operating band [{f_1x_h:.1f}, {f_1x_m:.1f}] Hz."
            )
        f_bpf_h, f_bpf_m = blades * f_1x_h, blades * f_1x_m
        if f_bpf_h <= fn_hz <= f_bpf_m:
            warnings.append(
                f"Arm 1st mode ({fn_hz:.1f} Hz) lies inside blade-pass operating band [{f_bpf_h:.1f}, {f_bpf_m:.1f}] Hz."
            )

    result: dict[str, Any] = {
        "section": section,
        "length_mm": length_mm,
        "arm_mass_g": round(m_beam_kg * 1000.0, 1),
        "design_load_n": round(f_design_n, 2),
        "bending_moment_nm": round(moment_nm, 2),
        "peak_stress_mpa": round(stress_mpa, 2),
        "safety_factor": round(safety_factor, 2),
        "static_1x_deflection_mm": round(static_1x_deflection_mm, 2),
        "tip_deflection_mm": round(tip_deflection_mm, 2),
        "natural_freq_hz": round(fn_hz, 1),
        "excitation": excitation,
        "warnings": warnings,
    }
    if motor_torque_val > 0.0:
        result["horizontal_bending_moment_nm"] = round(m_horiz_nm, 2)
        result["vertical_bending_stress_mpa"] = round(sigma_vert_mpa, 2)
        result["horizontal_bending_stress_mpa"] = round(sigma_horiz_mpa, 2)
    if torsion_val > 0.0:
        result["design_torsion_nm"] = round(t_design_nm, 2)
        result["torsional_shear_mpa"] = round(tau_mpa, 2)
        result["von_mises_mpa"] = round(von_mises_mpa, 2)
        result["safety_factor_vm"] = round(safety_factor_vm, 2)
        if safety_factor_shear is not None:
            result["safety_factor_shear"] = round(safety_factor_shear, 2)
    result.update(tube_meta)
    return result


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


def main() -> int:
    parser = argparse.ArgumentParser(description="UAV CG/MoI and arm structural calculator.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_cg = sub.add_parser("cg", help="Compute 3D CG and parallel-axis moments of inertia (with optional dims_mm/radius_mm).")
    p_cg.add_argument("--config", help="Path to JSON array of components, or '-' for stdin.")
    p_cg.add_argument("--wheelbase-mm", type=float, help="Optional motor-to-motor wheelbase in mm.")
    p_cg.add_argument("--example", action="store_true", help="Print example component JSON and exit.")
    p_cg.add_argument("--json", action="store_true", help="Output result as JSON.")

    p_arm = sub.add_parser("arm", help="Compute cantilever arm bending stress, deflection, and 1st natural frequency.")
    p_arm.add_argument("--length-mm", type=float, required=True)
    p_arm.add_argument("--thrust-max-g", type=float, required=True)
    p_arm.add_argument("--load-factor", type=float, default=3.0)
    p_arm.add_argument("--section", choices=["tube", "rect"], required=True)
    p_arm.add_argument("--od-mm", type=float)
    p_arm.add_argument("--id-mm", type=float, default=0.0)
    p_arm.add_argument("--width-mm", type=float)
    p_arm.add_argument("--height-mm", type=float)
    p_arm.add_argument("--e-gpa", type=float, default=70.0, help="Elastic modulus in GPa (default 70).")
    p_arm.add_argument("--strength-mpa", type=float, default=500.0, help="Material strength in MPa (default 500).")
    p_arm.add_argument("--tip-mass-g", type=float, default=80.0, help="Motor + prop mass at tip in g.")
    p_arm.add_argument("--density-gcc", type=float, default=1.55, help="Arm density in g/cm^3 (default 1.55).")
    p_arm.add_argument("--hover-rpm", type=float, help="Optional hover motor RPM for operating-band resonance check.")
    p_arm.add_argument("--max-rpm", type=float, help="Optional max motor RPM for resonance margin check.")
    p_arm.add_argument("--motor-torque-nm", type=float, help="Optional motor yaw reaction torque (N·m) for in-plane horizontal bending check (factored by load_factor).")
    p_arm.add_argument("--arm-torsion-nm", type=float, help="Optional axial arm torsion (N·m) for torsional shear / von Mises check (factored by load_factor).")
    p_arm.add_argument("--shear-strength-mpa", type=float, help="Optional material/composite shear allowable (MPa) for torsional shear SF.")
    p_arm.add_argument("--blades", type=int, default=2)
    p_arm.add_argument("--json", action="store_true", help="Output result as JSON.")

    args = parser.parse_args()

    if args.cmd == "cg":
        if args.example:
            print(json.dumps(EXAMPLE_COMPONENTS, indent=2, allow_nan=False))
            return 0
        if not args.config:
            p_cg.error("Provide --config <file.json|-> or --example")
        try:
            _ensure_finite_args(args)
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
            comps = json.loads(raw, parse_constant=_reject_json_constant)
            _ensure_finite_json(comps)
            res = _normalize_zero(compute_cg(comps, args.wheelbase_mm))
            _ensure_finite_json(res, "result")
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print(f"Total Mass : {res['total_mass_g']} g ({res['component_count']} items)")
                print(f"3D CG (mm) : X={res['cg_mm']['x']}, Y={res['cg_mm']['y']}, Z={res['cg_mm']['z']} (XY offset={res['xy_offset_mm']} mm)")
                if res["xy_offset_pct_wheelbase"] is not None:
                    print(f"Offset/WB  : {res['xy_offset_pct_wheelbase']}%")
                moi = res["inertia_kg_m2"]
                print(f"MoI (kg·m2): Ixx={moi['Ixx']}, Iyy={moi['Iyy']}, Izz={moi['Izz']}")
                for w in res["warnings"]:
                    print(f"WARNING: {w}")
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

    try:
        _ensure_finite_args(args)
        res = _normalize_zero(compute_arm(
            length_mm=args.length_mm,
            thrust_max_g=args.thrust_max_g,
            load_factor=args.load_factor,
            section=args.section,
            od_mm=args.od_mm,
            id_mm=args.id_mm,
            width_mm=args.width_mm,
            height_mm=args.height_mm,
            e_gpa=args.e_gpa,
            strength_mpa=args.strength_mpa,
            tip_mass_g=args.tip_mass_g,
            density_gcc=args.density_gcc,
            max_rpm=args.max_rpm,
            blades=args.blades,
            hover_rpm=args.hover_rpm,
            motor_torque_nm=args.motor_torque_nm,
            arm_torsion_nm=args.arm_torsion_nm,
            shear_strength_mpa=args.shear_strength_mpa,
        ))
        _ensure_finite_json(res, "result")
        if args.json:
            print(json.dumps(res, indent=2, allow_nan=False))
        else:
            print(f"Arm ({res['section']}, {res['length_mm']} mm, {res['arm_mass_g']} g)")
            if "wall_thickness_mm" in res:
                print(f"Tube Wall   : t={res['wall_thickness_mm']} mm | D/t={res['d_over_t']}")
            print(f"Design Load : {res['design_load_n']} N | Moment: {res['bending_moment_nm']} N·m")
            if "horizontal_bending_stress_mpa" in res:
                print(
                    f"In-Plane    : M_horiz={res['horizontal_bending_moment_nm']} N·m | "
                    f"Sigma_v={res['vertical_bending_stress_mpa']} MPa | Sigma_h={res['horizontal_bending_stress_mpa']} MPa"
                )
            print(f"Peak Stress : {res['peak_stress_mpa']} MPa | Safety Factor: {res['safety_factor']}")
            if "von_mises_mpa" in res:
                sh_str = f" | SF_shear={res['safety_factor_shear']}" if "safety_factor_shear" in res else ""
                print(f"Torsion/VM  : T_des={res['design_torsion_nm']} N·m | Tau={res['torsional_shear_mpa']} MPa | VM={res['von_mises_mpa']} MPa | SF_vm={res['safety_factor_vm']}{sh_str}")
            print(f"Deflection  : {res['tip_deflection_mm']} mm (1x={res['static_1x_deflection_mm']} mm) | 1st Natural Freq: {res['natural_freq_hz']} Hz")
            if res["excitation"]:
                parts = [f"{k}={v} Hz" for k, v in res["excitation"].items()]
                print("Excitation  : " + " | ".join(parts))
            for w in res["warnings"]:
                print(f"WARNING: {w}")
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
