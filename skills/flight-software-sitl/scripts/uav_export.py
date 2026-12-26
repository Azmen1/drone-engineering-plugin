#!/usr/bin/env python3
"""Pure-stdlib UAV exporter: uav_physics_sim JSON -> Gazebo SDF, ROS 2 URDF, PX4 CA_*, ArduPilot .parm."""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape

C_H_DEFAULT = 0.15
C_R_DEFAULT = 0.10
ROTOR_VISUAL_HEIGHT_M = 0.005
MAX_ROTOR_LINK_MASS_KG = 0.001
MAX_ROTOR_MASS_FRACTION = 0.01
MIN_ROTOR_LINK_MASS_KG = 1e-6
ALTITUDE_MIN_M = -500.0
ALTITUDE_MAX_M = 50000.0
MAX_JSON_BYTES = 10 * 1024 * 1024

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


def _clean_zero(val: float, eps: float = 1e-12) -> float:
    if not math.isfinite(val):
        raise ValueError(f"Non-finite numeric value encountered: {val}")
    return 0.0 if abs(val) < eps else val


def _sanitize_json(obj: Any) -> Any:
    if isinstance(obj, bool) or obj is None or isinstance(obj, (int, str)):
        return obj
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise ValueError(f"Non-finite float in JSON output: {obj!r}")
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, dict):
        return {k: _sanitize_json(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_sanitize_json(v) for v in obj]
    return obj


def _reject_bool_num(val: Any, label: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{label} must be a finite number (not bool/str), got {val!r}.")
    fval = float(val)
    if not math.isfinite(fval):
        raise ValueError(f"{label} must be finite, got {val!r}.")
    return 0.0 if fval == 0.0 else fval


def _validate_cfg_strict(cfg: dict[str, Any], altitude_m: float | None) -> None:
    if not isinstance(cfg, dict):
        raise ValueError("Configuration root must be a JSON object.")

    def _check_mapping_nums(sec_obj: Any, sec_name: str, skip_keys: frozenset[str] = frozenset()) -> None:
        if not isinstance(sec_obj, dict):
            return
        for k, v in sec_obj.items():
            if k in skip_keys or v is None or isinstance(v, (str, dict)):
                continue
            if isinstance(v, list):
                for idx, item in enumerate(v):
                    if isinstance(item, bool):
                        raise ValueError(f"{sec_name}.{k}[{idx}] must be numeric, not bool ({item!r}).")
                    if isinstance(item, float) and not math.isfinite(item):
                        raise ValueError(f"{sec_name}.{k}[{idx}] must be finite, got {item!r}.")
                continue
            if isinstance(v, bool):
                raise ValueError(f"{sec_name}.{k} must be numeric, not bool ({v!r}).")
            if isinstance(v, float) and not math.isfinite(v):
                raise ValueError(f"{sec_name}.{k} must be finite, got {v!r}.")

    _check_mapping_nums(cfg.get("environment"), "environment")
    _check_mapping_nums(cfg.get("airframe"), "airframe")
    _check_mapping_nums(cfg.get("payload"), "payload", frozenset({"name"}))
    _check_mapping_nums(cfg.get("propeller"), "propeller", frozenset({"name"}))
    _check_mapping_nums(cfg.get("motor"), "motor", frozenset({"name"}))
    _check_mapping_nums(cfg.get("battery"), "battery", frozenset({"name", "chemistry"}))
    for i, comp in enumerate(cfg.get("components") or []):
        _check_mapping_nums(comp, f"components[{i}]", frozenset({"name"}))
    for i, rot in enumerate(cfg.get("rotors") or []):
        _check_mapping_nums(rot, f"rotors[{i}]", frozenset({"id", "name", "enabled", "turning_direction"}))

    env_raw = cfg.get("environment")
    if env_raw is not None and not isinstance(env_raw, dict):
        raise ValueError("environment must be a JSON object.")
    env = env_raw or {}
    raw_alt = altitude_m if altitude_m is not None else env.get("altitude_m", 0.0)
    alt = _reject_bool_num(raw_alt, "environment.altitude_m" if altitude_m is None else "--altitude-m")
    if not (ALTITUDE_MIN_M <= alt <= ALTITUDE_MAX_M):
        raise ValueError(f"altitude_m must be in [{ALTITUDE_MIN_M:g}, {ALTITUDE_MAX_M:g}] m, got {alt!r}.")


def _fmt_f(val: float, digits: int = 6) -> str:
    s = f"{_clean_zero(val):.{digits}f}"
    if s.startswith("-") and float(s) == 0.0:
        return s[1:]
    return s


def _fmt_e(val: float, digits: int = 6) -> str:
    s = f"{_clean_zero(val):.{digits}e}"
    if s.startswith("-") and float(s) == 0.0:
        return s[1:]
    return s


def _param_comment_safe(text: Any) -> str:
    safe = re.sub(r"[\r\n\x0b\x0c\x85\u2028\u2029]+", " ", str(text))
    safe = re.sub(r"[\x00-\x08\x0e-\x1f\x7f]+", "", safe)
    return safe.strip()


def _xml_comment_safe(text: str) -> str:
    safe = _param_comment_safe(text)
    while "--" in safe:
        safe = safe.replace("--", "-")
    return safe.rstrip("-").strip()


def _sanitize_model_name(raw: str) -> str:
    slug = re.sub(r"[^a-z0-9_]+", "_", raw.strip().lower()).strip("_")
    if not slug or not slug[0].isalpha():
        slug = f"uav_{slug}" if slug else "uav_model"
    return slug


def _reject_json_constant(token: str) -> Any:
    raise ValueError(f"Non-finite JSON constant rejected: {token}")


def _fmt_mass(val: float, digits: int = 6) -> str:
    return _fmt_e(val, digits) if (val != 0.0 and abs(val) < 1e-3) else _fmt_f(val, digits)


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


def _load_cfg(config_arg: str | None, preset: str, sim: Any) -> dict[str, Any]:
    if config_arg is None:
        return sim.get_preset(preset)
    raw = _read_bounded_json_text(config_arg)
    data = json.loads(raw, parse_constant=_reject_json_constant)
    if not isinstance(data, dict):
        raise ValueError("Config JSON root must be an object.")
    return data


def _ensure_finite_args(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise ValueError(f"Argument '--{key.replace('_', '-')}' must be a finite number.")


def frd_mm_to_flu_m(x_mm: float, y_mm: float, z_mm: float) -> tuple[float, float, float]:
    return (float(x_mm) / 1000.0, -float(y_mm) / 1000.0, -float(z_mm) / 1000.0)


def inertia_frd_to_flu(
    ixx: float,
    iyy: float,
    izz: float,
    ixy: float = 0.0,
    ixz: float = 0.0,
    iyz: float = 0.0,
) -> tuple[float, float, float, float, float, float]:
    # R = diag(1, -1, -1): R * I * R^T negates Ixy and Ixz while preserving Ixx, Iyy, Izz, Iyz
    return (float(ixx), float(iyy), float(izz), -float(ixy), -float(ixz), float(iyz))


def _symmetric_3x3_eigenvalues(
    ixx: float, iyy: float, izz: float, ixy: float, ixz: float, iyz: float
) -> list[float]:
    a = [
        [ixx, ixy, ixz],
        [ixy, iyy, iyz],
        [ixz, iyz, izz],
    ]
    for _ in range(50):
        # Find largest off-diagonal element
        p, q = 0, 1
        max_off = abs(a[0][1])
        for i, j in ((0, 2), (1, 2)):
            if abs(a[i][j]) > max_off:
                max_off = abs(a[i][j])
                p, q = i, j
        if max_off < 1e-18:
            break
        diff = a[q][q] - a[p][p]
        if abs(diff) < 1e-24:
            phi = math.pi / 4.0
        else:
            tau = diff / (2.0 * a[p][q])
            t = math.copysign(1.0 / (abs(tau) + math.sqrt(1.0 + tau * tau)), tau)
            phi = math.atan(t)
        c = math.cos(phi)
        s = math.sin(phi)
        app, aqq, apq = a[p][p], a[q][q], a[p][q]
        a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq
        a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq
        a[p][q] = 0.0
        a[q][p] = 0.0
        for r in range(3):
            if r != p and r != q:
                arp, arq = a[r][p], a[r][q]
                a[r][p] = c * arp - s * arq
                a[p][r] = a[r][p]
                a[r][q] = s * arp + c * arq
                a[q][r] = a[r][q]
    return sorted([a[0][0], a[1][1], a[2][2]])


def validate_inertia_tensor(
    ixx: float,
    iyy: float,
    izz: float,
    ixy: float = 0.0,
    ixz: float = 0.0,
    iyz: float = 0.0,
    label: str = "inertia",
) -> None:
    vals = (ixx, iyy, izz, ixy, ixz, iyz)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError(f"{label}: inertia tensor contains non-finite value.")
    d1 = ixx
    d2 = ixx * iyy - ixy * ixy
    d3 = (
        ixx * (iyy * izz - iyz * iyz)
        - ixy * (ixy * izz - iyz * ixz)
        + ixz * (ixy * iyz - iyy * ixz)
    )
    if d1 <= 0.0 or d2 <= 0.0 or d3 <= 0.0:
        raise ValueError(f"{label}: inertia tensor is not positive-definite (Sylvester minors: {d1:.3e}, {d2:.3e}, {d3:.3e}).")
    e0, e1, e2 = _symmetric_3x3_eigenvalues(ixx, iyy, izz, ixy, ixz, iyz)
    if e0 <= 0.0:
        raise ValueError(f"{label}: inertia tensor has non-positive principal moment ({e0:.3e}).")
    if e0 + e1 < e2 - 1e-12:
        raise ValueError(
            f"{label}: inertia tensor violates triangle inequality ({e0:.3e} + {e1:.3e} < {e2:.3e})."
        )


def _subtract_steiner(
    i_tot: tuple[float, float, float, float, float, float],
    m_tot: float,
    cg_flu: tuple[float, float, float],
    rotor_positions_flu: list[tuple[float, float, float]],
    m_r: float,
    ixy_r: float,
    iz_r: float,
) -> tuple[float, tuple[float, float, float], tuple[float, float, float, float, float, float]]:
    n = len(rotor_positions_flu)
    m_base = m_tot - n * m_r
    if m_base <= 0.0:
        raise ValueError("base_link mass must remain > 0 after deducting rotor links.")
    r_base = (
        (m_tot * cg_flu[0] - sum(m_r * rp[0] for rp in rotor_positions_flu)) / m_base,
        (m_tot * cg_flu[1] - sum(m_r * rp[1] for rp in rotor_positions_flu)) / m_base,
        (m_tot * cg_flu[2] - sum(m_r * rp[2] for rp in rotor_positions_flu)) / m_base,
    )
    ixx, iyy, izz, ixy, ixz, iyz = i_tot
    for rp in rotor_positions_flu:
        dx, dy, dz = rp[0] - cg_flu[0], rp[1] - cg_flu[1], rp[2] - cg_flu[2]
        ixx -= ixy_r + m_r * (dy * dy + dz * dz)
        iyy -= ixy_r + m_r * (dx * dx + dz * dz)
        izz -= iz_r + m_r * (dx * dx + dy * dy)
        ixy -= -m_r * dx * dy
        ixz -= -m_r * dx * dz
        iyz -= -m_r * dy * dz

    dx, dy, dz = r_base[0] - cg_flu[0], r_base[1] - cg_flu[1], r_base[2] - cg_flu[2]
    ixx -= m_base * (dy * dy + dz * dz)
    iyy -= m_base * (dx * dx + dz * dz)
    izz -= m_base * (dx * dx + dy * dy)
    ixy -= -m_base * dx * dy
    ixz -= -m_base * dx * dz
    iyz -= -m_base * dy * dz
    return m_base, r_base, (ixx, iyy, izz, ixy, ixz, iyz)


# Canonical ArduCopter AP_MotorsMatrix.cpp tables in SERVO1..SERVOn order.
# Each spec tuple: (angle_deg_frd_cw_from_plus_x, spin [+1 CCW / -1 CW], layer ["single"|"top"|"bottom"]).
ARDUPILOT_FRAME_SPECS: list[tuple[int, int, str, bool, list[tuple[float, int, str]]]] = [
    (1, 0, "Quad Plus", False, [(90.0, -1, "single"), (270.0, -1, "single"), (0.0, 1, "single"), (180.0, 1, "single")]),
    (1, 1, "Quad X", False, [(45.0, 1, "single"), (225.0, 1, "single"), (315.0, -1, "single"), (135.0, -1, "single")]),
    (2, 0, "Hexa Plus", False, [(0.0, -1, "single"), (180.0, 1, "single"), (240.0, -1, "single"), (60.0, 1, "single"), (300.0, 1, "single"), (120.0, -1, "single")]),
    (2, 1, "Hexa X", False, [(90.0, -1, "single"), (270.0, 1, "single"), (330.0, -1, "single"), (150.0, 1, "single"), (30.0, 1, "single"), (210.0, -1, "single")]),
    (3, 0, "Octa Plus", False, [(0.0, -1, "single"), (180.0, -1, "single"), (45.0, 1, "single"), (135.0, 1, "single"), (315.0, 1, "single"), (225.0, 1, "single"), (90.0, -1, "single"), (270.0, -1, "single")]),
    (3, 1, "Octa X", False, [(22.5, -1, "single"), (202.5, -1, "single"), (67.5, 1, "single"), (157.5, 1, "single"), (337.5, 1, "single"), (247.5, 1, "single"), (112.5, -1, "single"), (292.5, -1, "single")]),
    (4, 0, "OctaQuad Plus", True, [
        (0.0, 1, "top"), (270.0, -1, "top"), (180.0, 1, "top"), (90.0, -1, "top"),
        (270.0, 1, "bottom"), (0.0, -1, "bottom"), (90.0, 1, "bottom"), (180.0, -1, "bottom"),
    ]),
    (4, 1, "OctaQuad X", True, [
        (45.0, 1, "top"), (315.0, -1, "top"), (225.0, 1, "top"), (135.0, -1, "top"),
        (315.0, 1, "bottom"), (45.0, -1, "bottom"), (135.0, 1, "bottom"), (225.0, -1, "bottom"),
    ]),
    (5, 0, "Y6A", True, [
        (300.0, -1, "top"), (60.0, 1, "top"), (180.0, 1, "top"),
        (300.0, 1, "bottom"), (60.0, -1, "bottom"), (180.0, -1, "bottom"),
    ]),
    (5, 10, "Y6B", True, [
        (60.0, -1, "top"), (300.0, 1, "top"), (180.0, 1, "top"),
        (180.0, -1, "bottom"), (60.0, 1, "bottom"), (300.0, -1, "bottom"),
    ]),
]


def _circ_angle_err_deg(a_deg: float, b_deg: float) -> float:
    diff = (a_deg - b_deg) % 360.0
    return min(diff, 360.0 - diff)


def _match_ardupilot_spec(
    active_rotors: list[dict[str, Any]],
    spec: tuple[int, int, str, bool, list[tuple[float, int, str]]],
) -> list[dict[str, Any]] | None:
    _fc, _ft, _label, is_coax, servo_specs = spec
    n = len(active_rotors)
    if n != len(servo_specs):
        return None
    radii = [math.hypot(float(r["x_mm"]), float(r["y_mm"])) for r in active_rotors]
    mean_r = sum(radii) / n
    if mean_r <= 1.0:
        return None
    if any(abs(rad - mean_r) > max(15.0, 0.15 * mean_r) for rad in radii):
        return None

    tol_mm = max(15.0, 0.05 * mean_r)
    rotor_meta: list[dict[str, Any]] = []
    if is_coax:
        # Cluster into XY coaxial pairs and verify strict vertical separation (FRD: z_top < z_bottom)
        clusters: list[list[dict[str, Any]]] = []
        for r in active_rotors:
            rx, ry = float(r["x_mm"]), float(r["y_mm"])
            placed = False
            for cl in clusters:
                cx = sum(float(item["x_mm"]) for item in cl) / len(cl)
                cy = sum(float(item["y_mm"]) for item in cl) / len(cl)
                if math.hypot(rx - cx, ry - cy) <= tol_mm:
                    cl.append(r)
                    placed = True
                    break
            if not placed:
                clusters.append([r])
        if any(len(cl) != 2 for cl in clusters) or len(clusters) * 2 != n:
            return None
        for cl in clusters:
            r0, r1 = sorted(cl, key=lambda item: float(item["z_mm"]))
            if float(r1["z_mm"]) - float(r0["z_mm"]) <= 1e-6:
                return None
            cx = 0.5 * (float(r0["x_mm"]) + float(r1["x_mm"]))
            cy = 0.5 * (float(r0["y_mm"]) + float(r1["y_mm"]))
            ang = math.degrees(math.atan2(cy, cx)) % 360.0
            rotor_meta.append({"rotor": r0, "angle_deg": ang, "spin": int(r0["spin"]), "layer": "top"})
            rotor_meta.append({"rotor": r1, "angle_deg": ang, "spin": int(r1["spin"]), "layer": "bottom"})
    else:
        for r in active_rotors:
            ang = math.degrees(math.atan2(float(r["y_mm"]), float(r["x_mm"]))) % 360.0
            rotor_meta.append({"rotor": r, "angle_deg": ang, "spin": int(r["spin"]), "layer": "single"})

    used: set[int] = set()
    servo_map: list[dict[str, Any]] = []
    for servo_idx, (exp_ang, exp_spin, exp_layer) in enumerate(servo_specs, start=1):
        match_i: int | None = None
        best_err = 999.0
        for i, rm in enumerate(rotor_meta):
            if i in used:
                continue
            if rm["layer"] != exp_layer or rm["spin"] != exp_spin:
                continue
            err = _circ_angle_err_deg(rm["angle_deg"], exp_ang)
            if err <= 5.0 and err < best_err:
                best_err = err
                match_i = i
        if match_i is None:
            return None
        used.add(match_i)
        matched = rotor_meta[match_i]
        servo_map.append(
            {
                "servo": servo_idx,
                "rotor_id": str(matched["rotor"]["id"]),
                "angle_deg": round(float(exp_ang), 1),
                "spin": int(exp_spin),
                "layer": exp_layer,
            }
        )
    return servo_map


def map_ardupilot_servo_order(
    active_rotors: list[dict[str, Any]],
    frame_class: int,
    frame_type: int,
) -> list[dict[str, Any]] | None:
    """Return SERVO1..SERVOn mapping when active_rotors exactly match AP_MotorsMatrix.cpp."""
    for spec in ARDUPILOT_FRAME_SPECS:
        if spec[0] == frame_class and spec[1] == frame_type:
            return _match_ardupilot_spec(active_rotors, spec)
    return None


def detect_ardupilot_frame(active_rotors: list[dict[str, Any]]) -> tuple[int, int, str] | None:
    """Detect exact standard ArduCopter FRAME_CLASS/FRAME_TYPE (angles, spin, layer) or None."""
    for spec in ARDUPILOT_FRAME_SPECS:
        if _match_ardupilot_spec(active_rotors, spec) is not None:
            return (spec[0], spec[1], spec[2])
    return None


def _pwm_from_thrust_expo(u_thrust: float, expo: float) -> float:
    u = max(0.0, min(1.0, u_thrust))
    if expo <= 1e-9:
        return u
    disc = max(0.0, (1.0 - expo) ** 2 + 4.0 * expo * u)
    return (-(1.0 - expo) + math.sqrt(disc)) / (2.0 * expo)


def _tensor_dict(t: tuple[float, float, float, float, float, float]) -> dict[str, float]:
    return {
        "ixx": t[0],
        "iyy": t[1],
        "izz": t[2],
        "ixy": t[3],
        "ixz": t[4],
        "iyz": t[5],
    }


def derive_export_model(
    cfg: dict[str, Any],
    *,
    model_name: str | None = None,
    altitude_m: float | None = None,
    payload_g: float | None = None,
    payload_x_mm: float | None = None,
    payload_y_mm: float | None = None,
    hover_only: bool = False,
    motor_constant: float | None = None,
    moment_constant: float | None = None,
    rotor_drag_coeff: float | None = None,
    rolling_moment_coeff: float | None = None,
    time_constant_up: float | None = None,
    time_constant_down: float | None = None,
    frame_class: int | None = None,
    frame_type: int | None = None,
    mot_thst_expo: float = 0.65,
    mot_spin_arm: float = 0.10,
    mot_spin_min: float = 0.15,
    require_ardupilot_frame: bool = False,
) -> dict[str, Any]:
    sim = _load_sim_module()
    _validate_cfg_strict(cfg, altitude_m)
    sim.validate_cfg(cfg)

    if hover_only and (rotor_drag_coeff is not None or rolling_moment_coeff is not None):
        raise ValueError("--hover-only cannot be combined with --rotor-drag-coeff or --rolling-moment-coeff.")
    if motor_constant is not None and (not math.isfinite(motor_constant) or motor_constant <= 0.0):
        raise ValueError("--motor-constant must be a finite number > 0.")
    if moment_constant is not None and (not math.isfinite(moment_constant) or moment_constant <= 0.0):
        raise ValueError("--moment-constant must be a finite number > 0.")
    if rotor_drag_coeff is not None and (not math.isfinite(rotor_drag_coeff) or rotor_drag_coeff < 0.0):
        raise ValueError("--rotor-drag-coeff must be a finite number >= 0.")
    if rolling_moment_coeff is not None and (not math.isfinite(rolling_moment_coeff) or rolling_moment_coeff < 0.0):
        raise ValueError("--rolling-moment-coeff must be a finite number >= 0.")
    if time_constant_up is not None and (not math.isfinite(time_constant_up) or time_constant_up <= 0.0):
        raise ValueError("--time-constant-up must be a finite number > 0.")
    if time_constant_down is not None and (not math.isfinite(time_constant_down) or time_constant_down <= 0.0):
        raise ValueError("--time-constant-down must be a finite number > 0.")
    if frame_class is not None and frame_class <= 0:
        raise ValueError("--frame-class must be > 0.")
    if frame_type is not None and frame_type < 0:
        raise ValueError("--frame-type must be >= 0.")
    if not (0.0 <= mot_thst_expo <= 1.0):
        raise ValueError("--mot-thst-expo must be in [0.0, 1.0].")
    if not (0.0 < mot_spin_arm < 1.0):
        raise ValueError("--mot-spin-arm must be in (0.0, 1.0).")
    if not (mot_spin_arm < mot_spin_min < 1.0):
        raise ValueError("--mot-spin-min must be in (mot_spin_arm, 1.0).")

    trim = sim.solve_static_trim(
        cfg,
        altitude_m=altitude_m,
        payload_g=payload_g,
        payload_x_mm=payload_x_mm,
        payload_y_mm=payload_y_mm,
    )
    if not trim.get("feasible", False):
        raise ValueError(f"Trim infeasible: {trim.get('reason', 'unknown error')}")

    env_raw = cfg.get("environment")
    if env_raw is not None and not isinstance(env_raw, dict):
        raise ValueError("environment must be a JSON object.")
    env = env_raw or {}
    alt = float(altitude_m if altitude_m is not None else env.get("altitude_m", 0.0))
    temp_c_raw = env.get("temp_c")
    temp_c_mode = str(env.get("temp_c_mode") or "local_oat_c")
    rho = float(sim.isa_air_density(alt, temp_c_raw, temp_c_mode=temp_c_mode))

    active_cfg_rotors = [dict(r) for r in cfg["rotors"] if r.get("enabled", True)]
    trim_by_id = {r["id"]: r for r in trim["rotors"]}
    n_rotors = len(active_cfg_rotors)
    if n_rotors == 0:
        raise ValueError("No active rotors available to export.")

    prop = cfg.get("propeller")
    mot = cfg.get("motor")
    bat = cfg.get("battery")
    if not isinstance(prop, dict):
        raise ValueError("propeller must be a JSON object.")
    if not isinstance(mot, dict):
        raise ValueError("motor must be a JSON object.")
    if not isinstance(bat, dict):
        raise ValueError("battery must be a JSON object.")
    af_raw = cfg.get("airframe")
    if af_raw is not None and not isinstance(af_raw, dict):
        raise ValueError("airframe must be a JSON object.")
    af = af_raw or {}

    diam_m = float(prop["diameter_in"]) * 0.0254
    radius_m = diam_m / 2.0
    area_m2 = math.pi * radius_m * radius_m
    solidity = float(prop.get("solidity", 0.085))
    cd0 = float(prop.get("cd0", 0.015))
    omega_max = float(prop["max_rpm"]) * (2.0 * math.pi / 60.0)
    t_max_sl_n = (float(prop["max_thrust_g"]) / 1000.0) * float(sim.G_ACCEL)
    t_max_local_n = t_max_sl_n * (rho / float(sim.RHO_SL))

    k_f_est = (t_max_sl_n / (omega_max * omega_max)) * (rho / float(sim.RHO_SL))
    k_f = float(motor_constant) if motor_constant is not None else k_f_est
    k_f_source = "cli_override" if motor_constant is not None else "estimate"

    tau_up_cfg = float(mot.get("tau_s", 0.030))
    tau_up = float(time_constant_up) if time_constant_up is not None else tau_up_cfg
    tau_up_source = "cli_override" if time_constant_up is not None else "config"

    tau_down_est = 2.0 * tau_up
    tau_down = float(time_constant_down) if time_constant_down is not None else tau_down_est
    tau_down_source = "cli_override" if time_constant_down is not None else "estimate"

    if hover_only:
        regime = "hover-only"
        k_d = 0.0
        k_d_source = "hover_only"
        k_r = 0.0
        k_r_source = "hover_only"
    else:
        regime = "forward-flight-baseline"
        k_d_ind = C_H_DEFAULT * math.sqrt(rho * area_m2 * k_f / 2.0)
        k_d_prof = 0.25 * rho * area_m2 * solidity * cd0 * radius_m
        k_d_est = k_d_ind + k_d_prof
        k_d = float(rotor_drag_coeff) if rotor_drag_coeff is not None else k_d_est
        k_d_source = "cli_override" if rotor_drag_coeff is not None else "estimate"

        k_r_est = C_R_DEFAULT * k_f
        k_r = float(rolling_moment_coeff) if rolling_moment_coeff is not None else k_r_est
        k_r_source = "cli_override" if rolling_moment_coeff is not None else "estimate"

    # Mass, CG & exact Steiner inertia decomposition (FRD mm -> FLU m)
    m_tot = float(trim["mass"]["auw_kg"])
    cg_mm = trim["mass"]["cg_mm"]
    cg_frd_m = (float(cg_mm["x"]) / 1000.0, float(cg_mm["y"]) / 1000.0, float(cg_mm["z"]) / 1000.0)
    cg_flu = frd_mm_to_flu_m(float(cg_mm["x"]), float(cg_mm["y"]), float(cg_mm["z"]))
    inertia_src = trim["mass"]["inertia_kg_m2"]
    i_tot_flu = inertia_frd_to_flu(
        float(inertia_src["Ixx"]),
        float(inertia_src["Iyy"]),
        float(inertia_src["Izz"]),
        float(inertia_src.get("Ixy", 0.0)),
        float(inertia_src.get("Ixz", 0.0)),
        float(inertia_src.get("Iyz", 0.0)),
    )
    validate_inertia_tensor(*i_tot_flu, label="total_inertia_flu")

    rotor_positions_flu = [
        frd_mm_to_flu_m(float(r["x_mm"]), float(r["y_mm"]), float(r["z_mm"]))
        for r in active_cfg_rotors
    ]

    # Exact Steiner subtraction; reduce m_r only if extreme synthetic geometry breaks PD/triangle
    m_r_trial = min(MAX_ROTOR_LINK_MASS_KG, (MAX_ROTOR_MASS_FRACTION * m_tot) / n_rotors)
    chosen: tuple[float, float, tuple[float, float, float], tuple[float, float, float, float, float, float], float, float] | None = None
    last_err: Exception | None = None
    while m_r_trial >= MIN_ROTOR_LINK_MASS_KG:
        ixy_r = m_r_trial * (3.0 * radius_m * radius_m + ROTOR_VISUAL_HEIGHT_M * ROTOR_VISUAL_HEIGHT_M) / 12.0
        iz_r = 0.5 * m_r_trial * radius_m * radius_m
        try:
            validate_inertia_tensor(ixy_r, ixy_r, iz_r, label="rotor_link")
            m_base, r_base_flu, i_base_flu = _subtract_steiner(
                i_tot_flu, m_tot, cg_flu, rotor_positions_flu, m_r_trial, ixy_r, iz_r
            )
            validate_inertia_tensor(*i_base_flu, label="base_link")
            chosen = (m_r_trial, m_base, r_base_flu, i_base_flu, ixy_r, iz_r)
            break
        except ValueError as exc:
            last_err = exc
            m_r_trial *= 0.5

    if chosen is None:
        raise ValueError(f"Failed to compute valid base_link inertia after Steiner subtraction: {last_err}")

    m_r, m_base, r_base_flu, i_base_flu, ixy_r, iz_r = chosen
    i_rotor_flu = (ixy_r, ixy_r, iz_r, 0.0, 0.0, 0.0)

    # Per-rotor export descriptors (fleet mean fallback avoids k_m_est == 0 when a rotor has zero hover thrust)
    pos_km_samples = [
        float(trim_by_id[r["id"]]["torque_nm"]) / float(trim_by_id[r["id"]]["thrust_n"])
        for r in active_cfg_rotors
        if float(trim_by_id[r["id"]]["thrust_n"]) > 1e-6 and float(trim_by_id[r["id"]]["torque_nm"]) > 1e-9
    ]
    km_fleet_fallback = (
        sum(pos_km_samples) / len(pos_km_samples)
        if pos_km_samples
        else max(1e-4, 0.05 * radius_m)
    )
    rotors_out: list[dict[str, Any]] = []
    for idx, r in enumerate(active_cfg_rotors):
        rr = trim_by_id[r["id"]]
        spin = int(r["spin"])
        t_hover = float(rr["thrust_n"])
        q_hover = float(rr["torque_nm"])
        if t_hover > 1e-6 and q_hover > 1e-9:
            k_m_est = q_hover / t_hover
        else:
            k_m_est = km_fleet_fallback
        k_m = float(moment_constant) if moment_constant is not None else k_m_est
        k_m_source = "cli_override" if moment_constant is not None else "estimate"
        x_mm, y_mm, z_mm = float(r["x_mm"]), float(r["y_mm"]), float(r["z_mm"])
        pos_flu = rotor_positions_flu[idx]
        arm_frd_cg = (
            x_mm / 1000.0 - cg_frd_m[0],
            y_mm / 1000.0 - cg_frd_m[1],
            z_mm / 1000.0 - cg_frd_m[2],
        )
        turning_dir = "ccw" if spin == 1 else "cw"
        km_signed = spin * k_m
        rotors_out.append(
            {
                "index": idx,
                "id": r["id"],
                "spin": spin,
                "turning_direction": turning_dir,
                "pos_frd_mm": [x_mm, y_mm, z_mm],
                "pos_flu_m": [pos_flu[0], pos_flu[1], pos_flu[2]],
                "arm_frd_cg_m": [arm_frd_cg[0], arm_frd_cg[1], arm_frd_cg[2]],
                "hover_thrust_n": t_hover,
                "hover_torque_nm": q_hover,
                "hover_rpm": float(rr["rpm"]),
                "hover_throttle_pct": float(rr["throttle_pct"]),
                "kappa_wake": float(rr["kappa_wake"]),
                "moment_constant_m": k_m,
                "moment_constant_source": k_m_source,
                "px4_km_signed_m": km_signed,
                "px4_ct_n": t_max_local_n,
            }
        )

    # ArduPilot frame detection (strict: never guess unknown custom geometries)
    detected = detect_ardupilot_frame(active_cfg_rotors)
    ardupilot_frame: dict[str, Any] | None = None
    if frame_class is not None or frame_type is not None:
        if frame_class is None or frame_type is None:
            if detected is None:
                raise ValueError(
                    f"Custom {n_rotors}-rotor geometry is not a standard ArduPilot frame; "
                    "provide both --frame-class and --frame-type explicitly."
                )
            fc = frame_class if frame_class is not None else detected[0]
            ft = frame_type if frame_type is not None else detected[1]
        else:
            fc, ft = frame_class, frame_type
        servo_map = map_ardupilot_servo_order(active_cfg_rotors, fc, ft)
        ardupilot_frame = {
            "frame_class": fc,
            "frame_type": ft,
            "label": f"CLI override ({fc}/{ft})",
            "source": "cli_override",
            "servo_map": servo_map,
        }
    elif detected is not None:
        servo_map = map_ardupilot_servo_order(active_cfg_rotors, detected[0], detected[1])
        ardupilot_frame = {
            "frame_class": detected[0],
            "frame_type": detected[1],
            "label": detected[2],
            "source": "auto_detected",
            "servo_map": servo_map,
        }
    elif require_ardupilot_frame:
        raise ValueError(
            f"Unmapped {n_rotors}-rotor geometry for ArduPilot .parm export; "
            "specify --frame-class and --frame-type explicitly (or export --format sdf/urdf/px4)."
        )

    # Battery specs (PX4 = V/cell; ArduPilot = pack V)
    chem = str(bat.get("chemistry", "lipo")).lower()
    if chem not in sim.CELL_SPECS:
        raise ValueError(f"Unsupported battery chemistry '{chem}'.")
    _v_nom, v_cell_low, v_cell_max = (float(x) for x in sim.CELL_SPECS[chem])
    v_cell_crit = float(sim.CELL_CRIT_V[chem])
    cells_s = int(bat["cells_s"])
    capacity_mah = int(round(float(bat["capacity_mah"])))

    # Linearized hover thrust ratio for ArduPilot AP_MotorsMulticopter
    mean_hover_t_n = sum(r["hover_thrust_n"] for r in rotors_out) / n_rotors
    mot_thst_hover = mean_hover_t_n / t_max_local_n
    pwm_implied_expo = _pwm_from_thrust_expo(mot_thst_hover, mot_thst_expo)
    mean_elec_thr_pct = sum(r["hover_throttle_pct"] for r in rotors_out) / n_rotors
    max_elec_thr_pct = float(trim["summary"]["max_rotor_throttle_pct"])

    # Body bounding box for visual/collision geometry
    wb_m = float(af.get("wheelbase_mm", 300.0)) / 1000.0
    body_xy = max(0.06, 0.35 * wb_m)
    body_z = max(0.04, 0.18 * wb_m)

    slug = _sanitize_model_name(model_name if model_name else str(cfg.get("name", "uav_model")))
    net_yaw_nm = sum(r["spin"] * r["moment_constant_m"] * r["hover_thrust_n"] for r in rotors_out)

    return {
        "source_name": str(cfg.get("name", "UAV")),
        "model_name": slug,
        "regime": regime,
        "hover_only": hover_only,
        "environment": {
            "altitude_m": alt,
            "temp_c": temp_c_raw,
            "temp_local_c": float(trim["environment"]["temp_local_c"]),
            "isa_deviation_c": float(trim["environment"]["isa_deviation_c"]),
            "temp_c_convention": temp_c_mode,
            "rho_kg_m3": rho,
        },
        "geometry": {
            "wheelbase_m": wb_m,
            "prop_diameter_m": diam_m,
            "prop_radius_m": radius_m,
            "rotor_visual_height_m": ROTOR_VISUAL_HEIGHT_M,
            "body_box_m": [body_xy, body_xy, body_z],
        },
        "mass": {
            "auw_kg": m_tot,
            "base_link_mass_kg": m_base,
            "rotor_link_mass_kg": m_r,
            "cg_frd_mm": [float(cg_mm["x"]), float(cg_mm["y"]), float(cg_mm["z"])],
            "cg_flu_m": [cg_flu[0], cg_flu[1], cg_flu[2]],
            "base_link_cg_flu_m": [r_base_flu[0], r_base_flu[1], r_base_flu[2]],
            "total_inertia_flu_kg_m2": _tensor_dict(i_tot_flu),
            "base_link_inertia_flu_kg_m2": _tensor_dict(i_base_flu),
            "rotor_link_inertia_flu_kg_m2": _tensor_dict(i_rotor_flu),
        },
        "trim_summary": {
            "twr_effective": float(trim["summary"]["twr_effective"]),
            "max_rotor_throttle_pct": max_elec_thr_pct,
            "mean_rotor_throttle_pct": mean_elec_thr_pct,
            "net_yaw_torque_nm": float(net_yaw_nm),
            "yaw_torque_check_nm": float(trim["summary"]["net_yaw_torque_nm"]),
        },
        "derived_parameters": {
            "omega_max_rad_s": omega_max,
            "t_max_local_n": t_max_local_n,
            "motor_constant": k_f,
            "motor_constant_source": k_f_source,
            "time_constant_up_s": tau_up,
            "time_constant_up_source": tau_up_source,
            "time_constant_down_s": tau_down,
            "time_constant_down_source": tau_down_source,
            "rotor_drag_coeff": k_d,
            "rotor_drag_coeff_source": k_d_source,
            "rolling_moment_coeff": k_r,
            "rolling_moment_coeff_source": k_r_source,
            "c_h_default": C_H_DEFAULT,
            "c_r_default": C_R_DEFAULT,
            "solidity": solidity,
            "cd0": cd0,
            "mot_thst_hover_linear": mot_thst_hover,
            "mot_thst_expo": mot_thst_expo,
            "pwm_implied_under_expo": pwm_implied_expo,
            "mot_spin_arm": mot_spin_arm,
            "mot_spin_min": mot_spin_min,
        },
        "battery": {
            "chemistry": chem,
            "cells_s": cells_s,
            "capacity_mah": capacity_mah,
            "v_cell_empty": v_cell_low,
            "v_cell_charged": v_cell_max,
            "v_cell_crit": v_cell_crit,
            "v_pack_max": cells_s * v_cell_max,
            "v_pack_low": cells_s * v_cell_low,
            "v_pack_crit": cells_s * v_cell_crit,
        },
        "ardupilot_frame": ardupilot_frame,
        "rotors": rotors_out,
    }


_NEG_ZERO_TOKEN_RE = re.compile(r"^-0(?:\.0+)?(?:e[+-]?\d+)?$", flags=re.IGNORECASE)
_XML_NUMERIC_TAGS = frozenset({
    "pose",
    "mass",
    "ixx",
    "ixy",
    "ixz",
    "iyy",
    "iyz",
    "izz",
    "size",
    "radius",
    "length",
    "xyz",
    "lower",
    "upper",
    "timeConstantUp",
    "timeConstantDown",
    "maxRotVelocity",
    "motorConstant",
    "momentConstant",
    "motorNumber",
    "rotorDragCoefficient",
    "rollingMomentCoefficient",
    "rotorVelocitySlowdownSim",
})
_XML_NUMERIC_ATTRS_BY_TAG: dict[str, frozenset[str]] = {
    "origin": frozenset({"xyz", "rpy"}),
    "mass": frozenset({"value"}),
    "inertia": frozenset({"ixx", "ixy", "ixz", "iyy", "iyz", "izz"}),
    "box": frozenset({"size"}),
    "cylinder": frozenset({"radius", "length"}),
    "axis": frozenset({"xyz"}),
}


def _check_xml_numeric_tokens(raw: str, label: str, where: str) -> None:
    for tok in raw.split():
        try:
            val = float(tok)
        except ValueError as exc:
            raise ValueError(f"{label}: non-numeric token {tok!r} in {where}.") from exc
        if not math.isfinite(val):
            raise ValueError(f"{label}: non-finite numeric token {tok!r} in {where}.")
        if _NEG_ZERO_TOKEN_RE.match(tok):
            raise ValueError(f"{label}: negative zero formatting {tok!r} in {where}.")


def _check_xml_clean(xml_text: str, label: str) -> None:
    root = ET.fromstring(xml_text)
    for el in root.iter():
        if el.tag in _XML_NUMERIC_TAGS and el.text and el.text.strip():
            _check_xml_numeric_tokens(el.text, label, f"<{el.tag}>")
        num_attrs = _XML_NUMERIC_ATTRS_BY_TAG.get(el.tag)
        if num_attrs:
            for attr, val in el.attrib.items():
                if attr in num_attrs:
                    _check_xml_numeric_tokens(val, label, f"<{el.tag} {attr}=...>")


def _comment_for_motor_constant(p: dict[str, Any]) -> str:
    if p["motor_constant_source"] == "cli_override":
        return "CLI override: motor-constant (units: N/(rad/s)^2)"
    return (
        "Initial estimate: near-hover k_F = (T_max_sl / omega_max^2) * (rho / rho_sl) "
        "from uav_physics_sim.py (units: N/(rad/s)^2); valid near-hover (NASA-20250010439)"
    )


def _comment_for_moment_constant(r: dict[str, Any]) -> str:
    if r["moment_constant_source"] == "cli_override":
        return "CLI override: moment-constant (units: m = N*m/N; magnitude only, sign set by turningDirection)"
    return (
        f"Initial estimate: hover trim Q_i/T_i from uav_physics_sim.py incl. kappa_wake={_fmt_f(r['kappa_wake'], 4)} "
        "(units: m = N*m/N); valid near-hover (NASA-20250010439)"
    )


def _comment_for_tau_up(p: dict[str, Any]) -> str:
    if p["time_constant_up_source"] == "cli_override":
        return "CLI override: time-constant-up (units: s)"
    return "From motor.tau_s in config (units: s)"


def _comment_for_tau_down(p: dict[str, Any]) -> str:
    if p["time_constant_down_source"] == "cli_override":
        return "CLI override: time-constant-down (units: s)"
    return (
        "Initial estimate: 2.0 * timeConstantUp (ESC spin-down asymmetry without aggressive "
        "regenerative braking; units: s; CLI override: time-constant-down)"
    )


def _comment_for_rotor_drag(p: dict[str, Any]) -> str:
    src = p["rotor_drag_coeff_source"]
    if src == "hover_only":
        return (
            "hover-only mode enabled: rotorDragCoefficient zeroed per near-hover constant C_T/C_Q "
            "simplification (NASA-20250010439). Valid ONLY near hover; forward-flight rotor H-force "
            "drag is disabled (arXiv:2106.08015 NeuroBEM)."
        )
    if src == "cli_override":
        return "CLI override: rotor-drag-coeff (units: N*s^2/(m*rad))"
    return (
        f"Initial estimate: k_D = c_H*sqrt(rho*A*k_F/2) + 0.25*rho*A*sigma*cd0*R "
        f"(c_H={_fmt_f(p['c_h_default'], 2)} momentum H-force + BET profile H-force; "
        "units: N*s^2/(m*rad)). Valid for moderate forward flight; calibrate via SysID/BEMT "
        "for agile high-speed flight (arXiv:2106.08015 NeuroBEM)."
    )


def _comment_for_rolling_moment(p: dict[str, Any]) -> str:
    src = p["rolling_moment_coeff_source"]
    if src == "hover_only":
        return (
            "hover-only mode enabled: rollingMomentCoefficient zeroed per near-hover simplification "
            "(NASA-20250010439). Valid ONLY near hover; edgewise lift-dissymmetry rolling moment "
            "is disabled (arXiv:2106.08015 NeuroBEM)."
        )
    if src == "cli_override":
        return "CLI override: rolling-moment-coeff (units: N*m*s^2/(m*rad))"
    return (
        f"Initial estimate: k_R = c_R*k_F (c_R={_fmt_f(p['c_r_default'], 2)} linearized BET "
        "advancing/retreating lift dissymmetry; units: N*m*s^2/(m*rad)). Valid for moderate "
        "forward flight; calibrate via SysID/BEMT for agile high-speed flight "
        "(arXiv:2106.08015 NeuroBEM)."
    )


def render_sdf(model: dict[str, Any]) -> str:
    m = model["mass"]
    env = model["environment"]
    geom = model["geometry"]
    ts = model["trim_summary"]
    p = model["derived_parameters"]
    name_esc = escape(model["model_name"], {'"': "&quot;"})
    src_cmt = _xml_comment_safe(model["source_name"])
    bx, by, bz = geom["body_box_m"]
    bcx, bcy, bcz = m["base_link_cg_flu_m"]
    bi = m["base_link_inertia_flu_kg_m2"]
    ri = m["rotor_link_inertia_flu_kg_m2"]
    cg_frd = m["cg_frd_mm"]
    cg_flu = m["cg_flu_m"]
    n_rot = len(model["rotors"])

    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        "<!--",
        "  Generated by uav_export.py (drone-engineering plugin, Phase 2)",
        f"  Source: {src_cmt} | Regime: {_xml_comment_safe(model['regime'])}",
        "  Frame: FLU (+X Forward, +Y Left, +Z Up), SI units (m, kg, s, rad, N, N*m)",
        f"  Environment: alt={_fmt_f(env['altitude_m'], 1)} m, temp={_fmt_f(env['temp_local_c'], 1)} C, rho={_fmt_f(env['rho_kg_m3'], 6)} kg/m^3",
        f"  Trim summary: AUW={_fmt_f(m['auw_kg'], 4)} kg, TWR={_fmt_f(ts['twr_effective'], 2)}, max_rotor_throttle={_fmt_f(ts['max_rotor_throttle_pct'], 1)}%",
        "  Validity: motorConstant/momentConstant are near-hover constants (NASA-20250010439);",
        "            rotorDragCoefficient/rollingMomentCoefficient are conservative initial",
        "            first-principles estimates for moderate forward flight unless hover-only",
        "            or overridden (agile high-speed flight requires SysID or BEMT per",
        "            arXiv:2106.08015 NeuroBEM).",
        "-->",
        '<sdf version="1.9">',
        f'  <model name="{name_esc}">',
        '    <link name="base_link">',
        "      <inertial>",
        f"        <!-- Composite CG FRD=({_fmt_f(cg_frd[0], 2)}, {_fmt_f(cg_frd[1], 2)}, {_fmt_f(cg_frd[2], 2)}) mm -> FLU=({_fmt_f(cg_flu[0])}, {_fmt_f(cg_flu[1])}, {_fmt_f(cg_flu[2])}) m;",
        f"             base_link mass and Steiner inertia exactly deduct {n_rot} x {_fmt_f(m['rotor_link_mass_kg'])} kg rotor links -->",
        f"        <pose>{_fmt_f(bcx)} {_fmt_f(bcy)} {_fmt_f(bcz)} 0 0 0</pose>",
        f"        <mass>{_fmt_mass(m['base_link_mass_kg'])}</mass>",
        "        <inertia>",
        f"          <ixx>{_fmt_e(bi['ixx'])}</ixx>",
        f"          <ixy>{_fmt_mass(bi['ixy'])}</ixy>",
        f"          <ixz>{_fmt_mass(bi['ixz'])}</ixz>",
        f"          <iyy>{_fmt_e(bi['iyy'])}</iyy>",
        f"          <iyz>{_fmt_mass(bi['iyz'])}</iyz>",
        f"          <izz>{_fmt_e(bi['izz'])}</izz>",
        "        </inertia>",
        "      </inertial>",
        '      <collision name="base_link_collision">',
        "        <geometry>",
        f"          <box><size>{_fmt_f(bx)} {_fmt_f(by)} {_fmt_f(bz)}</size></box>",
        "        </geometry>",
        "      </collision>",
        '      <visual name="base_link_visual">',
        "        <geometry>",
        f"          <box><size>{_fmt_f(bx)} {_fmt_f(by)} {_fmt_f(bz)}</size></box>",
        "        </geometry>",
        "      </visual>",
        "    </link>",
    ]

    for r in model["rotors"]:
        idx = r["index"]
        rid_cmt = _xml_comment_safe(r["id"])
        frd = r["pos_frd_mm"]
        flu = r["pos_flu_m"]
        spin_txt = "+1 (CCW from above, +Mz_FRD / -Mz_FLU)" if r["spin"] == 1 else "-1 (CW from above, -Mz_FRD / +Mz_FLU)"
        lines.extend(
            [
                "",
                f"    <!-- Rotor {idx} ({rid_cmt}): FRD=({_fmt_f(frd[0], 1)}, {_fmt_f(frd[1], 1)}, {_fmt_f(frd[2], 1)}) mm -> "
                f"FLU=({_fmt_f(flu[0])}, {_fmt_f(flu[1])}, {_fmt_f(flu[2])}) m | spin={spin_txt} -->",
                f'    <link name="rotor_{idx}">',
                f'      <pose relative_to="base_link">{_fmt_f(flu[0])} {_fmt_f(flu[1])} {_fmt_f(flu[2])} 0 0 0</pose>',
                "      <inertial>",
                f"        <mass>{_fmt_mass(m['rotor_link_mass_kg'])}</mass>",
                "        <inertia>",
                f"          <ixx>{_fmt_e(ri['ixx'])}</ixx>",
                f"          <ixy>{_fmt_mass(ri['ixy'])}</ixy>",
                f"          <ixz>{_fmt_mass(ri['ixz'])}</ixz>",
                f"          <iyy>{_fmt_e(ri['iyy'])}</iyy>",
                f"          <iyz>{_fmt_mass(ri['iyz'])}</iyz>",
                f"          <izz>{_fmt_e(ri['izz'])}</izz>",
                "        </inertia>",
                "      </inertial>",
                f'      <visual name="rotor_{idx}_visual">',
                "        <geometry>",
                f"          <cylinder><radius>{_fmt_f(geom['prop_radius_m'])}</radius><length>{_fmt_f(geom['rotor_visual_height_m'])}</length></cylinder>",
                "        </geometry>",
                "      </visual>",
                "    </link>",
                f'    <joint name="rotor_{idx}_joint" type="revolute">',
                "      <parent>base_link</parent>",
                f"      <child>rotor_{idx}</child>",
                "      <axis>",
                "        <xyz>0 0 1</xyz>",
                "        <limit><lower>-1e16</lower><upper>1e16</upper></limit>",
                "      </axis>",
                "    </joint>",
                '    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">',
                f"      <robotNamespace>{name_esc}</robotNamespace>",
                f"      <jointName>rotor_{idx}_joint</jointName>",
                f"      <linkName>rotor_{idx}</linkName>",
                f"      <turningDirection>{r['turning_direction']}</turningDirection>",
                f"      <!-- {_xml_comment_safe(_comment_for_tau_up(p))} -->",
                f"      <timeConstantUp>{_fmt_f(p['time_constant_up_s'])}</timeConstantUp>",
                f"      <!-- {_xml_comment_safe(_comment_for_tau_down(p))} -->",
                f"      <timeConstantDown>{_fmt_f(p['time_constant_down_s'])}</timeConstantDown>",
                "      <!-- From propeller.max_rpm * 2*pi/60 (units: rad/s) -->",
                f"      <maxRotVelocity>{_fmt_f(p['omega_max_rad_s'], 4)}</maxRotVelocity>",
                f"      <!-- {_xml_comment_safe(_comment_for_motor_constant(p))} -->",
                f"      <motorConstant>{_fmt_e(p['motor_constant'])}</motorConstant>",
                f"      <!-- {_xml_comment_safe(_comment_for_moment_constant(r))} -->",
                f"      <momentConstant>{_fmt_e(r['moment_constant_m'])}</momentConstant>",
                "      <commandSubTopic>command/motor_speed</commandSubTopic>",
                f"      <motorNumber>{idx}</motorNumber>",
                f"      <!-- {_xml_comment_safe(_comment_for_rotor_drag(p))} -->",
                f"      <rotorDragCoefficient>{_fmt_e(p['rotor_drag_coeff'])}</rotorDragCoefficient>",
                f"      <!-- {_xml_comment_safe(_comment_for_rolling_moment(p))} -->",
                f"      <rollingMomentCoefficient>{_fmt_e(p['rolling_moment_coeff'])}</rollingMomentCoefficient>",
                "      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>",
                "      <motorType>velocity</motorType>",
                "    </plugin>",
            ]
        )

    lines.extend(["  </model>", "</sdf>", ""])
    xml_text = "\n".join(lines)
    _check_xml_clean(xml_text, "SDF")
    return xml_text


def render_urdf(model: dict[str, Any]) -> str:
    m = model["mass"]
    geom = model["geometry"]
    name_esc = escape(model["model_name"], {'"': "&quot;"})
    src_cmt = _xml_comment_safe(model["source_name"])
    bx, by, bz = geom["body_box_m"]
    bcx, bcy, bcz = m["base_link_cg_flu_m"]
    bi = m["base_link_inertia_flu_kg_m2"]
    ri = m["rotor_link_inertia_flu_kg_m2"]

    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        "<!--",
        "  Generated by uav_export.py (drone-engineering plugin, Phase 2)",
        f"  Source: {src_cmt} | Frame: FLU (+X Forward, +Y Left, +Z Up), SI units (m, kg, s, rad)",
        f"  Total AUW: {_fmt_f(m['auw_kg'], 4)} kg (exact Steiner decomposition across base_link and {len(model['rotors'])} rotor links)",
        "-->",
        f'<robot name="{name_esc}">',
        '  <link name="base_link">',
        "    <inertial>",
        f'      <origin xyz="{_fmt_f(bcx)} {_fmt_f(bcy)} {_fmt_f(bcz)}" rpy="0 0 0"/>',
        f'      <mass value="{_fmt_mass(m["base_link_mass_kg"])}"/>',
        f'      <inertia ixx="{_fmt_e(bi["ixx"])}" ixy="{_fmt_mass(bi["ixy"])}" ixz="{_fmt_mass(bi["ixz"])}" '
        f'iyy="{_fmt_e(bi["iyy"])}" iyz="{_fmt_mass(bi["iyz"])}" izz="{_fmt_e(bi["izz"])}"/>',
        "    </inertial>",
        "    <visual>",
        "      <geometry>",
        f'        <box size="{_fmt_f(bx)} {_fmt_f(by)} {_fmt_f(bz)}"/>',
        "      </geometry>",
        "    </visual>",
        "    <collision>",
        "      <geometry>",
        f'        <box size="{_fmt_f(bx)} {_fmt_f(by)} {_fmt_f(bz)}"/>',
        "      </geometry>",
        "    </collision>",
        "  </link>",
    ]

    for r in model["rotors"]:
        idx = r["index"]
        rid_cmt = _xml_comment_safe(r["id"])
        flu = r["pos_flu_m"]
        lines.extend(
            [
                f"  <!-- Rotor {idx} ({rid_cmt}): {r['turning_direction'].upper()} (spin={r['spin']:+d}) -->",
                f'  <link name="rotor_{idx}">',
                "    <inertial>",
                '      <origin xyz="0 0 0" rpy="0 0 0"/>',
                f'      <mass value="{_fmt_mass(m["rotor_link_mass_kg"])}"/>',
                f'      <inertia ixx="{_fmt_e(ri["ixx"])}" ixy="{_fmt_mass(ri["ixy"])}" ixz="{_fmt_mass(ri["ixz"])}" '
                f'iyy="{_fmt_e(ri["iyy"])}" iyz="{_fmt_mass(ri["iyz"])}" izz="{_fmt_e(ri["izz"])}"/>',
                "    </inertial>",
                "    <visual>",
                "      <geometry>",
                f'        <cylinder radius="{_fmt_f(geom["prop_radius_m"])}" length="{_fmt_f(geom["rotor_visual_height_m"])}"/>',
                "      </geometry>",
                "    </visual>",
                "  </link>",
                f'  <joint name="rotor_{idx}_joint" type="continuous">',
                '    <parent link="base_link"/>',
                f'    <child link="rotor_{idx}"/>',
                f'    <origin xyz="{_fmt_f(flu[0])} {_fmt_f(flu[1])} {_fmt_f(flu[2])}" rpy="0 0 0"/>',
                '    <axis xyz="0 0 1"/>',
                "  </joint>",
            ]
        )

    lines.extend(["</robot>", ""])
    xml_text = "\n".join(lines)
    _check_xml_clean(xml_text, "URDF")
    return xml_text


def render_px4_params(model: dict[str, Any]) -> str:
    if len(model["rotors"]) > 12:
        raise ValueError(
            f"PX4 Control Allocation supports at most 12 rotors (CA_ROTOR0..11), got {len(model['rotors'])}."
        )
    b = model["battery"]
    env = model["environment"]
    lines = [
        "# Generated by uav_export.py (drone-engineering plugin, Phase 2)",
        f"# Source: {_param_comment_safe(model['source_name'])} | Frame: FRD (+X Forward, +Y Right, +Z Down)",
        f"# Environment: alt={_fmt_f(env['altitude_m'], 1)} m, temp={_fmt_f(env['temp_local_c'], 1)} C, rho={_fmt_f(env['rho_kg_m3'], 6)} kg/m^3",
        "# Rotor positions (PX/PY/PZ) are relative to composite CG in FRD meters.",
        "# CA_ROTOR<i>_KM is signed: + for CCW (spin=+1, +Mz_FRD), - for CW (spin=-1, -Mz_FRD).",
        "# Verify motor ordering and spin direction with PROPS REMOVED before flight.",
        "",
        f"param set-default CA_ROTOR_COUNT {len(model['rotors'])}",
    ]

    for r in model["rotors"]:
        i = r["index"]
        ax, ay, az = r["arm_frd_cg_m"]
        lines.extend(
            [
                "",
                f"# Rotor {i}: {_param_comment_safe(r['id'])} | {r['turning_direction'].upper()} (spin={r['spin']:+d}) | kappa_wake={_fmt_f(r['kappa_wake'], 4)}",
                f"param set-default CA_ROTOR{i}_PX {_fmt_f(ax)}",
                f"param set-default CA_ROTOR{i}_PY {_fmt_f(ay)}",
                f"param set-default CA_ROTOR{i}_PZ {_fmt_f(az)}",
                f"param set-default CA_ROTOR{i}_AX 0.000000",
                f"param set-default CA_ROTOR{i}_AY 0.000000",
                f"param set-default CA_ROTOR{i}_AZ -1.000000",
                f"param set-default CA_ROTOR{i}_CT {_fmt_f(r['px4_ct_n'], 4)}",
                f"param set-default CA_ROTOR{i}_KM {_fmt_f(r['px4_km_signed_m'], 6)}",
            ]
        )

    lines.extend(
        [
            "",
            f"# Battery parameters ({b['chemistry'].upper()} {b['cells_s']}S)",
            f"param set-default BAT1_N_CELLS {b['cells_s']}",
            f"param set-default BAT1_CAPACITY {b['capacity_mah']}  # mAh",
            f"param set-default BAT1_V_EMPTY {_fmt_f(b['v_cell_empty'], 2)}  # V/cell (NOT pack voltage)",
            f"param set-default BAT1_V_CHARGED {_fmt_f(b['v_cell_charged'], 2)}  # V/cell (NOT pack voltage)",
            "",
        ]
    )
    return "\n".join(lines)


def render_ardupilot_parm(model: dict[str, Any]) -> str:
    frame = model["ardupilot_frame"]
    if frame is None:
        raise ValueError(
            "Unmapped rotor geometry for ArduPilot .parm export; "
            "provide --frame-class and --frame-type explicitly."
        )
    p = model["derived_parameters"]
    b = model["battery"]
    ts = model["trim_summary"]
    env = model["environment"]
    u_hover = p["mot_thst_hover_linear"]

    lines = [
        "# Generated by uav_export.py (drone-engineering plugin, Phase 2)",
        f"# Source: {_param_comment_safe(model['source_name'])} | Frame: FRD (+X Forward, +Y Right, +Z Down)",
        f"# Detected/Selected Frame: {_param_comment_safe(frame['label'])} ({_param_comment_safe(frame['source'])})",
        f"# Environment: alt={_fmt_f(env['altitude_m'], 1)} m, temp={_fmt_f(env['temp_local_c'], 1)} C, rho={_fmt_f(env['rho_kg_m3'], 6)} kg/m^3",
        "# Verify motor order and spin direction against AP_MotorsMatrix diagram with PROPS REMOVED.",
        "# Rotor spin mapping (from above):",
    ]
    for r in model["rotors"]:
        mz_sign = "+Mz_FRD" if r["spin"] == 1 else "-Mz_FRD"
        lines.append(
            f"#   [{r['index']}] {_param_comment_safe(r['id'])}: {r['turning_direction'].upper()} (spin={r['spin']:+d}, {mz_sign}), "
            f"FRD=({_fmt_f(r['pos_frd_mm'][0], 1)}, {_fmt_f(r['pos_frd_mm'][1], 1)}, {_fmt_f(r['pos_frd_mm'][2], 1)}) mm"
        )
    servo_map = frame.get("servo_map")
    if servo_map:
        lines.append("# AP_MotorsMatrix SERVO1..SERVOn order:")
        for sm in servo_map:
            s_dir = "CCW" if sm["spin"] == 1 else "CW"
            layer_txt = f", {sm['layer']}" if sm["layer"] != "single" else ""
            lines.append(
                f"#   SERVO{sm['servo']} -> {_param_comment_safe(sm['rotor_id'])} ({s_dir}, angle={sm['angle_deg']:.1f} deg{layer_txt})"
            )

    lines.extend(
        [
            "",
            f"FRAME_CLASS {frame['frame_class']}",
            f"FRAME_TYPE {frame['frame_type']}",
            "# MOT_THST_HOVER is linearized mean thrust ratio mean(T_i)/T_max_local for AP_MotorsMulticopter",
            f"# (implied PWM under MOT_THST_EXPO={_fmt_f(p['mot_thst_expo'], 2)}: {_fmt_f(p['pwm_implied_under_expo'], 4)}; "
            f"sim electrical throttle mean={_fmt_f(ts['mean_rotor_throttle_pct'], 1)}%, max={_fmt_f(ts['max_rotor_throttle_pct'], 1)}%)",
        ]
    )
    if u_hover < 0.125 or u_hover > 0.8:
        lines.append(
            f"# WARNING: MOT_THST_HOVER={_fmt_f(u_hover, 4)} is outside typical ArduCopter bounds [0.125, 0.800]; verify TWR/sizing."
        )

    lines.extend(
        [
            f"MOT_THST_HOVER {_fmt_f(u_hover, 4)}",
            f"MOT_THST_EXPO {_fmt_f(p['mot_thst_expo'], 4)}",
            f"MOT_SPIN_ARM {_fmt_f(p['mot_spin_arm'], 4)}",
            f"MOT_SPIN_MIN {_fmt_f(p['mot_spin_min'], 4)}",
            f"# Battery pack voltages ({b['chemistry'].upper()} {b['cells_s']}S)",
            f"MOT_BAT_VOLT_MAX {_fmt_f(b['v_pack_max'], 2)}",
            f"MOT_BAT_VOLT_MIN {_fmt_f(b['v_pack_crit'], 2)}",
            f"BATT_CAPACITY {b['capacity_mah']}",
            f"BATT_LOW_VOLT {_fmt_f(b['v_pack_low'], 2)}",
            f"BATT_CRT_VOLT {_fmt_f(b['v_pack_crit'], 2)}",
            "# Keep all pre-arm safety checks enabled for flight",
            "ARMING_CHECK 1",
            "",
        ]
    )
    return "\n".join(lines)


def _selected_formats(fmt: str) -> list[str]:
    return ["sdf", "urdf", "px4", "parm"] if fmt == "all" else [fmt]


def _ext_for_format(fmt: str) -> str:
    return {"sdf": ".sdf", "urdf": ".urdf", "px4": ".px4params", "parm": ".parm"}[fmt]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Export uav_physics_sim.py JSON specs to Gazebo SDF, ROS 2 URDF, PX4 CA_*, and ArduPilot .parm."
    )
    parser.add_argument("--config", help="Path to JSON config file, or '-' for stdin.")
    parser.add_argument("--preset", choices=["quad", "hex", "coax"], default="quad")
    parser.add_argument("--format", choices=["sdf", "urdf", "px4", "parm", "all"], default="all")
    parser.add_argument("--out-dir", help="Write <model-name>.{sdf,urdf,px4params,parm} into this directory.")
    parser.add_argument("--force", action="store_true", help="Allow overwriting existing files in --out-dir (never follows symlinks).")
    parser.add_argument("--model-name", help="Override sanitized XML/SDF/URDF model name.")
    parser.add_argument("--json", action="store_true", help="Emit structured JSON output (allow_nan=False).")

    parser.add_argument("--altitude-m", type=float)
    parser.add_argument("--payload-g", type=float)
    parser.add_argument("--payload-x-mm", type=float)
    parser.add_argument("--payload-y-mm", type=float)

    parser.add_argument("--hover-only", action="store_true", help="Zero rotorDragCoefficient and rollingMomentCoefficient.")
    parser.add_argument("--motor-constant", type=float, help="Override k_F [N/(rad/s)^2] (> 0).")
    parser.add_argument("--moment-constant", type=float, help="Override |k_M| [m = N*m/N] (> 0; sign comes from spin).")
    parser.add_argument("--rotor-drag-coeff", type=float, help="Override k_D [N*s^2/(m*rad)] (>= 0).")
    parser.add_argument("--rolling-moment-coeff", type=float, help="Override k_R [N*m*s^2/(m*rad)] (>= 0).")
    parser.add_argument("--time-constant-up", type=float, help="Override motor spin-up tau [s] (> 0).")
    parser.add_argument("--time-constant-down", type=float, help="Override motor spin-down tau [s] (> 0).")

    parser.add_argument("--frame-class", type=int, help="Override ArduPilot FRAME_CLASS (> 0).")
    parser.add_argument("--frame-type", type=int, help="Override ArduPilot FRAME_TYPE (>= 0).")
    parser.add_argument("--mot-thst-expo", type=float, default=0.65, help="ArduPilot MOT_THST_EXPO in [0.0, 1.0].")
    parser.add_argument("--mot-spin-arm", type=float, default=0.10, help="ArduPilot MOT_SPIN_ARM in (0.0, 1.0).")
    parser.add_argument("--mot-spin-min", type=float, default=0.15, help="ArduPilot MOT_SPIN_MIN in (mot_spin_arm, 1.0).")
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    try:
        _ensure_finite_args(args)
        sim = _load_sim_module()
        cfg = _load_cfg(args.config, args.preset, sim)
        selected = _selected_formats(args.format)
        model = derive_export_model(
            cfg,
            model_name=args.model_name,
            altitude_m=args.altitude_m,
            payload_g=args.payload_g,
            payload_x_mm=args.payload_x_mm,
            payload_y_mm=args.payload_y_mm,
            hover_only=args.hover_only,
            motor_constant=args.motor_constant,
            moment_constant=args.moment_constant,
            rotor_drag_coeff=args.rotor_drag_coeff,
            rolling_moment_coeff=args.rolling_moment_coeff,
            time_constant_up=args.time_constant_up,
            time_constant_down=args.time_constant_down,
            frame_class=args.frame_class,
            frame_type=args.frame_type,
            mot_thst_expo=args.mot_thst_expo,
            mot_spin_arm=args.mot_spin_arm,
            mot_spin_min=args.mot_spin_min,
            require_ardupilot_frame=("parm" in selected),
        )

        renderers = {
            "sdf": render_sdf,
            "urdf": render_urdf,
            "px4": render_px4_params,
            "parm": render_ardupilot_parm,
        }
        artifacts = {fmt: renderers[fmt](model) for fmt in selected}

        written_files: dict[str, str] = {}
        if args.out_dir:
            out_dir = Path(args.out_dir)
            if out_dir.is_symlink():
                raise ValueError(f"Refusing to write to symlink --out-dir: {out_dir}")
            out_dir.mkdir(parents=True, exist_ok=True)
            planned_dests = {
                fmt: out_dir / f"{model['model_name']}{_ext_for_format(fmt)}"
                for fmt in artifacts
            }
            for fmt, dest in planned_dests.items():
                if dest.is_symlink():
                    raise ValueError(f"Refusing to write through symlink destination: {dest}")
                if dest.exists() and not args.force:
                    raise ValueError(f"Refusing to overwrite existing file without --force: {dest}")
            flags = os.O_WRONLY | os.O_CREAT | os.O_NOFOLLOW | (os.O_TRUNC if args.force else os.O_EXCL)
            for fmt, content in artifacts.items():
                dest = planned_dests[fmt]
                try:
                    fd = os.open(str(dest), flags, 0o644)
                except FileExistsError as exc:
                    raise ValueError(f"Refusing to overwrite existing file without --force: {dest}") from exc
                with os.fdopen(fd, "w", encoding="utf-8") as fh:
                    fh.write(content)
                written_files[fmt] = str(dest)

        if args.json:
            payload: dict[str, Any] = {
                "model_name": model["model_name"],
                "source_name": model["source_name"],
                "regime": model["regime"],
                "environment": model["environment"],
                "mass": model["mass"],
                "trim_summary": model["trim_summary"],
                "derived_parameters": model["derived_parameters"],
                "battery": model["battery"],
                "ardupilot_frame": model["ardupilot_frame"],
                "rotors": model["rotors"],
                "artifacts": artifacts,
            }
            if written_files:
                payload["written_files"] = written_files
            print(json.dumps(_sanitize_json(payload), indent=2, allow_nan=False))
            return 0

        if written_files and args.format == "all":
            print(f"Exported {model['model_name']} ({model['regime']}) to {args.out_dir}:")
            for fmt, path_str in written_files.items():
                print(f"  [{fmt}] {path_str}")
            return 0

        if len(selected) == 1:
            sys.stdout.write(artifacts[selected[0]])
            return 0

        print(f"=== UAV Export: {model['model_name']} ({model['regime']}) ===")
        for fmt in selected:
            print(f"\n--- {fmt.upper()} ---")
            sys.stdout.write(artifacts[fmt])
        return 0
    except (ValueError, OverflowError, OSError, KeyError, TypeError, ET.ParseError, json.JSONDecodeError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
