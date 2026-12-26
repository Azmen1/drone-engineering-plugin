#!/usr/bin/env python3
"""UAV coordinate-frame vector/quaternion converter and motor notch-frequency calculator."""

from __future__ import annotations

import argparse
import json
import math
import sys
from typing import Any

# Change-of-basis matrices (both involutions: M = M^T = M^-1)
R_NED_TO_ENU = ((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0))
R_FLU_TO_FRD = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))


def matmul(a: tuple[tuple[float, ...], ...], b: tuple[tuple[float, ...], ...]) -> tuple[tuple[float, ...], ...]:
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _normalize_quat_wxyz(w: float, x: float, y: float, z: float) -> tuple[float, float, float, float]:
    if not all(math.isfinite(c) for c in (w, x, y, z)):
        raise ValueError("Quaternion components must be finite")
    scale = max(abs(w), abs(x), abs(y), abs(z))
    if scale == 0.0:
        raise ValueError("Quaternion norm cannot be zero")
    ws, xs, ys, zs = w / scale, x / scale, y / scale, z / scale
    n_s = math.hypot(ws, xs, ys, zs)
    if not (math.isfinite(n_s) and n_s > 0.0):
        raise ValueError("Quaternion norm must be finite and non-zero")
    return (ws / n_s, xs / n_s, ys / n_s, zs / n_s)


def quat_wxyz_to_rot(w: float, x: float, y: float, z: float) -> tuple[tuple[float, ...], ...]:
    w, x, y, z = _normalize_quat_wxyz(w, x, y, z)
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)),
        (2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)),
        (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)),
    )


def rot_to_quat_wxyz(r: tuple[tuple[float, ...], ...]) -> tuple[float, float, float, float]:
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2][1] - r[1][2]) / s
        y = (r[0][2] - r[2][0]) / s
        z = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        w = (r[2][1] - r[1][2]) / s
        x = 0.25 * s
        y = (r[0][1] + r[1][0]) / s
        z = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        w = (r[0][2] - r[2][0]) / s
        x = (r[0][1] + r[1][0]) / s
        y = 0.25 * s
        z = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        w = (r[1][0] - r[0][1]) / s
        x = (r[0][2] + r[2][0]) / s
        y = (r[1][2] + r[2][1]) / s
        z = 0.25 * s
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    return (w, x, y, z)


def rot_to_rpy_deg(r: tuple[tuple[float, ...], ...]) -> tuple[float, float, float]:
    sinp = max(-1.0, min(1.0, -r[2][0]))
    pitch = math.asin(sinp)
    if abs(abs(sinp) - 1.0) > 1e-6:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-r[0][1], r[1][1])
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def _check_finite_num(val: Any, label: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{label} must be a finite number, got {val!r}.")
    fval = float(val)
    if not math.isfinite(fval):
        raise ValueError(f"{label} must be finite, got {val!r}.")
    return fval


def _check_int(val: Any, label: str) -> int:
    if isinstance(val, bool) or not isinstance(val, int):
        raise ValueError(f"{label} must be an integer, got {val!r}.")
    return val


def convert_vec(src: str, dst: str, x: float, y: float, z: float) -> dict[str, Any]:
    world = {"ned", "enu"}
    body = {"frd", "flu"}
    if not ((src in world and dst in world) or (src in body and dst in body)):
        raise ValueError(f"Cannot convert directly between {src} and {dst} (must both be world or both body).")
    x = _check_finite_num(x, "x")
    y = _check_finite_num(y, "y")
    z = _check_finite_num(z, "z")

    if src == dst:
        ox, oy, oz = x, y, z
    elif src in world:
        ox, oy, oz = y, x, -z
    else:
        ox, oy, oz = x, -y, -z

    return {"from": src, "to": dst, "input": [x, y, z], "output": [round(ox, 6), round(oy, 6), round(oz, 6)]}


def convert_quat(src: str, dst: str, q_vals: list[float]) -> dict[str, Any]:
    valid_frames = ("ned_frd", "enu_flu")
    if src not in valid_frames or dst not in valid_frames:
        raise ValueError(f"src/dst must be one of {valid_frames}, got src={src!r}, dst={dst!r}.")
    if not isinstance(q_vals, (list, tuple)) or len(q_vals) != 4:
        raise ValueError("Provide exactly 4 quaternion components.")
    q_clean = [_check_finite_num(v, f"q[{i}]") for i, v in enumerate(q_vals)]
    if src == "ned_frd":
        w, x, y, z = q_clean
    else:
        x, y, z, w = q_clean

    r_src = quat_wxyz_to_rot(w, x, y, z)
    if src == dst:
        r_dst = r_src
    else:
        # Both transforms are symmetric involutions: R_dst = R_NED_TO_ENU * R_src * R_FLU_TO_FRD
        r_dst = matmul(matmul(R_NED_TO_ENU, r_src), R_FLU_TO_FRD)

    qw, qx, qy, qz = rot_to_quat_wxyz(r_dst)
    roll, pitch, yaw = rot_to_rpy_deg(r_dst)
    out = [qw, qx, qy, qz] if dst == "ned_frd" else [qx, qy, qz, qw]
    order = "w,x,y,z" if dst == "ned_frd" else "x,y,z,w"

    return {
        "from": src,
        "to": dst,
        "output_order": order,
        "quaternion": [round(v, 6) for v in out],
        "euler_deg_zyx": {"roll": round(roll, 2), "pitch": round(pitch, 2), "yaw": round(yaw, 2)},
    }


def rpy_deg_to_rot(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[tuple[float, ...], ...]:
    r, p, y = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


BOARD_ROTATIONS: dict[int, tuple[str, tuple[float, float, float]]] = {
    0: ("ROTATION_NONE", (0.0, 0.0, 0.0)),
    1: ("ROTATION_YAW_45", (0.0, 0.0, 45.0)),
    2: ("ROTATION_YAW_90", (0.0, 0.0, 90.0)),
    3: ("ROTATION_YAW_135", (0.0, 0.0, 135.0)),
    4: ("ROTATION_YAW_180", (0.0, 0.0, 180.0)),
    5: ("ROTATION_YAW_225", (0.0, 0.0, 225.0)),
    6: ("ROTATION_YAW_270", (0.0, 0.0, 270.0)),
    7: ("ROTATION_YAW_315", (0.0, 0.0, 315.0)),
    8: ("ROTATION_ROLL_180", (180.0, 0.0, 0.0)),
    9: ("ROTATION_ROLL_180_YAW_45", (180.0, 0.0, 45.0)),
    10: ("ROTATION_ROLL_180_YAW_90", (180.0, 0.0, 90.0)),
    11: ("ROTATION_ROLL_180_YAW_135", (180.0, 0.0, 135.0)),
    12: ("ROTATION_PITCH_180", (0.0, 180.0, 0.0)),
    13: ("ROTATION_ROLL_180_YAW_225", (180.0, 0.0, 225.0)),
    14: ("ROTATION_ROLL_180_YAW_270", (180.0, 0.0, 270.0)),
    15: ("ROTATION_ROLL_180_YAW_315", (180.0, 0.0, 315.0)),
    16: ("ROTATION_ROLL_90", (90.0, 0.0, 0.0)),
    20: ("ROTATION_ROLL_270", (270.0, 0.0, 0.0)),
    24: ("ROTATION_PITCH_90", (0.0, 90.0, 0.0)),
    25: ("ROTATION_PITCH_270", (0.0, 270.0, 0.0)),
}

BOARD_ROTATION_ALIASES: dict[str, int] = {
    "ROTATION_ROLL_180_YAW_180": 12,
    "ROLL_180_YAW_180": 12,
}

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_B = WGS84_A * (1.0 - WGS84_F)
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
WGS84_EP2 = (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B)


def _lla_to_ecef(lat_deg: float, lon_deg: float, alt_m: float) -> tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    s_lat = math.sin(lat)
    c_lat = math.cos(lat)
    s_lon = math.sin(lon)
    c_lon = math.cos(lon)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s_lat * s_lat)
    x = (n + alt_m) * c_lat * c_lon
    y = (n + alt_m) * c_lat * s_lon
    z = (n * (1.0 - WGS84_E2) + alt_m) * s_lat
    return (x, y, z)


def _ecef_to_lla(x: float, y: float, z: float) -> tuple[float, float, float]:
    """Convert ECEF (m) to WGS84 (lat_deg, lon_deg, alt_ellipsoidal_m) via Bowring refinement."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    if p < 1e-12:
        lat = math.copysign(math.pi / 2.0, z)
        alt = abs(z) - WGS84_B
        return (math.degrees(lat), math.degrees(lon), alt)
    theta = math.atan2(z * WGS84_A, p * WGS84_B)
    st, ct = math.sin(theta), math.cos(theta)
    lat = math.atan2(
        z + WGS84_EP2 * WGS84_B * (st**3),
        p - WGS84_E2 * WGS84_A * (ct**3),
    )
    for _ in range(3):
        s_lat = math.sin(lat)
        c_lat = math.cos(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s_lat * s_lat)
        alt = (p / c_lat - n) if abs(c_lat) > 1e-6 else (z / s_lat - n * (1.0 - WGS84_E2))
        lat = math.atan2(z + WGS84_E2 * n * s_lat, p)
    s_lat = math.sin(lat)
    c_lat = math.cos(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s_lat * s_lat)
    alt = (p / c_lat - n) if abs(c_lat) > 1e-6 else (z / s_lat - n * (1.0 - WGS84_E2))
    lon_deg = ((math.degrees(lon) + 180.0) % 360.0) - 180.0
    return (math.degrees(lat), lon_deg, alt)


def convert_euler(
    frame: str,
    roll_deg: float | None,
    pitch_deg: float | None,
    yaw_deg: float | None,
    q_vals: list[float] | None,
) -> dict[str, Any]:
    if frame not in ("ned_frd", "enu_flu"):
        raise ValueError(f"frame must be 'ned_frd' or 'enu_flu', got {frame!r}.")
    order = "w,x,y,z" if frame == "ned_frd" else "x,y,z,w"
    has_rpy = any(v is not None for v in (roll_deg, pitch_deg, yaw_deg))
    if q_vals is not None and has_rpy:
        raise ValueError("Provide either --q or (--roll-deg, --pitch-deg, --yaw-deg), not both.")
    if q_vals is not None:
        if not isinstance(q_vals, (list, tuple)) or len(q_vals) != 4:
            raise ValueError("Provide exactly 4 quaternion components.")
        q_clean = [_check_finite_num(v, f"q[{i}]") for i, v in enumerate(q_vals)]
        w, x, y, z = q_clean if frame == "ned_frd" else (q_clean[3], q_clean[0], q_clean[1], q_clean[2])
        r_mat = quat_wxyz_to_rot(w, x, y, z)
        r_deg, p_deg, y_deg = rot_to_rpy_deg(r_mat)
        return {
            "frame": frame,
            "input_order": order,
            "quaternion": [round(v, 6) for v in q_clean],
            "euler_deg_zyx": {"roll": round(r_deg, 3), "pitch": round(p_deg, 3), "yaw": round(y_deg, 3)},
        }
    if roll_deg is None or pitch_deg is None or yaw_deg is None:
        raise ValueError("Provide --roll-deg, --pitch-deg, and --yaw-deg, or --q.")
    roll_deg = _check_finite_num(roll_deg, "roll_deg")
    pitch_deg = _check_finite_num(pitch_deg, "pitch_deg")
    yaw_deg = _check_finite_num(yaw_deg, "yaw_deg")
    r_mat = rpy_deg_to_rot(roll_deg, pitch_deg, yaw_deg)
    qw, qx, qy, qz = rot_to_quat_wxyz(r_mat)
    q_out = [qw, qx, qy, qz] if frame == "ned_frd" else [qx, qy, qz, qw]
    return {
        "frame": frame,
        "output_order": order,
        "euler_deg_zyx": {"roll": round(roll_deg, 3), "pitch": round(pitch_deg, 3), "yaw": round(yaw_deg, 3)},
        "quaternion": [round(v, 6) for v in q_out],
    }


def lookup_board_rot(enum_id: int | None, name: str | None) -> dict[str, Any]:
    found_id: int | None = None
    if enum_id is not None and name is not None:
        raise ValueError("Provide either --id or --name, not both.")
    if enum_id is not None:
        enum_id = _check_int(enum_id, "enum_id")
        if enum_id not in BOARD_ROTATIONS:
            raise ValueError(f"Unsupported board rotation ID {enum_id}. Known IDs: {sorted(BOARD_ROTATIONS)}")
        found_id = enum_id
    elif name is not None:
        norm = name.strip().upper()
        if norm in BOARD_ROTATION_ALIASES:
            found_id = BOARD_ROTATION_ALIASES[norm]
        else:
            for k, (nm, _) in BOARD_ROTATIONS.items():
                if nm == norm or nm.replace("ROTATION_", "") == norm:
                    found_id = k
                    break
        if found_id is None:
            raise ValueError(f"Unsupported board rotation name '{name}'.")
    else:
        raise ValueError("Provide --id or --name.")

    rot_name, (r_deg, p_deg, y_deg) = BOARD_ROTATIONS[found_id]
    r_mat = rpy_deg_to_rot(r_deg, p_deg, y_deg)
    qw, qx, qy, qz = rot_to_quat_wxyz(r_mat)
    return {
        "id": found_id,
        "px4_sens_board_rot": found_id,
        "ardupilot_ahrs_orientation": found_id,
        "name": rot_name,
        "euler_deg_zyx": {"roll": r_deg, "pitch": p_deg, "yaw": y_deg},
        "rotation_matrix": [[round(v, 6) for v in row] for row in r_mat],
        "quaternion_wxyz": [round(v, 6) for v in (qw, qx, qy, qz)],
    }


def convert_lla(
    lat0: float,
    lon0: float,
    alt0: float,
    frame: str,
    lat: float | None,
    lon: float | None,
    alt: float | None,
    x: float | None,
    y: float | None,
    z: float | None,
    mode: str,
) -> dict[str, Any]:
    lat0 = _check_finite_num(lat0, "lat0")
    lon0 = _check_finite_num(lon0, "lon0")
    alt0 = _check_finite_num(alt0, "alt0")
    if mode not in ("to_local", "to_lla"):
        raise ValueError(f"Unsupported mode '{mode}'. Use 'to_local' or 'to_lla'.")
    if not (-90.0 <= lat0 <= 90.0) or not (-180.0 <= lon0 <= 180.0):
        raise ValueError("Origin lat0 must be in [-90, 90] and lon0 in [-180, 180].")
    if frame not in ("ned", "enu"):
        raise ValueError(f"Unsupported local frame '{frame}'. Use 'ned' or 'enu'.")
    lat0_r = math.radians(lat0)
    lon0_r = math.radians(lon0)
    sl, cl = math.sin(lat0_r), math.cos(lat0_r)
    so, co = math.sin(lon0_r), math.cos(lon0_r)
    x0, y0, z0 = _lla_to_ecef(lat0, lon0, alt0)

    if mode == "to_local":
        if lat is None or lon is None or alt is None:
            raise ValueError("Provide --lat, --lon, --alt for --to-local.")
        lat = _check_finite_num(lat, "lat")
        lon = _check_finite_num(lon, "lon")
        alt = _check_finite_num(alt, "alt")
        if not (-90.0 <= lat <= 90.0) or not (-180.0 <= lon <= 180.0):
            raise ValueError("Target lat must be in [-90, 90] and lon in [-180, 180].")
        xt, yt, zt = _lla_to_ecef(lat, lon, alt)
        dx, dy, dz = xt - x0, yt - y0, zt - z0
        east = -so * dx + co * dy
        north = -sl * co * dx - sl * so * dy + cl * dz
        up = cl * co * dx + cl * so * dy + sl * dz
        out = [north, east, -up] if frame == "ned" else [east, north, up]
        return {
            "mode": "lla_to_local",
            "frame": frame,
            "method": "wgs84_ecef_bowring",
            "altitude_datum": "alt_ellipsoidal_m",
            "origin_lla": [lat0, lon0, alt0],
            "input_lla": [lat, lon, alt],
            "local_m": [round(v, 4) for v in out],
        }
    if x is None or y is None or z is None:
        raise ValueError("Provide --x, --y, --z for --to-lla.")
    x = _check_finite_num(x, "x")
    y = _check_finite_num(y, "y")
    z = _check_finite_num(z, "z")
    north, east, up = (x, y, -z) if frame == "ned" else (y, x, z)
    dx = -so * east - sl * co * north + cl * co * up
    dy = co * east - sl * so * north + cl * so * up
    dz = cl * north + sl * up
    out_lat, out_lon, out_alt = _ecef_to_lla(x0 + dx, y0 + dy, z0 + dz)
    return {
        "mode": "local_to_lla",
        "frame": frame,
        "method": "wgs84_ecef_bowring",
        "altitude_datum": "alt_ellipsoidal_m",
        "origin_lla": [lat0, lon0, alt0],
        "input_local_m": [x, y, z],
        "lla": [round(out_lat, 9), round(out_lon, 9), round(out_alt, 4)],
    }


def calc_notch(
    rpm: float,
    blades: int,
    poles: int,
    hover_rpm: float | None = None,
    hover_throttle: float = 0.40,
) -> dict[str, Any]:
    rpm = _check_finite_num(rpm, "rpm")
    blades = _check_int(blades, "blades")
    poles = _check_int(poles, "poles")
    if hover_rpm is not None:
        hover_rpm = _check_finite_num(hover_rpm, "hover_rpm")
    hover_throttle = _check_finite_num(hover_throttle, "hover_throttle")
    if rpm <= 0 or blades <= 0 or poles <= 0 or poles % 2 != 0:
        raise ValueError("rpm > 0, blades > 0, and poles must be a positive even integer.")
    if hover_rpm is not None and hover_rpm <= 0:
        raise ValueError("hover_rpm must be > 0.")
    if hover_rpm is not None and hover_rpm > rpm:
        raise ValueError("hover_rpm must be <= rpm.")
    if not (0.05 <= hover_throttle <= 0.95):
        raise ValueError("hover_throttle must be in [0.05, 0.95].")
    f_1x = rpm / 60.0
    f_bpf = f_1x * blades
    f_elec = f_1x * (poles / 2.0)
    ref_rpm = hover_rpm if hover_rpm is not None else rpm
    ref_1x = ref_rpm / 60.0
    ap_freq_hz = round(ref_1x, 1)
    raw_ap_bw = min(0.5 * ref_1x, max(10.0, ref_1x * 0.25))
    ap_bw_hz = math.floor(min(raw_ap_bw, 0.5 * ap_freq_hz) * 10.0 + 1e-9) / 10.0
    px_bw_hz = round(min(100.0, ap_bw_hz), 1)
    hmncs_set = {1, 2}
    if 1 <= blades <= 8:
        hmncs_set.add(blades)
    hmncs_mask = sum(1 << (h - 1) for h in hmncs_set)
    return {
        "rpm": rpm,
        "hover_rpm": round(ref_rpm, 1),
        "blades": blades,
        "motor_poles": poles,
        "motor_1x_hz": round(f_1x, 2),
        "motor_2x_hz": round(2.0 * f_1x, 2),
        "motor_3x_hz": round(3.0 * f_1x, 2),
        "blade_pass_1x_hz": round(f_bpf, 2),
        "blade_pass_2x_hz": round(2.0 * f_bpf, 2),
        "electrical_freq_hz": round(f_elec, 2),
        "ardupilot_params": {
            "INS_HNTCH_ENABLE": 1,
            "INS_HNTCH_MODE": 1,
            "INS_HNTCH_FREQ": ap_freq_hz,
            "INS_HNTCH_BW": ap_bw_hz,
            "INS_HNTCH_REF": round(hover_throttle, 2),
            "INS_HNTCH_HMNCS": hmncs_mask,
        },
        "px4_params": {
            "IMU_GYRO_NF0_FRQ": ap_freq_hz,
            "IMU_GYRO_NF0_BW": px_bw_hz,
            "IMU_GYRO_DNF_EN": 1,
        },
    }


def format_transform_report(cmd: str, res: dict[str, Any]) -> str:
    if cmd == "vec":
        return f"Vector {res['from'].upper()} -> {res['to'].upper()}: {res['input']} -> {res['output']}"
    if cmd == "quat":
        e = res["euler_deg_zyx"]
        return "\n".join([
            f"=== Quaternion {res['from'].upper()} -> {res['to'].upper()} ({res['output_order']}) ===",
            f"Quaternion       : {res['quaternion']}",
            f"Euler ZYX (deg)  : roll={e['roll']}, pitch={e['pitch']}, yaw={e['yaw']}",
        ])
    if cmd == "euler":
        e = res["euler_deg_zyx"]
        order = res.get("output_order", res.get("input_order", ""))
        return "\n".join([
            f"=== Euler <-> Quaternion ({res['frame'].upper()}, {order}) ===",
            f"Euler ZYX (deg)  : roll={e['roll']}, pitch={e['pitch']}, yaw={e['yaw']}",
            f"Quaternion       : {res['quaternion']}",
        ])
    if cmd == "board-rot":
        e = res["euler_deg_zyx"]
        rows = "\n".join(f"  {row}" for row in res["rotation_matrix"])
        return "\n".join([
            f"=== Board Rotation [{res['id']}] {res['name']} ===",
            f"PX4 / ArduPilot  : SENS_BOARD_ROT={res['px4_sens_board_rot']} | AHRS_ORIENTATION={res['ardupilot_ahrs_orientation']}",
            f"Euler ZYX (deg)  : roll={e['roll']}, pitch={e['pitch']}, yaw={e['yaw']}",
            f"Quat (w,x,y,z)   : {res['quaternion_wxyz']}",
            "Rotation Matrix  :",
            rows,
        ])
    if cmd == "lla":
        if res["mode"] == "lla_to_local":
            return "\n".join([
                f"=== WGS84 LLA -> Local {res['frame'].upper()} (m) ===",
                f"Origin LLA       : {res['origin_lla']}",
                f"Input LLA        : {res['input_lla']}",
                f"Local (m)        : {res['local_m']}",
            ])
        return "\n".join([
            f"=== Local {res['frame'].upper()} (m) -> WGS84 LLA ===",
            f"Origin LLA       : {res['origin_lla']}",
            f"Input Local (m)  : {res['input_local_m']}",
            f"Output LLA       : {res['lla']}",
        ])
    ap = res["ardupilot_params"]
    px = res["px4_params"]
    return "\n".join([
        f"=== Harmonic Notch ({res['rpm']} RPM, {res['blades']} blades, {res['motor_poles']} poles) ===",
        f"Motor Harmonics  : 1x={res['motor_1x_hz']} Hz | 2x={res['motor_2x_hz']} Hz | 3x={res['motor_3x_hz']} Hz",
        f"BPF / Electrical : BPF1={res['blade_pass_1x_hz']} Hz | BPF2={res['blade_pass_2x_hz']} Hz | Elec={res['electrical_freq_hz']} Hz",
        f"ArduPilot Params : INS_HNTCH_ENABLE={ap['INS_HNTCH_ENABLE']} INS_HNTCH_MODE={ap['INS_HNTCH_MODE']} INS_HNTCH_FREQ={ap['INS_HNTCH_FREQ']} INS_HNTCH_BW={ap['INS_HNTCH_BW']} INS_HNTCH_REF={ap['INS_HNTCH_REF']} INS_HNTCH_HMNCS={ap['INS_HNTCH_HMNCS']}",
        f"PX4 Params       : IMU_GYRO_NF0_FRQ={px['IMU_GYRO_NF0_FRQ']} IMU_GYRO_NF0_BW={px['IMU_GYRO_NF0_BW']} IMU_GYRO_DNF_EN={px['IMU_GYRO_DNF_EN']}",
    ])


def _ensure_finite_args(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise ValueError(f"Argument '{key}' must be a finite number.")
        if isinstance(val, list):
            for item in val:
                if isinstance(item, float) and not math.isfinite(item):
                    raise ValueError(f"Argument '{key}' must contain only finite numbers.")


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
    parser = argparse.ArgumentParser(description="UAV frame transform, board rotation, LLA, and notch frequency tool.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_vec = sub.add_parser("vec", help="Convert 3D vector between NED<->ENU or FRD<->FLU.")
    p_vec.add_argument("--from", dest="src", choices=["ned", "enu", "frd", "flu"], required=True)
    p_vec.add_argument("--to", dest="dst", choices=["ned", "enu", "frd", "flu"], required=True)
    p_vec.add_argument("--x", type=float, required=True)
    p_vec.add_argument("--y", type=float, required=True)
    p_vec.add_argument("--z", type=float, required=True)
    p_vec.add_argument("--json", action="store_true")

    p_q = sub.add_parser("quat", help="Convert attitude quaternion between ned_frd (wxyz) and enu_flu (xyzw).")
    p_q.add_argument("--from", dest="src", choices=["ned_frd", "enu_flu"], required=True)
    p_q.add_argument("--to", dest="dst", choices=["ned_frd", "enu_flu"], required=True)
    p_q.add_argument("--q", nargs=4, type=float, required=True, metavar=("Q0", "Q1", "Q2", "Q3"))
    p_q.add_argument("--json", action="store_true")

    p_e = sub.add_parser("euler", help="Convert between Euler ZYX (deg) and quaternion.")
    p_e.add_argument("--frame", choices=["ned_frd", "enu_flu"], default="ned_frd")
    p_e.add_argument("--roll-deg", type=float)
    p_e.add_argument("--pitch-deg", type=float)
    p_e.add_argument("--yaw-deg", type=float)
    p_e.add_argument("--q", nargs=4, type=float, metavar=("Q0", "Q1", "Q2", "Q3"))
    p_e.add_argument("--json", action="store_true")

    p_br = sub.add_parser("board-rot", help="Lookup PX4 SENS_BOARD_ROT / ArduPilot AHRS_ORIENTATION enum.")
    p_br.add_argument("--id", dest="enum_id", type=int)
    p_br.add_argument("--name")
    p_br.add_argument("--json", action="store_true")

    p_lla = sub.add_parser("lla", help="Convert GPS WGS84 (lat, lon, alt_ellipsoidal_m) <-> local NED/ENU (m).")
    p_lla.add_argument("--lat0", type=float, required=True)
    p_lla.add_argument("--lon0", type=float, required=True)
    p_lla.add_argument("--alt0", type=float, default=0.0, help="Origin WGS84 ellipsoidal altitude (alt_ellipsoidal_m).")
    p_lla.add_argument("--frame", choices=["ned", "enu"], default="ned")
    dir_grp = p_lla.add_mutually_exclusive_group(required=True)
    dir_grp.add_argument("--to-local", action="store_true")
    dir_grp.add_argument("--to-lla", action="store_true")
    p_lla.add_argument("--lat", type=float)
    p_lla.add_argument("--lon", type=float)
    p_lla.add_argument("--alt", type=float, help="Target WGS84 ellipsoidal altitude (alt_ellipsoidal_m).")
    p_lla.add_argument("--x", type=float)
    p_lla.add_argument("--y", type=float)
    p_lla.add_argument("--z", type=float)
    p_lla.add_argument("--json", action="store_true")

    p_n = sub.add_parser("notch", help="Compute motor shaft, blade-pass, electrical frequencies & firmware notch params.")
    p_n.add_argument("--rpm", type=float, required=True)
    p_n.add_argument("--hover-rpm", type=float)
    p_n.add_argument("--hover-throttle", type=float, default=0.40)
    p_n.add_argument("--blades", type=int, default=2)
    p_n.add_argument("--poles", type=int, default=14)
    p_n.add_argument("--json", action="store_true")

    args = parser.parse_args()
    try:
        _ensure_finite_args(args)
        if args.cmd == "vec":
            res = convert_vec(args.src, args.dst, args.x, args.y, args.z)
        elif args.cmd == "quat":
            res = convert_quat(args.src, args.dst, args.q)
        elif args.cmd == "euler":
            res = convert_euler(args.frame, args.roll_deg, args.pitch_deg, args.yaw_deg, args.q)
        elif args.cmd == "board-rot":
            res = lookup_board_rot(args.enum_id, args.name)
        elif args.cmd == "lla":
            res = convert_lla(
                args.lat0, args.lon0, args.alt0, args.frame,
                args.lat, args.lon, args.alt, args.x, args.y, args.z,
                "to_local" if args.to_local else "to_lla",
            )
        else:
            res = calc_notch(args.rpm, args.blades, args.poles, args.hover_rpm, args.hover_throttle)
        res = _normalize_zero(res)
    except (ValueError, OverflowError, KeyError, TypeError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps(res, indent=2, allow_nan=False))
    else:
        print(format_transform_report(args.cmd, res))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
