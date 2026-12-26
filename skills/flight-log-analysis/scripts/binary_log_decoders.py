#!/usr/bin/env python3
"""Pure-stdlib binary flight log decoders for Phase 6b (PX4 ULog v1 & ArduPilot DataFlash).

Zero external dependencies (struct, io, math, re, bisect, dataclasses only).
All malformed, truncated, unsupported, cyclic, non-finite, or out-of-order inputs
fail closed by raising BinaryDecodeError.
"""

from __future__ import annotations

import bisect
import dataclasses
import io
import math
import re
import struct
from typing import Any

ULOG_MAGIC = b"ULog\x01\x12\x35"
DATAFLASH_MAGIC = b"\xa3\x95"
DATAFLASH_FMT_TYPE = 0x80

MAX_ULOG_FORMATS = 1024
MAX_ULOG_SUBSCRIPTIONS = 2048
MAX_ULOG_ARRAY_LEN = 4096
MAX_NEST_DEPTH = 16
MAX_FLAT_FIELDS = 2048
MAX_STRUCT_BYTES = 65535
MAX_INSTANCES_PER_MSG = 32
MAX_TOTAL_TARGET_ROWS_MULTIPLIER = 16

_ULOG_FIELD_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)(?:\[(\d+)\])?\s+([A-Za-z_][A-Za-z0-9_]*)$")
_ULOG_PRIMITIVES: dict[str, tuple[str, int, bool]] = {
    "int8_t": ("b", 1, False),
    "uint8_t": ("B", 1, False),
    "int16_t": ("h", 2, False),
    "uint16_t": ("H", 2, False),
    "int32_t": ("i", 4, False),
    "uint32_t": ("I", 4, False),
    "int64_t": ("q", 8, False),
    "uint64_t": ("Q", 8, False),
    "float": ("f", 4, True),
    "double": ("d", 8, True),
    "bool": ("B", 1, False),
    "char": ("c", 1, False),
}

# ArduPilot DataFlash format character -> (struct_fmt, byte_size, scale_or_None_for_text_or_array)
DATAFLASH_FMT_TABLE: dict[str, tuple[str, int, float | None]] = {
    "b": ("b", 1, 1.0),
    "B": ("B", 1, 1.0),
    "h": ("h", 2, 1.0),
    "H": ("H", 2, 1.0),
    "i": ("i", 4, 1.0),
    "I": ("I", 4, 1.0),
    "q": ("q", 8, 1.0),
    "Q": ("Q", 8, 1.0),
    "f": ("f", 4, 1.0),
    "d": ("d", 8, 1.0),
    "n": ("4s", 4, None),
    "N": ("16s", 16, None),
    "Z": ("64s", 64, None),
    "c": ("h", 2, 0.01),
    "C": ("H", 2, 0.01),
    "e": ("i", 4, 0.01),
    "E": ("I", 4, 0.01),
    "L": ("i", 4, 1e-7),
    "M": ("B", 1, 1.0),
    # Safe-skip compatibility for real logs containing ISBD raw accel arrays
    "a": ("32h", 64, None),
}

_ULOG_TARGET_TOPICS = frozenset({
    "sensor_gyro",
    "sensor_accel",
    "sensor_combined",
    "esc_status",
    "rpm",
    "vehicle_thrust_setpoint",
    "actuator_controls_0",
    "vehicle_imu_status",
    "battery_status",
    "estimator_status",
    "estimator_innovation_test_ratios",
    "actuator_outputs",
    "actuator_motors",
    "vehicle_gps_position",
    "sensor_gps",
    "input_rc",
})

_DF_TARGET_MSGS = frozenset({
    "IMU",
    "GYR",
    "VIBE",
    "BAT",
    "CURR",
    "XKF4",
    "NKF4",
    "RCOU",
    "GPS",
    "RCIN",
    "RSSI",
    "ESC",
    "RPM",
    "CTUN",
})


class BinaryDecodeError(ValueError):
    """Fail-closed binary log decoding error."""


@dataclasses.dataclass
class DecodedSeries:
    time_s: list[float]
    columns: dict[str, list[float]]
    source: str
    meta: dict[str, Any] = dataclasses.field(default_factory=dict)
    sparse_columns: dict[str, tuple[list[float], list[float]]] = dataclasses.field(default_factory=dict)


@dataclasses.dataclass
class DecodedBinaryLog:
    mode: str
    source: str
    time_unit_used: str
    subsystems: dict[str, DecodedSeries]
    instances_selected: dict[str, int]
    instances_available: dict[str, list[int]]
    binary_meta: dict[str, Any]


def _read_exact(stream: io.BufferedIOBase | io.RawIOBase, n: int) -> bytes:
    """Read up to n bytes reliably from any buffered or pipe binary stream."""
    if n == 0:
        return b""
    chunks: list[bytes] = []
    remaining = n
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            break
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _interp_clamped(t_src: list[float], y_src: list[float], t_dst: list[float]) -> list[float]:
    """Linearly interpolate y_src(t_src) onto t_dst, clamping at boundaries."""
    if not t_src or len(t_src) != len(y_src):
        raise BinaryDecodeError("Internal error: empty or mismatched interpolation source.")
    t_first = t_src[0]
    t_last = t_src[-1]
    y_first = y_src[0]
    y_last = y_src[-1]
    n_src = len(t_src)
    out: list[float] = []
    for tq in t_dst:
        if tq <= t_first:
            out.append(y_first)
            continue
        if tq >= t_last:
            out.append(y_last)
            continue
        idx = bisect.bisect_left(t_src, tq)
        if idx == 0:
            out.append(y_first)
        elif idx >= n_src:
            out.append(y_last)
        else:
            t_l = t_src[idx - 1]
            t_r = t_src[idx]
            if t_r == t_l:
                out.append(y_src[idx])
            else:
                frac = (tq - t_l) / (t_r - t_l)
                out.append(y_src[idx - 1] + frac * (y_src[idx] - y_src[idx - 1]))
    return out


def _select_instance(available: list[int], requested: int | None, label: str) -> int:
    avail_sorted = sorted(set(available))
    if not avail_sorted:
        raise BinaryDecodeError(f"No instances available for {label}.")
    if requested is not None:
        if requested not in avail_sorted:
            avail_str = ", ".join(str(x) for x in avail_sorted)
            raise BinaryDecodeError(
                f"Requested {label} instance {requested} not found; available instance(s): {avail_str}."
            )
        return requested
    return 0 if 0 in avail_sorted else avail_sorted[0]


def _check_finite(val: float, label: str) -> float:
    if not math.isfinite(val):
        raise BinaryDecodeError(f"Non-finite floating-point value ({val!r}) in {label}.")
    return 0.0 if val == 0.0 else float(val)


def _check_monotonic(
    prev_times: dict[Any, float],
    stream_key: Any,
    t_s: float,
    label: str,
) -> None:
    prev = prev_times.get(stream_key)
    if prev is not None and t_s < prev:
        raise BinaryDecodeError(
            f"Regressive timestamp in {label}: {t_s:.6f} s < previous {prev:.6f} s."
        )
    prev_times[stream_key] = t_s


def _bump_rows(row_counts: dict[Any, int], stream_key: Any, max_rows: int, label: str) -> None:
    cnt = row_counts.get(stream_key, 0) + 1
    if cnt > max_rows:
        raise BinaryDecodeError(
            f"Stream {label} exceeds --max-rows limit ({max_rows}). "
            "Increase --max-rows or filter with --t-start/--t-end."
        )
    row_counts[stream_key] = cnt


def _track_stream_limits(
    row_counts: dict[tuple[str, int], int],
    msg_row_counts: dict[str, int],
    seen_instances: dict[str, set[int]],
    mname: str,
    inst_id: int,
    max_rows: int,
    total_target_rows: int,
    label: str,
) -> int:
    insts = seen_instances.setdefault(mname, set())
    if inst_id not in insts:
        if len(insts) >= MAX_INSTANCES_PER_MSG:
            raise BinaryDecodeError(
                f"Message '{mname}' exceeds maximum distinct instances ({MAX_INSTANCES_PER_MSG})."
            )
        insts.add(inst_id)
    _bump_rows(row_counts, (mname, inst_id), max_rows, label)
    msg_row_counts[mname] = msg_row_counts.get(mname, 0) + 1
    new_total = total_target_rows + 1
    global_cap = max_rows * MAX_TOTAL_TARGET_ROWS_MULTIPLIER
    if new_total > global_cap:
        raise BinaryDecodeError(
            f"Total decoded target rows exceed --max-rows global cap ({global_cap})."
        )
    return new_total


def _finalize_optional_nan_buf(
    times: list[float],
    cols: dict[str, list[float]],
    optional_cols: set[str] | frozenset[str],
    nan_skipped: dict[str, int],
    label_prefix: str,
    *,
    preserve_nonzero_cols: tuple[str, ...] = ("fault_flags",),
) -> tuple[list[float], dict[str, list[float]], dict[str, tuple[list[float], list[float]]]] | None:
    """Filter NaN sentinels per channel without dropping rows from any other column."""
    del preserve_nonzero_cols  # all rows are unconditionally preserved now
    total_rows = len(times)
    for k, v in cols.items():
        if len(v) != total_rows:
            raise BinaryDecodeError(
                f"Column length mismatch in {label_prefix}.{k}: {len(v)} != {total_rows}."
            )
    if total_rows == 0 or not cols:
        return None

    min_keep = max(2, int(0.5 * total_rows))
    dense_cols: dict[str, list[float]] = {}
    sparse_cols: dict[str, tuple[list[float], list[float]]] = {}

    for k, vals in cols.items():
        n_nan = sum(1 for v in vals if math.isnan(v))
        if n_nan == 0:
            dense_cols[k] = list(vals)
            continue
        if k not in optional_cols:
            raise BinaryDecodeError(
                f"Non-finite floating-point value (nan) in {label_prefix}.{k}."
            )
        skey = f"{label_prefix}.{k}"
        nan_skipped[skey] = nan_skipped.get(skey, 0) + n_nan
        n_fin = total_rows - n_nan
        if n_fin < min_keep:
            continue
        ft: list[float] = []
        fv: list[float] = []
        for t, v in zip(times, vals):
            if not math.isnan(v):
                ft.append(t)
                fv.append(v)
        sparse_cols[k] = (ft, fv)

    if not dense_cols and not sparse_cols:
        return None
    return list(times), dense_cols, sparse_cols


def _validate_series_lengths(subsystems: dict[str, DecodedSeries], source_label: str) -> None:
    """Enforce uniform column length and finiteness invariant across all decoded subsystems."""
    for sub_name, ds in subsystems.items():
        n = len(ds.time_s)
        for col_name, vals in ds.columns.items():
            if len(vals) != n:
                raise BinaryDecodeError(
                    f"Column length mismatch in '{source_label}' subsystem '{sub_name}.{col_name}': "
                    f"{len(vals)} != {n}."
                )
            for v in vals:
                if not math.isfinite(v):
                    raise BinaryDecodeError(
                        f"Non-finite value leaked into '{source_label}' subsystem '{sub_name}.{col_name}'."
                    )
        for col_name, (st, sv) in ds.sparse_columns.items():
            if len(st) != len(sv):
                raise BinaryDecodeError(
                    f"Sparse column length mismatch in '{source_label}' subsystem '{sub_name}.{col_name}': "
                    f"{len(st)} != {len(sv)}."
                )
            for v in sv:
                if not math.isfinite(v):
                    raise BinaryDecodeError(
                        f"Non-finite value leaked into '{source_label}' sparse subsystem '{sub_name}.{col_name}'."
                    )


def _ensure_positive_duration(subsystems: dict[str, DecodedSeries], source_label: str) -> None:
    if not subsystems:
        raise BinaryDecodeError(
            f"Binary log '{source_label}' yielded zero recognized flight-log subsystems."
        )
    t_min = min(cs.time_s[0] for cs in subsystems.values())
    t_max = max(cs.time_s[-1] for cs in subsystems.values())
    if t_max <= t_min:
        raise BinaryDecodeError(
            f"Zero-duration log in '{source_label}' (all timestamps identical)."
        )


def _validate_instance_arg(val: int | None, name: str) -> None:
    if val is not None and val < 0:
        raise BinaryDecodeError(f"--{name}-instance must be >= 0, got {val}.")


# ---------------------------------------------------------------------------
# PX4 ULog v1 (.ulg) Decoder
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class _ULogFieldSpec:
    offset: int
    struct_fmt: str
    is_float: bool
    unpacker: struct.Struct


@dataclasses.dataclass
class _ULogFormat:
    name: str
    fields: dict[str, _ULogFieldSpec]
    full_size: int
    stripped_size: int


@dataclasses.dataclass
class _ULogSub:
    msg_id: int
    multi_id: int
    msg_name: str
    fmt: _ULogFormat
    is_target: bool
    plan: dict[str, Any]


def _parse_ulog_format_def(payload: bytes, source_label: str, offset: int) -> tuple[str, list[tuple[str, int | None, str]]]:
    if not payload:
        raise BinaryDecodeError(f"Empty ULog 'F' format message in '{source_label}' at offset {offset}.")
    try:
        text = payload.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise BinaryDecodeError(
            f"Invalid UTF-8 in ULog 'F' format message in '{source_label}' at offset {offset}: {exc}"
        ) from exc
    if ":" not in text:
        raise BinaryDecodeError(
            f"Malformed ULog 'F' format message (missing ':') in '{source_label}' at offset {offset}."
        )
    msg_name, fields_str = text.split(":", 1)
    msg_name = msg_name.strip()
    if not msg_name or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", msg_name):
        raise BinaryDecodeError(
            f"Invalid ULog message name {msg_name!r} in '{source_label}' at offset {offset}."
        )
    # PX4 standard allows a single trailing ';'
    if fields_str.endswith(";"):
        fields_str = fields_str[:-1]
    if not fields_str:
        raise BinaryDecodeError(
            f"Empty field list in ULog 'F' format '{msg_name}' at offset {offset}."
        )
    parsed_fields: list[tuple[str, int | None, str]] = []
    for raw_item in fields_str.split(";"):
        if not raw_item:
            raise BinaryDecodeError(
                f"Empty field entry in ULog 'F' format '{msg_name}' at offset {offset}."
            )
        m = _ULOG_FIELD_RE.match(raw_item)
        if not m:
            raise BinaryDecodeError(
                f"Malformed field {raw_item!r} in ULog 'F' format '{msg_name}' at offset {offset}."
            )
        t_name, arr_str, f_name = m.group(1), m.group(2), m.group(3)
        arr_len: int | None = None
        if arr_str is not None:
            arr_len = int(arr_str)
            if arr_len < 1 or arr_len > MAX_ULOG_ARRAY_LEN:
                raise BinaryDecodeError(
                    f"Invalid array length {arr_len} for '{msg_name}.{f_name}' "
                    f"(allowed 1..{MAX_ULOG_ARRAY_LEN})."
                )
        parsed_fields.append((t_name, arr_len, f_name))
    return msg_name, parsed_fields


_STRUCT_CACHE: dict[str, struct.Struct] = {}


def _get_struct(fmt: str) -> struct.Struct:
    st = _STRUCT_CACHE.get(fmt)
    if st is None:
        st = struct.Struct(fmt)
        _STRUCT_CACHE[fmt] = st
    return st


def _resolve_ulog_formats(
    raw_formats: dict[str, list[tuple[str, int | None, str]]],
    existing_resolved: dict[str, _ULogFormat] | None = None,
) -> dict[str, _ULogFormat]:
    """Flatten all ULog 'F' definitions with cycle, depth, field-count, memoization, and size checks."""
    resolved: dict[str, _ULogFormat] = dict(existing_resolved) if existing_resolved else {}
    flat_memo: dict[str, tuple[list[tuple[str, int, str, bool, bool]], int, int]] = {}

    def _flatten_one(
        msg_name: str,
        visiting: set[str],
        depth: int,
    ) -> tuple[list[tuple[str, int, str, bool, bool]], int, int]:
        # Returns (flat_entries, full_size, stripped_size)
        # flat_entry = (name, rel_offset, struct_fmt, is_float, is_padding_root)
        if depth > MAX_NEST_DEPTH:
            raise BinaryDecodeError(
                f"ULog format nesting depth exceeded ({MAX_NEST_DEPTH}) at '{msg_name}'."
            )
        if msg_name in visiting:
            raise BinaryDecodeError(
                f"Cyclic ULog format definition detected involving '{msg_name}'."
            )
        cached = flat_memo.get(msg_name)
        if cached is not None:
            return cached
        raw_fields = raw_formats.get(msg_name)
        if raw_fields is None:
            raise BinaryDecodeError(f"Undefined nested ULog format type '{msg_name}'.")

        visiting.add(msg_name)
        entries: list[tuple[str, int, str, bool, bool]] = []
        top_field_spans: list[tuple[bool, int]] = []  # (is_padding, end_offset)
        cur_off = 0
        try:
            for t_name, arr_len, f_name in raw_fields:
                is_pad = f_name.startswith("_padding")
                prim = _ULOG_PRIMITIVES.get(t_name)
                if prim is not None:
                    fmt_ch, elem_size, is_flt = prim
                    if t_name == "char" and arr_len is not None:
                        # Treat char[N] as a single Ns string field (avoid MAX_FLAT_FIELDS blowup)
                        entries.append((f_name, cur_off, f"{arr_len}s", False, is_pad))
                        cur_off += arr_len
                    elif is_pad and arr_len is not None:
                        # Skip padding array as single raw byte span
                        span = elem_size * arr_len
                        entries.append((f_name, cur_off, f"{span}s", False, True))
                        cur_off += span
                    elif arr_len is not None:
                        for i in range(arr_len):
                            entries.append((f"{f_name}[{i}]", cur_off, fmt_ch, is_flt, is_pad))
                            cur_off += elem_size
                    else:
                        entries.append((f_name, cur_off, fmt_ch, is_flt, is_pad))
                        cur_off += elem_size
                else:
                    nested_entries, nested_size, _ = _flatten_one(t_name, visiting, depth + 1)
                    if arr_len is not None:
                        for i in range(arr_len):
                            base_off = cur_off + i * nested_size
                            prefix = f"{f_name}[{i}]."
                            for nf_name, nf_off, nf_fmt, nf_flt, _ in nested_entries:
                                entries.append((prefix + nf_name, base_off + nf_off, nf_fmt, nf_flt, is_pad))
                            if len(entries) > MAX_FLAT_FIELDS:
                                raise BinaryDecodeError(
                                    f"ULog format '{msg_name}' exceeds MAX_FLAT_FIELDS ({MAX_FLAT_FIELDS})."
                                )
                        cur_off += arr_len * nested_size
                    else:
                        prefix = f_name + "."
                        for nf_name, nf_off, nf_fmt, nf_flt, _ in nested_entries:
                            entries.append((prefix + nf_name, cur_off + nf_off, nf_fmt, nf_flt, is_pad))
                        cur_off += nested_size

                if len(entries) > MAX_FLAT_FIELDS:
                    raise BinaryDecodeError(
                        f"ULog format '{msg_name}' exceeds MAX_FLAT_FIELDS ({MAX_FLAT_FIELDS})."
                    )
                if cur_off > MAX_STRUCT_BYTES:
                    raise BinaryDecodeError(
                        f"ULog format '{msg_name}' exceeds max struct size ({MAX_STRUCT_BYTES} bytes)."
                    )
                top_field_spans.append((is_pad, cur_off))
        finally:
            visiting.remove(msg_name)

        # Stripped size excludes trailing root-level _padding* fields
        stripped = cur_off
        for is_pad, _ in reversed(top_field_spans):
            if is_pad:
                top_field_spans.pop()
                stripped = top_field_spans[-1][1] if top_field_spans else 0
            else:
                break
        result = (entries, cur_off, stripped)
        flat_memo[msg_name] = result
        return result

    for name in raw_formats:
        if name in resolved:
            continue
        entries, full_sz, strip_sz = _flatten_one(name, set(), 0)
        field_map: dict[str, _ULogFieldSpec] = {}
        for f_name, f_off, f_fmt, f_flt, _ in entries:
            if f_name.startswith("_padding"):
                continue
            full_fmt = "<" + f_fmt
            field_map[f_name] = _ULogFieldSpec(
                offset=f_off,
                struct_fmt=full_fmt,
                is_float=f_flt,
                unpacker=_get_struct(full_fmt),
            )
        resolved[name] = _ULogFormat(
            name=name,
            fields=field_map,
            full_size=full_sz,
            stripped_size=strip_sz,
        )
    return resolved


def _require_ulog_ts(fmt: _ULogFormat) -> _ULogFieldSpec:
    spec = fmt.fields.get("timestamp")
    if spec is None or spec.struct_fmt != "<Q":
        raise BinaryDecodeError(
            f"ULog target topic '{fmt.name}' is missing required uint64 'timestamp' field."
        )
    return spec


def _spec_if_numeric(fmt: _ULogFormat, name: str) -> _ULogFieldSpec | None:
    sp = fmt.fields.get(name)
    if sp is None or sp.struct_fmt.endswith("s") or sp.struct_fmt.endswith("c"):
        return None
    return sp


def _first_numeric_spec(fmt: _ULogFormat, candidates: tuple[str, ...]) -> _ULogFieldSpec | None:
    for c in candidates:
        sp = _spec_if_numeric(fmt, c)
        if sp is not None:
            return sp
    return None


def _build_ulog_plan(msg_name: str, fmt: _ULogFormat) -> dict[str, Any]:
    plan: dict[str, Any] = {"ts": _require_ulog_ts(fmt)}
    flds = fmt.fields

    if msg_name == "sensor_gyro":
        specs = {k: _spec_if_numeric(fmt, k) for k in ("x", "y", "z")}
        if all(specs.values()):
            plan["gyro"] = (specs["x"], specs["y"], specs["z"])
    elif msg_name == "sensor_accel":
        specs = {k: _spec_if_numeric(fmt, k) for k in ("x", "y", "z")}
        if all(specs.values()):
            plan["acc"] = (specs["x"], specs["y"], specs["z"])
    elif msg_name == "sensor_combined":
        gx = tuple(_spec_if_numeric(fmt, f"gyro_rad[{i}]") for i in range(3))
        ax = tuple(_spec_if_numeric(fmt, f"accelerometer_m_s2[{i}]") for i in range(3))
        if all(gx):
            plan["gyro"] = gx
        if all(ax):
            plan["acc"] = ax
    elif msg_name == "esc_status":
        plan["esc_count"] = _spec_if_numeric(fmt, "esc_count")
        esc_rpms: list[_ULogFieldSpec] = []
        i = 0
        while True:
            sp = _spec_if_numeric(fmt, f"esc[{i}].esc_rpm")
            if sp is None:
                break
            esc_rpms.append(sp)
            i += 1
        plan["esc_rpms"] = esc_rpms
    elif msg_name == "rpm":
        plan["rpm"] = _first_numeric_spec(fmt, ("indicated_frequency_rpm", "rpm"))
    elif msg_name == "vehicle_thrust_setpoint":
        plan["thrust_z"] = _spec_if_numeric(fmt, "xyz[2]")
    elif msg_name == "actuator_controls_0":
        plan["ctrl_thr"] = _spec_if_numeric(fmt, "control[3]")
    elif msg_name == "vehicle_imu_status":
        vx = _first_numeric_spec(fmt, ("vibe_x", "accel_vibration_metrics[0]"))
        vy = _first_numeric_spec(fmt, ("vibe_y", "accel_vibration_metrics[1]"))
        vz = _first_numeric_spec(fmt, ("vibe_z", "accel_vibration_metrics[2]"))
        if vx and vy and vz:
            plan["vibe_vec"] = (vx, vy, vz)
        else:
            plan["vibe_scalar"] = _spec_if_numeric(fmt, "accel_vibration_metric")
        clips: list[tuple[str, _ULogFieldSpec]] = []
        for idx in range(3):
            cs = _spec_if_numeric(fmt, f"accel_clipping[{idx}]")
            if cs is not None:
                clips.append((f"clip_{idx}", cs))
        plan["clips"] = clips
    elif msg_name == "battery_status":
        # Prefer raw voltage_v/current_a over filtered duplicates (consistent with CSV)
        plan["volt"] = _first_numeric_spec(fmt, ("voltage_v", "voltage_filtered_v"))
        plan["curr"] = _first_numeric_spec(fmt, ("current_a", "current_filtered_a"))
    elif msg_name == "estimator_status":
        for src, dst in (
            ("vel_test_ratio", "vel_ratio"),
            ("pos_test_ratio", "pos_ratio"),
            ("hgt_test_ratio", "hgt_ratio"),
            ("mag_test_ratio", "mag_ratio"),
        ):
            sp = _spec_if_numeric(fmt, src)
            if sp is not None:
                plan[dst] = sp
        plan["fault_flags"] = _first_numeric_spec(fmt, ("filter_fault_flags", "innovation_check_flags"))
    elif msg_name == "estimator_innovation_test_ratios":
        plan["vel_items"] = [sp for name in ("gps_hvel", "gps_vvel", "gps_hvel[0]", "gps_hvel[1]") if (sp := _spec_if_numeric(fmt, name)) is not None]
        plan["pos_items"] = [sp for name in ("gps_hpos", "gps_hpos[0]", "gps_hpos[1]") if (sp := _spec_if_numeric(fmt, name)) is not None]
        plan["hgt_items"] = [sp for name in ("baro_vpos", "ev_vpos", "gps_vpos") if (sp := _spec_if_numeric(fmt, name)) is not None]
        plan["mag_items"] = [sp for name in ("mag_field", "mag_field[0]", "mag_field[1]", "mag_field[2]") if (sp := _spec_if_numeric(fmt, name)) is not None]
    elif msg_name == "actuator_outputs":
        plan["noutputs"] = _spec_if_numeric(fmt, "noutputs")
        outs: list[_ULogFieldSpec] = []
        for i in range(8):
            sp = _spec_if_numeric(fmt, f"output[{i}]")
            if sp is None:
                break
            outs.append(sp)
        plan["outputs"] = outs
    elif msg_name == "actuator_motors":
        ctrls: list[_ULogFieldSpec] = []
        for i in range(8):
            sp = _spec_if_numeric(fmt, f"control[{i}]")
            if sp is None:
                break
            ctrls.append(sp)
        plan["controls"] = ctrls
    elif msg_name in ("vehicle_gps_position", "sensor_gps"):
        plan["hdop"] = _first_numeric_spec(fmt, ("hdop", "eph"))
        plan["nsats"] = _spec_if_numeric(fmt, "satellites_used")
        plan["fix_type"] = _spec_if_numeric(fmt, "fix_type")
    elif msg_name == "input_rc":
        plan["rssi"] = _spec_if_numeric(fmt, "rssi")
        plan["rc_failsafe"] = _spec_if_numeric(fmt, "rc_failsafe")
        plan["rc_lost"] = _spec_if_numeric(fmt, "rc_lost")
    return plan


def _unpack_ulog_val(spec: _ULogFieldSpec, data: bytes, label: str, *, allow_nan: bool = False) -> float:
    if spec.offset + spec.unpacker.size > len(data):
        raise BinaryDecodeError(
            f"Truncated field in {label}: need {spec.offset + spec.unpacker.size} bytes, got {len(data)}."
        )
    val = spec.unpacker.unpack_from(data, spec.offset)[0]
    if spec.is_float:
        fval = float(val)
        if allow_nan:
            if math.isinf(fval):
                raise BinaryDecodeError(f"Non-finite Inf value ({fval!r}) in {label}.")
            return 0.0 if fval == 0.0 else fval
        return _check_finite(fval, label)
    return 0.0 if val == 0 else float(val)


def _new_buf() -> tuple[list[float], dict[str, list[float]]]:
    return [], {}


def _append_row(buf: tuple[list[float], dict[str, list[float]]], t_s: float, vals: dict[str, float]) -> None:
    times, cols = buf
    times.append(t_s)
    for k, v in vals.items():
        cols.setdefault(k, []).append(v)


def decode_ulog_stream(
    stream: io.BufferedIOBase | io.RawIOBase,
    source_label: str,
    *,
    total_size: int,
    max_rows: int,
    imu_instance: int | None = None,
    bat_instance: int | None = None,
    ekf_instance: int | None = None,
    gnss_instance: int | None = None,
    allow_truncated_eof: bool = False,
) -> DecodedBinaryLog:
    """Decode PX4 ULog v1 (.ulg) binary stream into normalized DecodedBinaryLog."""
    _validate_instance_arg(imu_instance, "imu")
    _validate_instance_arg(bat_instance, "bat")
    _validate_instance_arg(ekf_instance, "ekf")
    _validate_instance_arg(gnss_instance, "gnss")

    header = _read_exact(stream, 16)
    if len(header) < 16:
        raise BinaryDecodeError(
            f"Truncated ULog header in '{source_label}': expected 16 bytes, got {len(header)}."
        )
    magic, version, start_ts_us = struct.unpack("<7sBQ", header)
    if magic != ULOG_MAGIC:
        raise BinaryDecodeError(f"Invalid PX4 ULog magic bytes in '{source_label}'.")
    if version != 1:
        raise BinaryDecodeError(
            f"Unsupported PX4 ULog version {version} in '{source_label}' (only version 1 is supported)."
        )

    pos = 16
    raw_formats: dict[str, list[tuple[str, int | None, str]]] = {}
    resolved_formats: dict[str, _ULogFormat] = {}
    format_defs_seen = 0
    formats_dirty = False
    active_subs: dict[int, _ULogSub] = {}

    flag_bits_seen = False
    incompat_flags_hex = "0000000000000000"
    appended_offsets: tuple[int, int, int] = (0, 0, 0)
    section_boundaries: list[int] = []
    dropout_count = 0
    dropout_total_ms = 0
    unknown_msg_types: set[str] = set()
    data_messages_seen = 0
    truncated_eof_salvaged = False
    truncated_eof_bytes_discarded = 0

    prev_times: dict[tuple[str, int], float] = {}
    row_counts: dict[tuple[str, int], int] = {}
    msg_row_counts: dict[str, int] = {}
    seen_instances: dict[str, set[int]] = {}
    total_target_rows = 0
    nan_skipped: dict[str, int] = {}

    # Per-topic, per-multi_id buffers
    gyro_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    acc_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    comb_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    esc_rpm_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    rpm_topic_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    thrust_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    act_ctrl0_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    vibe_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    bat_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    ekf_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    ekf_innov_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    gps_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    sensor_gps_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    rc_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}

    # actuator_outputs: multi_id -> (times, noutputs_list, rows_of_8_or_n)
    act_out_bufs: dict[int, tuple[list[float], list[int], list[list[float]]]] = {}
    # actuator_motors: multi_id -> (times, rows_of_n)
    act_mot_bufs: dict[int, tuple[list[float], list[list[float]]]] = {}

    def _ensure_formats_resolved() -> None:
        nonlocal resolved_formats, formats_dirty
        if formats_dirty:
            resolved_formats = _resolve_ulog_formats(raw_formats, resolved_formats)
            formats_dirty = False

    while True:
        if section_boundaries and pos >= section_boundaries[0]:
            section_boundaries.pop(0)
        next_bound = section_boundaries[0] if section_boundaries else None
        if next_bound is not None and pos + 3 > next_bound:
            skip_n = next_bound - pos
            if skip_n > 0:
                _read_exact(stream, skip_n)
                pos += skip_n
            section_boundaries.pop(0)
            continue
        hdr_off = pos
        hdr = _read_exact(stream, 3)
        if not hdr:
            break
        if len(hdr) < 3:
            if allow_truncated_eof and data_messages_seen > 0:
                truncated_eof_salvaged = True
                truncated_eof_bytes_discarded = len(hdr)
                break
            raise BinaryDecodeError(
                f"Truncated ULog message header in '{source_label}' at offset {hdr_off}: got {len(hdr)} byte(s)."
            )
        msg_size, msg_type_int = struct.unpack("<HB", hdr)
        pos += 3
        if next_bound is not None and pos + msg_size > next_bound:
            skip_n = next_bound - pos
            if skip_n > 0:
                _read_exact(stream, skip_n)
                pos += skip_n
            section_boundaries.pop(0)
            continue
        if not (0x20 <= msg_type_int <= 0x7E):
            raise BinaryDecodeError(
                f"Corrupted ULog message type 0x{msg_type_int:02X} in '{source_label}' at offset {hdr_off}."
            )
        msg_type = chr(msg_type_int)
        payload = _read_exact(stream, msg_size)
        if len(payload) < msg_size:
            if allow_truncated_eof and data_messages_seen > 0:
                truncated_eof_salvaged = True
                truncated_eof_bytes_discarded = 3 + len(payload)
                break
            raise BinaryDecodeError(
                f"Truncated ULog message '{msg_type}' payload in '{source_label}' at offset {hdr_off}: "
                f"expected {msg_size} bytes, got {len(payload)}."
            )
        pos += msg_size

        if msg_type == "B":
            if msg_size != 40:
                raise BinaryDecodeError(
                    f"Invalid ULog 'B' flag-bits message size {msg_size} (expected 40) at offset {hdr_off}."
                )
            flag_bits_seen = True
            incompat = payload[8:16]
            incompat_flags_hex = incompat.hex()
            if (incompat[0] & 0xFE) != 0 or any(b != 0 for b in incompat[1:]):
                raise BinaryDecodeError(
                    f"Unsupported ULog incompat_flags 0x{incompat_flags_hex} in '{source_label}'."
                )
            appended_offsets = struct.unpack_from("<3Q", payload, 16)
            if incompat[0] & 0x01:
                if appended_offsets[0] == 0:
                    raise BinaryDecodeError(
                        f"ULog DATA_APPENDED flag set with zero appended_offsets[0] in '{source_label}'."
                    )
                prev_off = pos
                saw_zero = False
                for idx_o, app_off in enumerate(appended_offsets):
                    if app_off == 0:
                        saw_zero = True
                        continue
                    if saw_zero:
                        raise BinaryDecodeError(
                            f"ULog appended_offsets[{idx_o}] non-zero after zero entry in '{source_label}'."
                        )
                    if not (prev_off < app_off < total_size):
                        raise BinaryDecodeError(
                            f"Invalid ULog DATA_APPENDED offset {app_off} "
                            f"(must satisfy {prev_off} < offset < {total_size}) in '{source_label}'."
                        )
                    prev_off = app_off
                section_boundaries = [o for o in appended_offsets if o > 0]

        elif msg_type == "F":
            format_defs_seen += 1
            if format_defs_seen > MAX_ULOG_FORMATS:
                raise BinaryDecodeError(
                    f"ULog format definition count exceeds limit ({MAX_ULOG_FORMATS})."
                )
            name, fields_list = _parse_ulog_format_def(payload, source_label, hdr_off)
            if name in raw_formats:
                raise BinaryDecodeError(
                    f"Duplicate/redefined ULog 'F' format '{name}' at offset {hdr_off}."
                )
            raw_formats[name] = fields_list
            formats_dirty = True

        elif msg_type == "A":
            _ensure_formats_resolved()
            if msg_size < 4:
                raise BinaryDecodeError(
                    f"Invalid ULog 'A' subscription size {msg_size} (expected >= 4) at offset {hdr_off}."
                )
            if len(active_subs) >= MAX_ULOG_SUBSCRIPTIONS:
                raise BinaryDecodeError(
                    f"ULog active subscriptions exceed limit ({MAX_ULOG_SUBSCRIPTIONS})."
                )
            multi_id, msg_id = struct.unpack_from("<BH", payload, 0)
            try:
                msg_name = payload[3:].decode("utf-8").strip()
            except UnicodeDecodeError as exc:
                raise BinaryDecodeError(
                    f"Invalid UTF-8 in ULog 'A' message name at offset {hdr_off}: {exc}"
                ) from exc
            fmt = resolved_formats.get(msg_name)
            if fmt is None:
                raise BinaryDecodeError(
                    f"ULog 'A' subscription references undefined format '{msg_name}' at offset {hdr_off}."
                )
            is_target = msg_name in _ULOG_TARGET_TOPICS
            plan = _build_ulog_plan(msg_name, fmt) if is_target else {}
            active_subs[msg_id] = _ULogSub(
                msg_id=msg_id,
                multi_id=multi_id,
                msg_name=msg_name,
                fmt=fmt,
                is_target=is_target,
                plan=plan,
            )

        elif msg_type == "R":
            _ensure_formats_resolved()
            if msg_size != 2:
                raise BinaryDecodeError(
                    f"Invalid ULog 'R' message size {msg_size} (expected 2) at offset {hdr_off}."
                )
            (msg_id,) = struct.unpack("<H", payload)
            active_subs.pop(msg_id, None)

        elif msg_type == "O":
            if msg_size != 2:
                raise BinaryDecodeError(
                    f"Invalid ULog 'O' dropout message size {msg_size} (expected 2) at offset {hdr_off}."
                )
            (drop_ms,) = struct.unpack("<H", payload)
            dropout_count += 1
            dropout_total_ms += drop_ms

        elif msg_type == "D":
            _ensure_formats_resolved()
            if msg_size < 2:
                raise BinaryDecodeError(
                    f"Invalid ULog 'D' data message size {msg_size} (expected >= 2) at offset {hdr_off}."
                )
            (msg_id,) = struct.unpack_from("<H", payload, 0)
            sub = active_subs.get(msg_id)
            if sub is None:
                raise BinaryDecodeError(
                    f"ULog 'D' message references unknown/unsubscribed msg_id={msg_id} at offset {hdr_off}."
                )
            data = payload[2:]
            dlen = len(data)
            if dlen != sub.fmt.stripped_size and dlen != sub.fmt.full_size:
                raise BinaryDecodeError(
                    f"ULog 'D' payload size mismatch for '{sub.msg_name}' (msg_id={msg_id}) at offset {hdr_off}: "
                    f"got {dlen} bytes, expected {sub.fmt.stripped_size} or {sub.fmt.full_size}."
                )
            data_messages_seen += 1
            if not sub.is_target:
                continue

            mname = sub.msg_name
            mid = sub.multi_id
            plan = sub.plan
            skey = (mname, mid)
            label = f"{mname}[{mid}]"
            ts_us = plan["ts"].unpacker.unpack_from(data, plan["ts"].offset)[0]
            t_s = ts_us * 1e-6
            _check_monotonic(prev_times, skey, t_s, label)
            total_target_rows = _track_stream_limits(
                row_counts,
                msg_row_counts,
                seen_instances,
                mname,
                mid,
                max_rows,
                total_target_rows,
                label,
            )

            if mname == "sensor_gyro" and "gyro" in plan:
                gx, gy, gz = (_unpack_ulog_val(sp, data, label) for sp in plan["gyro"])
                _append_row(gyro_bufs.setdefault(mid, _new_buf()), t_s, {"gyro_x": gx, "gyro_y": gy, "gyro_z": gz})

            elif mname == "sensor_accel" and "acc" in plan:
                ax, ay, az = (_unpack_ulog_val(sp, data, label) for sp in plan["acc"])
                _append_row(acc_bufs.setdefault(mid, _new_buf()), t_s, {"acc_x": ax, "acc_y": ay, "acc_z": az})

            elif mname == "sensor_combined":
                vals: dict[str, float] = {}
                if "gyro" in plan:
                    gx, gy, gz = (_unpack_ulog_val(sp, data, label) for sp in plan["gyro"])
                    vals["gyro_x"] = gx
                    vals["gyro_y"] = gy
                    vals["gyro_z"] = gz
                if "acc" in plan:
                    ax, ay, az = (_unpack_ulog_val(sp, data, label) for sp in plan["acc"])
                    vals["acc_x"] = ax
                    vals["acc_y"] = ay
                    vals["acc_z"] = az
                if vals:
                    _append_row(comb_bufs.setdefault(mid, _new_buf()), t_s, vals)

            elif mname == "esc_status":
                rpm_specs: list[_ULogFieldSpec] = plan.get("esc_rpms", [])
                if rpm_specs:
                    cnt = len(rpm_specs)
                    if plan.get("esc_count") is not None:
                        ec = int(round(_unpack_ulog_val(plan["esc_count"], data, label)))
                        cnt = max(0, min(len(rpm_specs), ec))
                    pos_rpms: list[float] = []
                    for i in range(cnt):
                        rv = _unpack_ulog_val(rpm_specs[i], data, f"{label}.esc[{i}].esc_rpm")
                        if rv > 0.0:
                            pos_rpms.append(rv)
                    if pos_rpms:
                        _append_row(esc_rpm_bufs.setdefault(mid, _new_buf()), t_s, {"rpm": sum(pos_rpms) / len(pos_rpms)})

            elif mname == "rpm" and plan.get("rpm") is not None:
                rv = _unpack_ulog_val(plan["rpm"], data, label)
                if rv > 0.0:
                    _append_row(rpm_topic_bufs.setdefault(mid, _new_buf()), t_s, {"rpm": rv})

            elif mname == "vehicle_thrust_setpoint" and plan.get("thrust_z") is not None:
                tz = _unpack_ulog_val(plan["thrust_z"], data, label, allow_nan=True)
                if math.isnan(tz):
                    skey_nan = "vehicle_thrust_setpoint.throttle"
                    nan_skipped[skey_nan] = nan_skipped.get(skey_nan, 0) + 1
                    continue
                thr = max(0.0, min(1.0, -tz))
                _append_row(thrust_bufs.setdefault(mid, _new_buf()), t_s, {"throttle": thr})

            elif mname == "actuator_controls_0" and plan.get("ctrl_thr") is not None:
                raw_thr = _unpack_ulog_val(plan["ctrl_thr"], data, label, allow_nan=True)
                if math.isnan(raw_thr):
                    skey_nan = "actuator_controls_0.throttle"
                    nan_skipped[skey_nan] = nan_skipped.get(skey_nan, 0) + 1
                    continue
                thr = max(0.0, min(1.0, raw_thr))
                _append_row(act_ctrl0_bufs.setdefault(mid, _new_buf()), t_s, {"throttle": thr})

            elif mname == "vehicle_imu_status":
                vals = {}
                if "vibe_vec" in plan:
                    vx, vy, vz = (_unpack_ulog_val(sp, data, label) for sp in plan["vibe_vec"])
                    vals["vibe_x"] = vx
                    vals["vibe_y"] = vy
                    vals["vibe_z"] = vz
                elif plan.get("vibe_scalar") is not None:
                    vals["vibe_x"] = _unpack_ulog_val(plan["vibe_scalar"], data, label)
                for ck, csp in plan.get("clips", []):
                    vals[ck] = _unpack_ulog_val(csp, data, label)
                if vals:
                    _append_row(vibe_bufs.setdefault(mid, _new_buf()), t_s, vals)

            elif mname == "battery_status":
                vals = {}
                if plan.get("volt") is not None:
                    vals["volt"] = _unpack_ulog_val(plan["volt"], data, label)
                if plan.get("curr") is not None:
                    cval = _unpack_ulog_val(plan["curr"], data, label, allow_nan=True)
                    # PX4 battery_status uses -1.0 A as the documented "no current sensor" sentinel
                    if not math.isnan(cval) and abs(cval + 1.0) < 1e-6:
                        cval = float("nan")
                    vals["curr"] = cval
                if vals:
                    _append_row(bat_bufs.setdefault(mid, _new_buf()), t_s, vals)

            elif mname == "estimator_status":
                vals = {}
                for k in ("vel_ratio", "pos_ratio", "hgt_ratio", "mag_ratio"):
                    if plan.get(k) is not None:
                        vals[k] = _unpack_ulog_val(plan[k], data, label, allow_nan=True)
                if plan.get("fault_flags") is not None:
                    vals["fault_flags"] = _unpack_ulog_val(plan["fault_flags"], data, label)
                if vals:
                    _append_row(ekf_bufs.setdefault(mid, _new_buf()), t_s, vals)

            elif mname == "estimator_innovation_test_ratios":
                vals = {}
                for key, specs in (
                    ("vel_ratio", plan.get("vel_items", [])),
                    ("pos_ratio", plan.get("pos_items", [])),
                    ("hgt_ratio", plan.get("hgt_items", [])),
                    ("mag_ratio", plan.get("mag_items", [])),
                ):
                    if specs:
                        raw_vals = [_unpack_ulog_val(sp, data, label, allow_nan=True) for sp in specs]
                        n_nan = sum(1 for v in raw_vals if math.isnan(v))
                        if n_nan > 0:
                            skey_nan = f"estimator_innovation_test_ratios.{key}"
                            nan_skipped[skey_nan] = nan_skipped.get(skey_nan, 0) + n_nan
                        finite_abs = [abs(v) for v in raw_vals if not math.isnan(v)]
                        vals[key] = max(finite_abs) if finite_abs else float("nan")
                if vals:
                    _append_row(ekf_innov_bufs.setdefault(mid, _new_buf()), t_s, vals)

            elif mname == "actuator_outputs":
                out_specs: list[_ULogFieldSpec] = plan.get("outputs", [])
                if not out_specs:
                    continue
                n_out = len(out_specs)
                if plan.get("noutputs") is not None:
                    n_out_raw = int(round(_unpack_ulog_val(plan["noutputs"], data, label)))
                    if n_out_raw <= 0:
                        continue  # disarmed row
                    n_out = min(n_out_raw, len(out_specs), 8)
                row_vals = [
                    _unpack_ulog_val(sp, data, f"{label}.output[{i}]", allow_nan=True)
                    for i, sp in enumerate(out_specs)
                ]
                buf_ao = act_out_bufs.setdefault(mid, ([], [], []))
                buf_ao[0].append(t_s)
                buf_ao[1].append(n_out)
                buf_ao[2].append(row_vals)

            elif mname == "actuator_motors":
                ctrl_specs: list[_ULogFieldSpec] = plan.get("controls", [])
                if not ctrl_specs:
                    continue
                row_vals = [
                    _unpack_ulog_val(sp, data, f"{label}.control[{i}]", allow_nan=True)
                    for i, sp in enumerate(ctrl_specs)
                ]
                if all(math.isnan(v) for v in row_vals):
                    skey_nan = "actuator_motors.disarmed_rows"
                    nan_skipped[skey_nan] = nan_skipped.get(skey_nan, 0) + 1
                    continue
                buf_am = act_mot_bufs.setdefault(mid, ([], []))
                buf_am[0].append(t_s)
                buf_am[1].append(row_vals)

            elif mname in ("vehicle_gps_position", "sensor_gps"):
                vals = {}
                if plan.get("hdop") is not None:
                    vals["hdop"] = _unpack_ulog_val(plan["hdop"], data, label, allow_nan=True)
                if plan.get("nsats") is not None:
                    vals["nsats"] = _unpack_ulog_val(plan["nsats"], data, label)
                if plan.get("fix_type") is not None:
                    vals["fix_type"] = _unpack_ulog_val(plan["fix_type"], data, label)
                if vals:
                    target_dict = gps_bufs if mname == "vehicle_gps_position" else sensor_gps_bufs
                    _append_row(target_dict.setdefault(mid, _new_buf()), t_s, vals)

            elif mname == "input_rc":
                vals = {}
                if plan.get("rssi") is not None:
                    vals["rc_rssi"] = _unpack_ulog_val(plan["rssi"], data, label)
                fs_flag = 0.0
                has_fs = False
                if plan.get("rc_failsafe") is not None:
                    has_fs = True
                    if _unpack_ulog_val(plan["rc_failsafe"], data, label) != 0.0:
                        fs_flag = 1.0
                if plan.get("rc_lost") is not None:
                    has_fs = True
                    if _unpack_ulog_val(plan["rc_lost"], data, label) != 0.0:
                        fs_flag = 1.0
                if has_fs:
                    vals["rc_failsafe"] = fs_flag
                if vals:
                    _append_row(rc_bufs.setdefault(mid, _new_buf()), t_s, vals)

        elif msg_type not in ("I", "M", "P", "Q", "L", "C", "S"):
            unknown_msg_types.add(msg_type)

    # Validate even definitions-only logs with cyclic 'F' entries
    _ensure_formats_resolved()

    subsystems: dict[str, DecodedSeries] = {}
    instances_selected: dict[str, int] = {}
    instances_available: dict[str, list[int]] = {}

    # 1. IMU (gyro + accel + interpolated rpm/throttle)
    imu_src_name = ""
    if gyro_bufs:
        avail_imu = sorted(gyro_bufs.keys())
        sel_imu = _select_instance(avail_imu, imu_instance, "imu")
        imu_t, imu_cols_raw = gyro_bufs[sel_imu]
        imu_cols = {k: list(v) for k, v in imu_cols_raw.items()}
        imu_src_name = f"sensor_gyro[{sel_imu}]"
        if sel_imu in acc_bufs:
            at, acols = acc_bufs[sel_imu]
            for ak in ("acc_x", "acc_y", "acc_z"):
                if ak in acols:
                    imu_cols[ak] = _interp_clamped(at, acols[ak], imu_t)
        elif sel_imu in comb_bufs:
            ct, ccols = comb_bufs[sel_imu]
            for ak in ("acc_x", "acc_y", "acc_z"):
                if ak in ccols:
                    imu_cols[ak] = _interp_clamped(ct, ccols[ak], imu_t)
        instances_available["imu"] = avail_imu
        instances_selected["imu"] = sel_imu
        imu_series = (imu_t, imu_cols)
    elif comb_bufs:
        avail_imu = sorted(comb_bufs.keys())
        sel_imu = _select_instance(avail_imu, imu_instance, "imu")
        ct, ccols = comb_bufs[sel_imu]
        imu_cols = {k: list(v) for k, v in ccols.items()}
        imu_src_name = f"sensor_combined[{sel_imu}]"
        instances_available["imu"] = avail_imu
        instances_selected["imu"] = sel_imu
        imu_series = (list(ct), imu_cols)
    elif acc_bufs:
        avail_imu = sorted(acc_bufs.keys())
        sel_imu = _select_instance(avail_imu, imu_instance, "imu")
        at, acols = acc_bufs[sel_imu]
        imu_cols = {k: list(v) for k, v in acols.items()}
        imu_src_name = f"sensor_accel[{sel_imu}]"
        instances_available["imu"] = avail_imu
        instances_selected["imu"] = sel_imu
        imu_series = (list(at), imu_cols)
    else:
        imu_series = None

    if imu_series is not None:
        imu_t, imu_cols = imu_series
        # Attach RPM interpolated onto imu_t
        if esc_rpm_bufs:
            ek = _select_instance(sorted(esc_rpm_bufs.keys()), None, "esc_status")
            rt, rcols = esc_rpm_bufs[ek]
            imu_cols["rpm"] = _interp_clamped(rt, rcols["rpm"], imu_t)
        elif rpm_topic_bufs:
            rk = _select_instance(sorted(rpm_topic_bufs.keys()), None, "rpm")
            rt, rcols = rpm_topic_bufs[rk]
            imu_cols["rpm"] = _interp_clamped(rt, rcols["rpm"], imu_t)
        # Attach throttle interpolated onto imu_t
        if thrust_bufs:
            tk = _select_instance(sorted(thrust_bufs.keys()), None, "vehicle_thrust_setpoint")
            tt, tcols = thrust_bufs[tk]
            imu_cols["throttle"] = _interp_clamped(tt, tcols["throttle"], imu_t)
        elif act_ctrl0_bufs:
            tk = _select_instance(sorted(act_ctrl0_bufs.keys()), None, "actuator_controls_0")
            tt, tcols = act_ctrl0_bufs[tk]
            imu_cols["throttle"] = _interp_clamped(tt, tcols["throttle"], imu_t)
        subsystems["imu"] = DecodedSeries(
            time_s=imu_t,
            columns=imu_cols,
            source=f"{source_label}:{imu_src_name}",
            meta={"time_unit_used": "us", "instance": instances_selected["imu"]},
        )

    # 2. VIBE
    if vibe_bufs:
        avail_vibe = sorted(vibe_bufs.keys())
        sel_vibe = _select_instance(avail_vibe, imu_instance, "vibe")
        vt, vcols = vibe_bufs[sel_vibe]
        instances_available["vibe"] = avail_vibe
        instances_selected["vibe"] = sel_vibe
        subsystems["vibe"] = DecodedSeries(
            time_s=vt,
            columns=vcols,
            source=f"{source_label}:vehicle_imu_status[{sel_vibe}]",
            meta={"time_unit_used": "us", "instance": sel_vibe},
        )

    # 3. Battery
    if bat_bufs:
        avail_bat = sorted(bat_bufs.keys())
        sel_bat = _select_instance(avail_bat, bat_instance, "battery")
        bt, bcols = bat_bufs[sel_bat]
        fin_bat = _finalize_optional_nan_buf(
            bt,
            bcols,
            {"curr"},
            nan_skipped,
            f"battery_status[{sel_bat}]",
        )
        if fin_bat is not None:
            instances_available["battery"] = avail_bat
            instances_selected["battery"] = sel_bat
            subsystems["battery"] = DecodedSeries(
                time_s=fin_bat[0],
                columns=fin_bat[1],
                source=f"{source_label}:battery_status[{sel_bat}]",
                meta={"time_unit_used": "us", "instance": sel_bat},
                sparse_columns=fin_bat[2],
            )

    # 4. EKF
    ekf_selected_data: tuple[str, int, list[int], list[float], dict[str, list[float]], dict[str, tuple[list[float], list[float]]]] | None = None
    for ekf_topic_lbl, ekf_src_map in (
        ("estimator_status", ekf_bufs),
        ("estimator_innovation_test_ratios", ekf_innov_bufs),
    ):
        if not ekf_src_map:
            continue
        avail_ekf = sorted(ekf_src_map.keys())
        sel_ekf = _select_instance(avail_ekf, ekf_instance, "ekf")
        et, ecols = ekf_src_map[sel_ekf]
        fin_ekf = _finalize_optional_nan_buf(
            et,
            ecols,
            {"vel_ratio", "pos_ratio", "hgt_ratio", "mag_ratio"},
            nan_skipped,
            f"{ekf_topic_lbl}[{sel_ekf}]",
            preserve_nonzero_cols=("fault_flags",),
        )
        if fin_ekf is not None:
            ekf_selected_data = (ekf_topic_lbl, sel_ekf, avail_ekf, fin_ekf[0], fin_ekf[1], fin_ekf[2])
            break
    if ekf_selected_data is not None:
        ekf_topic_lbl, sel_ekf, avail_ekf, et_f, ecols_f, esparse_f = ekf_selected_data
        instances_available["ekf"] = avail_ekf
        instances_selected["ekf"] = sel_ekf
        subsystems["ekf"] = DecodedSeries(
            time_s=et_f,
            columns=ecols_f,
            source=f"{source_label}:{ekf_topic_lbl}[{sel_ekf}]",
            meta={"time_unit_used": "us", "instance": sel_ekf},
            sparse_columns=esparse_f,
        )

    # 5. Motors (actuator_outputs primary, actuator_motors fallback)
    motors_series: DecodedSeries | None = None
    if act_out_bufs:
        avail_ao = sorted(act_out_bufs.keys())
        sel_ao = _select_instance(avail_ao, None, "actuator_outputs")
        ao_t, ao_n_list, ao_rows = act_out_bufs[sel_ao]
        if ao_t:
            k_max = max(ao_n_list)
            if k_max > 0:
                mot_cols: dict[str, list[float]] = {f"mot_{j + 1}": [] for j in range(k_max)}
                for r_idx, row_vals in enumerate(ao_rows):
                    if len(row_vals) < k_max:
                        raise BinaryDecodeError(
                            f"Inconsistent actuator_outputs[{sel_ao}] width at row {r_idx}: "
                            f"got {len(row_vals)}, expected >= {k_max}."
                        )
                    for j in range(k_max):
                        v = row_vals[j]
                        if not math.isfinite(v):
                            raise BinaryDecodeError(
                                f"Non-finite value ({v!r}) in active actuator_outputs[{sel_ao}].output[{j}] "
                                f"at row {r_idx}."
                            )
                        mot_cols[f"mot_{j + 1}"].append(v)
                # Filter only AUX channels whose global maximum across the entire log is <= 0.0
                # (a motor that drops to 0.0 mid-flight still has max > 0.0 and remains visible).
                active_mot_cols = {k: v for k, v in mot_cols.items() if max(v) > 0.0}
                if active_mot_cols:
                    instances_available["motors"] = avail_ao
                    instances_selected["motors"] = sel_ao
                    motors_series = DecodedSeries(
                        time_s=ao_t,
                        columns=active_mot_cols,
                        source=f"{source_label}:actuator_outputs[{sel_ao}]",
                        meta={"time_unit_used": "us", "instance": sel_ao, "active_channels": len(active_mot_cols)},
                    )

    if motors_series is None and act_mot_bufs:
        avail_am = sorted(act_mot_bufs.keys())
        sel_am = _select_instance(avail_am, None, "actuator_motors")
        am_t, am_rows = act_mot_bufs[sel_am]
        if am_t:
            n_slots = len(am_rows[0])
            for r_idx, r in enumerate(am_rows):
                if len(r) != n_slots:
                    raise BinaryDecodeError(
                        f"Inconsistent actuator_motors[{sel_am}] width at row {r_idx}: "
                        f"got {len(r)}, expected {n_slots}."
                    )
            mot_cols = {}
            for j in range(n_slots):
                col_vals = [r[j] for r in am_rows]
                nan_count = sum(1 for v in col_vals if math.isnan(v))
                if nan_count == len(col_vals):
                    continue  # persistently inactive slot across entire log
                if nan_count > 0:
                    raise BinaryDecodeError(
                        f"Mid-stream NaN corruption in active actuator_motors[{sel_am}].control[{j}] "
                        f"({nan_count}/{len(col_vals)} NaN samples)."
                    )
                mot_cols[f"mot_{j + 1}"] = col_vals
            if mot_cols:
                instances_available["motors"] = avail_am
                instances_selected["motors"] = sel_am
                motors_series = DecodedSeries(
                    time_s=am_t,
                    columns=mot_cols,
                    source=f"{source_label}:actuator_motors[{sel_am}]",
                    meta={"time_unit_used": "us", "instance": sel_am, "active_channels": len(mot_cols)},
                )
    if motors_series is not None:
        subsystems["motors"] = motors_series

    # 6. GNSS
    gps_src_map = gps_bufs if gps_bufs else sensor_gps_bufs
    gps_topic_lbl = "vehicle_gps_position" if gps_bufs else "sensor_gps"
    if gps_src_map:
        avail_gnss = sorted(gps_src_map.keys())
        sel_gnss = _select_instance(avail_gnss, gnss_instance, "gnss")
        gt, gcols = gps_src_map[sel_gnss]
        fin_gnss = _finalize_optional_nan_buf(
            gt,
            gcols,
            {"hdop"},
            nan_skipped,
            f"{gps_topic_lbl}[{sel_gnss}]",
        )
        if fin_gnss is not None:
            instances_available["gnss"] = avail_gnss
            instances_selected["gnss"] = sel_gnss
            subsystems["gnss"] = DecodedSeries(
                time_s=fin_gnss[0],
                columns=fin_gnss[1],
                source=f"{source_label}:{gps_topic_lbl}[{sel_gnss}]",
                meta={"time_unit_used": "us", "instance": sel_gnss},
                sparse_columns=fin_gnss[2],
            )

    # 7. RC
    if rc_bufs:
        avail_rc = sorted(rc_bufs.keys())
        sel_rc = _select_instance(avail_rc, None, "input_rc")
        rt_rc, rcols_rc = rc_bufs[sel_rc]
        instances_available["rc"] = avail_rc
        instances_selected["rc"] = sel_rc
        subsystems["rc"] = DecodedSeries(
            time_s=rt_rc,
            columns=rcols_rc,
            source=f"{source_label}:input_rc[{sel_rc}]",
            meta={"time_unit_used": "us", "instance": sel_rc},
        )

    _validate_series_lengths(subsystems, source_label)
    _ensure_positive_duration(subsystems, source_label)

    binary_meta: dict[str, Any] = {
        "format": "px4_ulog",
        "ulog_version": version,
        "start_timestamp_us": start_ts_us,
        "flag_bits_present": flag_bits_seen,
        "incompat_flags_hex": incompat_flags_hex,
        "format_defs_count": len(raw_formats),
        "data_messages_count": data_messages_seen,
        "dropout_count": dropout_count,
        "dropout_total_ms": dropout_total_ms,
        "unknown_msg_types": sorted(unknown_msg_types),
        "truncated_eof_salvaged": truncated_eof_salvaged,
        "truncated_eof_bytes_discarded": truncated_eof_bytes_discarded,
        "nan_sentinels_skipped": dict(sorted(nan_skipped.items())),
    }
    return DecodedBinaryLog(
        mode="px4_ulog",
        source=source_label,
        time_unit_used="us",
        subsystems=subsystems,
        instances_selected=instances_selected,
        instances_available=instances_available,
        binary_meta=binary_meta,
    )


# ---------------------------------------------------------------------------
# ArduPilot DataFlash (.bin) Decoder
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class _DFFormat:
    msg_type: int
    length: int
    name: str
    fmt: str
    columns: tuple[str, ...]
    col_specs: dict[str, tuple[int, struct.Struct, float | None, str]]  # col -> (offset, unpacker, scale, fmt_char)


def _compile_df_format(
    msg_type: int,
    length: int,
    name: str,
    fmt: str,
    columns: tuple[str, ...],
) -> _DFFormat:
    if length < 3:
        raise BinaryDecodeError(
            f"Invalid DataFlash FMT Length {length} for '{name}' (Type {msg_type}); must be >= 3."
        )
    if fmt and len(columns) != len(fmt):
        raise BinaryDecodeError(
            f"DataFlash FMT column count mismatch for '{name}' (Type {msg_type}): "
            f"format has {len(fmt)} char(s), columns has {len(columns)}."
        )
    offset = 0
    col_specs: dict[str, tuple[int, struct.Struct, float | None, str]] = {}
    for idx, ch in enumerate(fmt):
        entry = DATAFLASH_FMT_TABLE.get(ch)
        if entry is None:
            raise BinaryDecodeError(
                f"Unknown DataFlash format char {ch!r} in FMT '{name}' (Type {msg_type})."
            )
        st_fmt, byte_sz, scale = entry
        full_fmt = "<" + st_fmt
        col_name = columns[idx] if idx < len(columns) else f"col_{idx}"
        col_specs[col_name] = (offset, struct.Struct(full_fmt), scale, ch)
        offset += byte_sz
    if offset + 3 != length:
        raise BinaryDecodeError(
            f"DataFlash FMT Length mismatch for '{name}' (Type {msg_type}): "
            f"declared Length={length}, computed format+header={offset + 3}."
        )
    return _DFFormat(
        msg_type=msg_type,
        length=length,
        name=name,
        fmt=fmt,
        columns=columns,
        col_specs=col_specs,
    )


def _decode_df_ascii(raw: bytes, field_label: str) -> str:
    trimmed = raw.split(b"\x00", 1)[0]
    try:
        return trimmed.decode("ascii").strip()
    except UnicodeDecodeError as exc:
        raise BinaryDecodeError(f"Non-ASCII bytes in DataFlash FMT {field_label}: {exc}") from exc


def _df_unpack_num(
    fmt: _DFFormat,
    col_name: str,
    payload: bytes,
    label: str,
    *,
    allow_nan: bool = False,
) -> float:
    off, unpacker, scale, ch = fmt.col_specs[col_name]
    if scale is None:
        raise BinaryDecodeError(
            f"Expected numeric field '{col_name}' in {label}, got format char {ch!r}."
        )
    raw = unpacker.unpack_from(payload, off)[0]
    if ch in ("f", "d"):
        fval = float(raw) * scale
        if allow_nan:
            if math.isinf(fval):
                raise BinaryDecodeError(f"Non-finite Inf value ({fval!r}) in {label}.{col_name}.")
            return 0.0 if fval == 0.0 else fval
        return _check_finite(fval, f"{label}.{col_name}")
    val = float(raw) * scale
    return 0.0 if val == 0.0 else val


def _df_first_col(fmt: _DFFormat, candidates: tuple[str, ...]) -> str | None:
    for c in candidates:
        sp = fmt.col_specs.get(c)
        if sp is not None and sp[2] is not None:
            return c
    return None


def decode_dataflash_stream(
    stream: io.BufferedIOBase | io.RawIOBase,
    source_label: str,
    *,
    total_size: int,
    max_rows: int,
    imu_instance: int | None = None,
    bat_instance: int | None = None,
    ekf_instance: int | None = None,
    gnss_instance: int | None = None,
    allow_truncated_eof: bool = False,
) -> DecodedBinaryLog:
    """Decode ArduPilot DataFlash (.bin) binary stream into normalized DecodedBinaryLog."""
    del total_size  # accepted for symmetric decoder API
    _validate_instance_arg(imu_instance, "imu")
    _validate_instance_arg(bat_instance, "bat")
    _validate_instance_arg(ekf_instance, "ekf")
    _validate_instance_arg(gnss_instance, "gnss")

    formats: dict[int, _DFFormat] = {
        DATAFLASH_FMT_TYPE: _compile_df_format(
            DATAFLASH_FMT_TYPE,
            89,
            "FMT",
            "BBnNZ",
            ("Type", "Length", "Name", "Format", "Columns"),
        )
    }
    formats_by_name: dict[str, _DFFormat] = {"FMT": formats[DATAFLASH_FMT_TYPE]}
    fmt_defs_seen = 0
    messages_seen = 0
    skipped_messages = 0
    skipped_unknown_fmt_types: set[str] = set()
    truncated_eof_salvaged = False
    truncated_eof_bytes_discarded = 0
    pos = 0
    first_msg = True

    prev_times: dict[tuple[str, int], float] = {}
    row_counts: dict[tuple[str, int], int] = {}
    msg_row_counts: dict[str, int] = {}
    seen_instances: dict[str, set[int]] = {}
    total_target_rows = 0
    nan_skipped: dict[str, int] = {}

    imu_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    gyr_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    vibe_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    vibe_has_inst_col = False
    bat_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    curr_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    xkf4_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    nkf4_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    rcou_buf: tuple[list[float], dict[str, list[float]]] = _new_buf()
    gps_bufs: dict[int, tuple[list[float], dict[str, list[float]]]] = {}
    rcin_buf: tuple[list[float], dict[str, list[float]]] = _new_buf()
    rssi_buf: tuple[list[float], dict[str, list[float]]] = _new_buf()
    # ESC raw events grouped after pass: list of (time_us, inst, rpm)
    esc_events: list[tuple[float, int, float]] = []
    rpm_msg_buf: tuple[list[float], dict[str, list[float]]] = _new_buf()
    ctun_buf: tuple[list[float], dict[str, list[float]]] = _new_buf()

    time_units_seen: set[str] = set()
    fmt_payload_struct = struct.Struct("<BB4s16s64s")

    while True:
        hdr_off = pos
        hdr = _read_exact(stream, 3)
        if not hdr:
            break
        if len(hdr) < 3:
            if allow_truncated_eof and messages_seen > 0:
                truncated_eof_salvaged = True
                truncated_eof_bytes_discarded = len(hdr)
                break
            raise BinaryDecodeError(
                f"Truncated DataFlash message header in '{source_label}' at offset {hdr_off}: got {len(hdr)} byte(s)."
            )
        if hdr[:2] != DATAFLASH_MAGIC:
            if first_msg:
                raise BinaryDecodeError(f"Invalid ArduPilot DataFlash magic bytes in '{source_label}'.")
            raise BinaryDecodeError(
                f"DataFlash framing sync lost in '{source_label}' at byte offset {hdr_off} "
                f"(got 0x{hdr[:2].hex()})."
            )
        first_msg = False
        msg_type = hdr[2]
        pos += 3

        if msg_type == DATAFLASH_FMT_TYPE:
            payload = _read_exact(stream, 86)
            if len(payload) < 86:
                if allow_truncated_eof and messages_seen > 0:
                    truncated_eof_salvaged = True
                    truncated_eof_bytes_discarded = 3 + len(payload)
                    break
                raise BinaryDecodeError(
                    f"Truncated DataFlash FMT payload in '{source_label}' at offset {hdr_off}: "
                    f"expected 86 bytes, got {len(payload)}."
                )
            pos += 86
            def_type, def_len, raw_name, raw_fmt, raw_cols = fmt_payload_struct.unpack(payload)
            def_name = _decode_df_ascii(raw_name, "Name")
            def_fmt = _decode_df_ascii(raw_fmt, "Format")
            cols_str = _decode_df_ascii(raw_cols, "Columns")
            def_cols = tuple(c.strip() for c in cols_str.split(",")) if cols_str else ()
            if not def_name:
                raise BinaryDecodeError(
                    f"Empty DataFlash FMT Name for Type {def_type} at offset {hdr_off}."
                )
            if def_len < 3:
                raise BinaryDecodeError(
                    f"Invalid DataFlash FMT Length {def_len} for '{def_name}' (Type {def_type}); must be >= 3."
                )
            if def_name not in _DF_TARGET_MSGS and (
                any(ch not in DATAFLASH_FMT_TABLE for ch in def_fmt)
                or (def_fmt and len(def_cols) != len(def_fmt) and b"\x00" not in raw_cols)
            ):
                compiled = _DFFormat(
                    msg_type=def_type,
                    length=def_len,
                    name=def_name,
                    fmt=def_fmt,
                    columns=def_cols,
                    col_specs={},
                )
                skipped_unknown_fmt_types.add(def_name)
            else:
                compiled = _compile_df_format(def_type, def_len, def_name, def_fmt, def_cols)
            existing = formats.get(def_type)
            if existing is not None:
                if (
                    existing.length != compiled.length
                    or existing.name != compiled.name
                    or existing.fmt != compiled.fmt
                    or existing.columns != compiled.columns
                ):
                    raise BinaryDecodeError(
                        f"Conflicting DataFlash FMT redefinition for Type {def_type} at offset {hdr_off}: "
                        f"existing ('{existing.name}', len={existing.length}, fmt='{existing.fmt}') vs "
                        f"new ('{compiled.name}', len={compiled.length}, fmt='{compiled.fmt}')."
                    )
            else:
                existing_by_name = formats_by_name.get(def_name)
                if existing_by_name is not None and existing_by_name.msg_type != def_type:
                    if (
                        existing_by_name.length != compiled.length
                        or existing_by_name.fmt != compiled.fmt
                        or existing_by_name.columns != compiled.columns
                    ):
                        raise BinaryDecodeError(
                            f"Conflicting DataFlash FMT definition for Name '{def_name}' at offset {hdr_off}: "
                            f"Type {existing_by_name.msg_type} (len={existing_by_name.length}, fmt='{existing_by_name.fmt}') vs "
                            f"Type {def_type} (len={compiled.length}, fmt='{compiled.fmt}')."
                        )
                elif existing_by_name is None:
                    formats_by_name[def_name] = compiled
                formats[def_type] = compiled
            fmt_defs_seen += 1
            continue

        fmt = formats.get(msg_type)
        if fmt is None:
            raise BinaryDecodeError(
                f"Undefined DataFlash message type {msg_type} (0x{msg_type:02X}) at offset {hdr_off}."
            )
        payload_len = fmt.length - 3
        payload = _read_exact(stream, payload_len)
        if len(payload) < payload_len:
            if allow_truncated_eof and messages_seen > 0:
                truncated_eof_salvaged = True
                truncated_eof_bytes_discarded = 3 + len(payload)
                break
            raise BinaryDecodeError(
                f"Truncated DataFlash '{fmt.name}' payload in '{source_label}' at offset {hdr_off}: "
                f"expected {payload_len} bytes, got {len(payload)}."
            )
        pos += payload_len
        messages_seen += 1

        mname = fmt.name
        if mname not in _DF_TARGET_MSGS:
            skipped_messages += 1
            continue

        # Timestamp resolution: TimeUS / SampleUS (preferred) -> TimeMS fallback
        ts_col = _df_first_col(fmt, ("TimeUS", "SampleUS", "TimeMS"))
        if ts_col is None:
            raise BinaryDecodeError(
                f"DataFlash target message '{mname}' is missing required TimeUS/SampleUS/TimeMS column."
            )
        ts_raw = _df_unpack_num(fmt, ts_col, payload, mname)
        if ts_col in ("TimeUS", "SampleUS"):
            t_s = ts_raw * 1e-6
            time_units_seen.add("us")
        else:
            t_s = ts_raw * 1e-3
            time_units_seen.add("ms")

        # Instance resolution per message type
        inst_id = 0
        if mname in ("IMU", "GYR", "GPS"):
            icol = _df_first_col(fmt, ("I", "Instance"))
            if icol is not None:
                inst_id = int(round(_df_unpack_num(fmt, icol, payload, mname)))
        elif mname == "VIBE":
            icol = _df_first_col(fmt, ("IMU", "I"))
            if icol is not None:
                vibe_has_inst_col = True
                inst_id = int(round(_df_unpack_num(fmt, icol, payload, mname)))
        elif mname in ("BAT", "CURR"):
            icol = _df_first_col(fmt, ("Inst", "Instance", "I"))
            if icol is not None:
                inst_id = int(round(_df_unpack_num(fmt, icol, payload, mname)))
        elif mname in ("XKF4", "NKF4"):
            icol = _df_first_col(fmt, ("C",))
            if icol is not None:
                inst_id = int(round(_df_unpack_num(fmt, icol, payload, mname)))
        elif mname == "ESC":
            icol = _df_first_col(fmt, ("Instance", "I"))
            if icol is not None:
                inst_id = int(round(_df_unpack_num(fmt, icol, payload, mname)))

        skey = (mname, inst_id)
        label = f"{mname}[{inst_id}]"
        _check_monotonic(prev_times, skey, t_s, label)
        total_target_rows = _track_stream_limits(
            row_counts,
            msg_row_counts,
            seen_instances,
            mname,
            inst_id,
            max_rows,
            total_target_rows,
            label,
        )

        if mname == "IMU":
            vals: dict[str, float] = {}
            for src, dst in (
                ("GyrX", "gyro_x"), ("GyrY", "gyro_y"), ("GyrZ", "gyro_z"),
                ("AccX", "acc_x"), ("AccY", "acc_y"), ("AccZ", "acc_z"),
            ):
                if src in fmt.col_specs and fmt.col_specs[src][2] is not None:
                    vals[dst] = _df_unpack_num(fmt, src, payload, label)
            if vals:
                _append_row(imu_bufs.setdefault(inst_id, _new_buf()), t_s, vals)

        elif mname == "GYR":
            vals = {}
            for src, dst in (("GyrX", "gyro_x"), ("GyrY", "gyro_y"), ("GyrZ", "gyro_z")):
                if src in fmt.col_specs and fmt.col_specs[src][2] is not None:
                    vals[dst] = _df_unpack_num(fmt, src, payload, label)
            if vals:
                _append_row(gyr_bufs.setdefault(inst_id, _new_buf()), t_s, vals)

        elif mname == "VIBE":
            vals = {}
            for src, dst in (("VibeX", "vibe_x"), ("VibeY", "vibe_y"), ("VibeZ", "vibe_z")):
                if src in fmt.col_specs and fmt.col_specs[src][2] is not None:
                    vals[dst] = _df_unpack_num(fmt, src, payload, label)
            has_vec_clip = False
            for src, dst in (("Clip0", "clip_0"), ("Clip1", "clip_1"), ("Clip2", "clip_2")):
                if src in fmt.col_specs and fmt.col_specs[src][2] is not None:
                    vals[dst] = _df_unpack_num(fmt, src, payload, label)
                    has_vec_clip = True
            if not has_vec_clip and "Clip" in fmt.col_specs and fmt.col_specs["Clip"][2] is not None:
                vals["clip_0"] = _df_unpack_num(fmt, "Clip", payload, label)
            if vals:
                _append_row(vibe_bufs.setdefault(inst_id, _new_buf()), t_s, vals)

        elif mname in ("BAT", "CURR"):
            vals = {}
            for src, dst, is_opt in (("Volt", "volt", False), ("Curr", "curr", True), ("VoltR", "volt_r", True)):
                if src in fmt.col_specs and fmt.col_specs[src][2] is not None:
                    vals[dst] = _df_unpack_num(fmt, src, payload, label, allow_nan=is_opt)
            if vals:
                tdict = bat_bufs if mname == "BAT" else curr_bufs
                _append_row(tdict.setdefault(inst_id, _new_buf()), t_s, vals)

        elif mname in ("XKF4", "NKF4"):
            vals = {}
            for src, dst in (
                ("SV", "vel_ratio"), ("SP", "pos_ratio"), ("SH", "hgt_ratio"),
                ("SM", "mag_ratio"), ("FS", "fault_flags"),
            ):
                if src in fmt.col_specs and fmt.col_specs[src][2] is not None:
                    vals[dst] = _df_unpack_num(fmt, src, payload, label)
            if vals:
                tdict = xkf4_bufs if mname == "XKF4" else nkf4_bufs
                _append_row(tdict.setdefault(inst_id, _new_buf()), t_s, vals)

        elif mname == "RCOU":
            vals = {}
            for i in range(1, 9):
                cname = f"C{i}"
                if cname in fmt.col_specs and fmt.col_specs[cname][2] is not None:
                    vals[f"mot_{i}"] = _df_unpack_num(fmt, cname, payload, label)
            if vals:
                _append_row(rcou_buf, t_s, vals)

        elif mname == "GPS":
            vals = {}
            for src, dst in (("HDop", "hdop"), ("NSats", "nsats"), ("Status", "fix_type")):
                if src in fmt.col_specs and fmt.col_specs[src][2] is not None:
                    vals[dst] = _df_unpack_num(fmt, src, payload, label)
            if vals:
                _append_row(gps_bufs.setdefault(inst_id, _new_buf()), t_s, vals)

        elif mname == "RCIN":
            vals = {}
            if "RSSI" in fmt.col_specs and fmt.col_specs["RSSI"][2] is not None:
                vals["rc_rssi"] = _df_unpack_num(fmt, "RSSI", payload, label)
            fs_col = _df_first_col(fmt, ("FS", "Failsafe"))
            if fs_col is not None:
                vals["rc_failsafe"] = _df_unpack_num(fmt, fs_col, payload, label)
            if vals:
                _append_row(rcin_buf, t_s, vals)

        elif mname == "RSSI":
            rc_col = _df_first_col(fmt, ("RXRSSI", "RSSI"))
            if rc_col is not None:
                _append_row(rssi_buf, t_s, {"rc_rssi": _df_unpack_num(fmt, rc_col, payload, label)})

        elif mname == "ESC":
            if "RPM" in fmt.col_specs and fmt.col_specs["RPM"][2] is not None:
                rpm_val = _df_unpack_num(fmt, "RPM", payload, label)
                if rpm_val > 0.0:
                    esc_events.append((t_s, inst_id, rpm_val))

        elif mname == "RPM":
            pos_rpms: list[float] = []
            for cname in ("Rpm1", "Rpm2"):
                if cname in fmt.col_specs and fmt.col_specs[cname][2] is not None:
                    rv = _df_unpack_num(fmt, cname, payload, label)
                    if rv > 0.0:
                        pos_rpms.append(rv)
            if pos_rpms:
                _append_row(rpm_msg_buf, t_s, {"rpm": sum(pos_rpms) / len(pos_rpms)})

        elif mname == "CTUN":
            if "ThO" in fmt.col_specs and fmt.col_specs["ThO"][2] is not None:
                _append_row(ctun_buf, t_s, {"throttle": _df_unpack_num(fmt, "ThO", payload, label)})

    subsystems: dict[str, DecodedSeries] = {}
    instances_selected: dict[str, int] = {}
    instances_available: dict[str, list[int]] = {}

    # 1. IMU (pick GYR over IMU if GYR has higher sample count for selected instance)
    all_imu_insts = sorted(set(imu_bufs.keys()) | set(gyr_bufs.keys()))
    if all_imu_insts:
        sel_imu = _select_instance(all_imu_insts, imu_instance, "imu")
        instances_available["imu"] = all_imu_insts
        instances_selected["imu"] = sel_imu
        has_imu = sel_imu in imu_bufs
        has_gyr = sel_imu in gyr_bufs
        if has_gyr and (not has_imu or len(gyr_bufs[sel_imu][0]) > len(imu_bufs[sel_imu][0])):
            imu_t, gcols = gyr_bufs[sel_imu]
            imu_cols = {k: list(v) for k, v in gcols.items()}
            imu_src_lbl = f"GYR[{sel_imu}]"
            if has_imu:
                it_raw, icols_raw = imu_bufs[sel_imu]
                for ak in ("acc_x", "acc_y", "acc_z"):
                    if ak in icols_raw:
                        imu_cols[ak] = _interp_clamped(it_raw, icols_raw[ak], imu_t)
        else:
            imu_t, icols_raw = imu_bufs[sel_imu]
            imu_cols = {k: list(v) for k, v in icols_raw.items()}
            imu_src_lbl = f"IMU[{sel_imu}]"

        # Group multi-instance ESC.RPM by exact timestamp keeping latest positive RPM per instance
        if esc_events:
            esc_events.sort(key=lambda e: (e[0], e[1]))
            latest_rpm: dict[int, float] = {}
            esc_t: list[float] = []
            esc_mean: list[float] = []
            idx_e = 0
            n_ev = len(esc_events)
            while idx_e < n_ev:
                cur_t = esc_events[idx_e][0]
                while idx_e < n_ev and esc_events[idx_e][0] == cur_t:
                    _, e_inst, e_rpm = esc_events[idx_e]
                    latest_rpm[e_inst] = e_rpm
                    idx_e += 1
                esc_t.append(cur_t)
                esc_mean.append(sum(latest_rpm.values()) / len(latest_rpm))
            imu_cols["rpm"] = _interp_clamped(esc_t, esc_mean, imu_t)
        elif rpm_msg_buf[0]:
            imu_cols["rpm"] = _interp_clamped(rpm_msg_buf[0], rpm_msg_buf[1]["rpm"], imu_t)

        # Attach CTUN.ThO (legacy 0..1000 scaled if max > 1.5)
        if ctun_buf[0]:
            tho_raw = ctun_buf[1]["throttle"]
            if max(tho_raw) > 1.5:
                tho_norm = [max(0.0, min(1.0, v / 1000.0)) for v in tho_raw]
            else:
                tho_norm = [max(0.0, min(1.0, v)) for v in tho_raw]
            imu_cols["throttle"] = _interp_clamped(ctun_buf[0], tho_norm, imu_t)

        subsystems["imu"] = DecodedSeries(
            time_s=imu_t,
            columns=imu_cols,
            source=f"{source_label}:{imu_src_lbl}",
            meta={"time_unit_used": "us" if "us" in time_units_seen else "ms", "instance": sel_imu},
        )

    # 2. VIBE (legacy VIBE without instance column maps to single instance 0)
    if vibe_bufs:
        avail_vibe = sorted(vibe_bufs.keys())
        if vibe_has_inst_col:
            sel_vibe = _select_instance(avail_vibe, imu_instance, "vibe")
        else:
            sel_vibe = avail_vibe[0]
        vt, vcols = vibe_bufs[sel_vibe]
        instances_available["vibe"] = avail_vibe
        instances_selected["vibe"] = sel_vibe
        subsystems["vibe"] = DecodedSeries(
            time_s=vt,
            columns=vcols,
            source=f"{source_label}:VIBE[{sel_vibe}]",
            meta={"time_unit_used": "us" if "us" in time_units_seen else "ms", "instance": sel_vibe},
        )

    # 3. Battery (BAT primary, CURR fallback)
    bat_src_map = bat_bufs if bat_bufs else curr_bufs
    bat_lbl = "BAT" if bat_bufs else "CURR"
    if bat_src_map:
        avail_bat = sorted(bat_src_map.keys())
        sel_bat = _select_instance(avail_bat, bat_instance, "battery")
        bt, bcols = bat_src_map[sel_bat]
        fin_bat = _finalize_optional_nan_buf(
            bt,
            bcols,
            {"curr", "volt_r"},
            nan_skipped,
            f"{bat_lbl}[{sel_bat}]",
        )
        if fin_bat is not None:
            instances_available["battery"] = avail_bat
            instances_selected["battery"] = sel_bat
            subsystems["battery"] = DecodedSeries(
                time_s=fin_bat[0],
                columns=fin_bat[1],
                source=f"{source_label}:{bat_lbl}[{sel_bat}]",
                meta={"time_unit_used": "us" if "us" in time_units_seen else "ms", "instance": sel_bat},
                sparse_columns=fin_bat[2],
            )

    # 4. EKF (XKF4 primary, NKF4 fallback)
    ekf_src_map = xkf4_bufs if xkf4_bufs else nkf4_bufs
    ekf_lbl = "XKF4" if xkf4_bufs else "NKF4"
    if ekf_src_map:
        avail_ekf = sorted(ekf_src_map.keys())
        sel_ekf = _select_instance(avail_ekf, ekf_instance, "ekf")
        et, ecols = ekf_src_map[sel_ekf]
        instances_available["ekf"] = avail_ekf
        instances_selected["ekf"] = sel_ekf
        subsystems["ekf"] = DecodedSeries(
            time_s=et,
            columns=ecols,
            source=f"{source_label}:{ekf_lbl}[{sel_ekf}]",
            meta={"time_unit_used": "us" if "us" in time_units_seen else "ms", "instance": sel_ekf},
        )

    # 5. Motors (RCOU: keep only active channels with any value > 0; omit if all zero)
    if rcou_buf[0]:
        active_mot_cols = {k: v for k, v in rcou_buf[1].items() if any(x > 0.0 for x in v)}
        if active_mot_cols:
            instances_available["motors"] = [0]
            instances_selected["motors"] = 0
            subsystems["motors"] = DecodedSeries(
                time_s=rcou_buf[0],
                columns=active_mot_cols,
                source=f"{source_label}:RCOU",
                meta={
                    "time_unit_used": "us" if "us" in time_units_seen else "ms",
                    "active_channels": len(active_mot_cols),
                },
            )

    # 6. GNSS
    if gps_bufs:
        avail_gnss = sorted(gps_bufs.keys())
        sel_gnss = _select_instance(avail_gnss, gnss_instance, "gnss")
        gt, gcols = gps_bufs[sel_gnss]
        instances_available["gnss"] = avail_gnss
        instances_selected["gnss"] = sel_gnss
        subsystems["gnss"] = DecodedSeries(
            time_s=gt,
            columns=gcols,
            source=f"{source_label}:GPS[{sel_gnss}]",
            meta={"time_unit_used": "us" if "us" in time_units_seen else "ms", "instance": sel_gnss},
        )

    # 7. RC (RCIN primary, RSSI fallback)
    if rcin_buf[0]:
        rc_cols = dict(rcin_buf[1])
        rc_src_lbl = "RCIN"
        if "rc_rssi" not in rc_cols and rssi_buf[0]:
            r_raw = rssi_buf[1]["rc_rssi"]
            if min(r_raw) >= 0.0 and max(r_raw) <= 1.0:
                r_scaled = [v * 100.0 for v in r_raw]
            else:
                r_scaled = r_raw
            rc_cols["rc_rssi"] = _interp_clamped(rssi_buf[0], r_scaled, rcin_buf[0])
            rc_src_lbl = "RCIN+RSSI"
        instances_available["rc"] = [0]
        instances_selected["rc"] = 0
        subsystems["rc"] = DecodedSeries(
            time_s=rcin_buf[0],
            columns=rc_cols,
            source=f"{source_label}:{rc_src_lbl}",
            meta={"time_unit_used": "us" if "us" in time_units_seen else "ms"},
        )
    elif rssi_buf[0]:
        r_raw = rssi_buf[1]["rc_rssi"]
        if min(r_raw) >= 0.0 and max(r_raw) <= 1.0:
            r_scaled = [v * 100.0 for v in r_raw]
        else:
            r_scaled = list(r_raw)
        instances_available["rc"] = [0]
        instances_selected["rc"] = 0
        subsystems["rc"] = DecodedSeries(
            time_s=rssi_buf[0],
            columns={"rc_rssi": r_scaled},
            source=f"{source_label}:RSSI",
            meta={"time_unit_used": "us" if "us" in time_units_seen else "ms"},
        )

    _validate_series_lengths(subsystems, source_label)
    _ensure_positive_duration(subsystems, source_label)

    time_unit_used = "us" if "us" in time_units_seen else ("ms" if "ms" in time_units_seen else "us")
    binary_meta: dict[str, Any] = {
        "format": "ardupilot_dataflash",
        "fmt_defs_count": fmt_defs_seen,
        "registered_types_count": len(formats),
        "messages_count": messages_seen,
        "skipped_messages_count": skipped_messages,
        "skipped_unknown_fmt_types": sorted(skipped_unknown_fmt_types),
        "truncated_eof_salvaged": truncated_eof_salvaged,
        "truncated_eof_bytes_discarded": truncated_eof_bytes_discarded,
        "nan_sentinels_skipped": dict(sorted(nan_skipped.items())),
    }
    return DecodedBinaryLog(
        mode="ardupilot_dataflash",
        source=source_label,
        time_unit_used=time_unit_used,
        subsystems=subsystems,
        instances_selected=instances_selected,
        instances_available=instances_available,
        binary_meta=binary_meta,
    )
