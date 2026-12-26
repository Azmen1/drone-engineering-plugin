#!/usr/bin/env python3
"""PCB trace current/drop, I2C pull-up window, and battery ADC divider calculator."""

from __future__ import annotations

import argparse
import json
import math
import sys
from typing import Any

E24_OHM = [
    100, 110, 120, 130, 150, 160, 180, 200, 220, 240, 270, 300, 330, 360, 390, 430, 470, 510,
    560, 620, 680, 750, 820, 910, 1000, 1100, 1200, 1300, 1500, 1600, 1800, 2000, 2200, 2400,
    2700, 3000, 3300, 3600, 3900, 4300, 4700, 5100, 5600, 6200, 6800, 7500, 8200, 9100, 10000,
    11000, 12000, 13000, 15000, 16000, 18000, 20000, 22000, 24000, 27000, 30000, 33000, 36000,
    39000, 43000, 47000, 51000, 56000, 62000, 68000, 75000, 82000, 91000, 100000,
]


def _ipc2221b_clearance_mm(v_max: float, layer: str) -> dict[str, float]:
    """IPC-2221B Table 6-1 minimum conductor spacing (B1 internal, B2/B4 external, <= 3050 m)."""
    if layer == "internal":
        if v_max <= 30.0:
            c_int = 0.05
        elif v_max <= 100.0:
            c_int = 0.10
        elif v_max <= 300.0:
            c_int = 0.20
        elif v_max <= 500.0:
            c_int = 0.25
        else:
            c_int = round(0.25 + 0.0025 * (v_max - 500.0), 4)
        return {"clearance_internal_mm": c_int}
    if v_max <= 30.0:
        c_unc, c_coat = 0.10, 0.05
    elif v_max <= 100.0:
        c_unc, c_coat = 0.60, 0.13
    elif v_max <= 150.0:
        c_unc, c_coat = 0.60, 0.40
    elif v_max <= 300.0:
        c_unc, c_coat = 1.25, 0.40
    elif v_max <= 500.0:
        c_unc, c_coat = 2.50, 0.80
    else:
        c_unc = round(2.50 + 0.005 * (v_max - 500.0), 4)
        c_coat = round(0.80 + 0.00305 * (v_max - 500.0), 4)
    return {"clearance_uncoated_mm": c_unc, "clearance_coated_mm": c_coat}


def _check_finite_num(val: Any, label: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{label} must be a finite number, got {val!r}")
    fval = float(val)
    if not math.isfinite(fval):
        raise ValueError(f"{label} must be finite, got {val!r}")
    return fval


def calc_trace(
    current_a: float,
    temp_rise_c: float,
    copper_oz: float,
    layer: str,
    length_mm: float,
    ambient_c: float = 25.0,
    via_amp_a: float = 1.2,
    v_max: float | None = None,
) -> dict[str, Any]:
    if layer not in ("external", "internal"):
        raise ValueError(f"layer must be 'external' or 'internal', got {layer!r}")
    current_a = _check_finite_num(current_a, "current_a")
    temp_rise_c = _check_finite_num(temp_rise_c, "temp_rise_c")
    copper_oz = _check_finite_num(copper_oz, "copper_oz")
    length_mm = _check_finite_num(length_mm, "length_mm")
    ambient_c = _check_finite_num(ambient_c, "ambient_c")
    via_amp_a = _check_finite_num(via_amp_a, "via_amp_a")
    if current_a <= 0 or temp_rise_c <= 0 or copper_oz <= 0 or length_mm <= 0 or via_amp_a <= 0:
        raise ValueError("All trace parameters must be > 0")

    # IPC-2221 empirical constants
    k = 0.048 if layer == "external" else 0.024
    area_mils2 = (current_a / (k * (temp_rise_c**0.44))) ** (1.0 / 0.725)
    thickness_mil = copper_oz * 1.378  # 1 oz = 35 um = 1.378 mil
    width_mil = area_mils2 / thickness_mil
    width_mm = width_mil * 0.0254
    # IPC-2152 plane-coupled reference: internal planes dissipate heat at least as well as external layers
    area_ext_mils2 = (current_a / (0.048 * (temp_rise_c**0.44))) ** (1.0 / 0.725)
    width_ext_mm = (area_ext_mils2 / thickness_mil) * 0.0254
    ipc2152_plane_width_mm = width_ext_mm * (0.65 if layer == "external" else 0.55)
    min_stitching_vias = max(1, int(math.ceil(current_a / via_amp_a)))

    area_m2 = area_mils2 * (0.0254e-3) ** 2
    if not (math.isfinite(area_m2) and area_m2 > 0.0):
        raise ValueError("Trace cross-section area underflowed/overflowed.")
    temp_c = ambient_c + temp_rise_c
    rho = 1.724e-8 * (1.0 + 0.00393 * (temp_c - 20.0))
    resistance_ohm = rho * (length_mm / 1000.0) / area_m2
    v_drop_v = current_a * resistance_ohm
    power_loss_w = (current_a**2) * resistance_ohm

    warnings: list[str] = []
    if temp_c >= 110.0:
        warnings.append(
            f"Estimated trace temperature ({temp_c:.0f} C) approaches standard FR-4 Tg (130-140 C); widen trace, use heavier copper, or specify high-Tg laminate."
        )

    out: dict[str, Any] = {
        "layer": layer,
        "current_a": current_a,
        "temp_rise_c": temp_rise_c,
        "copper_oz": copper_oz,
        "length_mm": length_mm,
        "min_width_mil": round(width_mil, 1),
        "min_width_mm": round(width_mm, 3),
        "ipc2152_plane_width_mm": round(ipc2152_plane_width_mm, 3),
        "min_stitching_vias": min_stitching_vias,
        "resistance_mohm": round(resistance_ohm * 1000.0, 2),
        "voltage_drop_mv": round(v_drop_v * 1000.0, 1),
        "power_loss_w": round(power_loss_w, 3),
        "warnings": warnings,
    }
    if v_max is not None:
        v_max = _check_finite_num(v_max, "v_max")
        if v_max < 0:
            raise ValueError("v_max must be >= 0")
        out["v_max_v"] = v_max
        out.update(_ipc2221b_clearance_mm(v_max, layer))
    return out


def _ensure_finite_args(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise ValueError(f"Argument '{key}' must be a finite number.")
        if isinstance(val, list):
            for item in val:
                if isinstance(item, float) and not math.isfinite(item):
                    raise ValueError(f"Argument '{key}' must contain only finite numbers.")


def calc_i2c(
    vdd: float,
    bus_cap_pf: float,
    mode: str,
    vol_max: float | None = None,
    iol_ma: float | None = None,
    existing_pullups_ohm: str | None = None,
) -> dict[str, Any]:
    if mode not in ("standard", "fast", "fast_plus"):
        raise ValueError(f"mode must be one of ('standard', 'fast', 'fast_plus'), got {mode!r}")
    vdd = _check_finite_num(vdd, "vdd")
    bus_cap_pf = _check_finite_num(bus_cap_pf, "bus_cap_pf")
    # NXP UM10204: for VDD <= 2.0 V, VOL_max = 0.2 * VDD and IOL = 2 mA (standard/fast)
    if vol_max is None:
        vol_max_eff = 0.2 * vdd if vdd <= 2.0 else 0.4
    else:
        vol_max_eff = _check_finite_num(vol_max, "vol_max")
    if vol_max_eff < 0.0:
        raise ValueError("vol_max must be >= 0.")
    if vdd <= vol_max_eff or bus_cap_pf <= 0:
        raise ValueError("vdd must exceed vol_max and bus_cap_pf must be > 0")

    mode_specs = {
        "standard": (1000e-9, 3.0),
        "fast": (300e-9, 3.0),
        "fast_plus": (120e-9, 20.0),
    }
    tr_s, base_iol = mode_specs[mode]
    default_iol = 2.0 if (vdd <= 2.0 and mode in ("standard", "fast")) else base_iol
    iol_ma_eff = _check_finite_num(iol_ma, "iol_ma") if iol_ma is not None else default_iol
    iol_a = iol_ma_eff / 1000.0
    if iol_a <= 0.0:
        raise ValueError("iol_ma must be > 0.")
    c_bus_f = bus_cap_pf * 1e-12
    if not (math.isfinite(iol_a) and iol_a > 0.0 and math.isfinite(c_bus_f) and c_bus_f > 0.0):
        raise ValueError("I2C parameters underflowed denominator to zero.")

    rp_min = (vdd - vol_max_eff) / iol_a
    rp_max = tr_s / (0.8473 * c_bus_f)

    candidates = [r for r in E24_OHM if rp_min <= r <= rp_max]
    recommended = candidates[len(candidates) // 2] if candidates else None
    warnings: list[str] = []
    if rp_min >= rp_max:
        warnings.append("No valid pull-up window: reduce bus capacitance or increase driver sink current.")

    out: dict[str, Any] = {
        "mode": mode,
        "vdd_v": vdd,
        "bus_cap_pf": bus_cap_pf,
        "rp_min_ohm": round(rp_min, 0),
        "rp_max_ohm": round(rp_max, 0),
        "recommended_e24_ohm": recommended,
        "warnings": warnings,
    }
    if existing_pullups_ohm:
        vals = [float(v.strip()) for v in existing_pullups_ohm.split(",") if v.strip()]
        if not vals or any(not math.isfinite(v) or v <= 0 for v in vals):
            raise ValueError("existing_pullups_ohm must contain positive finite resistances")
        r_eq = 1.0 / sum(1.0 / v for v in vals)
        in_window = rp_min <= r_eq <= rp_max
        out["existing_parallel_ohm"] = round(r_eq, 1)
        out["existing_in_window"] = in_window
        if r_eq < rp_min:
            warnings.append(
                f"Cumulative parallel pull-up ({r_eq:.0f} ohm) is too strong (< Rp_min {rp_min:.0f} ohm); remove duplicate pull-ups."
            )
        elif r_eq > rp_max:
            warnings.append(
                f"Cumulative parallel pull-up ({r_eq:.0f} ohm) is too weak (> Rp_max {rp_max:.0f} ohm); rise time exceeds spec."
            )
    return out


def calc_divider(
    r_top_ohm: float,
    r_bot_ohm: float,
    cells_s: int | None,
    v_max: float | None,
    lihv: bool,
    adc_max_v: float,
    adc_bits: int = 12,
) -> dict[str, Any]:
    r_top_ohm = _check_finite_num(r_top_ohm, "r_top_ohm")
    r_bot_ohm = _check_finite_num(r_bot_ohm, "r_bot_ohm")
    adc_max_v = _check_finite_num(adc_max_v, "adc_max_v")
    if isinstance(adc_bits, bool) or not isinstance(adc_bits, int):
        raise ValueError(f"adc_bits must be an integer, got {adc_bits!r}")
    if cells_s is not None and (isinstance(cells_s, bool) or not isinstance(cells_s, int)):
        raise ValueError(f"cells_s must be an integer, got {cells_s!r}")
    if v_max is not None:
        v_max = _check_finite_num(v_max, "v_max")
    if r_top_ohm <= 0 or r_bot_ohm <= 0 or adc_max_v <= 0 or adc_bits <= 0:
        raise ValueError("Resistances, adc_max_v, and adc_bits must be > 0")
    if adc_bits > 32:
        raise ValueError("adc_bits must be in [1, 32]")

    if v_max is not None and cells_s is not None:
        raise ValueError("Provide either --v-max or --cells-s, not both.")
    if v_max is None:
        if cells_s is None or cells_s <= 0:
            raise ValueError("Provide --v-max or --cells-s")
        v_max = cells_s * (4.35 if lihv else 4.25)
    elif v_max <= 0.0:
        raise ValueError("v_max must be > 0.")

    ratio = (r_top_ohm + r_bot_ohm) / r_bot_ohm
    v_adc_max = v_max / ratio
    i_div_a = v_max / (r_top_ohm + r_bot_ohm)
    i_div_ma = i_div_a * 1000.0
    r_top_power_mw = (i_div_a**2) * r_top_ohm * 1000.0
    r_bot_power_mw = (i_div_a**2) * r_bot_ohm * 1000.0
    r_thev_ohm = (r_top_ohm * r_bot_ohm) / (r_top_ohm + r_bot_ohm)
    margin_v = adc_max_v - v_adc_max
    adc_res_mv_per_lsb = (adc_max_v / (2**adc_bits - 1)) * 1000.0

    warnings: list[str] = []
    if v_adc_max > adc_max_v:
        warnings.append(f"CRITICAL: V_adc_max ({v_adc_max:.3f} V) exceeds ADC max ({adc_max_v:.2f} V)!")
    elif v_adc_max > adc_max_v * 0.95:
        warnings.append(f"Low ADC headroom ({margin_v:.3f} V); inductive spikes may clip or damage ADC pin.")
    if r_thev_ohm > 10000.0:
        warnings.append(f"Thevenin source impedance ({r_thev_ohm:.0f} ohm) > 10 kOhm; add >= 10 nF ADC shunt cap.")
    if r_top_power_mw > 62.5:
        warnings.append(f"R_top dissipation ({r_top_power_mw:.1f} mW) exceeds 50% derating for 1/8 W (0603/0805) resistor.")
    if r_bot_power_mw > 62.5:
        warnings.append(f"R_bot dissipation ({r_bot_power_mw:.1f} mW) exceeds 50% derating for 1/8 W (0603/0805) resistor.")

    return {
        "v_max_v": round(v_max, 2),
        "r_top_ohm": r_top_ohm,
        "r_bot_ohm": r_bot_ohm,
        "scale_v_per_v": round(ratio, 4),
        "ardupilot_batt_volt_mult": round(ratio, 4),
        "px4_bat1_v_div": round(ratio, 4),
        "v_adc_max_v": round(v_adc_max, 3),
        "adc_headroom_v": round(margin_v, 3),
        "adc_resolution_mv_per_lsb": round(adc_res_mv_per_lsb, 3),
        "divider_current_ma": round(i_div_ma, 3),
        "r_top_power_mw": round(r_top_power_mw, 2),
        "r_bot_power_mw": round(r_bot_power_mw, 2),
        "r_thevenin_ohm": round(r_thev_ohm, 1),
        "warnings": warnings,
    }


def calc_shunt(
    current_max_a: float,
    shunt_mohm: float,
    amp_gain: float = 20.0,
    adc_max_v: float = 3.3,
) -> dict[str, Any]:
    current_max_a = _check_finite_num(current_max_a, "current_max_a")
    shunt_mohm = _check_finite_num(shunt_mohm, "shunt_mohm")
    amp_gain = _check_finite_num(amp_gain, "amp_gain")
    adc_max_v = _check_finite_num(adc_max_v, "adc_max_v")
    if current_max_a <= 0 or shunt_mohm <= 0 or amp_gain <= 0 or adc_max_v <= 0:
        raise ValueError("All shunt parameters must be > 0")
    r_ohm = shunt_mohm / 1000.0
    v_shunt_max_v = current_max_a * r_ohm
    v_shunt_max_mv = v_shunt_max_v * 1000.0
    p_loss_max_w = (current_max_a**2) * r_ohm
    rec_rating_w = max(0.25, 2.0 * p_loss_max_w)
    v_adc_max_v = v_shunt_max_v * amp_gain
    denom_amp = r_ohm * amp_gain
    if not (math.isfinite(denom_amp) and denom_amp > 0.0):
        raise ValueError("Shunt parameters underflowed/overflowed amplifier scaling denominator.")
    amp_per_volt = 1.0 / denom_amp

    warnings: list[str] = []
    if v_adc_max_v > adc_max_v:
        warnings.append(
            f"CRITICAL: Amplifier output ({v_adc_max_v:.3f} V) exceeds ADC max ({adc_max_v:.2f} V) at {current_max_a:.1f} A!"
        )
    elif v_adc_max_v > 0.95 * adc_max_v:
        warnings.append(f"Low current-sense ADC headroom ({adc_max_v - v_adc_max_v:.3f} V).")
    if p_loss_max_w > 3.0:
        warnings.append(
            f"Shunt dissipation ({p_loss_max_w:.1f} W) exceeds 3 W SMD PCB thermal guideline; use lower resistance or a Hall-effect sensor."
        )

    return {
        "current_max_a": current_max_a,
        "shunt_mohm": shunt_mohm,
        "amp_gain": amp_gain,
        "v_shunt_max_mv": round(v_shunt_max_mv, 2),
        "p_loss_max_w": round(p_loss_max_w, 3),
        "recommended_shunt_rating_w": round(rec_rating_w, 2),
        "v_adc_max_v": round(v_adc_max_v, 3),
        "ardupilot_batt_amp_pervlt": round(amp_per_volt, 4),
        "px4_bat1_a_per_v": round(amp_per_volt, 4),
        "warnings": warnings,
    }


def format_pcb_report(cmd: str, res: dict[str, Any]) -> str:
    if cmd == "trace":
        lines = [
            f"=== PCB Trace Check ({res['layer']}, {res['copper_oz']} oz, {res['current_a']} A, dT={res['temp_rise_c']} C) ===",
            f"Width (IPC-2221) : {res['min_width_mm']} mm ({res['min_width_mil']} mil)",
            f"Width (IPC-2152) : {res['ipc2152_plane_width_mm']} mm (plane-coupled estimate)",
            f"Stitching Vias   : >= {res['min_stitching_vias']} vias",
            f"Drop / Loss      : {res['resistance_mohm']} mOhm | {res['voltage_drop_mv']} mV | {res['power_loss_w']} W ({res['length_mm']} mm)",
        ]
        if "clearance_internal_mm" in res:
            lines.append(f"Clearance (B1)   : >= {res['clearance_internal_mm']} mm internal @ {res['v_max_v']} V")
        elif "clearance_uncoated_mm" in res:
            lines.append(
                f"Clearance (B2/4) : >= {res['clearance_uncoated_mm']} mm uncoated / "
                f"{res['clearance_coated_mm']} mm coated @ {res['v_max_v']} V"
            )
    elif cmd == "i2c":
        rec_str = (
            f"{res['recommended_e24_ohm']} ohm"
            if res["recommended_e24_ohm"] is not None
            else "None (no valid E24 resistor in window)"
        )
        lines = [
            f"=== I2C Pull-Up Window ({res['mode']}, {res['vdd_v']} V, C_bus={res['bus_cap_pf']} pF) ===",
            f"Window           : {res['rp_min_ohm']:.0f} ohm <= Rp <= {res['rp_max_ohm']:.0f} ohm",
            f"Recommended E24  : {rec_str}",
        ]
        if "existing_parallel_ohm" in res:
            status = "IN WINDOW" if res["existing_in_window"] else "OUT OF WINDOW"
            lines.append(f"Existing Pull-Up : {res['existing_parallel_ohm']} ohm parallel ({status})")
    elif cmd == "divider":
        lines = [
            f"=== Battery ADC Divider (V_max={res['v_max_v']} V) ===",
            f"Ratio / Scale    : {res['scale_v_per_v']} (BATT_VOLT_MULT / BAT1_V_DIV = {res['ardupilot_batt_volt_mult']})",
            f"ADC Max / Margin : {res['v_adc_max_v']} V (headroom {res['adc_headroom_v']} V, {res['adc_resolution_mv_per_lsb']} mV/LSB)",
            f"Impedance/Power  : R_th={res['r_thevenin_ohm']} ohm | I_div={res['divider_current_ma']} mA | P_top={res['r_top_power_mw']} mW | P_bot={res['r_bot_power_mw']} mW",
        ]
    else:
        lines = [
            f"=== Current Shunt ({res['current_max_a']} A max, {res['shunt_mohm']} mOhm, gain={res['amp_gain']}x) ===",
            f"Shunt Drop/Power : {res['v_shunt_max_mv']} mV | {res['p_loss_max_w']} W (rate >= {res['recommended_shunt_rating_w']} W)",
            f"ADC Out / Scale  : {res['v_adc_max_v']} V max | BATT_AMP_PERVLT / BAT1_A_PER_V = {res['ardupilot_batt_amp_pervlt']}",
        ]
    warnings = res.get("warnings", [])
    if warnings:
        lines.append("")
        lines.append("Warnings:")
        for w in warnings:
            lines.append(f"  - {w}")
    return "\n".join(lines)


def _ensure_finite_json(obj: Any, path: str = "result") -> None:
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
    parser = argparse.ArgumentParser(description="PCB trace width, I2C pull-up, ADC divider, and current shunt calculator.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_tr = sub.add_parser("trace", help="IPC-2221 / IPC-2152 trace width, via count, clearance, and voltage drop.")
    p_tr.add_argument("--current-a", type=float, required=True)
    p_tr.add_argument("--temp-rise-c", type=float, default=10.0)
    p_tr.add_argument("--copper-oz", type=float, default=1.0)
    p_tr.add_argument("--layer", choices=["external", "internal"], default="external")
    p_tr.add_argument("--length-mm", type=float, default=50.0)
    p_tr.add_argument("--via-amp-a", type=float, default=1.2)
    p_tr.add_argument("--v-max", type=float, help="Optional max rail voltage for IPC-2221B clearance.")
    p_tr.add_argument("--json", action="store_true")

    p_i2c = sub.add_parser("i2c", help="I2C pull-up resistor window and cumulative parallel pull-up check.")
    p_i2c.add_argument("--vdd", type=float, default=3.3)
    p_i2c.add_argument("--bus-cap-pf", type=float, default=100.0)
    p_i2c.add_argument("--mode", choices=["standard", "fast", "fast_plus"], default="fast")
    p_i2c.add_argument("--vol-max", type=float, default=None, help="Max V_OL (default: 0.2*VDD for VDD<=2.0 V per UM10204, else 0.4 V).")
    p_i2c.add_argument("--iol-ma", type=float)
    p_i2c.add_argument("--existing-pullups-ohm", help="Comma-separated existing pull-up resistors (e.g. 4700,4700).")
    p_i2c.add_argument("--json", action="store_true")

    p_div = sub.add_parser("divider", help="Battery sense voltage divider check.")
    p_div.add_argument("--r-top-ohm", type=float, required=True)
    p_div.add_argument("--r-bot-ohm", type=float, required=True)
    p_div.add_argument("--cells-s", type=int)
    p_div.add_argument("--v-max", type=float)
    p_div.add_argument("--lihv", action="store_true")
    p_div.add_argument("--adc-max-v", type=float, default=3.3)
    p_div.add_argument("--adc-bits", type=int, default=12)
    p_div.add_argument("--json", action="store_true")

    p_sh = sub.add_parser("shunt", help="Current-sense shunt resistor & amplifier scaling calculator.")
    p_sh.add_argument("--current-max-a", type=float, required=True)
    p_sh.add_argument("--shunt-mohm", type=float, required=True)
    p_sh.add_argument("--amp-gain", type=float, default=20.0)
    p_sh.add_argument("--adc-max-v", type=float, default=3.3)
    p_sh.add_argument("--json", action="store_true")

    args = parser.parse_args()
    try:
        _ensure_finite_args(args)
        if args.cmd == "trace":
            res = calc_trace(
                args.current_a, args.temp_rise_c, args.copper_oz, args.layer, args.length_mm,
                via_amp_a=args.via_amp_a, v_max=args.v_max,
            )
        elif args.cmd == "i2c":
            res = calc_i2c(
                args.vdd, args.bus_cap_pf, args.mode, args.vol_max, args.iol_ma,
                existing_pullups_ohm=args.existing_pullups_ohm,
            )
        elif args.cmd == "divider":
            res = calc_divider(
                args.r_top_ohm, args.r_bot_ohm, args.cells_s, args.v_max, args.lihv, args.adc_max_v,
                adc_bits=args.adc_bits,
            )
        else:
            res = calc_shunt(args.current_max_a, args.shunt_mohm, args.amp_gain, args.adc_max_v)
        res = _normalize_zero(res)
        _ensure_finite_json(res, "result")
        if args.json:
            print(json.dumps(res, indent=2, allow_nan=False))
        else:
            print(format_pcb_report(args.cmd, res))
    except (
        ValueError,
        OverflowError,
        ZeroDivisionError,
        AttributeError,
        IndexError,
        KeyError,
        TypeError,
        OSError,
        UnicodeDecodeError,
        RecursionError,
    ) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
