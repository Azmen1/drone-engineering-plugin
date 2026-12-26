#!/usr/bin/env python3
"""Pure-stdlib read-only KiCad 6/7/8/9 S-expression auditor (Phase 7 — Module E).

Parses .kicad_pcb and .kicad_sch files using an iterative, fail-closed S-expression
parser with zero external dependencies, reusing calc_trace() and calc_i2c() from
pcb_trace_calc.py in read-only mode.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from pcb_trace_calc import calc_i2c, calc_trace  # noqa: E402

SCHEMA_VERSION = "1.0"
PHASE_SCOPE = "7_kicad_sexpr_audit"
MIN_KICAD_VERSION = 20210000
MAX_NODES_DEFAULT = 2_000_000
MAX_DEPTH_DEFAULT = 128
MAX_FILE_MB_DEFAULT = 25.0
OZ_PER_MM = 1.0 / 0.035  # 1 oz copper ~= 35 um = 0.035 mm

CATEGORY_ORDER = (
    "power_traces_vias",
    "hv_clearance_mounting",
    "i2c_pullups",
    "mcu_decoupling_an4488",
    "rf_gnss_esd_impedance",
    "can_connectors_buses",
)

I2C_MODE_SPECS: dict[str, tuple[float, float]] = {
    "standard": (1000e-9, 3.0),
    "fast": (300e-9, 3.0),
    "fast_plus": (120e-9, 20.0),
}

THRESHOLD_SPECS: dict[str, dict[str, Any]] = {
    "vbat_current_a": {
        "default": 30.0,
        "unit": "A",
        "formula": "IPC-2221 / IPC-2152 trace width and via count target current",
        "provenance": "initial_estimate",
        "source": "Default multicopter power rail estimate; override per airframe/net",
        "override_key": "vbat_current_a",
    },
    "vbat_max_v": {
        "default": 25.5,
        "unit": "V",
        "formula": "6S LiPo max (6 * 4.25 V = 25.5 V) for IPC-2221B Table 6-1 clearance",
        "provenance": "initial_estimate",
        "source": "Default 6S LiPo ceiling; override for 4S-12S/LiHV packs",
        "override_key": "vbat_max_v",
    },
    "temp_rise_c": {
        "default": 10.0,
        "unit": "C",
        "formula": "Allowable trace temperature rise dT in IPC-2221 empirical equation",
        "provenance": "initial_estimate",
        "source": "Conservative FR-4 delta-T baseline matching pcb_trace_calc.py",
        "override_key": "temp_rise_c",
    },
    "via_amp_a": {
        "default": 1.2,
        "unit": "A",
        "formula": "min_stitching_vias = max(1, ceil(current_a / via_amp_a))",
        "provenance": "initial_estimate",
        "source": "Consistent with pcb_trace_calc.py default per-via current",
        "override_key": "via_amp_a",
    },
    "min_power_via_drill_mm": {
        "default": 0.30,
        "unit": "mm",
        "formula": "via.drill_mm < min_power_via_drill_mm -> CAUTION",
        "provenance": "initial_estimate",
        "source": "Common PCB fab guideline for high-current stitching vias",
        "override_key": "min_power_via_drill_mm",
    },
    "min_annular_ring_mm": {
        "default": 0.125,
        "unit": "mm",
        "formula": "(via.size_mm - via.drill_mm) / 2 < min_annular_ring_mm -> CAUTION",
        "provenance": "initial_estimate",
        "source": "Common IPC Class 2/standard fab annular ring guideline",
        "override_key": "min_annular_ring_mm",
    },
    "carbon_mounting_fail_mm": {
        "default": 1.5,
        "unit": "mm",
        "formula": "edge_dist(MountingHole, HV) < max(carbon_mounting_fail_mm, c_uncoated) -> FAIL",
        "provenance": "initial_estimate",
        "source": "CFRP conductive frame edge/screw insulation margin",
        "override_key": "carbon_mounting_fail_mm",
    },
    "carbon_mounting_caution_mm": {
        "default": 3.0,
        "unit": "mm",
        "formula": "edge_dist(MountingHole, HV) < carbon_mounting_caution_mm -> CAUTION",
        "provenance": "initial_estimate",
        "source": "M2/M3 screw head / standoff radial clearance estimate",
        "override_key": "carbon_mounting_caution_mm",
    },
    "hv_tight_margin_factor": {
        "default": 1.25,
        "unit": "ratio",
        "formula": "For V > 30 V: c_req <= d < hv_tight_margin_factor * c_req -> CAUTION",
        "provenance": "initial_estimate",
        "source": "25% clearance margin guard above IPC-2221B Table 6-1 minimum",
        "override_key": None,
    },
    "i2c_vdd_v": {
        "default": 3.3,
        "unit": "V",
        "formula": "Rp(min) = (Vdd - Vol_max) / Iol",
        "provenance": "verified_reference",
        "source": "TI-SLVA689A & DS-009/DS-010 3.3 V I2C bus domain",
        "override_key": "i2c_vdd_v",
    },
    "i2c_bus_cap_pf": {
        "default": 200.0,
        "unit": "pF",
        "formula": "Rp(max) = tr / (0.8473 * C_bus)",
        "provenance": "verified_reference",
        "source": "TI-SLVA689A Fast-mode worked example (200 pF -> Rp_max = 1770.33 ohm)",
        "override_key": "i2c_bus_cap_pf",
    },
    "i2c_vol_max_v": {
        "default": 0.4,
        "unit": "V",
        "formula": "Rp(min) = (Vdd - Vol_max) / Iol",
        "provenance": "verified_reference",
        "source": "TI-SLVA689A / I2C spec Vol(max) = 0.4 V at 3 mA (Vdd > 2 V)",
        "override_key": "i2c_vol_max_v",
    },
    "i2c_iol_ma": {
        "default": 3.0,
        "unit": "mA",
        "formula": "Rp(min) = (Vdd - Vol_max) / Iol",
        "provenance": "verified_reference",
        "source": "TI-SLVA689A / NXP UM10204 (3 mA Standard/Fast; 20 mA Fast-mode Plus)",
        "override_key": "i2c_iol_ma",
    },
    "autopilot_i2c_pullup_ohm": {
        "default": 1500.0,
        "unit": "ohm",
        "formula": "Added in parallel when --bus-standard ds009|ds010 or --include-autopilot-i2c-pullup",
        "provenance": "verified_reference",
        "source": "DS-009 Pixhawk Connector Standard & DS-010 PAB (1.5 kOhm on autopilot)",
        "override_key": "autopilot_i2c_pullup_ohm",
    },
    "i2c_asymmetry_pct": {
        "default": 20.0,
        "unit": "%",
        "formula": "|Req_SCL - Req_SDA| / max(Req_SCL, Req_SDA) * 100 > i2c_asymmetry_pct -> CAUTION",
        "provenance": "initial_estimate",
        "source": "Heuristic balance check between SCL and SDA pull-up strength",
        "override_key": None,
    },
    "strict_vdda_ferrite": {
        "default": True,
        "unit": "bool",
        "formula": "Require series ferrite bead/inductor (FB*/L*) between VDD and VDDA",
        "provenance": "initial_estimate",
        "source": "STM32-AN4488 Rev 7 recommends ferrite bead as optional filter; enforced as CAUTION",
        "override_key": "strict_vdda_ferrite",
    },
    "rf_switching_fail_mm": {
        "default": 3.0,
        "unit": "mm",
        "formula": "edge_dist(RF, switching/power net) < rf_switching_fail_mm -> FAIL",
        "provenance": "initial_estimate",
        "source": "GNSS/RF isolation heuristic guided by UBX-18010802 §8.9",
        "override_key": "rf_switching_fail_mm",
    },
    "rf_switching_caution_mm": {
        "default": 5.0,
        "unit": "mm",
        "formula": "edge_dist(RF, switching/power net) < rf_switching_caution_mm -> CAUTION",
        "provenance": "initial_estimate",
        "source": "Conservative GNSS/RF spacing margin from high di/dt buck nodes",
        "override_key": "rf_switching_caution_mm",
    },
    "impedance_tol_pct": {
        "default": 15.0,
        "unit": "%",
        "formula": "|Z_calc - Z_target| / Z_target * 100 > impedance_tol_pct -> CAUTION (targets: 50/90/100 ohm)",
        "provenance": "initial_estimate",
        "source": "First-order IPC-2141 tolerance around DS-010 50/90/100 ohm targets",
        "override_key": "impedance_tol_pct",
    },
    "usb_skew_max_mm": {
        "default": 1.0,
        "unit": "mm",
        "formula": "|L(USB_DP) - L(USB_DM)| > usb_skew_max_mm -> CAUTION",
        "provenance": "initial_estimate",
        "source": "Practical USB 2.0 FS/HS intra-pair length match heuristic",
        "override_key": "usb_skew_max_mm",
    },
    "eth_skew_max_mm": {
        "default": 0.5,
        "unit": "mm",
        "formula": "|L(ETH_P) - L(ETH_N)| > eth_skew_max_mm -> CAUTION",
        "provenance": "initial_estimate",
        "source": "Practical 100BASE-TX intra-pair length match heuristic",
        "override_key": "eth_skew_max_mm",
    },
    "can_skew_max_mm": {
        "default": 5.0,
        "unit": "mm",
        "formula": "|L(CAN_H) - L(CAN_L)| > can_skew_max_mm -> CAUTION",
        "provenance": "initial_estimate",
        "source": "Practical DroneCAN / CAN FD intra-pair length match heuristic",
        "override_key": "can_skew_max_mm",
    },
}

CONFIG_ALLOWED_KEYS = frozenset({
    "schema_version",
    "mcu",
    "bus_standard",
    "copper_oz",
    "coated",
    "carbon_frame",
    "power_nets",
    "thresholds",
})

VALID_MCU_VALUES = ("auto", "stm32f4", "stm32h7", "imxrt", "generic")
VALID_BUS_STANDARDS = ("auto", "ds009", "ds010", "ds012", "ds020", "generic")

POWER_NET_RE = re.compile(
    r"^(?:\+?(?:VBATT?|V_BATT?|BATT?\+?|BAT_MAIN|BATT_MAIN|V_?PACK|PACK\+?|PWR_IN|VIN|VSYS|VCC_BAT|ESC_PWR))(?:$|[_/\-\d+].*)",
    re.IGNORECASE,
)
POWER_NET_EXCLUDE_RE = re.compile(
    r"(?:^|[_\-])(?:SENSE|SNS|ADC|DIV|MON|MEAS|FB|VSENSE|ISENSE|CS|IMON|VMON|"
    r"DET|DETECT|PG|PGOOD|EN|ENABLE|SHDN|FAULT|ALERT|STAT|FLAG|TEMP|NTC|ID|"
    r"SCL|SDA|TX|RX|CLK|3V3|3\.3V|1V8|1\.8V|2V5|5V0?|LDO)(?:$|[_\-\d])",
    re.IGNORECASE,
)
NOISY_NET_RE = re.compile(
    r"^(?:(?:[A-Z0-9]+_)?(?:BUCK_SW|DCDC_SW|SW_NODE|SW_OUT|SW_BUCK|SW_LX)\d*|"
    r"LX\d*|PHASE(?:[_\-]?(?:[A-C0-9]+))?|PH[_\-]?[A-C0-9]+|"
    r"ESC_[A-Z0-9_]+|PWM_MOT[A-Z0-9_]*|MOT_PWR[A-Z0-9_]*)$",
    re.IGNORECASE,
)
RF_NET_RE = re.compile(
    r"(?:^|[_/\-\.])(?:RF_IN|GNSS_RF|GPS_ANT|ANT_RF|RF_ANT|RF_50R|RF_OUT|GNSS_ANT|LNA_IN)(?:$|[_/\-\.\d])",
    re.IGNORECASE,
)
USB_PAIR_RE = re.compile(
    r"^(.*?USB(?:\d+|_(?:OTG\d*|FS|HS|SS\d*|HOST\d*|DEV\d*|PORT\d*|PHY\d*|HUB\d*|DATA|TX\d*|RX\d*|D))*?)"
    r"(?:_?(DP|D\+|DM|D-|DN)|[_\-](P|N|\+|-))$",
    re.IGNORECASE,
)
ETH_PAIR_RE = re.compile(
    r"^(.*?ETH\d*)(?:[_\-]?(TXD?|RXD?|TD|RD|MDI\d*)[_\-]?|[_\-]|(?=[+\-]))(P|N|\+|-)$",
    re.IGNORECASE,
)
MCU_SYMBOL_RE = re.compile(
    r"(?:STM32|MIMXRT|IMXRT|RP2040|RP2350|ESP32|NRF5[234]|ATSAM|SAMD\d|"
    r"LPC\d{4}|MK\d{2}|TMS320|MSP430|ATMEGA|ATTINY|PIC\d{2}|GD32|CH32|\bMCU\b)",
    re.IGNORECASE,
)
NON_MCU_IC_RE = re.compile(
    r"(?:ICM\d|MPU\d|BMI\d|MS56|BMP\d|DPS\d|LDO|BUCK|TPS\d|AMS1117|MIC5|INA\d|"
    r"ADXL|IST83|QMC\d|HMC\d|TJA10|SN65|MCP25)",
    re.IGNORECASE,
)
SUBSYMBOL_UNIT_RE = re.compile(r"^.+_(\d+)_(\d+)$")
MOUNT_PIN_NUM_RE = re.compile(r"^(?:MP|MH|SH|S|MTG|MOUNT|SHIELD)\d*$", re.IGNORECASE)
MOUNT_PIN_NAME_RE = re.compile(
    r"^(?:MOUNT(?:ING)?[_\-\s]?PIN\d*|MOUNTPIN\d*|SHIELD\d*|CHASSIS\d*|"
    r"MECH(?:ANICAL)?\d*|PEGS?\d*|MP\d*|MH\d*|SH\d*)$",
    re.IGNORECASE,
)
CAN_NET_RE = re.compile(r"^(.*?)CAN(\d*)_?(H|L|HIGH|LOW|P|N)$", re.IGNORECASE)
I2C_NET_RE = re.compile(r"^(.*?)I2C(\d*)_?(SCL|SDA)(\d*)(?:_(?:3V3|5V|1V8|INT|EXT))?$", re.IGNORECASE)
I2C_PLAIN_RE = re.compile(r"^(?:.*/)?(SCL|SDA)(\d*)$", re.IGNORECASE)
MOUNTING_HOLE_RE = re.compile(r"(?:MountingHole|MTG|M[2-5]_?HOLE|\bHOLE\b)", re.IGNORECASE)
LOW_CAP_ESD_RE = re.compile(
    r"(?:PESD0402-140|PESD0402|TPD1E05|TPD1E04|LESD\w*|ESD.*RF|TVS.*RF|RCLAMP0501|PESD5V0U1)",
    re.IGNORECASE,
)
HIGH_CAP_TVS_RE = re.compile(
    r"(?:SMBJ|SMAJ|SMCJ|PESD2CAN|NUP2105|P6KE|1\.5KE|SMLJ|TPD2E001|TVS_CAN)",
    re.IGNORECASE,
)
UBLOX_SYMBOL_RE = re.compile(r"(?:ZED-F9P|ZED-F9|NEO-M9|NEO-M8|MAX-M10|UBLOX|u-?blox)", re.IGNORECASE)
JST_GH_RE = re.compile(
    r"(?:JST[_\-\s]?GH|BM(?:04|06|10)B-GHS|SM(?:04|06|10)B-GHS|GHS-TB)",
    re.IGNORECASE,
)
GND_NET_RE = re.compile(r"^(?:[/+]?)(?:GND|AGND|DGND|PGND|VSS|VSSA|GNDD|GNDA|GND_PWR|EARTH)(?:$|[_/\-])", re.IGNORECASE)
SUPPLY_NAME_RE = re.compile(r"^(?:[/+]?)(?:[0-9]+(?:\.[0-9]+)?V[0-9]*|VDD\w*|VCC\w*|VBUS|VBATT?\w*|V_BATT?\w*|BATT?\+|BAT_MAIN\w*|BATT_MAIN\w*|V_?PACK\w*|PACK\+|VSYS|VIN)$", re.IGNORECASE)
NF_UPPER_RE = re.compile(r"(?<!\d)\bNF\b")
DNP_DNI_RE = re.compile(r"\b(?:DNP|DNI)\b", re.IGNORECASE)


class AuditError(ValueError):
    """Domain or parsing error reported cleanly with exit code 2."""


class Symbol(str):
    """Unquoted S-expression atom distinct from quoted string literals."""


# ---------------------------------------------------------------------------
# Numeric, JSON, R/C Value, and DNP Helpers
# ---------------------------------------------------------------------------


def _parse_finite_float(val: Any, label: str = "value") -> float:
    if isinstance(val, bool):
        raise AuditError(f"Invalid numeric {label}: {val!r}")
    try:
        num = float(val)
    except (TypeError, ValueError) as exc:
        raise AuditError(f"Invalid numeric {label}: {val!r}") from exc
    if not math.isfinite(num):
        raise AuditError(f"Non-finite numeric {label}: {val!r}")
    return 0.0 if num == 0.0 else num


def _parse_int(val: Any, label: str = "integer") -> int:
    if isinstance(val, bool):
        raise AuditError(f"Invalid {label}: {val!r}")
    s = str(val)
    if not re.fullmatch(r"[+-]?\d+", s):
        raise AuditError(f"Invalid {label}: {val!r}")
    return int(s)


def _sanitize_json(obj: Any) -> Any:
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise AuditError(f"Non-finite value in output JSON: {obj!r}")
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, dict):
        return {k: _sanitize_json(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_sanitize_json(v) for v in obj]
    if isinstance(obj, tuple):
        return [_sanitize_json(v) for v in obj]
    return obj


def _round_clean(val: float, digits: int = 4) -> float:
    if not math.isfinite(val):
        raise AuditError(f"Non-finite result: {val!r}")
    r = round(val, digits)
    return 0.0 if r == 0.0 else r


def _net_leaf(name: str) -> str:
    s = name.strip().rstrip("/")
    if not s:
        return ""
    return s.rsplit("/", 1)[-1] if "/" in s else s


def _is_gnd_net(name: str) -> bool:
    leaf = _net_leaf(name)
    if not leaf:
        return False
    return bool(GND_NET_RE.match(leaf))


def _supply_voltage_v(name: str, vbat_max_v: float) -> float | None:
    s = _net_leaf(name).upper()
    if not s or _is_gnd_net(s):
        return None
    # Exclude sense/ADC/monitor/divider/control signals (e.g. VBAT_SENSE, VBUS_DET)
    if re.search(r"(?:^|_)(?:SENSE|SNS|ADC|MON|DIV|FB|EN|PG|PGOOD|FAULT|ALERT|DET|MEAS)(?:$|_)", s):
        return None
    if re.match(r"^(?:\+)?(?:VBATT?|V_BATT?|BATT?\+?|BAT_MAIN\w*|BATT_MAIN\w*|V_?PACK|PACK\+?|PWR_IN|VIN|VSYS)", s):
        return vbat_max_v
    # Match explicit voltage tags before generic VDD/VCC fallbacks (e.g. VDD_5V_PERIPH -> 5.0 V)
    if re.search(r"(?:^|[_\+\-])12(?:\.0+)?V(?:$|[^0-9])", s):
        return 12.0
    if re.search(r"(?:^|[_\+\-])(?:5(?:\.0+)?V|5V0)(?:$|[^0-9])", s) or re.match(r"^VBUS\b|^USB_5V\b", s):
        return 5.0
    if re.search(r"(?:^|[_\+\-])(?:3(?:\.3+)?V|3V3)(?:$|[^0-9])", s):
        return 3.3
    if re.search(r"(?:^|[_\+\-])(?:2(?:\.5+)?V|2V5)(?:$|[^0-9])", s):
        return 2.5
    if re.search(r"(?:^|[_\+\-])(?:1(?:\.8+)?V|1V8)(?:$|[^0-9])", s):
        return 1.8
    if re.match(r"^VDD(?:_?IO|_?MCU|_?A)?\b|^VCC\b|^VDD|^VCC", s):
        return 3.3
    return None


def _is_supply_net(name: str, vbat_max_v: float = 25.5) -> bool:
    leaf = _net_leaf(name)
    return _supply_voltage_v(name, vbat_max_v) is not None or bool(SUPPLY_NAME_RE.match(leaf))


def _is_value_dnp(val: str) -> bool:
    if not val:
        return False
    if DNP_DNI_RE.search(val):
        return True
    # Strip leading numeric nanofarad value ("100 NF", "120 NF") so it is never confused with Not Fitted ("NF").
    stripped = re.sub(r"^\s*(?:\d+(?:\.\d+)?|\.\d+)\s*NF\b", "", val)
    return bool(NF_UPPER_RE.search(stripped))


_R_MULT: dict[str, float] = {
    "m": 1e-3,
    "R": 1.0,
    "r": 1.0,
    "Ω": 1.0,
    "Ω": 1.0,
    "k": 1e3,
    "K": 1e3,
    "M": 1e6,
    "Meg": 1e6,
    "MEG": 1e6,
    "G": 1e9,
}

_C_MULT: dict[str, float] = {
    "p": 1e-12,
    "P": 1e-12,
    "n": 1e-9,
    "N": 1e-9,
    "u": 1e-6,
    "U": 1e-6,
    "µ": 1e-6,
    "μ": 1e-6,
    "m": 1e-3,
}


def parse_resistance_ohm(text: str) -> float | None:
    """Parse standard & European resistance strings (case-sensitive m vs M)."""
    if not text:
        return None
    s = text.strip()
    if _is_value_dnp(s):
        return None
    # Strip trailing tolerance / power annotations by inspecting leading token(s)
    m = re.match(
        r"^(\d+)(Meg|MEG|[mRrΩΩkKMG])(\d+)(?:\s*(?:Ω|Ω|[oO]hm[sS]?))?(?=\s|$|[,;/])",
        s,
    )
    if m:
        val = float(f"{m.group(1)}.{m.group(3)}") * _R_MULT[m.group(2)]
        return (0.0 if val == 0.0 else val) if math.isfinite(val) and val >= 0.0 else None

    m = re.match(
        r"^((?:\d+(?:\.\d+)?|\.\d+))\s*(?:(Meg|MEG|[mkKMG])(?:\s*(?:[Rr]|[oO]hm[sS]?|Ω|Ω))?|([RrΩΩ]|[oO]hm[sS]?))?(?=\s|$|[,;/])",
        s,
    )
    if m:
        base = float(m.group(1))
        pref = m.group(2)
        unit = m.group(3)
        mult = _R_MULT[pref] if pref else 1.0
        # Ensure we didn't match a capacitor like "100nF", "100 nF", or "100 PF"
        rest = s[m.end():]
        if rest and re.match(r"^[fF]\b", rest):
            return None
        if pref is None and unit is None and re.match(r"^\s*[pPnNuUµμmM]?[fF]\b", s[len(m.group(1)):]):
            return None
        # Reject trailing non-unit letters attached to suffix (e.g. "100nF", "10V", "10mm")
        if rest and re.match(r"^[A-Za-zµμΩΩ]", rest):
            return None
        val = base * mult
        return (0.0 if val == 0.0 else val) if math.isfinite(val) and val >= 0.0 else None
    return None


def parse_capacitance_f(text: str) -> float | None:
    """Parse standard & European capacitance strings (case-sensitive m vs M)."""
    if not text:
        return None
    s = text.strip()
    if _is_value_dnp(s):
        return None
    # European notation: 2u2, 4u7, 100n0, 4p7 (optional trailing F)
    m = re.match(r"^(\d+)([pPnNuUµμm])(\d+)[fF]?(?=\s|$|[,;/])", s)
    if m:
        val = float(f"{m.group(1)}.{m.group(3)}") * _C_MULT[m.group(2)]
        return val if math.isfinite(val) and val > 0.0 else None

    # Standard notation: 100n, 100nF, 100 nF, .1uF, 0.1uF, 4.7µF, 10uF, 1mF
    m = re.match(r"^((?:\d+(?:\.\d+)?|\.\d+))\s*([pPnNuUµμm])([fF])?(?=\s|$|[,;/])", s)
    if m:
        prefix = m.group(2)
        has_f = bool(m.group(3))
        if prefix == "m" and not has_f:
            # Bare "10m" is ambiguous (often resistor/meter); require explicit F for mF
            return None
        val = float(m.group(1)) * _C_MULT[prefix]
        return val if math.isfinite(val) and val > 0.0 else None

    # Explicit bare Farads rarely used
    m = re.match(r"^((?:\d+(?:\.\d+)?|\.\d+))\s*[fF](?=\s|$|[,;/])", s)
    if m:
        val = float(m.group(1))
        return val if math.isfinite(val) and val > 0.0 else None
    return None


# ---------------------------------------------------------------------------
# Iterative Fail-Closed S-Expression Parser
# ---------------------------------------------------------------------------


def _read_limited_text(path_arg: str, max_file_mb: float, label: str) -> str:
    if not math.isfinite(max_file_mb) or max_file_mb <= 0.0:
        raise AuditError("--max-file-mb must be a finite number > 0")
    max_bytes = max(1, int(max_file_mb * 1024.0 * 1024.0))
    if path_arg == "-":
        chunks: list[bytes] = []
        total = 0
        while True:
            chunk = sys.stdin.buffer.read(min(65536, max_bytes + 1 - total))
            if not chunk:
                break
            chunks.append(chunk)
            total += len(chunk)
            if total > max_bytes:
                raise AuditError(f"Input {label} exceeds --max-file-mb ({max_file_mb} MB)")
        raw = b"".join(chunks)
    else:
        p = Path(path_arg)
        if not p.exists():
            raise AuditError(f"File not found: {path_arg}")
        if not p.is_file():
            raise AuditError(f"Not a regular file: {path_arg}")
        size = p.stat().st_size
        if size > max_bytes:
            raise AuditError(f"File '{path_arg}' ({size} bytes) exceeds --max-file-mb ({max_file_mb} MB)")
        with p.open("rb") as fh:
            raw = fh.read(max_bytes + 1)
        if len(raw) > max_bytes:
            raise AuditError(f"File '{path_arg}' exceeds --max-file-mb ({max_file_mb} MB)")

    if b"\x00" in raw:
        raise AuditError(f"NUL byte detected in input ({label})")
    if raw.startswith(b"\xef\xbb\xbf"):
        raw = raw[3:]
    try:
        return raw.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise AuditError(f"Invalid UTF-8 in input ({label}): {exc}") from exc


def parse_sexpr(
    text: str,
    max_depth: int = MAX_DEPTH_DEFAULT,
    max_nodes: int = MAX_NODES_DEFAULT,
) -> list[Any]:
    """Iterative S-expression parser with strict error checking and depth/node caps."""
    if not isinstance(max_depth, int) or max_depth < 2:
        raise AuditError("--max-depth must be an integer >= 2")
    n = len(text)
    i = 0
    line = 1
    col = 1
    stack: list[list[Any]] = []
    root: list[Any] | None = None
    node_count = 0

    def advance(ch: str) -> None:
        nonlocal line, col
        if ch == "\n":
            line += 1
            col = 1
        else:
            col += 1

    while i < n:
        ch = text[i]
        if ch in " \t\r\n":
            if ch == "\r" and i + 1 < n and text[i + 1] == "\n":
                i += 2
                line += 1
                col = 1
                continue
            i += 1
            advance(ch)
            continue

        if ch == "(":
            if root is not None and not stack:
                raise AuditError(f"Unexpected trailing token '(' after root expression at {line}:{col}")
            node_count += 1
            if node_count > max_nodes:
                raise AuditError(f"Maximum S-expression node count ({max_nodes}) exceeded at {line}:{col}")
            new_list: list[Any] = []
            if stack:
                if len(stack) >= max_depth:
                    raise AuditError(
                        f"Maximum S-expression nesting depth ({max_depth}) exceeded at {line}:{col}"
                    )
                stack[-1].append(new_list)
            stack.append(new_list)
            i += 1
            col += 1
            continue

        if ch == ")":
            if not stack:
                raise AuditError(f"Unmatched ')' at {line}:{col}")
            closed = stack.pop()
            if not stack:
                root = closed
            i += 1
            col += 1
            continue

        if not stack:
            raise AuditError(f"Unexpected token outside root S-expression at {line}:{col}")

        if ch == '"':
            start_line, start_col = line, col
            i += 1
            col += 1
            buf: list[str] = []
            terminated = False
            while i < n:
                c = text[i]
                if c == "\\":
                    if i + 1 >= n:
                        raise AuditError(f"Unterminated escape in string at {line}:{col}")
                    nxt = text[i + 1]
                    if nxt == "n":
                        buf.append("\n")
                    elif nxt == "r":
                        buf.append("\r")
                    elif nxt == "t":
                        buf.append("\t")
                    elif nxt == "\\":
                        buf.append("\\")
                    elif nxt == '"':
                        buf.append('"')
                    else:
                        buf.append(nxt)
                    i += 2
                    if nxt == "\n":
                        line += 1
                        col = 1
                    else:
                        col += 2
                    continue
                if c == '"':
                    i += 1
                    col += 1
                    terminated = True
                    break
                buf.append(c)
                if c == "\r" and i + 1 < n and text[i + 1] == "\n":
                    buf.pop()
                    buf.append("\n")
                    i += 2
                    line += 1
                    col = 1
                    continue
                i += 1
                advance(c)
            if not terminated:
                raise AuditError(f"Unterminated string starting at {start_line}:{start_col}")
            node_count += 1
            if node_count > max_nodes:
                raise AuditError(f"Maximum S-expression node count ({max_nodes}) exceeded at {line}:{col}")
            stack[-1].append("".join(buf))
            continue

        # Unquoted atom
        start = i
        start_col = col
        while i < n and text[i] not in " \t\r\n()\"":
            i += 1
            col += 1
        atom = text[start:i]
        if not atom:
            raise AuditError(f"Empty atom at {line}:{start_col}")
        node_count += 1
        if node_count > max_nodes:
            raise AuditError(f"Maximum S-expression node count ({max_nodes}) exceeded at {line}:{col}")
        stack[-1].append(Symbol(atom))

    if stack:
        raise AuditError(f"Unclosed '(' at EOF ({line}:{col})")
    if root is None:
        raise AuditError("Empty S-expression input")
    if not root:
        raise AuditError("Empty root S-expression '()'")
    return root


def _head(node: Any) -> str | None:
    if isinstance(node, list) and node and isinstance(node[0], Symbol):
        return str(node[0])
    return None


def _children(node: list[Any], tag: str) -> list[list[Any]]:
    return [item for item in node[1:] if _head(item) == tag]


def _first_child(node: list[Any], tag: str) -> list[Any] | None:
    for item in node[1:]:
        if _head(item) == tag:
            return item
    return None


def _atom_str(val: Any) -> str:
    return str(val) if isinstance(val, (str, Symbol)) else ""


def _parse_at(node: list[Any], default_rot: float = 0.0) -> tuple[float, float, float]:
    at = _first_child(node, "at")
    if at is None or len(at) < 3:
        return (0.0, 0.0, default_rot)
    x = _parse_finite_float(at[1], "at.x")
    y = _parse_finite_float(at[2], "at.y")
    rot = _parse_finite_float(at[3], "at.rot") if len(at) >= 4 else default_rot
    return (x, y, rot)


def _parse_xy(node: list[Any], label: str) -> tuple[float, float]:
    if len(node) < 3:
        raise AuditError(f"Malformed ({label}) coordinate node")
    return (_parse_finite_float(node[1], f"{label}.x"), _parse_finite_float(node[2], f"{label}.y"))


def _validate_kicad_root_and_version(tree: list[Any], expected_root: str) -> int:
    root_tag = _head(tree)
    if root_tag != expected_root:
        raise AuditError(f"Expected root tag '{expected_root}', got {root_tag!r}")
    ver_node = _first_child(tree, "version")
    if ver_node is None or len(ver_node) < 2:
        raise AuditError(f"Missing (version ...) header in {expected_root}")
    ver = _parse_int(ver_node[1], f"{expected_root}.version")
    if ver < MIN_KICAD_VERSION:
        raise AuditError(
            f"Unsupported legacy KiCad version {ver} (< {MIN_KICAD_VERSION}; KiCad 6+ required)"
        )
    return ver


def _detect_root_kind(tree: list[Any]) -> str:
    root_tag = _head(tree)
    if root_tag == "kicad_pcb":
        return "pcb"
    if root_tag == "kicad_sch":
        return "sch"
    raise AuditError(f"Expected root tag 'kicad_pcb' or 'kicad_sch', got {root_tag!r}")


# ---------------------------------------------------------------------------
# 2D Geometry Helpers (Exact Edge-to-Edge Distances)
# ---------------------------------------------------------------------------


def _dist_pt_pt(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


def _closest_pt_on_seg(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> tuple[float, float, float]:
    dx = bx - ax
    dy = by - ay
    denom = dx * dx + dy * dy
    if denom == 0.0:
        return (ax, ay, math.hypot(px - ax, py - ay))
    t = ((px - ax) * dx + (py - ay) * dy) / denom
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    cx = ax + t * dx
    cy = ay + t * dy
    return (cx, cy, math.hypot(px - cx, py - cy))


def _dist_seg_seg(
    ax: float, ay: float, bx: float, by: float,
    cx: float, cy: float, dx: float, dy: float,
) -> tuple[float, float, float]:
    """Return (distance, mid_x, mid_y) between closed segments AB and CD."""
    # Check proper intersection first
    def cross(ox: float, oy: float, ux: float, uy: float, vx: float, vy: float) -> float:
        return (ux - ox) * (vy - oy) - (uy - oy) * (vx - ox)

    def on_seg(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> bool:
        return (
            min(x1, x2) - 1e-12 <= px <= max(x1, x2) + 1e-12
            and min(y1, y2) - 1e-12 <= py <= max(y1, y2) + 1e-12
        )

    d1 = cross(cx, cy, dx, dy, ax, ay)
    d2 = cross(cx, cy, dx, dy, bx, by)
    d3 = cross(ax, ay, bx, by, cx, cy)
    d4 = cross(ax, ay, bx, by, dx, dy)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
        denom = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx)
        if denom != 0.0:
            t = ((cx - ax) * (dy - cy) - (cy - ay) * (dx - cx)) / denom
            ix = ax + t * (bx - ax)
            iy = ay + t * (by - ay)
            return (0.0, ix, iy)
    if d1 == 0.0 and on_seg(ax, ay, cx, cy, dx, dy):
        return (0.0, ax, ay)
    if d2 == 0.0 and on_seg(bx, by, cx, cy, dx, dy):
        return (0.0, bx, by)
    if d3 == 0.0 and on_seg(cx, cy, ax, ay, bx, by):
        return (0.0, cx, cy)
    if d4 == 0.0 and on_seg(dx, dy, ax, ay, bx, by):
        return (0.0, dx, dy)

    candidates = []
    q1x, q1y, dist1 = _closest_pt_on_seg(ax, ay, cx, cy, dx, dy)
    candidates.append((dist1, 0.5 * (ax + q1x), 0.5 * (ay + q1y)))
    q2x, q2y, dist2 = _closest_pt_on_seg(bx, by, cx, cy, dx, dy)
    candidates.append((dist2, 0.5 * (bx + q2x), 0.5 * (by + q2y)))
    q3x, q3y, dist3 = _closest_pt_on_seg(cx, cy, ax, ay, bx, by)
    candidates.append((dist3, 0.5 * (cx + q3x), 0.5 * (cy + q3y)))
    q4x, q4y, dist4 = _closest_pt_on_seg(dx, dy, ax, ay, bx, by)
    candidates.append((dist4, 0.5 * (dx + q4x), 0.5 * (dy + q4y)))
    return min(candidates, key=lambda item: item[0])


def _obb_corners(cx: float, cy: float, w: float, h: float, rot_deg: float) -> list[tuple[float, float]]:
    # KiCad Y-down CCW rotation by rot_deg
    rad = math.radians(rot_deg)
    ca = math.cos(rad)
    sa = math.sin(rad)
    hw = 0.5 * w
    hh = 0.5 * h
    local = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
    return [(cx + lx * ca + ly * sa, cy - lx * sa + ly * ca) for lx, ly in local]


def _pt_in_obb(px: float, py: float, cx: float, cy: float, w: float, h: float, rot_deg: float) -> bool:
    rad = math.radians(rot_deg)
    ca = math.cos(rad)
    sa = math.sin(rad)
    dx = px - cx
    dy = py - cy
    # Inverse of Y-down CCW rotation
    lx = dx * ca - dy * sa
    ly = dx * sa + dy * ca
    return abs(lx) <= 0.5 * w + 1e-12 and abs(ly) <= 0.5 * h + 1e-12


def _dist_pt_obb(
    px: float, py: float, cx: float, cy: float, w: float, h: float, rot_deg: float
) -> tuple[float, float, float]:
    rad = math.radians(rot_deg)
    ca = math.cos(rad)
    sa = math.sin(rad)
    dx = px - cx
    dy = py - cy
    lx = dx * ca - dy * sa
    ly = dx * sa + dy * ca
    hw = 0.5 * w
    hh = 0.5 * h
    clx = max(-hw, min(hw, lx))
    cly = max(-hh, min(hh, ly))
    qx = cx + clx * ca + cly * sa
    qy = cy - clx * sa + cly * ca
    d = math.hypot(px - qx, py - qy)
    return (d, 0.5 * (px + qx), 0.5 * (py + qy))


def _dist_seg_obb(
    ax: float, ay: float, bx: float, by: float,
    cx: float, cy: float, w: float, h: float, rot_deg: float,
) -> tuple[float, float, float]:
    if _pt_in_obb(ax, ay, cx, cy, w, h, rot_deg):
        return (0.0, ax, ay)
    if _pt_in_obb(bx, by, cx, cy, w, h, rot_deg):
        return (0.0, bx, by)
    corners = _obb_corners(cx, cy, w, h, rot_deg)
    best = (float("inf"), cx, cy)
    for idx in range(4):
        p1 = corners[idx]
        p2 = corners[(idx + 1) % 4]
        cand = _dist_seg_seg(ax, ay, bx, by, p1[0], p1[1], p2[0], p2[1])
        if cand[0] < best[0]:
            best = cand
    return best


def _dist_obb_obb(
    c1x: float, c1y: float, w1: float, h1: float, r1: float,
    c2x: float, c2y: float, w2: float, h2: float, r2: float,
) -> tuple[float, float, float]:
    c1 = _obb_corners(c1x, c1y, w1, h1, r1)
    c2 = _obb_corners(c2x, c2y, w2, h2, r2)
    for px, py in c1:
        if _pt_in_obb(px, py, c2x, c2y, w2, h2, r2):
            return (0.0, px, py)
    for px, py in c2:
        if _pt_in_obb(px, py, c1x, c1y, w1, h1, r1):
            return (0.0, px, py)
    best = (float("inf"), 0.5 * (c1x + c2x), 0.5 * (c1y + c2y))
    for i in range(4):
        a1, a2 = c1[i], c1[(i + 1) % 4]
        for j in range(4):
            b1, b2 = c2[j], c2[(j + 1) % 4]
            cand = _dist_seg_seg(a1[0], a1[1], a2[0], a2[1], b1[0], b1[1], b2[0], b2[1])
            if cand[0] < best[0]:
                best = cand
    return best


def _discretize_arc(
    sx: float, sy: float, mx: float, my: float, ex: float, ey: float, n_seg: int = 12
) -> list[tuple[float, float, float, float]]:
    """Convert KiCad 3-point arc (start, mid, end) into deterministic chord segments."""
    ax, ay = sx, sy
    bx, by = mx, my
    cx, cy = ex, ey
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return [(sx, sy, ex, ey)]
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    if not math.isfinite(r) or r <= 0.0:
        return [(sx, sy, ex, ey)]

    def ang(px: float, py: float) -> float:
        return math.atan2(py - uy, px - ux)

    a_start = ang(sx, sy)
    a_mid = ang(mx, my)
    a_end = ang(ex, ey)

    def norm_ccw(delta: float) -> float:
        while delta < 0.0:
            delta += 2.0 * math.pi
        while delta >= 2.0 * math.pi:
            delta -= 2.0 * math.pi
        return delta

    sweep_ccw = norm_ccw(a_end - a_start)
    mid_ccw = norm_ccw(a_mid - a_start)
    if mid_ccw <= sweep_ccw:
        sweep = sweep_ccw
    else:
        sweep = sweep_ccw - 2.0 * math.pi

    pts = [
        (ux + r * math.cos(a_start + sweep * k / n_seg), uy + r * math.sin(a_start + sweep * k / n_seg))
        for k in range(n_seg + 1)
    ]
    return [(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]) for k in range(n_seg)]


# ---------------------------------------------------------------------------
# PCB Data Model & Parser (.kicad_pcb)
# ---------------------------------------------------------------------------


@dataclasses.dataclass
class PcbSegment:
    net: str
    layer: str
    x1: float
    y1: float
    x2: float
    y2: float
    width: float
    is_arc: bool = False


@dataclasses.dataclass
class PcbVia:
    net: str
    x: float
    y: float
    size: float
    drill: float
    layers: list[str]


@dataclasses.dataclass
class PcbZone:
    net: str
    layers: list[str]
    has_polygon: bool
    filled_polygon_count: int
    filled_polygons: list[list[tuple[float, float]]] = dataclasses.field(default_factory=list)
    filled_polygon_layers: list[str | None] = dataclasses.field(default_factory=list)


@dataclasses.dataclass
class PcbPad:
    ref: str
    fp_value: str
    fp_lib: str
    pad_num: str
    pad_type: str
    shape: str
    net: str
    layers: list[str]
    x: float
    y: float
    size_x: float
    size_y: float
    rot_deg: float  # board-absolute pad angle (NOT frot + prot)
    drill: float
    is_dnp: bool


@dataclasses.dataclass
class PcbFootprint:
    ref: str
    value: str
    lib_id: str
    x: float
    y: float
    rot_deg: float
    is_dnp: bool
    pads: list[PcbPad]
    is_mounting_hole: bool


@dataclasses.dataclass
class PcbStackup:
    copper_thickness_mm: dict[str, float]
    dielectric_thickness_mm: float | None
    epsilon_r: float | None
    copper_layer_order: list[str] = dataclasses.field(default_factory=list)


@dataclasses.dataclass
class PcbBoard:
    version: int
    nets: dict[int, str]
    stackup: PcbStackup
    segments: list[PcbSegment]
    vias: list[PcbVia]
    zones: list[PcbZone]
    footprints: list[PcbFootprint]
    copper_layers: list[str] = dataclasses.field(default_factory=lambda: ["F.Cu", "B.Cu"])


def _canonical_copper_layers(stackup_order: list[str], extra_layers: list[str]) -> list[str]:
    """Return physical top-to-bottom copper layer order for KiCad 6/7/8/9."""
    def _sort_key(item: tuple[int, str]) -> tuple[int, int, str]:
        idx, name = item
        if name == "F.Cu":
            return (0, 0, "")
        m = re.fullmatch(r"In(\d+)\.Cu", name)
        if m:
            return (1, int(m.group(1)), "")
        if name == "B.Cu":
            return (3, 0, "")
        return (2, idx, name)

    seen_stack: list[str] = []
    for lyr in stackup_order:
        if _is_copper_layer(lyr) and lyr not in seen_stack:
            seen_stack.append(lyr)

    all_extra: list[str] = []
    for lyr in extra_layers:
        if _is_copper_layer(lyr) and lyr not in seen_stack and lyr not in all_extra:
            all_extra.append(lyr)

    if "F.Cu" in seen_stack and "B.Cu" in seen_stack:
        out = list(seen_stack)
        if all_extra:
            out.extend(x for _, x in sorted(enumerate(all_extra), key=_sort_key))
        return out

    merged = list(seen_stack) + all_extra
    if not merged:
        return ["F.Cu", "B.Cu"]
    return [x for _, x in sorted(enumerate(merged), key=_sort_key)]


def _expand_via_layers(raw_layers: list[str], copper_layers: list[str]) -> list[str]:
    """Expand wildcard, 'F&B.Cu', or (start_layer, end_layer) span to all traversed copper layers."""
    if any(lyr == "*.Cu" or "*" in lyr for lyr in raw_layers):
        return list(copper_layers)
    expanded_raw: list[str] = []
    for lyr in raw_layers:
        if lyr in ("F&B.Cu", "B&F.Cu"):
            expanded_raw.extend(c for c in ("F.Cu", "B.Cu") if c in copper_layers or not copper_layers)
        else:
            expanded_raw.append(lyr)
    cu = [lyr for lyr in expanded_raw if _is_copper_layer(lyr)]
    if len(cu) == 2 and cu[0] in copper_layers and cu[1] in copper_layers:
        i0 = copper_layers.index(cu[0])
        i1 = copper_layers.index(cu[1])
        return copper_layers[min(i0, i1) : max(i0, i1) + 1]
    order_idx = {lyr: i for i, lyr in enumerate(copper_layers)}
    dedup: list[str] = []
    for lyr in cu:
        if lyr not in dedup:
            dedup.append(lyr)
    dedup.sort(key=lambda lyr: (order_idx.get(lyr, len(order_idx)), lyr))
    return dedup


def _pad_effective_copper_layers(pad: PcbPad, copper_layers: list[str]) -> list[str]:
    """Expand through-hole pad barrels across internal layers even if declared (F.Cu B.Cu)."""
    exp = _extract_copper_layers_from_wildcard(pad.layers, copper_layers)
    if pad.pad_type == "thru_hole" and len(exp) >= 2:
        return _expand_via_layers(exp, copper_layers)
    return [lyr for lyr in exp if _is_copper_layer(lyr)]


def _extract_copper_layers_from_wildcard(layers: list[str], copper_names: list[str]) -> list[str]:
    out: list[str] = []
    for lyr in layers:
        if lyr == "*.Cu":
            for c in copper_names:
                if c not in out:
                    out.append(c)
        elif lyr in ("F&B.Cu", "B&F.Cu"):
            targets = [c for c in ("F.Cu", "B.Cu") if c in copper_names] or ["F.Cu", "B.Cu"]
            for c in targets:
                if c not in out:
                    out.append(c)
        elif lyr.endswith(".Cu") and "*" not in lyr and "&" not in lyr:
            if lyr not in out:
                out.append(lyr)
    return out


def _is_copper_layer(layer: str) -> bool:
    return layer.endswith(".Cu") and "*" not in layer and "&" not in layer


def _layer_kind(layer: str) -> str:
    return "external" if layer in ("F.Cu", "B.Cu") else "internal"


def _parse_stackup(tree: list[Any]) -> PcbStackup:
    copper_mm: dict[str, float] = {}
    copper_order: list[str] = []
    diel_mm: float | None = None
    eps_r: float | None = None
    setup = _first_child(tree, "setup")
    if setup is None:
        return PcbStackup(copper_mm, diel_mm, eps_r, copper_order)
    stackup = _first_child(setup, "stackup")
    if stackup is None:
        return PcbStackup(copper_mm, diel_mm, eps_r, copper_order)

    for ln in _children(stackup, "layer"):
        if len(ln) < 2:
            continue
        lname = _atom_str(ln[1])
        tn = _first_child(ln, "type")
        ltype = _atom_str(tn[1]).lower() if tn and len(tn) >= 2 else ""
        thn = _first_child(ln, "thickness")
        thick = _parse_finite_float(thn[1], f"stackup.{lname}.thickness") if thn and len(thn) >= 2 else None
        ern = _first_child(ln, "epsilon_r")
        er = _parse_finite_float(ern[1], f"stackup.{lname}.epsilon_r") if ern and len(ern) >= 2 else None

        if _is_copper_layer(lname):
            if lname not in copper_order:
                copper_order.append(lname)
            total_t = thick if (thick is not None and thick > 0.0) else 0.0
            for sub in _children(ln, "addsublayer"):
                sthn = _first_child(sub, "thickness")
                if sthn and len(sthn) >= 2:
                    st = _parse_finite_float(sthn[1], f"stackup.{lname}.addsublayer.thickness")
                    if st > 0.0:
                        total_t += st
            if total_t > 0.0:
                copper_mm[lname] = total_t
        elif ("core" in ltype or "prepreg" in ltype or "dielectric" in ltype or lname.lower().startswith("dielectric")):
            plies: list[tuple[float, float | None]] = []
            if thick is not None and thick > 0.0:
                plies.append((thick, er if (er is not None and er > 0.0) else None))
            for sub in _children(ln, "addsublayer"):
                sthn = _first_child(sub, "thickness")
                sern = _first_child(sub, "epsilon_r")
                st = _parse_finite_float(sthn[1], f"stackup.{lname}.addsublayer.thickness") if sthn and len(sthn) >= 2 else None
                ser = _parse_finite_float(sern[1], f"stackup.{lname}.addsublayer.epsilon_r") if sern and len(sern) >= 2 else None
                if st is not None and st > 0.0:
                    eff_ply_er = ser if (ser is not None and ser > 0.0) else (er if (er is not None and er > 0.0) else None)
                    plies.append((st, eff_ply_er))
            if plies:
                h_total = sum(h for h, _ in plies)
                if diel_mm is None and h_total > 0.0:
                    diel_mm = h_total
                if eps_r is None:
                    if all(pe is not None and pe > 0.0 for _, pe in plies):
                        inv_sum = sum(h / float(pe) for h, pe in plies)
                        if inv_sum > 0.0:
                            eps_r = h_total / inv_sum
                    elif er is not None and er > 0.0:
                        eps_r = er
            elif eps_r is None and er is not None and er > 0.0:
                eps_r = er
    return PcbStackup(copper_mm, diel_mm, eps_r, copper_order)


def _extract_fp_prop(fp_node: list[Any], prop_name: str, legacy_kind: str) -> str:
    for pn in _children(fp_node, "property"):
        if len(pn) >= 3 and _atom_str(pn[1]).lower() == prop_name.lower():
            return _atom_str(pn[2])
    for ft in _children(fp_node, "fp_text"):
        if len(ft) >= 3 and _atom_str(ft[1]).lower() == legacy_kind.lower():
            return _atom_str(ft[2])
    return ""


def _parse_drill_node(node: list[Any], label: str) -> float:
    dn = _first_child(node, "drill")
    if dn is None or len(dn) < 2:
        return 0.0
    vals: list[float] = []
    for item in dn[1:]:
        if isinstance(item, list):
            continue
        tok = _atom_str(item).lower()
        if tok == "oval":
            continue
        if tok == "offset":
            break
        v = _parse_finite_float(item, label)
        if v < 0.0:
            raise AuditError(f"Negative {label}: {v}")
        vals.append(v)
    return max(vals) if vals else 0.0


def parse_pcb(tree: list[Any]) -> PcbBoard:
    version = _validate_kicad_root_and_version(tree, "kicad_pcb")
    nets: dict[int, str] = {}
    for nn in _children(tree, "net"):
        if len(nn) >= 3:
            nid = _parse_int(nn[1], "net.id")
            nets[nid] = _atom_str(nn[2])

    discovered_cu: list[str] = []
    layers_node = _first_child(tree, "layers")
    if layers_node is not None:
        for entry in layers_node[1:]:
            if isinstance(entry, list) and len(entry) >= 2:
                lname = _atom_str(entry[1])
                if _is_copper_layer(lname):
                    discovered_cu.append(lname)

    stackup = _parse_stackup(tree)

    def resolve_net(node: list[Any]) -> str:
        nn = _first_child(node, "net")
        if nn is None or len(nn) < 2:
            return ""
        if len(nn) >= 3:
            return _atom_str(nn[2])
        raw = nn[1]
        if isinstance(raw, Symbol) and re.fullmatch(r"\d+", str(raw)):
            return nets.get(int(str(raw)), "")
        return _atom_str(raw)

    segments: list[PcbSegment] = []
    for sn in _children(tree, "segment"):
        stn = _first_child(sn, "start")
        enn = _first_child(sn, "end")
        wn = _first_child(sn, "width")
        ln = _first_child(sn, "layer")
        if stn is None or enn is None or wn is None or ln is None:
            raise AuditError("Malformed PCB (segment) missing start/end/width/layer")
        if len(wn) < 2 or len(ln) < 2:
            raise AuditError("Malformed PCB (segment) empty width or layer")
        sx, sy = _parse_xy(stn, "segment.start")
        ex, ey = _parse_xy(enn, "segment.end")
        width = _parse_finite_float(wn[1], "segment.width")
        if width < 0.0:
            raise AuditError(f"Negative segment width: {width}")
        seg_layer = _atom_str(ln[1])
        if _is_copper_layer(seg_layer):
            discovered_cu.append(seg_layer)
        segments.append(PcbSegment(resolve_net(sn), seg_layer, sx, sy, ex, ey, width, False))

    for an in _children(tree, "arc"):
        stn = _first_child(an, "start")
        mdn = _first_child(an, "mid")
        enn = _first_child(an, "end")
        wn = _first_child(an, "width")
        ln = _first_child(an, "layer")
        if stn is None or mdn is None or enn is None or wn is None or ln is None:
            raise AuditError("Malformed PCB (arc) missing start/mid/end/width/layer")
        if len(wn) < 2 or len(ln) < 2:
            raise AuditError("Malformed PCB (arc) empty width or layer")
        sx, sy = _parse_xy(stn, "arc.start")
        mx, my = _parse_xy(mdn, "arc.mid")
        ex, ey = _parse_xy(enn, "arc.end")
        width = _parse_finite_float(wn[1], "arc.width")
        if width < 0.0:
            raise AuditError(f"Negative arc width: {width}")
        net_name = resolve_net(an)
        layer_name = _atom_str(ln[1])
        if _is_copper_layer(layer_name):
            discovered_cu.append(layer_name)
        for x1, y1, x2, y2 in _discretize_arc(sx, sy, mx, my, ex, ey):
            segments.append(PcbSegment(net_name, layer_name, x1, y1, x2, y2, width, True))

    vias: list[PcbVia] = []
    for vn in _children(tree, "via"):
        vx, vy, _ = _parse_at(vn)
        szn = _first_child(vn, "size")
        lysn = _first_child(vn, "layers")
        size = _parse_finite_float(szn[1], "via.size") if szn and len(szn) >= 2 else 0.0
        drill = _parse_drill_node(vn, "via.drill")
        if size < 0.0:
            raise AuditError("Negative via size")
        vlayers = [_atom_str(x) for x in lysn[1:]] if lysn else ["F.Cu", "B.Cu"]
        for vl in vlayers:
            if _is_copper_layer(vl):
                discovered_cu.append(vl)
        vias.append(PcbVia(resolve_net(vn), vx, vy, size, drill, vlayers))

    raw_zones: list[tuple[str, list[str], bool, int, list[list[tuple[float, float]]], list[str | None]]] = []
    for zn in _children(tree, "zone"):
        znet = resolve_net(zn)
        if not znet:
            znn = _first_child(zn, "net_name")
            if znn and len(znn) >= 2:
                znet = _atom_str(znn[1])
        lysn = _first_child(zn, "layers")
        lyn = _first_child(zn, "layer")
        if lysn:
            zlayers = [_atom_str(x) for x in lysn[1:]]
        elif lyn and len(lyn) >= 2:
            zlayers = [_atom_str(lyn[1])]
        else:
            zlayers = []
        for zl in zlayers:
            if _is_copper_layer(zl):
                discovered_cu.append(zl)
        has_poly = _first_child(zn, "polygon") is not None
        fp_nodes = _children(zn, "filled_polygon")
        filled_cnt = len(fp_nodes)
        filled_polys: list[list[tuple[float, float]]] = []
        filled_poly_layers: list[str | None] = []
        for fpn in fp_nodes:
            pts_node = _first_child(fpn, "pts")
            if pts_node is None:
                continue
            pts_xy = [_parse_xy(p, "filled_polygon.xy") for p in _children(pts_node, "xy")]
            if len(pts_xy) >= 3:
                fp_lyn = _first_child(fpn, "layer")
                fp_lyr = _atom_str(fp_lyn[1]) if fp_lyn and len(fp_lyn) >= 2 else None
                if fp_lyr and _is_copper_layer(fp_lyr):
                    discovered_cu.append(fp_lyr)
                filled_polys.append(pts_xy)
                filled_poly_layers.append(fp_lyr)
        raw_zones.append((znet, zlayers, has_poly, filled_cnt, filled_polys, filled_poly_layers))

    # Collect raw pad layer names before finalizing canonical copper stackup order
    for fn in _children(tree, "footprint"):
        for pn in _children(fn, "pad"):
            lysn = _first_child(pn, "layers")
            if lysn:
                for x in lysn[1:]:
                    lx = _atom_str(x)
                    if _is_copper_layer(lx):
                        discovered_cu.append(lx)

    copper_names = _canonical_copper_layers(stackup.copper_layer_order, discovered_cu)

    zones: list[PcbZone] = [
        PcbZone(
            znet,
            _extract_copper_layers_from_wildcard(zlayers, copper_names),
            has_poly,
            filled_cnt,
            filled_polys,
            filled_poly_layers,
        )
        for znet, zlayers, has_poly, filled_cnt, filled_polys, filled_poly_layers in raw_zones
    ]

    footprints: list[PcbFootprint] = []
    for fn in _children(tree, "footprint"):
        lib_id = _atom_str(fn[1]) if len(fn) >= 2 else ""
        fx, fy, frot = _parse_at(fn)
        ref = _extract_fp_prop(fn, "Reference", "reference")
        val = _extract_fp_prop(fn, "Value", "value")
        attr_node = _first_child(fn, "attr")
        attr_tokens = {_atom_str(t).lower() for t in attr_node[1:]} if attr_node else set()
        fp_dnp = ("dnp" in attr_tokens) or _is_value_dnp(val)

        f_rad = math.radians(frot)
        ca = math.cos(f_rad)
        sa = math.sin(f_rad)

        pads: list[PcbPad] = []
        has_large_mech_hole = False
        for pn in _children(fn, "pad"):
            pnum = _atom_str(pn[1]) if len(pn) >= 2 else ""
            ptype = _atom_str(pn[2]) if len(pn) >= 3 else ""
            pshape = _atom_str(pn[3]) if len(pn) >= 4 else "circle"
            # KiCad .kicad_pcb pad (at px py prot):
            # - (px, py) is footprint-local -> rotate by frot (Y-down CCW) and translate by (fx, fy)
            # - prot is ALREADY board-absolute! Do NOT add frot + prot.
            px, py, prot = _parse_at(pn, default_rot=0.0)
            gx = fx + px * ca + py * sa
            gy = fy - px * sa + py * ca
            szn = _first_child(pn, "size")
            if szn is not None and len(szn) >= 3:
                sx = _parse_finite_float(szn[1], "pad.size.x")
                sy = _parse_finite_float(szn[2], "pad.size.y")
            else:
                sx, sy = 0.0, 0.0
            if sx < 0.0 or sy < 0.0:
                raise AuditError("Negative pad size")
            drill = _parse_drill_node(pn, "pad.drill")
            lysn = _first_child(pn, "layers")
            players = _extract_copper_layers_from_wildcard(
                [_atom_str(x) for x in lysn[1:]] if lysn else [], copper_names
            )
            if ptype == "np_thru_hole" and drill >= 2.0:
                has_large_mech_hole = True
            elif ptype == "thru_hole" and drill >= 2.0 and MOUNTING_HOLE_RE.search(f"{lib_id} {ref} {val}"):
                has_large_mech_hole = True
            pads.append(
                PcbPad(
                    ref=ref,
                    fp_value=val,
                    fp_lib=lib_id,
                    pad_num=pnum,
                    pad_type=ptype,
                    shape=pshape,
                    net=resolve_net(pn),
                    layers=players,
                    x=gx,
                    y=gy,
                    size_x=sx,
                    size_y=sy,
                    rot_deg=prot,
                    drill=drill,
                    is_dnp=fp_dnp,
                )
            )

        is_mh = bool(MOUNTING_HOLE_RE.search(f"{lib_id} {ref} {val}")) or has_large_mech_hole
        footprints.append(PcbFootprint(ref, val, lib_id, fx, fy, frot, fp_dnp, pads, is_mh))

    return PcbBoard(version, nets, stackup, segments, vias, zones, footprints, copper_layers=copper_names)


# ---------------------------------------------------------------------------
# Schematic Data Model, Pin Transform & Union-Find Netlist (.kicad_sch)
# ---------------------------------------------------------------------------


@dataclasses.dataclass
class LibPin:
    number: str
    name: str
    pin_type: str
    x: float
    y: float
    rot_deg: float
    unit: int = 0
    convert: int = 0


@dataclasses.dataclass
class SchPinInstance:
    number: str
    name: str
    pin_type: str
    x: float
    y: float
    net: str = ""


@dataclasses.dataclass
class SchSymbol:
    ref: str
    value: str
    lib_id: str
    footprint: str
    x: float
    y: float
    rot_deg: float
    mirror: str | None
    is_dnp: bool
    is_power: bool
    pins: list[SchPinInstance]
    props: dict[str, str]
    unit: int = 1


@dataclasses.dataclass
class SchWire:
    x1: float
    y1: float
    x2: float
    y2: float


@dataclasses.dataclass
class SchLabel:
    name: str
    kind: str
    x: float
    y: float


@dataclasses.dataclass
class SchSheet:
    name: str
    file: str


@dataclasses.dataclass
class Schematic:
    version: int
    symbols: list[SchSymbol]
    wires: list[SchWire]
    junctions: list[tuple[float, float]]
    labels: list[SchLabel]
    nets: dict[str, list[tuple[SchSymbol, SchPinInstance]]]
    unlinked_symbols: list[str]
    dnp_symbols: list[str]
    sheets: list[SchSheet] = dataclasses.field(default_factory=list)


class _DSU:
    def __init__(self) -> None:
        self.parent: dict[Any, Any] = {}

    def find(self, x: Any) -> Any:
        if x not in self.parent:
            self.parent[x] = x
            return x
        root = x
        while self.parent[root] != root:
            root = self.parent[root]
        while self.parent[x] != root:
            nxt = self.parent[x]
            self.parent[x] = root
            x = nxt
        return root

    def union(self, a: Any, b: Any) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[rb] = ra


def _qpt(x: float, y: float) -> tuple[int, int]:
    """Quantize schematic coordinate to 0.01 mm grid."""
    return (int(round(x * 100.0)), int(round(y * 100.0)))


def _pt_on_wire(px: float, py: float, w: SchWire, tol: float = 0.02) -> bool:
    _, _, d = _closest_pt_on_seg(px, py, w.x1, w.y1, w.x2, w.y2)
    return d <= tol


def _extract_lib_pins(lib_node: list[Any]) -> list[LibPin]:
    pins: list[LibPin] = []
    # Track (unit, convert) from KiCad sub-unit symbol names (e.g. "STM32F405_2_1").
    stack: list[tuple[list[Any], int, int]] = [(lib_node, 0, 0)]
    while stack:
        cur, cur_unit, cur_convert = stack.pop()
        for child in cur[1:]:
            h = _head(child)
            if h == "symbol":
                sub_name = _atom_str(child[1]) if len(child) >= 2 else ""
                m_sub = SUBSYMBOL_UNIT_RE.match(sub_name)
                if m_sub:
                    stack.append((child, int(m_sub.group(1)), int(m_sub.group(2))))
                else:
                    stack.append((child, cur_unit, cur_convert))
            elif h == "pin":
                ptype = _atom_str(child[1]) if len(child) >= 2 else ""
                px, py, prot = _parse_at(child)
                nn = _first_child(child, "name")
                numn = _first_child(child, "number")
                pname = _atom_str(nn[1]) if nn and len(nn) >= 2 else ""
                pnum = _atom_str(numn[1]) if numn and len(numn) >= 2 else ""
                pins.append(LibPin(pnum, pname, ptype, px, py, prot, unit=cur_unit, convert=cur_convert))
    return pins


def _merge_multi_unit_symbols(symbols: list[SchSymbol]) -> list[SchSymbol]:
    """Group multi-unit instances sharing the same annotated Reference into logical symbols."""
    groups: dict[str, list[SchSymbol]] = {}
    out: list[SchSymbol] = []
    order: list[tuple[str, str | SchSymbol]] = []
    for sym in symbols:
        if sym.is_power or not sym.ref or sym.ref.endswith("?"):
            order.append(("single", sym))
            continue
        if sym.ref not in groups:
            groups[sym.ref] = []
            order.append(("group", sym.ref))
        groups[sym.ref].append(sym)
    for kind, item in order:
        if kind == "single":
            assert isinstance(item, SchSymbol)
            out.append(item)
            continue
        assert isinstance(item, str)
        grp = sorted(groups[item], key=lambda u: (u.unit, u.x, u.y))
        if len(grp) == 1:
            out.append(grp[0])
            continue
        first = grp[0]
        merged_props: dict[str, str] = {}
        merged_pins: list[SchPinInstance] = []
        seen_pin_idx: dict[tuple[str, str], int] = {}
        value = ""
        footprint = ""
        lib_id = ""
        for u in grp:
            for p in u.pins:
                if p.number:
                    pkey = (p.number, p.name)
                    if pkey in seen_pin_idx:
                        ex_i = seen_pin_idx[pkey]
                        if not merged_pins[ex_i].net and p.net:
                            merged_pins[ex_i] = p
                        continue
                    seen_pin_idx[pkey] = len(merged_pins)
                merged_pins.append(p)
            if not value and u.value:
                value = u.value
            if not footprint and u.footprint:
                footprint = u.footprint
            if not lib_id and u.lib_id:
                lib_id = u.lib_id
            for pk, pv in u.props.items():
                if pk not in merged_props or (not merged_props[pk] and pv):
                    merged_props[pk] = pv
        out.append(
            SchSymbol(
                ref=first.ref,
                value=value or first.value,
                lib_id=lib_id or first.lib_id,
                footprint=footprint or first.footprint,
                x=first.x,
                y=first.y,
                rot_deg=first.rot_deg,
                mirror=first.mirror,
                is_dnp=all(u.is_dnp for u in grp),
                is_power=False,
                pins=merged_pins,
                props=merged_props,
                unit=first.unit,
            )
        )
    return out


def _transform_sch_pin(
    px: float, py: float, sx: float, sy: float, sdeg: float, mirror: str | None
) -> tuple[float, float]:
    """KiCad eeschema pin transform:
    1) rotate CCW by sdeg in lib_symbols Y-up space,
    2) convert Y-up offset to sheet Y-down offset (dy = -ry),
    3) apply sheet-axis mirror (mirror x -> flip dy; mirror y -> flip dx),
    4) translate by (sx, sy).
    """
    a = math.radians(sdeg)
    ca = math.cos(a)
    sa = math.sin(a)
    rx = px * ca - py * sa
    ry = px * sa + py * ca
    dx = rx
    dy = -ry
    if mirror == "x":
        dy = -dy
    elif mirror == "y":
        dx = -dx
    return (sx + dx, sy + dy)


def _extract_sch_props(sym_node: list[Any]) -> dict[str, str]:
    props: dict[str, str] = {}
    for pn in _children(sym_node, "property"):
        if len(pn) >= 3:
            props[_atom_str(pn[1])] = _atom_str(pn[2])
    return props


def _is_sch_symbol_dnp(sym_node: list[Any], props: dict[str, str]) -> bool:
    dnp_node = _first_child(sym_node, "dnp")
    if dnp_node is not None and len(dnp_node) >= 2:
        if _atom_str(dnp_node[1]).lower() in ("yes", "true", "1"):
            return True
    for k, v in props.items():
        if k.strip().lower() == "dnp" and v.strip().lower() in ("yes", "true", "1", "dnp"):
            return True
    val = props.get("Value", "")
    return _is_value_dnp(val)


def parse_sch(tree: list[Any]) -> Schematic:
    version = _validate_kicad_root_and_version(tree, "kicad_sch")

    lib_pins_map: dict[str, list[LibPin]] = {}
    lib_extends: dict[str, str] = {}
    lib_syms = _first_child(tree, "lib_symbols")
    if lib_syms is not None:
        for lsym in _children(lib_syms, "symbol"):
            if len(lsym) < 2:
                continue
            lid = _atom_str(lsym[1])
            ext = _first_child(lsym, "extends")
            if ext is not None and len(ext) >= 2:
                lib_extends[lid] = _atom_str(ext[1])
            lib_pins_map[lid] = _extract_lib_pins(lsym)

    def _resolve_extends_target(cur_lid: str, raw_target: str) -> str:
        if raw_target in lib_pins_map or raw_target in lib_extends:
            return raw_target
        if ":" in cur_lid and ":" not in raw_target:
            qual = cur_lid.split(":", 1)[0] + ":" + raw_target
            if qual in lib_pins_map or qual in lib_extends:
                return qual
        return raw_target

    # Resolve single-hop/multi-hop extends iteratively with cycle protection & lib prefix preservation
    for lid in sorted(lib_extends):
        if lib_pins_map.get(lid):
            continue
        cur = lid
        seen: set[str] = {cur}
        while cur in lib_extends:
            nxt = _resolve_extends_target(cur, lib_extends[cur])
            if nxt in seen:
                break
            seen.add(nxt)
            if lib_pins_map.get(nxt):
                lib_pins_map[lid] = list(lib_pins_map[nxt])
                break
            cur = nxt

    wires: list[SchWire] = []
    for wn in _children(tree, "wire"):
        pts = _first_child(wn, "pts")
        if pts is None:
            continue
        xys = [_parse_xy(p, "wire.xy") for p in _children(pts, "xy")]
        for k in range(len(xys) - 1):
            wires.append(SchWire(xys[k][0], xys[k][1], xys[k + 1][0], xys[k + 1][1]))

    junctions: list[tuple[float, float]] = []
    for jn in _children(tree, "junction"):
        jx, jy, _ = _parse_at(jn)
        junctions.append((jx, jy))

    labels: list[SchLabel] = []
    for lkind in ("label", "global_label", "hierarchical_label"):
        for ln in _children(tree, lkind):
            if len(ln) < 2:
                continue
            lname = _atom_str(ln[1])
            lx, ly, _ = _parse_at(ln)
            labels.append(SchLabel(lname, lkind, lx, ly))

    symbols: list[SchSymbol] = []
    unlinked_symbols: list[str] = []
    dnp_symbols: list[str] = []

    for sn in _children(tree, "symbol"):
        lib_id_node = _first_child(sn, "lib_id")
        if lib_id_node is None or len(lib_id_node) < 2:
            continue
        lib_id = _atom_str(lib_id_node[1])
        sx, sy, sdeg = _parse_at(sn)
        mir_node = _first_child(sn, "mirror")
        mirror: str | None = None
        if mir_node is not None and len(mir_node) >= 2:
            mv = _atom_str(mir_node[1]).lower()
            if mv in ("x", "y"):
                mirror = mv
        props = _extract_sch_props(sn)
        ref = props.get("Reference", "")
        val = props.get("Value", "")
        fp = props.get("Footprint", "")
        is_pwr_flag = (
            lib_id.lower() in ("power:pwr_flag", "pwr_flag")
            or val.strip().upper() == "PWR_FLAG"
            or ref.startswith("#FLG")
        )
        is_power = lib_id.lower().startswith("power:") or ref.startswith("#PWR") or is_pwr_flag
        is_dnp = _is_sch_symbol_dnp(sn, props) and not is_power
        if is_dnp and ref:
            dnp_symbols.append(ref)

        unit_node = _first_child(sn, "unit")
        inst_unit = _parse_int(unit_node[1], "symbol.unit") if unit_node is not None and len(unit_node) >= 2 else 1
        conv_node = _first_child(sn, "convert")
        inst_convert = _parse_int(conv_node[1], "symbol.convert") if conv_node is not None and len(conv_node) >= 2 else 1

        lp = lib_pins_map.get(lib_id)
        if lp is None:
            lib_name_node = _first_child(sn, "lib_name")
            if lib_name_node is not None and len(lib_name_node) >= 2:
                lp = lib_pins_map.get(_atom_str(lib_name_node[1]))
        pins: list[SchPinInstance] = []
        if lp is None:
            if ref and not is_power:
                unlinked_symbols.append(f"{ref} ({lib_id})")
        else:
            for p in lp:
                if (p.unit == 0 or p.unit == inst_unit) and (p.convert == 0 or p.convert == inst_convert):
                    wx, wy = _transform_sch_pin(p.x, p.y, sx, sy, sdeg, mirror)
                    pins.append(SchPinInstance(p.number, p.name, p.pin_type, wx, wy))

        symbols.append(
            SchSymbol(
                ref=ref,
                value=val,
                lib_id=lib_id,
                footprint=fp,
                x=sx,
                y=sy,
                rot_deg=sdeg,
                mirror=mirror,
                is_dnp=is_dnp,
                is_power=is_power,
                pins=pins,
                props=props,
                unit=inst_unit,
            )
        )

    # Reconstruct nets via Union-Find on 0.01 mm quantized points + spatial grid for O(P+W) attachment
    dsu = _DSU()
    wire_boxes: list[tuple[float, float, float, float]] = []
    for w in wires:
        dsu.union(_qpt(w.x1, w.y1), _qpt(w.x2, w.y2))
        wire_boxes.append((min(w.x1, w.x2), min(w.y1, w.y2), max(w.x1, w.x2), max(w.y1, w.y2)))
    wire_grid = _SpatialGrid(wire_boxes, cell_size=10.0) if wires else None

    # Connect junctions, labels, and pins that sit on wire segments
    def attach_to_wires(x: float, y: float) -> tuple[int, int]:
        qk = _qpt(x, y)
        dsu.find(qk)
        if wire_grid is not None:
            for widx in wire_grid.query_radius((x, y, x, y), 0.05):
                w = wires[widx]
                if _pt_on_wire(x, y, w):
                    dsu.union(qk, _qpt(w.x1, w.y1))
        return qk

    for jx, jy in junctions:
        attach_to_wires(jx, jy)

    label_roots: dict[str, list[tuple[int, int]]] = {}
    for lb in labels:
        qk = attach_to_wires(lb.x, lb.y)
        label_roots.setdefault(lb.name, []).append(qk)

    power_roots: dict[str, list[tuple[int, int]]] = {}
    for sym in symbols:
        if sym.is_power:
            # Never merge distinct rails through ERC-only power:PWR_FLAG / #FLG* symbols
            if (
                sym.lib_id.lower() in ("power:pwr_flag", "pwr_flag")
                or sym.value.strip().upper() == "PWR_FLAG"
                or sym.ref.startswith("#FLG")
            ):
                continue
            pname = sym.value.strip() or (sym.lib_id.split(":", 1)[1] if ":" in sym.lib_id else sym.lib_id)
            for pin in sym.pins:
                qk = attach_to_wires(pin.x, pin.y)
                power_roots.setdefault(pname, []).append(qk)
        else:
            for pin in sym.pins:
                attach_to_wires(pin.x, pin.y)

    # Union all labels/power nodes sharing the same name
    for qlist in label_roots.values():
        for other in qlist[1:]:
            dsu.union(qlist[0], other)
    for qlist in power_roots.values():
        for other in qlist[1:]:
            dsu.union(qlist[0], other)

    # Assign canonical net name to each DSU root
    root_name: dict[Any, str] = {}
    for pname in sorted(power_roots):
        for qk in power_roots[pname]:
            r = dsu.find(qk)
            root_name.setdefault(r, pname)
    # Prefer global_label > hierarchical_label > label deterministically
    prio = {"global_label": 0, "hierarchical_label": 1, "label": 2}
    for lb in sorted(labels, key=lambda x: (prio.get(x.kind, 9), x.name)):
        r = dsu.find(_qpt(lb.x, lb.y))
        root_name.setdefault(r, lb.name)

    nets: dict[str, list[tuple[SchSymbol, SchPinInstance]]] = {}
    anon_idx = 1
    for sym in symbols:
        if sym.is_power:
            continue
        for pin in sym.pins:
            r = dsu.find(_qpt(pin.x, pin.y))
            if r not in root_name:
                root_name[r] = f"__net_{anon_idx}"
                anon_idx += 1
            nname = root_name[r]
            pin.net = nname
            nets.setdefault(nname, []).append((sym, pin))

    sheets: list[SchSheet] = []
    for sh_node in _children(tree, "sheet"):
        sh_props = _extract_sch_props(sh_node)
        sh_name = sh_props.get("Sheetname") or sh_props.get("Sheet name") or ""
        sh_file = sh_props.get("Sheetfile") or sh_props.get("Sheet file") or ""
        sheets.append(SchSheet(name=sh_name, file=sh_file))

    return Schematic(
        version=version,
        symbols=symbols,
        wires=wires,
        junctions=junctions,
        labels=labels,
        nets=nets,
        unlinked_symbols=sorted(unlinked_symbols),
        dnp_symbols=sorted(dnp_symbols),
        sheets=sheets,
    )


# ---------------------------------------------------------------------------
# Helpers for Audit Rules
# ---------------------------------------------------------------------------


def _make_finding(
    rule_id: str,
    category: str,
    severity: str,
    source_file: str,
    message: str,
    recommendation: str,
    provenance: str,
    reference_doc: str,
    net: str = "",
    references: list[str] | None = None,
    location_mm: tuple[float, float] | None = None,
    layer: str | None = None,
    measured: float | None = None,
    limit: float | None = None,
    unit: str | None = None,
) -> dict[str, Any]:
    loc = (
        {"x": _round_clean(location_mm[0], 3), "y": _round_clean(location_mm[1], 3)}
        if location_mm is not None
        else None
    )
    return {
        "rule_id": rule_id,
        "category": category,
        "severity": severity,
        "source_file": source_file,
        "net": net,
        "references": sorted(references or []),
        "location_mm": loc,
        "layer": layer,
        "measured": _round_clean(measured, 4) if measured is not None else None,
        "limit": _round_clean(limit, 4) if limit is not None else None,
        "unit": unit,
        "provenance": provenance,
        "reference_doc": reference_doc,
        "message": message,
        "recommendation": recommendation,
    }


def _category_status(fail_count: int, caution_count: int, applicable: bool) -> str:
    if not applicable:
        return "NOT_APPLICABLE"
    if fail_count > 0:
        return "FAIL"
    if caution_count > 0:
        return "CAUTION"
    return "PASS"


def _detect_symbol_mcu_family(sym: SchSymbol) -> str:
    blob = f"{sym.value} {sym.lib_id}".upper()
    if "STM32F4" in blob:
        return "stm32f4"
    if "STM32H7" in blob:
        return "stm32h7"
    if "MIMXRT106" in blob or "MIMXRT117" in blob or "IMXRT" in blob:
        return "imxrt"
    return "generic"


def _detect_mcu_family(sch: Schematic | None) -> str:
    if sch is None:
        return "generic"
    logical_syms = _merge_multi_unit_symbols(sch.symbols)
    mcu_candidates = sorted(
        (s for s in logical_syms if not s.is_dnp and not s.is_power and MCU_SYMBOL_RE.search(f"{s.value} {s.lib_id}")),
        key=lambda s: (s.ref, s.lib_id, s.value),
    )
    for sym in mcu_candidates:
        fam = _detect_symbol_mcu_family(sym)
        if fam != "generic":
            return fam
    for sym in logical_syms:
        if sym.is_dnp or sym.is_power:
            continue
        fam = _detect_symbol_mcu_family(sym)
        if fam != "generic":
            return fam
    return "generic"


def _detect_copper_oz(
    pcb: PcbBoard | None, cli_oz: float | None, cfg_oz: float | None
) -> tuple[float, str]:
    if cli_oz is not None:
        return (cli_oz, "cli")
    if cfg_oz is not None:
        return (cfg_oz, "config")
    if pcb is not None and pcb.stackup.copper_thickness_mm:
        # Conservative minimum copper thickness across all copper layers (handles 2 oz ext / 0.5 oz int)
        return (min(pcb.stackup.copper_thickness_mm.values()) * OZ_PER_MM, "pcb_stackup")
    return (1.0, "default")


def _layer_copper_oz(
    pcb: PcbBoard | None, layer: str, default_oz: float, explicit_override: bool
) -> float:
    if not explicit_override and pcb is not None and layer in pcb.stackup.copper_thickness_mm:
        return pcb.stackup.copper_thickness_mm[layer] * OZ_PER_MM
    return default_oz


def _pad_distance_to_seg(pad: PcbPad, seg: PcbSegment) -> tuple[float, float, float]:
    half_w = 0.5 * seg.width
    if pad.shape in ("rect", "roundrect", "trapezoid", "custom"):
        d, mx, my = _dist_seg_obb(seg.x1, seg.y1, seg.x2, seg.y2, pad.x, pad.y, pad.size_x, pad.size_y, pad.rot_deg)
        return (max(0.0, d - half_w), mx, my)
    # Circle/oval approximation by outer radius or OBB
    if pad.shape == "oval" and abs(pad.size_x - pad.size_y) > 1e-6:
        d, mx, my = _dist_seg_obb(seg.x1, seg.y1, seg.x2, seg.y2, pad.x, pad.y, pad.size_x, pad.size_y, pad.rot_deg)
        return (max(0.0, d - half_w), mx, my)
    r = 0.5 * max(pad.size_x, pad.size_y)
    cx, cy, d = _closest_pt_on_seg(pad.x, pad.y, seg.x1, seg.y1, seg.x2, seg.y2)
    return (max(0.0, d - r - half_w), 0.5 * (pad.x + cx), 0.5 * (pad.y + cy))


def _pad_distance_to_via(pad: PcbPad, via: PcbVia) -> tuple[float, float, float]:
    vr = 0.5 * via.size
    if pad.shape in ("rect", "roundrect", "trapezoid", "custom") or (
        pad.shape == "oval" and abs(pad.size_x - pad.size_y) > 1e-6
    ):
        d, mx, my = _dist_pt_obb(via.x, via.y, pad.x, pad.y, pad.size_x, pad.size_y, pad.rot_deg)
        return (max(0.0, d - vr), mx, my)
    pr = 0.5 * max(pad.size_x, pad.size_y)
    return (max(0.0, _dist_pt_pt(pad.x, pad.y, via.x, via.y) - pr - vr), 0.5 * (pad.x + via.x), 0.5 * (pad.y + via.y))


def _pad_distance_to_pad(p1: PcbPad, p2: PcbPad) -> tuple[float, float, float]:
    def is_box(p: PcbPad) -> bool:
        return p.shape in ("rect", "roundrect", "trapezoid", "custom") or (
            p.shape == "oval" and abs(p.size_x - p.size_y) > 1e-6
        )

    b1, b2 = is_box(p1), is_box(p2)
    if b1 and b2:
        return _dist_obb_obb(p1.x, p1.y, p1.size_x, p1.size_y, p1.rot_deg, p2.x, p2.y, p2.size_x, p2.size_y, p2.rot_deg)
    if b1 and not b2:
        d, mx, my = _dist_pt_obb(p2.x, p2.y, p1.x, p1.y, p1.size_x, p1.size_y, p1.rot_deg)
        return (max(0.0, d - 0.5 * max(p2.size_x, p2.size_y)), mx, my)
    if b2 and not b1:
        d, mx, my = _dist_pt_obb(p1.x, p1.y, p2.x, p2.y, p2.size_x, p2.size_y, p2.rot_deg)
        return (max(0.0, d - 0.5 * max(p1.size_x, p1.size_y)), mx, my)
    r1 = 0.5 * max(p1.size_x, p1.size_y)
    r2 = 0.5 * max(p2.size_x, p2.size_y)
    return (max(0.0, _dist_pt_pt(p1.x, p1.y, p2.x, p2.y) - r1 - r2), 0.5 * (p1.x + p2.x), 0.5 * (p1.y + p2.y))


def _feature_distance_to_pt(feat_kind: str, feat: Any, px: float, py: float, pr: float) -> tuple[float, float, float]:
    if feat_kind == "zone_poly":
        return _polygon_distance_to_circle(feat, px, py, pr)
    if feat_kind == "seg":
        cx, cy, d = _closest_pt_on_seg(px, py, feat.x1, feat.y1, feat.x2, feat.y2)
        return (max(0.0, d - 0.5 * feat.width - pr), 0.5 * (px + cx), 0.5 * (py + cy))
    if feat_kind == "via":
        return (max(0.0, _dist_pt_pt(px, py, feat.x, feat.y) - 0.5 * feat.size - pr), 0.5 * (px + feat.x), 0.5 * (py + feat.y))
    # pad
    pad: PcbPad = feat
    if pad.shape in ("rect", "roundrect", "trapezoid", "custom") or (
        pad.shape == "oval" and abs(pad.size_x - pad.size_y) > 1e-6
    ):
        d, mx, my = _dist_pt_obb(px, py, pad.x, pad.y, pad.size_x, pad.size_y, pad.rot_deg)
        return (max(0.0, d - pr), mx, my)
    r = 0.5 * max(pad.size_x, pad.size_y)
    return (max(0.0, _dist_pt_pt(px, py, pad.x, pad.y) - r - pr), 0.5 * (px + pad.x), 0.5 * (py + pad.y))


def _feature_aabb(kind: str, feat: Any) -> tuple[float, float, float, float]:
    """Conservative axis-aligned bounding box (guaranteed enclosing)."""
    if kind == "zone_poly":
        xs = [p[0] for p in feat]
        ys = [p[1] for p in feat]
        return (min(xs), min(ys), max(xs), max(ys))
    if kind == "seg":
        hw = 0.5 * feat.width
        return (
            (feat.x1 if feat.x1 < feat.x2 else feat.x2) - hw,
            (feat.y1 if feat.y1 < feat.y2 else feat.y2) - hw,
            (feat.x1 if feat.x1 > feat.x2 else feat.x2) + hw,
            (feat.y1 if feat.y1 > feat.y2 else feat.y2) + hw,
        )
    if kind == "via":
        r = 0.5 * feat.size
        return (feat.x - r, feat.y - r, feat.x + r, feat.y + r)
    # pad: enclosing circle radius covers arbitrary rotation
    r = 0.5 * math.hypot(feat.size_x, feat.size_y)
    return (feat.x - r, feat.y - r, feat.x + r, feat.y + r)


def _aabb_min_dist(b1: tuple[float, float, float, float], b2: tuple[float, float, float, float]) -> float:
    dx = b1[0] - b2[2]
    if b2[0] - b1[2] > dx:
        dx = b2[0] - b1[2]
    dy = b1[1] - b2[3]
    if b2[1] - b1[3] > dy:
        dy = b2[1] - b1[3]
    if dx <= 0.0 and dy <= 0.0:
        return 0.0
    if dx <= 0.0:
        return dy
    if dy <= 0.0:
        return dx
    return math.hypot(dx, dy)


MAX_GRID_CELLS_PER_ITEM = 4096
MAX_GRID_QUERY_CELLS = 16384


class _SpatialGrid:
    """Pure-stdlib 2D uniform spatial grid for exact radius/lower-bound queries."""

    def __init__(self, boxes: list[tuple[float, float, float, float]], cell_size: float) -> None:
        self.boxes = boxes
        self.cell_size = max(1.0, float(cell_size))
        inv = 1.0 / self.cell_size
        self.cells: dict[tuple[int, int], list[int]] = {}
        self.oversized: list[int] = []
        for idx, b in enumerate(boxes):
            if not all(math.isfinite(c) for c in b):
                self.oversized.append(idx)
                continue
            ix0 = math.floor(b[0] * inv)
            ix1 = math.floor(b[2] * inv)
            iy0 = math.floor(b[1] * inv)
            iy1 = math.floor(b[3] * inv)
            nx = ix1 - ix0 + 1
            ny = iy1 - iy0 + 1
            if nx > MAX_GRID_CELLS_PER_ITEM or ny > MAX_GRID_CELLS_PER_ITEM or nx * ny > MAX_GRID_CELLS_PER_ITEM:
                self.oversized.append(idx)
                continue
            for ix in range(ix0, ix1 + 1):
                for iy in range(iy0, iy1 + 1):
                    self.cells.setdefault((ix, iy), []).append(idx)

    def query_radius(self, box: tuple[float, float, float, float], radius: float) -> list[int]:
        lim = radius + 1e-9
        boxes = self.boxes
        if not (math.isfinite(radius) and all(math.isfinite(c) for c in box)):
            return [idx for idx, b in enumerate(boxes) if _aabb_min_dist(box, b) <= lim]
        inv = 1.0 / self.cell_size
        ix0 = math.floor((box[0] - lim) * inv)
        ix1 = math.floor((box[2] + lim) * inv)
        iy0 = math.floor((box[1] - lim) * inv)
        iy1 = math.floor((box[3] + lim) * inv)
        qnx = ix1 - ix0 + 1
        qny = iy1 - iy0 + 1
        if qnx > MAX_GRID_QUERY_CELLS or qny > MAX_GRID_QUERY_CELLS or qnx * qny > MAX_GRID_QUERY_CELLS:
            return [idx for idx, b in enumerate(boxes) if _aabb_min_dist(box, b) <= lim]
        seen: set[int] = set()
        out: list[int] = []
        cells = self.cells
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                bucket = cells.get((ix, iy))
                if not bucket:
                    continue
                for idx in bucket:
                    if idx in seen:
                        continue
                    seen.add(idx)
                    if _aabb_min_dist(box, boxes[idx]) <= lim:
                        out.append(idx)
        for idx in self.oversized:
            if idx in seen:
                continue
            seen.add(idx)
            if _aabb_min_dist(box, boxes[idx]) <= lim:
                out.append(idx)
        return out


def _polygon_distance_to_seg(poly: list[tuple[float, float]], seg: PcbSegment) -> tuple[float, float, float]:
    hw = 0.5 * seg.width
    if _point_in_polygon(seg.x1, seg.y1, poly) or _point_in_polygon(seg.x2, seg.y2, poly):
        mx, my = (seg.x1, seg.y1) if _point_in_polygon(seg.x1, seg.y1, poly) else (seg.x2, seg.y2)
        return (0.0, mx, my)
    best_d = float("inf")
    best_loc = (0.5 * (seg.x1 + seg.x2), 0.5 * (seg.y1 + seg.y2))
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        d, mx, my = _dist_seg_seg(seg.x1, seg.y1, seg.x2, seg.y2, x1, y1, x2, y2)
        if d < best_d:
            best_d = d
            best_loc = (mx, my)
            if best_d == 0.0:
                break
    return (max(0.0, best_d - hw), best_loc[0], best_loc[1])


def _polygon_distance_to_via(poly: list[tuple[float, float]], via: PcbVia) -> tuple[float, float, float]:
    return _polygon_distance_to_circle(poly, via.x, via.y, 0.5 * via.size)


def _polygon_distance_to_pad(poly: list[tuple[float, float]], pad: PcbPad) -> tuple[float, float, float]:
    is_box = pad.shape in ("rect", "roundrect", "trapezoid", "custom") or (
        pad.shape == "oval" and abs(pad.size_x - pad.size_y) > 1e-6
    )
    if not is_box:
        return _polygon_distance_to_circle(poly, pad.x, pad.y, 0.5 * max(pad.size_x, pad.size_y))
    if _point_in_polygon(pad.x, pad.y, poly):
        return (0.0, pad.x, pad.y)
    # Check if any polygon vertex falls inside the pad OBB
    rad = math.radians(-pad.rot_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    hx, hy = 0.5 * pad.size_x, 0.5 * pad.size_y
    for px, py in poly:
        lx = (px - pad.x) * ca - (py - pad.y) * sa
        ly = (px - pad.x) * sa + (py - pad.y) * ca
        if abs(lx) <= hx and abs(ly) <= hy:
            return (0.0, px, py)
    best_d = float("inf")
    best_loc = (pad.x, pad.y)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        d, mx, my = _dist_seg_obb(x1, y1, x2, y2, pad.x, pad.y, pad.size_x, pad.size_y, pad.rot_deg)
        if d < best_d:
            best_d = d
            best_loc = (mx, my)
            if best_d == 0.0:
                break
    return (max(0.0, best_d), best_loc[0], best_loc[1])


def _polygon_distance_to_polygon(
    poly1: list[tuple[float, float]], poly2: list[tuple[float, float]]
) -> tuple[float, float, float]:
    for px, py in poly1:
        if _point_in_polygon(px, py, poly2):
            return (0.0, px, py)
    for px, py in poly2:
        if _point_in_polygon(px, py, poly1):
            return (0.0, px, py)
    best_d = float("inf")
    best_loc = (poly1[0][0], poly1[0][1])
    n1, n2 = len(poly1), len(poly2)
    for i in range(n1):
        ax1, ay1 = poly1[i]
        ax2, ay2 = poly1[(i + 1) % n1]
        for j in range(n2):
            bx1, by1 = poly2[j]
            bx2, by2 = poly2[(j + 1) % n2]
            d, mx, my = _dist_seg_seg(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2)
            if d < best_d:
                best_d = d
                best_loc = (mx, my)
                if best_d == 0.0:
                    return (0.0, mx, my)
    return (max(0.0, best_d), best_loc[0], best_loc[1])


def _pair_edge_distance(k1: str, f1: Any, k2: str, f2: Any) -> tuple[float, float, float]:
    if k1 == "zone_poly" and k2 == "zone_poly":
        return _polygon_distance_to_polygon(f1, f2)
    if k1 == "zone_poly" and k2 == "seg":
        return _polygon_distance_to_seg(f1, f2)
    if k1 == "seg" and k2 == "zone_poly":
        return _polygon_distance_to_seg(f2, f1)
    if k1 == "zone_poly" and k2 == "via":
        return _polygon_distance_to_via(f1, f2)
    if k1 == "via" and k2 == "zone_poly":
        return _polygon_distance_to_via(f2, f1)
    if k1 == "zone_poly" and k2 == "pad":
        return _polygon_distance_to_pad(f1, f2)
    if k1 == "pad" and k2 == "zone_poly":
        return _polygon_distance_to_pad(f2, f1)
    if k1 == "seg" and k2 == "seg":
        d, mx, my = _dist_seg_seg(f1.x1, f1.y1, f1.x2, f1.y2, f2.x1, f2.y1, f2.x2, f2.y2)
        return (max(0.0, d - 0.5 * (f1.width + f2.width)), mx, my)
    if k1 == "seg" and k2 == "via":
        cx, cy, d = _closest_pt_on_seg(f2.x, f2.y, f1.x1, f1.y1, f1.x2, f1.y2)
        return (max(0.0, d - 0.5 * (f1.width + f2.size)), 0.5 * (cx + f2.x), 0.5 * (cy + f2.y))
    if k1 == "via" and k2 == "seg":
        return _pair_edge_distance(k2, f2, k1, f1)
    if k1 == "via" and k2 == "via":
        return (max(0.0, _dist_pt_pt(f1.x, f1.y, f2.x, f2.y) - 0.5 * (f1.size + f2.size)), 0.5 * (f1.x + f2.x), 0.5 * (f1.y + f2.y))
    if k1 == "pad" and k2 == "seg":
        return _pad_distance_to_seg(f1, f2)
    if k1 == "seg" and k2 == "pad":
        return _pad_distance_to_seg(f2, f1)
    if k1 == "pad" and k2 == "via":
        return _pad_distance_to_via(f1, f2)
    if k1 == "via" and k2 == "pad":
        return _pad_distance_to_via(f2, f1)
    return _pad_distance_to_pad(f1, f2)


def _lookup_power_net_cfg(net: str, power_nets_cfg: dict[str, Any]) -> dict[str, Any]:
    if net in power_nets_cfg and isinstance(power_nets_cfg[net], dict):
        return power_nets_cfg[net]
    leaf = _net_leaf(net)
    if leaf and leaf in power_nets_cfg and isinstance(power_nets_cfg[leaf], dict):
        return power_nets_cfg[leaf]
    return {}


def _point_in_polygon(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / ((yj - yi) + 1e-30) + xi):
            inside = not inside
        j = i
    return inside


def _polygon_distance_to_circle(
    poly: list[tuple[float, float]], cx: float, cy: float, r: float
) -> tuple[float, float, float]:
    if _point_in_polygon(cx, cy, poly):
        return (0.0, cx, cy)
    best_d = float("inf")
    best_loc = (cx, cy)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        qx, qy, d_pt = _closest_pt_on_seg(cx, cy, x1, y1, x2, y2)
        if d_pt < best_d:
            best_d = d_pt
            best_loc = (0.5 * (cx + qx), 0.5 * (cy + qy))
    return (max(0.0, best_d - r), best_loc[0], best_loc[1])


def _is_power_net_name(name: str, extra_power_nets: dict[str, Any]) -> bool:
    if not name:
        return False
    leaf = _net_leaf(name)
    if name in extra_power_nets or (leaf and leaf in extra_power_nets):
        return True
    if not leaf or POWER_NET_EXCLUDE_RE.search(leaf):
        return False
    return bool(POWER_NET_RE.match(leaf))


def _is_noisy_net_name(name: str, extra_power_nets: dict[str, Any] | None = None) -> bool:
    leaf = _net_leaf(name)
    if not leaf:
        return False
    return bool(NOISY_NET_RE.match(leaf)) or _is_power_net_name(name, extra_power_nets or {})


def _exact_i2c_window(vdd: float, bus_cap_pf: float, mode: str, vol_max: float, iol_ma: float) -> tuple[float, float]:
    tr_s, _ = I2C_MODE_SPECS[mode]
    denom_min = iol_ma * 1e-3
    denom_max = 0.8473 * (bus_cap_pf * 1e-12)
    if denom_min <= 0.0 or denom_max <= 0.0:
        raise AuditError("I2C parameters underflow denominator to zero.")
    rp_min = (vdd - vol_max) / denom_min
    rp_max = tr_s / denom_max
    if not (math.isfinite(rp_min) and math.isfinite(rp_max)):
        raise AuditError("I2C pull-up window overflowed to non-finite value.")
    return (rp_min, rp_max)


def _ipc2141_microstrip_z0(w_mm: float, h_mm: float, t_mm: float, eps_r: float) -> tuple[float | None, bool, str]:
    """First-order microstrip Z0 with strict validity-domain guard.

    Returns (z0_ohm, out_of_domain, reason).
    """
    if h_mm <= 0.0 or w_mm <= 0.0 or t_mm < 0.0 or eps_r <= 0.0:
        return (None, True, "Invalid non-positive dielectric/trace geometry for IPC-2141.")
    wh_ratio = w_mm / h_mm
    denom = 0.8 * w_mm + t_mm
    if denom <= 0.0:
        return (None, True, "Invalid zero denominator (0.8*w + t) in IPC-2141.")
    arg = (5.98 * h_mm) / denom
    if arg <= 1.0:
        return (
            None,
            True,
            f"IPC-2141 microstrip argument 5.98*h/(0.8*w+t)={arg:.3f} <= 1.0 (w={w_mm:.3f} mm too wide for h={h_mm:.3f} mm).",
        )
    if wh_ratio < 0.1 or wh_ratio > 2.0:
        return (
            None,
            True,
            f"IPC-2141 w/h={wh_ratio:.3f} outside first-order validity domain [0.1, 2.0].",
        )
    z0 = (87.0 / math.sqrt(eps_r + 1.41)) * math.log(arg)
    if not math.isfinite(z0) or z0 <= 0.0:
        return (None, True, "Computed IPC-2141 Z0 is non-finite or non-positive.")
    return (z0, False, "")


def _is_resistor_sym(sym: SchSymbol) -> bool:
    if sym.is_power:
        return False
    return bool(re.match(r"^R\d+", sym.ref)) or ":R" in sym.lib_id or sym.lib_id.upper() in ("R", "R_SMALL", "R_US")


def _is_cap_sym(sym: SchSymbol) -> bool:
    if sym.is_power:
        return False
    return bool(re.match(r"^C\d+", sym.ref)) or ":C" in sym.lib_id or sym.lib_id.upper() in ("C", "C_SMALL", "CP")


def _is_ferrite_or_inductor(sym: SchSymbol) -> bool:
    if sym.is_power:
        return False
    if re.match(r"^(?:FB|L)\d+", sym.ref, re.IGNORECASE):
        return True
    blob = f"{sym.lib_id} {sym.value}".upper()
    return "FERRITE" in blob or "BEAD" in blob or ":L" in blob


def _symbol_two_pin_nets(sym: SchSymbol) -> tuple[str, str] | None:
    if len(sym.pins) != 2:
        return None
    n1, n2 = sym.pins[0].net, sym.pins[1].net
    if not n1 or not n2:
        return None
    return (n1, n2)


def _symbol_connected_nets(sym: SchSymbol) -> set[str]:
    return {p.net for p in sym.pins if p.net}


def _net_total_length_mm(pcb: PcbBoard, net_name: str) -> float:
    return sum(math.hypot(s.x2 - s.x1, s.y2 - s.y1) for s in pcb.segments if s.net == net_name)


# ---------------------------------------------------------------------------
# Audit Engine (6 Categories)
# ---------------------------------------------------------------------------


def _audit_power_traces_vias(
    pcb: PcbBoard | None,
    copper_oz: float,
    thresholds: dict[str, Any],
    power_nets_cfg: dict[str, Any],
    findings: list[dict[str, Any]],
) -> dict[str, Any]:
    if pcb is None:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    all_nets = set(pcb.nets.values()) | {s.net for s in pcb.segments} | {z.net for z in pcb.zones} | {
        p.net for fp in pcb.footprints for p in fp.pads
    }
    pwr_nets = sorted(n for n in all_nets if _is_power_net_name(n, power_nets_cfg))
    if not pwr_nets:
        return {
            "status": "NOT_APPLICABLE",
            "checks_evaluated": 0,
            "fail_count": 0,
            "caution_count": 0,
            "metrics": {"power_nets_detected": []},
        }

    default_i = float(thresholds["vbat_current_a"])
    default_v = float(thresholds["vbat_max_v"])
    temp_rise_c = float(thresholds["temp_rise_c"])
    via_amp_a = float(thresholds["via_amp_a"])
    min_drill = float(thresholds["min_power_via_drill_mm"])
    min_ann = float(thresholds["min_annular_ring_mm"])

    fails = 0
    cautions = 0
    checks = 0
    by_net: dict[str, Any] = {}

    for net in pwr_nets:
        ncfg = _lookup_power_net_cfg(net, power_nets_cfg)
        curr_a = float(ncfg.get("current_a", default_i))
        vmax_v = float(ncfg.get("v_max_v", default_v))
        segs = [s for s in pcb.segments if s.net == net and _is_copper_layer(s.layer)]
        vias = [v for v in pcb.vias if v.net == net]
        zones = [z for z in pcb.zones if z.net == net]
        pads = [p for fp in pcb.footprints for p in fp.pads if p.net == net and not fp.is_dnp]

        routed_layers = {s.layer for s in segs} | {ly for z in zones for ly in z.layers}
        smd_pad_layers = {
            p.layers[0] for p in pads if len(p.layers) == 1 and _is_copper_layer(p.layers[0])
        }
        active_layers = routed_layers | smd_pad_layers
        used_layers = (
            sorted(active_layers)
            if active_layers
            else sorted({ly for p in pads for ly in p.layers if _is_copper_layer(ly)})
        )
        zone_layers = sorted({ly for z in zones for ly in z.layers})
        filled_poly_count = sum(z.filled_polygon_count for z in zones)
        unfilled_zones = [z for z in zones if z.has_polygon and z.filled_polygon_count == 0]
        if unfilled_zones:
            checks += 1
            cautions += 1
            findings.append(
                _make_finding(
                    "PWR_ZONE_UNFILLED",
                    "power_traces_vias",
                    "CAUTION",
                    "pcb",
                    f"Power net '{net}' has {len(unfilled_zones)} unfilled zone(s) (polygon defined with zero filled_polygon entries); run zone fill ('B') in KiCad before DRC/audit.",
                    "Refill all copper zones in KiCad PCB Editor and re-run audit.",
                    "verified_reference",
                    "KiCad PCB zone fill hygiene",
                    net=net,
                    measured=float(len(unfilled_zones)),
                    limit=0.0,
                    unit="count",
                )
            )
        uses_pour = len(zones) > 0
        if uses_pour and segs:
            routing_style = "pour_and_traces"
        elif uses_pour:
            routing_style = "pour_only"
        else:
            routing_style = "discrete_traces_only"

        explicit_oz_override = bool(power_nets_cfg.get("_explicit_copper_oz", False))
        seg_oz_cache: dict[tuple[str, float], dict[str, Any]] = {}
        ext_ref = calc_trace(curr_a, temp_rise_c, copper_oz, "external", 50.0, via_amp_a=via_amp_a, v_max=vmax_v)
        int_ref = calc_trace(curr_a, temp_rise_c, copper_oz, "internal", 50.0, via_amp_a=via_amp_a, v_max=vmax_v)
        copper_oz_by_layer: dict[str, float] = {}

        min_seg_w = min((s.width for s in segs), default=None)
        for seg in segs:
            checks += 1
            lkind = _layer_kind(seg.layer)
            seg_oz = _layer_copper_oz(pcb, seg.layer, copper_oz, explicit_oz_override)
            copper_oz_by_layer[seg.layer] = _round_clean(seg_oz, 4)
            skey = (lkind, round(seg_oz, 4))
            if skey not in seg_oz_cache:
                seg_oz_cache[skey] = calc_trace(curr_a, temp_rise_c, seg_oz, lkind, 50.0, via_amp_a=via_amp_a, v_max=vmax_v)
            ref = seg_oz_cache[skey]
            w_2221 = float(ref["min_width_mm"])
            w_2152 = float(ref["ipc2152_plane_width_mm"])
            mid = (0.5 * (seg.x1 + seg.x2), 0.5 * (seg.y1 + seg.y2))
            if seg.width < w_2152:
                fails += 1
                findings.append(
                    _make_finding(
                        "PWR_TRACE_UNDER_IPC2152",
                        "power_traces_vias",
                        "FAIL",
                        "pcb",
                        f"Net '{net}' segment width {seg.width:.3f} mm on {seg.layer} is below IPC-2152 estimate {w_2152:.3f} mm ({curr_a:.1f} A, {seg_oz:.2f} oz, dT={temp_rise_c:.1f} C).",
                        f"Widen trace to >= {w_2221:.3f} mm (IPC-2221) or >= {w_2152:.3f} mm plane-coupled pour, or increase copper weight.",
                        "initial_estimate",
                        "IPC-2221 / IPC-2152 (via pcb_trace_calc.py)",
                        net=net,
                        location_mm=mid,
                        layer=seg.layer,
                        measured=seg.width,
                        limit=w_2152,
                        unit="mm",
                    )
                )
            elif seg.width < w_2221:
                cautions += 1
                findings.append(
                    _make_finding(
                        "PWR_TRACE_BETWEEN_IPC2152_AND_IPC2221",
                        "power_traces_vias",
                        "CAUTION",
                        "pcb",
                        f"Net '{net}' segment width {seg.width:.3f} mm on {seg.layer} meets IPC-2152 ({w_2152:.3f} mm) but is below conservative IPC-2221 ({w_2221:.3f} mm).",
                        f"Widen trace to >= {w_2221:.3f} mm or ensure solid plane coupling for thermal dissipation.",
                        "verified_reference",
                        "IPC-2221 (via pcb_trace_calc.py)",
                        net=net,
                        location_mm=mid,
                        layer=seg.layer,
                        measured=seg.width,
                        limit=w_2221,
                        unit="mm",
                    )
                )

        min_vias = int(ext_ref["min_stitching_vias"])
        if len(active_layers) >= 2:
            checks += 1
            if len(vias) < min_vias:
                fails += 1
                loc = (vias[0].x, vias[0].y) if vias else (
                    (0.5 * (segs[0].x1 + segs[0].x2), 0.5 * (segs[0].y1 + segs[0].y2)) if segs else None
                )
                findings.append(
                    _make_finding(
                        "PWR_INSUFFICIENT_STITCHING_VIAS",
                        "power_traces_vias",
                        "FAIL",
                        "pcb",
                        f"Multi-layer power net '{net}' has {len(vias)} stitching via(s), below required {min_vias} ({curr_a:.1f} A / {via_amp_a:.2f} A per via).",
                        f"Add at least {min_vias - len(vias)} more stitching vias across power layers.",
                        "initial_estimate",
                        "pcb_trace_calc.py (via_amp_a estimate)",
                        net=net,
                        location_mm=loc,
                        measured=float(len(vias)),
                        limit=float(min_vias),
                        unit="count",
                    )
                )

        for v in vias:
            annular = 0.5 * (v.size - v.drill)
            checks += 1
            if v.drill < min_drill:
                cautions += 1
                findings.append(
                    _make_finding(
                        "PWR_VIA_DRILL_OR_ANNULAR_SMALL",
                        "power_traces_vias",
                        "CAUTION",
                        "pcb",
                        f"Power net '{net}' via drill {v.drill:.3f} mm is below recommended minimum {min_drill:.3f} mm.",
                        f"Increase power via drill to >= {min_drill:.3f} mm to reduce inductance and heating.",
                        "initial_estimate",
                        "Standard PCB fab power-via guideline",
                        net=net,
                        location_mm=(v.x, v.y),
                        measured=v.drill,
                        limit=min_drill,
                        unit="mm",
                    )
                )
            if annular < min_ann:
                cautions += 1
                findings.append(
                    _make_finding(
                        "PWR_VIA_DRILL_OR_ANNULAR_SMALL",
                        "power_traces_vias",
                        "CAUTION",
                        "pcb",
                        f"Power net '{net}' via annular ring {annular:.3f} mm is below minimum {min_ann:.3f} mm.",
                        f"Increase via pad diameter so (size - drill)/2 >= {min_ann:.3f} mm.",
                        "initial_estimate",
                        "Standard PCB fab annular ring guideline",
                        net=net,
                        location_mm=(v.x, v.y),
                        measured=annular,
                        limit=min_ann,
                        unit="mm",
                    )
                )

        by_net[net] = {
            "current_a": curr_a,
            "v_max_v": vmax_v,
            "ipc2221_external_width_mm": ext_ref["min_width_mm"],
            "ipc2152_external_width_mm": ext_ref["ipc2152_plane_width_mm"],
            "ipc2221_internal_width_mm": int_ref["min_width_mm"],
            "ipc2152_internal_width_mm": int_ref["ipc2152_plane_width_mm"],
            "min_stitching_vias": min_vias,
            "actual_vias": len(vias),
            "segment_count": len(segs),
            "min_segment_width_mm": min_seg_w,
            "used_layers": used_layers,
            "zone_count": len(zones),
            "filled_polygon_count": filled_poly_count,
            "zone_layers": zone_layers,
            "copper_oz_by_layer": copper_oz_by_layer,
            "uses_copper_pour": uses_pour,
            "routing_style": routing_style,
        }

    return {
        "status": _category_status(fails, cautions, True),
        "checks_evaluated": checks,
        "fail_count": fails,
        "caution_count": cautions,
        "metrics": {"copper_oz": _round_clean(copper_oz, 4), "by_net": by_net},
    }


def _audit_hv_clearance_mounting(
    pcb: PcbBoard | None,
    copper_oz: float,
    coated: bool,
    carbon_frame: bool,
    thresholds: dict[str, Any],
    power_nets_cfg: dict[str, Any],
    findings: list[dict[str, Any]],
) -> dict[str, Any]:
    if pcb is None:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    default_v = float(thresholds["vbat_max_v"])
    carbon_fail = float(thresholds["carbon_mounting_fail_mm"])
    carbon_caution = float(thresholds["carbon_mounting_caution_mm"])
    tight_factor = float(thresholds["hv_tight_margin_factor"])

    # Collect copper features per layer (expanding through-hole/blind vias & THT pads across internal layers)
    features_by_layer: dict[str, list[tuple[str, str, Any]]] = {}
    for seg in pcb.segments:
        if _is_copper_layer(seg.layer) and seg.net:
            features_by_layer.setdefault(seg.layer, []).append((seg.net, "seg", seg))
    for via in pcb.vias:
        if not via.net:
            continue
        for lyr in _expand_via_layers(via.layers, pcb.copper_layers):
            features_by_layer.setdefault(lyr, []).append((via.net, "via", via))
    for fp in pcb.footprints:
        for pad in fp.pads:
            if not pad.net:
                continue
            for lyr in _pad_effective_copper_layers(pad, pcb.copper_layers):
                features_by_layer.setdefault(lyr, []).append((pad.net, "pad", pad))
    for z in pcb.zones:
        if not z.net or not z.filled_polygons or not _is_power_net_name(z.net, power_nets_cfg):
            continue
        fallback_layers = [l for l in z.layers if _is_copper_layer(l)]
        for idx, poly in enumerate(z.filled_polygons):
            if len(poly) < 3:
                continue
            fp_lyr = z.filled_polygon_layers[idx] if idx < len(z.filled_polygon_layers) else None
            target_layers = [fp_lyr] if (fp_lyr and _is_copper_layer(fp_lyr)) else fallback_layers
            for lyr in target_layers:
                features_by_layer.setdefault(lyr, []).append((z.net, "zone_poly", poly))

    hv_nets = {
        n for items in features_by_layer.values() for n, _, _ in items if _is_power_net_name(n, power_nets_cfg)
    } | {z.net for z in pcb.zones if z.filled_polygons and _is_power_net_name(z.net, power_nets_cfg)}
    mounting_holes = [fp for fp in pcb.footprints if fp.is_mounting_hole]
    if not hv_nets and not mounting_holes:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    fails = 0
    cautions = 0
    checks = 0
    clr_cache: dict[tuple[float, str], float] = {}

    def required_clearance(vmax: float, lyr: str) -> tuple[float, float]:
        lkind = _layer_kind(lyr)
        key = (vmax, lkind)
        if key not in clr_cache:
            res = calc_trace(1.0, 10.0, copper_oz, lkind, 10.0, v_max=vmax)
            if lkind == "internal":
                clr_cache[key] = float(res["clearance_internal_mm"])
            else:
                clr_cache[key] = float(res["clearance_coated_mm"] if coated else res["clearance_uncoated_mm"])
        c_unc_key = (vmax, "external_uncoated")
        if c_unc_key not in clr_cache:
            res_u = calc_trace(1.0, 10.0, copper_oz, "external", 10.0, v_max=vmax)
            clr_cache[c_unc_key] = float(res_u["clearance_uncoated_mm"])
        return clr_cache[key], clr_cache[c_unc_key]

    hv_boxes_by_layer: dict[str, list[tuple[tuple[float, float, float, float], str, str, Any]]] = {}
    for lyr in sorted(features_by_layer):
        items = features_by_layer[lyr]
        hv_items = [(n, k, f) for n, k, f in items if n in hv_nets]
        if not hv_items:
            continue
        hv_boxes_by_layer[lyr] = [(_feature_aabb(hk, hf), hn, hk, hf) for hn, hk, hf in hv_items]
        # Query against ALL layer features so distinct HV-to-HV pairs are also verified.
        all_boxes = [_feature_aabb(ok, of) for _, ok, of in items]
        hv_net_limits: dict[str, tuple[float, float, float]] = {}
        max_layer_lim = 0.0
        for hn, _, _ in hv_items:
            if hn not in hv_net_limits:
                ncfg = _lookup_power_net_cfg(hn, power_nets_cfg)
                vmax = float(ncfg.get("v_max_v", default_v))
                c_req, _ = required_clearance(vmax, lyr)
                alert_lim = max(c_req, tight_factor * c_req) if vmax > 30.0 else c_req
                hv_net_limits[hn] = (vmax, c_req, alert_lim)
                if alert_lim > max_layer_lim:
                    max_layer_lim = alert_lim
        grid = _SpatialGrid(all_boxes, cell_size=max(2.0, max_layer_lim))
        all_net_set = {on for on, _, _ in items}
        seen_pair_keys: set[tuple[str, str]] = set()
        for hn in sorted(hv_net_limits):
            for on in sorted(all_net_set):
                if on == hn:
                    continue
                pk = (hn, on) if (hn in hv_nets and on in hv_nets and hn > on) else (hn, on)
                if on in hv_nets and hn > on:
                    pk = (on, hn)
                seen_pair_keys.add(pk)
        checks += len(seen_pair_keys)
        best_by_pair: dict[tuple[str, str], tuple[float, float, float, float, float, float]] = {}
        for hv_box, hn, hk, hf in hv_boxes_by_layer[lyr]:
            vmax_h, c_req_h, alert_h = hv_net_limits[hn]
            for idx in grid.query_radius(hv_box, alert_h):
                on, ok, of = items[idx]
                if on == hn:
                    continue
                if on in hv_net_limits:
                    vmax_o, c_req_o, alert_o = hv_net_limits[on]
                    pair_key = (hn, on) if hn < on else (on, hn)
                    vmax_p = max(vmax_h, vmax_o)
                    c_req_p = max(c_req_h, c_req_o)
                    alert_p = max(alert_h, alert_o)
                else:
                    pair_key = (hn, on)
                    vmax_p, c_req_p, alert_p = vmax_h, c_req_h, alert_h
                d, mx, my = _pair_edge_distance(hk, hf, ok, of)
                if d >= alert_p - 1e-9:
                    continue
                prev = best_by_pair.get(pair_key)
                if prev is None or (d, mx, my) < (prev[0], prev[1], prev[2]):
                    best_by_pair[pair_key] = (d, mx, my, vmax_p, c_req_p, alert_p)
        margin_pct = int(round((tight_factor - 1.0) * 100.0))
        for (hn, on), (d, mx, my, vmax, c_req, alert_lim) in sorted(best_by_pair.items()):
            if d < c_req - 1e-9:
                fails += 1
                findings.append(
                    _make_finding(
                        "HV_CLEARANCE_VIOLATION",
                        "hv_clearance_mounting",
                        "FAIL",
                        "pcb",
                        f"Edge-to-edge clearance {d:.3f} mm between HV net '{hn}' and '{on}' on {lyr} is below IPC-2221B minimum {c_req:.3f} mm ({vmax:.1f} V, {'coated' if coated else 'uncoated'}).",
                        f"Increase spacing between '{hn}' and '{on}' to >= {c_req:.3f} mm (or apply conformal coating where appropriate).",
                        "verified_reference",
                        "IPC-2221B Table 6-1 (via pcb_trace_calc.py)",
                        net=hn,
                        references=[on],
                        location_mm=(mx, my),
                        layer=lyr,
                        measured=d,
                        limit=c_req,
                        unit="mm",
                    )
                )
            elif vmax > 30.0 and d < alert_lim - 1e-9:
                cautions += 1
                findings.append(
                    _make_finding(
                        "HV_CLEARANCE_TIGHT_MARGIN",
                        "hv_clearance_mounting",
                        "CAUTION",
                        "pcb",
                        f"Edge-to-edge clearance {d:.3f} mm between HV net '{hn}' and '{on}' on {lyr} meets {c_req:.3f} mm but lacks {margin_pct}% margin ({alert_lim:.4f} mm) at {vmax:.1f} V.",
                        f"Increase spacing to >= {alert_lim:.3f} mm for manufacturing/contamination margin.",
                        "initial_estimate",
                        f"IPC-2221B Table 6-1 + {margin_pct}% margin guard",
                        net=hn,
                        references=[on],
                        location_mm=(mx, my),
                        layer=lyr,
                        measured=d,
                        limit=alert_lim,
                        unit="mm",
                    )
                )

    # MountingHole CFRP / HV checks (AABB-pruned exact minimum distance)
    all_hv_with_boxes: list[tuple[tuple[float, float, float, float], str, str, Any]] = [
        entry for entries in hv_boxes_by_layer.values() for entry in entries
    ]
    for mh in mounting_holes:
        mh_pads = mh.pads if mh.pads else []
        for mp in mh_pads:
            if mp.net in hv_nets:
                checks += 1
                fails += 1
                findings.append(
                    _make_finding(
                        "MOUNTING_HOLE_ON_HV_NET",
                        "hv_clearance_mounting",
                        "FAIL",
                        "pcb",
                        f"MountingHole '{mh.ref}' pad '{mp.pad_num}' is electrically tied to HV net '{mp.net}'.",
                        "Isolate mounting holes from high-voltage nets to prevent short circuits through standoffs or CFRP frames.",
                        "verified_reference",
                        "rules/kicad-pcb-safety.md",
                        net=mp.net,
                        references=[mh.ref],
                        location_mm=(mp.x, mp.y),
                        measured=0.0,
                        limit=carbon_fail,
                        unit="mm",
                    )
                )
        if not carbon_frame:
            continue
        r_hole = max((max(mp.size_x, mp.size_y, mp.drill) * 0.5 for mp in mh_pads), default=1.6)
        hx = mh_pads[0].x if mh_pads else mh.x
        hy = mh_pads[0].y if mh_pads else mh.y
        mh_box = (hx - r_hole, hy - r_hole, hx + r_hole, hy + r_hole)
        best_dist = float("inf")
        best_loc: tuple[float, float] = (hx, hy)
        best_net = ""
        best_vmax = default_v
        for hv_box, hn, hk, hf in all_hv_with_boxes:
            if _aabb_min_dist(mh_box, hv_box) >= best_dist:
                continue
            d, mx, my = _feature_distance_to_pt(hk, hf, hx, hy, r_hole)
            if d < best_dist:
                ncfg = _lookup_power_net_cfg(hn, power_nets_cfg)
                best_dist = d
                best_loc = (mx, my)
                best_net = hn
                best_vmax = float(ncfg.get("v_max_v", default_v))
        if best_net:
            checks += 1
            _, c_uncoated = required_clearance(best_vmax, "F.Cu")
            fail_lim = max(carbon_fail, c_uncoated)
            if best_dist < fail_lim - 1e-9:
                fails += 1
                findings.append(
                    _make_finding(
                        "CARBON_MOUNTING_HOLE_VBAT_CLEARANCE",
                        "hv_clearance_mounting",
                        "FAIL",
                        "pcb",
                        f"MountingHole '{mh.ref}' is only {best_dist:.3f} mm from HV net '{best_net}' on CFRP frame (minimum {fail_lim:.3f} mm).",
                        f"Move HV copper >= {carbon_caution:.2f} mm away from mounting holes or add insulating nylon washers/keep-out.",
                        "initial_estimate",
                        "CFRP conductive frame clearance estimate + IPC-2221B uncoated floor",
                        net=best_net,
                        references=[mh.ref],
                        location_mm=best_loc,
                        measured=best_dist,
                        limit=fail_lim,
                        unit="mm",
                    )
                )
            elif best_dist < carbon_caution - 1e-9:
                cautions += 1
                findings.append(
                    _make_finding(
                        "CARBON_MOUNTING_HOLE_STANDOFF_MARGIN",
                        "hv_clearance_mounting",
                        "CAUTION",
                        "pcb",
                        f"MountingHole '{mh.ref}' clearance {best_dist:.3f} mm to HV net '{best_net}' is below standoff margin {carbon_caution:.3f} mm.",
                        f"Keep >= {carbon_caution:.2f} mm keep-out around M2/M3 screw heads and standoffs on carbon frames.",
                        "initial_estimate",
                        "M2/M3 screw head / standoff clearance estimate",
                        net=best_net,
                        references=[mh.ref],
                        location_mm=best_loc,
                        measured=best_dist,
                        limit=carbon_caution,
                        unit="mm",
                    )
                )

    c_req_ref, c_unc_ref = required_clearance(default_v, "F.Cu")
    return {
        "status": _category_status(fails, cautions, True),
        "checks_evaluated": checks,
        "fail_count": fails,
        "caution_count": cautions,
        "metrics": {
            "v_max_v_default": default_v,
            "coated": coated,
            "carbon_frame": carbon_frame,
            "required_external_clearance_mm": c_req_ref,
            "required_external_uncoated_mm": c_unc_ref,
            "mounting_holes_count": len(mounting_holes),
            "hv_nets": sorted(hv_nets),
        },
    }


def _audit_i2c_pullups(
    sch: Schematic | None,
    bus_standard: str,
    include_autopilot: bool,
    i2c_mode: str,
    thresholds: dict[str, Any],
    findings: list[dict[str, Any]],
) -> dict[str, Any]:
    if sch is None:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    i2c_nets: dict[str, tuple[str, str]] = {}
    for nname in sorted(sch.nets):
        if nname.startswith("__net_"):
            continue
        m = I2C_NET_RE.match(nname)
        if m:
            bus_key = f"{m.group(1)}I2C{m.group(2)}{m.group(4)}"
            i2c_nets[nname] = (bus_key, m.group(3).upper())
            continue
        m2 = I2C_PLAIN_RE.match(nname)
        if m2:
            bus_key = f"I2C{m2.group(2)}"
            i2c_nets[nname] = (bus_key, m2.group(1).upper())

    if not i2c_nets:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    vdd = float(thresholds["i2c_vdd_v"])
    c_bus = float(thresholds["i2c_bus_cap_pf"])
    vol_max = float(thresholds["i2c_vol_max_v"])
    iol_ma = float(thresholds["i2c_iol_ma"])
    ap_pullup = float(thresholds["autopilot_i2c_pullup_ohm"])
    asym_pct = float(thresholds["i2c_asymmetry_pct"])
    vbat_max = float(thresholds["vbat_max_v"])

    add_ap = include_autopilot or bus_standard in ("ds009", "ds010")
    rp_min_exact, rp_max_exact = _exact_i2c_window(vdd, c_bus, i2c_mode, vol_max, iol_ma)

    fails = 0
    cautions = 0
    checks = 0
    dnp_ignored: list[str] = []
    bus_results: dict[str, dict[str, float]] = {}
    net_metrics: dict[str, Any] = {}

    for net, (bus_key, line_kind) in sorted(i2c_nets.items()):
        pullups_ohm: list[float] = []
        pullup_refs: list[str] = []
        for sym in sch.symbols:
            if not _is_resistor_sym(sym):
                continue
            pair = _symbol_two_pin_nets(sym)
            if pair is None or net not in pair:
                continue
            other = pair[1] if pair[0] == net else pair[0]
            if not _is_supply_net(other, vbat_max):
                continue
            if sym.is_dnp:
                dnp_ignored.append(sym.ref)
                continue
            rail_v = _supply_voltage_v(other, vbat_max)
            checks += 1
            if rail_v is not None and rail_v > vdd + 0.5:
                fails += 1
                findings.append(
                    _make_finding(
                        "I2C_PULLUP_VOLTAGE_DOMAIN_MISMATCH",
                        "i2c_pullups",
                        "FAIL",
                        "sch",
                        f"Pull-up '{sym.ref}' on I2C net '{net}' connects to '{other}' ({rail_v:.1f} V > {vdd:.1f} V domain).",
                        f"Tie I2C pull-up to {vdd:.1f} V domain or insert bidirectional level shifter.",
                        "verified_reference",
                        "TI-SLVA689A",
                        net=net,
                        references=[sym.ref],
                        location_mm=(sym.x, sym.y),
                        measured=rail_v,
                        limit=vdd,
                        unit="V",
                    )
                )
            r_ohm = parse_resistance_ohm(sym.value)
            if r_ohm is not None:
                pullups_ohm.append(r_ohm)
                pullup_refs.append(sym.ref)

        if add_ap:
            pullups_ohm.append(ap_pullup)
            pullup_refs.append("AUTOPILOT_INTERNAL")

        checks += 1
        if not pullups_ohm:
            cautions += 1
            findings.append(
                _make_finding(
                    "I2C_NO_PULLUP_DETECTED",
                    "i2c_pullups",
                    "CAUTION",
                    "sch",
                    f"No pull-up resistor detected on I2C net '{net}'.",
                    f"Add a pull-up within [{rp_min_exact:.2f}, {rp_max_exact:.2f}] ohm (or confirm autopilot internal 1.5 kOhm pull-up via --bus-standard ds009).",
                    "verified_reference",
                    "TI-SLVA689A",
                    net=net,
                    limit=rp_max_exact,
                    unit="ohm",
                )
            )
            net_metrics[net] = {"pullups_ohm": [], "refs": [], "r_eq_ohm": None}
            continue

        if 0.0 in pullups_ohm:
            r_eq = 0.0
            in_window = False
        else:
            existing_csv = ",".join(f"{r:.6f}" for r in pullups_ohm)
            calc = calc_i2c(vdd, c_bus, i2c_mode, vol_max=vol_max, iol_ma=iol_ma, existing_pullups_ohm=existing_csv)
            r_eq = 1.0 / sum(1.0 / r for r in pullups_ohm)
            in_window = bool(calc["existing_in_window"])
        bus_results.setdefault(bus_key, {})[line_kind] = r_eq

        net_metrics[net] = {
            "pullups_ohm": [_round_clean(r, 2) for r in pullups_ohm],
            "refs": pullup_refs,
            "r_eq_ohm": _round_clean(r_eq, 2),
            "rp_min_ohm": _round_clean(rp_min_exact, 2),
            "rp_max_ohm": _round_clean(rp_max_exact, 2),
            "in_window": in_window,
            "autopilot_pullup_included": add_ap,
        }
        if r_eq < rp_min_exact - 1e-9:
            fails += 1
            findings.append(
                _make_finding(
                    "I2C_PULLUP_BELOW_RP_MIN",
                    "i2c_pullups",
                    "FAIL",
                    "sch",
                    f"Cumulative parallel pull-up on '{net}' is {r_eq:.2f} ohm ({pullup_refs}), below Rp(min) = {rp_min_exact:.2f} ohm.",
                    "Remove duplicate external pull-ups (remember DS-009/DS-010 autopilots embed 1.5 kOhm).",
                    "verified_reference",
                    "TI-SLVA689A + DS-009/DS-010",
                    net=net,
                    references=pullup_refs,
                    measured=r_eq,
                    limit=rp_min_exact,
                    unit="ohm",
                )
            )
        elif r_eq > rp_max_exact + 1e-9:
            fails += 1
            findings.append(
                _make_finding(
                    "I2C_PULLUP_ABOVE_RP_MAX",
                    "i2c_pullups",
                    "FAIL",
                    "sch",
                    f"Cumulative parallel pull-up on '{net}' is {r_eq:.2f} ohm ({pullup_refs}), above Rp(max) = {rp_max_exact:.2f} ohm for C_bus={c_bus:.0f} pF.",
                    f"Lower pull-up resistance into [{rp_min_exact:.2f}, {rp_max_exact:.2f}] ohm or reduce bus capacitance.",
                    "verified_reference",
                    "TI-SLVA689A",
                    net=net,
                    references=pullup_refs,
                    measured=r_eq,
                    limit=rp_max_exact,
                    unit="ohm",
                )
            )

    for bus_key, lines in sorted(bus_results.items()):
        if "SCL" in lines and "SDA" in lines:
            r_scl, r_sda = lines["SCL"], lines["SDA"]
            denom = max(r_scl, r_sda)
            if denom <= 0.0:
                continue
            diff_pct = abs(r_scl - r_sda) / denom * 100.0
            checks += 1
            if diff_pct > asym_pct:
                cautions += 1
                findings.append(
                    _make_finding(
                        "I2C_ASYMMETRIC_PULLUPS",
                        "i2c_pullups",
                        "CAUTION",
                        "sch",
                        f"I2C bus '{bus_key}' pull-ups are asymmetric: SCL={r_scl:.2f} ohm vs SDA={r_sda:.2f} ohm ({diff_pct:.1f}% > {asym_pct:.1f}%).",
                        "Match SCL and SDA effective pull-up resistances for balanced rise times.",
                        "initial_estimate",
                        "Bus rise-time symmetry heuristic",
                        net=bus_key,
                        measured=diff_pct,
                        limit=asym_pct,
                        unit="%",
                    )
                )

    return {
        "status": _category_status(fails, cautions, True),
        "checks_evaluated": checks,
        "fail_count": fails,
        "caution_count": cautions,
        "metrics": {
            "mode": i2c_mode,
            "vdd_v": vdd,
            "bus_cap_pf": c_bus,
            "i2c_iol_ma": iol_ma,
            "rp_min_ohm": _round_clean(rp_min_exact, 2),
            "rp_max_ohm": _round_clean(rp_max_exact, 2),
            "autopilot_pullup_included": add_ap,
            "autopilot_pullup_ohm": ap_pullup if add_ap else None,
            "dnp_ignored_references": sorted(set(dnp_ignored)),
            "by_net": net_metrics,
        },
    }


def _audit_mcu_decoupling_an4488(
    sch: Schematic | None,
    mcu_requested: str,
    mcu_effective: str,
    thresholds: dict[str, Any],
    findings: list[dict[str, Any]],
    notes: list[str],
) -> dict[str, Any]:
    if sch is None:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    logical_syms = _merge_multi_unit_symbols(sch.symbols)
    # Tier 1: known MCU families (prevents sensors like ICM-42688-P with VDD pin from hijacking audit)
    mcu_syms = [
        s for s in logical_syms
        if not s.is_power and not s.is_dnp
        and MCU_SYMBOL_RE.search(f"{s.value} {s.lib_id}")
    ]
    # Tier 2 fallback: only if no known MCU symbol matched, excluding known non-MCU ICs
    if not mcu_syms:
        min_vdd_pins = 1 if mcu_requested != "auto" else 2
        mcu_syms = [
            s for s in logical_syms
            if not s.is_power and not s.is_dnp
            and not NON_MCU_IC_RE.search(f"{s.value} {s.lib_id}")
            and (
                any(
                    p.name.upper().startswith("VDDA") or re.match(r"^VCAP_?\d*$", p.name.upper())
                    for p in s.pins
                )
                or sum(1 for p in s.pins if re.match(r"^VDD(?:_\d+|\d*)$", p.name.upper())) >= min_vdd_pins
            )
        ]
    if not mcu_syms:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    mcu_syms = sorted(mcu_syms, key=lambda s: (s.ref, s.lib_id, s.value))
    strict_ferrite = bool(thresholds["strict_vdda_ferrite"])
    vbat_max = float(thresholds["vbat_max_v"])
    fails = 0
    cautions = 0
    checks = 0
    dnp_ignored: list[str] = []

    # Collect non-DNP capacitors connected to GND/VSSA
    caps_to_gnd: list[tuple[str, float, SchSymbol]] = []  # (other_net, cap_f, sym)
    for sym in sch.symbols:
        if not _is_cap_sym(sym):
            continue
        pair = _symbol_two_pin_nets(sym)
        if pair is None:
            continue
        n1, n2 = pair
        if _is_gnd_net(n1) and not _is_gnd_net(n2):
            other = n2
        elif _is_gnd_net(n2) and not _is_gnd_net(n1):
            other = n1
        else:
            continue
        if sym.is_dnp:
            dnp_ignored.append(sym.ref)
            continue
        c_f = parse_capacitance_f(sym.value)
        if c_f is not None:
            caps_to_gnd.append((other, c_f, sym))

    def has_100nf(net_set: set[str]) -> list[str]:
        return [s.ref for on, cf, s in caps_to_gnd if on in net_set and 80e-9 <= cf <= 150e-9]

    def has_1uf(net_set: set[str]) -> list[str]:
        return [s.ref for on, cf, s in caps_to_gnd if on in net_set and 0.8e-6 <= cf <= 2.2e-6]

    def has_bulk(net_set: set[str]) -> list[str]:
        return [s.ref for on, cf, s in caps_to_gnd if on in net_set and cf >= 4.7e-6]

    def has_vcap(net_set: set[str]) -> list[str]:
        return [s.ref for on, cf, s in caps_to_gnd if on in net_set and 1.8e-6 <= cf <= 4.7e-6]

    mcus_metrics: list[dict[str, Any]] = []
    mcu_vdd_info: list[tuple[SchSymbol, set[str], int, bool]] = []
    skipped_f4_refs: list[str] = []

    for mcu in mcu_syms:
        sym_mcu_eff = _detect_symbol_mcu_family(mcu) if mcu_requested == "auto" else mcu_requested
        vdd_pins = [p for p in mcu.pins if re.match(r"^VDD(?:_\d+|\d*)$", p.name.upper()) or p.name.upper() == "VDD"]
        vdda_pins = [p for p in mcu.pins if p.name.upper().startswith("VDDA")]
        vref_pins = [p for p in mcu.pins if p.name.upper() in ("VREF+", "VREFP", "VREF_POS")]
        vcap_pins = [p for p in mcu.pins if re.match(r"^VCAP_?\d*$", p.name.upper())]
        pa0_pins = [p for p in mcu.pins if p.name.upper() in ("PA0", "PA0-WKUP", "PA0_WKUP")]

        vdd_nets = {p.net for p in vdd_pins if p.net}
        vdda_nets = {p.net for p in vdda_pins if p.net}
        vref_nets = {p.net for p in vref_pins if p.net}

        vdd_100nf = has_100nf(vdd_nets)
        vdd_bulk = has_bulk(vdd_nets)
        vdd_failed = False

        if vdd_pins:
            checks += 1
            if len(vdd_100nf) < len(vdd_pins):
                fails += 1
                vdd_failed = True
                findings.append(
                    _make_finding(
                        "MCU_VDD_INSUFFICIENT_100NF_DECOUPLING",
                        "mcu_decoupling_an4488",
                        "FAIL",
                        "sch",
                        f"MCU '{mcu.ref}' has {len(vdd_pins)} VDD pin(s) but only {len(vdd_100nf)} decoupling cap(s) (~100 nF) on VDD->GND.",
                        f"Place one 100 nF ceramic capacitor close to each VDD/VSS pin pair (need >= {len(vdd_pins)}).",
                        "verified_reference",
                        "STM32-AN4488 Rev 7",
                        net=",".join(sorted(vdd_nets)),
                        references=[mcu.ref, *vdd_100nf],
                        location_mm=(mcu.x, mcu.y),
                        measured=float(len(vdd_100nf)),
                        limit=float(len(vdd_pins)),
                        unit="count",
                    )
                )
            checks += 1
            if not vdd_bulk:
                cautions += 1
                findings.append(
                    _make_finding(
                        "MCU_VDD_NO_BULK_CAP",
                        "mcu_decoupling_an4488",
                        "CAUTION",
                        "sch",
                        f"MCU '{mcu.ref}' VDD rail lacks a bulk capacitor (>= 4.7 uF).",
                        "Add a 4.7 uF - 10 uF bulk capacitor on VDD to absorb transient currents.",
                        "initial_estimate",
                        "STM32-AN4488 Rev 7 (bulk decoupling)",
                        net=",".join(sorted(vdd_nets)),
                        references=[mcu.ref],
                        location_mm=(mcu.x, mcu.y),
                        measured=0.0,
                        limit=4.7,
                        unit="uF",
                    )
                )

        mcu_vdd_info.append((mcu, vdd_nets, len(vdd_pins), vdd_failed))

        vdda_100nf: list[str] = []
        vdda_1uf: list[str] = []
        vdda_ferrite: list[str] = []
        if vdda_nets:
            vdda_100nf = has_100nf(vdda_nets)
            vdda_1uf = has_1uf(vdda_nets)
            checks += 1
            if not vdda_100nf or not vdda_1uf:
                fails += 1
                missing = []
                if not vdda_100nf:
                    missing.append("100 nF")
                if not vdda_1uf:
                    missing.append("1 uF")
                findings.append(
                    _make_finding(
                        "MCU_VDDA_MISSING_DECOUPLING",
                        "mcu_decoupling_an4488",
                        "FAIL",
                        "sch",
                        f"MCU '{mcu.ref}' VDDA rail is missing required decoupling capacitor(s): {', '.join(missing)}.",
                        "Add both 100 nF and 1 uF ceramic capacitors between VDDA and VSSA/GND.",
                        "verified_reference",
                        "STM32-AN4488 Rev 7",
                        net=",".join(sorted(vdda_nets)),
                        references=[mcu.ref, *vdda_100nf, *vdda_1uf],
                        location_mm=(mcu.x, mcu.y),
                    )
                )
            elif strict_ferrite:
                for sym in sch.symbols:
                    if not _is_ferrite_or_inductor(sym) or sym.is_dnp:
                        continue
                    pair = _symbol_two_pin_nets(sym)
                    if pair is None:
                        continue
                    if (pair[0] in vdda_nets and pair[1] in vdd_nets) or (pair[1] in vdda_nets and pair[0] in vdd_nets):
                        vdda_ferrite.append(sym.ref)
                checks += 1
                if not vdda_ferrite:
                    cautions += 1
                    findings.append(
                        _make_finding(
                            "MCU_VDDA_NO_FERRITE_BEAD",
                            "mcu_decoupling_an4488",
                            "CAUTION",
                            "sch",
                            f"MCU '{mcu.ref}' VDDA rail has 100 nF + 1 uF decoupling but no series ferrite bead/inductor from VDD.",
                            "Insert a ferrite bead between VDD and VDDA (recommended noise filtering per AN4488 Rev 7).",
                            "initial_estimate",
                            "STM32-AN4488 Rev 7 (optional ferrite bead)",
                            net=",".join(sorted(vdda_nets)),
                            references=[mcu.ref],
                            location_mm=(mcu.x, mcu.y),
                        )
                    )

        distinct_vref = vref_nets - vdda_nets
        if distinct_vref:
            checks += 1
            if not has_100nf(distinct_vref) or not has_1uf(distinct_vref):
                cautions += 1
                findings.append(
                    _make_finding(
                        "MCU_VREF_MISSING_DECOUPLING",
                        "mcu_decoupling_an4488",
                        "CAUTION",
                        "sch",
                        f"MCU '{mcu.ref}' VREF+ rail ({','.join(sorted(distinct_vref))}) is missing 100 nF + 1 uF decoupling.",
                        "Decouple VREF+ with 100 nF + 1 uF capacitors to VSSA/GND.",
                        "verified_reference",
                        "STM32-AN4488 Rev 7",
                        net=",".join(sorted(distinct_vref)),
                        references=[mcu.ref],
                        location_mm=(mcu.x, mcu.y),
                    )
                )

        f4_applied = sym_mcu_eff == "stm32f4"
        if f4_applied:
            for vp in vcap_pins:
                checks += 1
                vcaps = has_vcap({vp.net}) if vp.net else []
                if not vcaps:
                    fails += 1
                    findings.append(
                        _make_finding(
                            "STM32F4_VCAP_MISSING_CAP",
                            "mcu_decoupling_an4488",
                            "FAIL",
                            "sch",
                            f"STM32F4 '{mcu.ref}' pin '{vp.name}' (net '{vp.net}') lacks required regulator cap (1.8-4.7 uF to GND).",
                            "Add a low-ESR 2.2 uF (or 4.7 uF single-VCAP) ceramic capacitor to GND per AN4488.",
                            "verified_reference",
                            "STM32-AN4488 Rev 7 (STM32F4 only)",
                            net=vp.net,
                            references=[mcu.ref],
                            location_mm=(vp.x, vp.y),
                            measured=0.0,
                            limit=2.2,
                            unit="uF",
                        )
                    )
            for p0 in pa0_pins:
                if p0.net and _is_supply_net(p0.net, vbat_max):
                    checks += 1
                    cautions += 1
                    findings.append(
                        _make_finding(
                            "STM32F4_PA0_DIRECT_SUPPLY_TIE",
                            "mcu_decoupling_an4488",
                            "CAUTION",
                            "sch",
                            f"STM32F4 '{mcu.ref}' pin '{p0.name}' is tied directly to supply rail '{p0.net}'.",
                            "Avoid tying PA0 directly to a supply rail without current limiting per STM32-AN4488.",
                            "verified_reference",
                            "STM32-AN4488 Rev 7 (STM32F4 only)",
                            net=p0.net,
                            references=[mcu.ref],
                            location_mm=(p0.x, p0.y),
                        )
                    )
        else:
            skipped_f4_refs.append(f"{mcu.ref}:{sym_mcu_eff}")

        mcus_metrics.append({
            "mcu_ref": mcu.ref,
            "mcu_value": mcu.value,
            "mcu_effective": sym_mcu_eff,
            "f4_rules_applied": f4_applied,
            "vdd_pin_count": len(vdd_pins),
            "vdd_100nf_caps": sorted(vdd_100nf),
            "vdd_bulk_caps": sorted(vdd_bulk),
            "vdda_100nf_caps": sorted(vdda_100nf),
            "vdda_1uf_caps": sorted(vdda_1uf),
            "vdda_ferrite_beads": sorted(vdda_ferrite),
        })

    # Shared-rail aggregate 100 nF decoupling budget check across multiple MCUs
    if len(mcu_vdd_info) > 1:
        dsu = _DSU()
        for idx, (_, vnets, vp_cnt, _) in enumerate(mcu_vdd_info):
            if vp_cnt <= 0 or not vnets:
                continue
            dsu.find(("mcu", idx))
            for vn in sorted(vnets):
                dsu.union(("mcu", idx), ("net", vn))
        grouped: dict[Any, list[int]] = {}
        for idx, (_, vnets, vp_cnt, _) in enumerate(mcu_vdd_info):
            if vp_cnt <= 0 or not vnets:
                continue
            grouped.setdefault(dsu.find(("mcu", idx)), []).append(idx)
        for root_key in sorted(grouped, key=lambda rk: grouped[rk][0]):
            idxs = grouped[root_key]
            if len(idxs) < 2:
                continue
            if any(mcu_vdd_info[i][3] for i in idxs):
                continue
            shared_nets: set[str] = set()
            total_vdd_pins = 0
            group_refs: list[str] = []
            for i in idxs:
                m_sym, vnets, vp_cnt, _ = mcu_vdd_info[i]
                shared_nets |= vnets
                total_vdd_pins += vp_cnt
                group_refs.append(m_sym.ref)
            group_caps = sorted(has_100nf(shared_nets))
            checks += 1
            if len(group_caps) < total_vdd_pins:
                fails += 1
                findings.append(
                    _make_finding(
                        "MCU_VDD_INSUFFICIENT_100NF_DECOUPLING",
                        "mcu_decoupling_an4488",
                        "FAIL",
                        "sch",
                        f"Shared VDD rail(s) ({','.join(sorted(shared_nets))}) across MCUs {sorted(group_refs)} have {total_vdd_pins} combined VDD pin(s) but only {len(group_caps)} decoupling cap(s) (~100 nF) on VDD->GND.",
                        f"Place one 100 nF ceramic capacitor close to each VDD/VSS pin pair across all MCUs (need >= {total_vdd_pins}).",
                        "verified_reference",
                        "STM32-AN4488 Rev 7",
                        net=",".join(sorted(shared_nets)),
                        references=sorted([*group_refs, *group_caps]),
                        location_mm=(mcu_vdd_info[idxs[0]][0].x, mcu_vdd_info[idxs[0]][0].y),
                        measured=float(len(group_caps)),
                        limit=float(total_vdd_pins),
                        unit="count",
                    )
                )

    any_f4_applied = any(m["f4_rules_applied"] for m in mcus_metrics)
    if not any_f4_applied:
        notes.append(
            f"STM32F4-specific AN4488 pin rules (VCAP1/2, PA0) skipped because effective MCU family is '{mcu_effective}'."
        )
    elif skipped_f4_refs:
        notes.append(
            f"STM32F4-specific AN4488 pin rules (VCAP1/2, PA0) skipped for non-STM32F4 MCU(s): {', '.join(skipped_f4_refs)}."
        )

    primary = mcus_metrics[0]
    return {
        "status": _category_status(fails, cautions, True),
        "checks_evaluated": checks,
        "fail_count": fails,
        "caution_count": cautions,
        "metrics": {
            "mcu_ref": primary["mcu_ref"],
            "mcu_value": primary["mcu_value"],
            "mcu_effective": primary["mcu_effective"],
            "f4_rules_applied": any_f4_applied,
            "mcu_count": len(mcus_metrics),
            "vdd_pin_count": primary["vdd_pin_count"],
            "vdd_100nf_caps": primary["vdd_100nf_caps"],
            "vdd_bulk_caps": primary["vdd_bulk_caps"],
            "vdda_100nf_caps": primary["vdda_100nf_caps"],
            "vdda_1uf_caps": primary["vdda_1uf_caps"],
            "vdda_ferrite_beads": primary["vdda_ferrite_beads"],
            "mcus": mcus_metrics,
            "dnp_ignored_references": sorted(set(dnp_ignored)),
        },
    }


def _audit_rf_gnss_esd_impedance(
    sch: Schematic | None,
    pcb: PcbBoard | None,
    thresholds: dict[str, Any],
    power_nets_cfg: dict[str, Any],
    findings: list[dict[str, Any]],
) -> dict[str, Any]:
    sch_rf_nets: set[str] = set()
    logical_sch_syms: list[SchSymbol] = []
    if sch is not None:
        logical_sch_syms = _merge_multi_unit_symbols(sch.symbols)
        for nname in sorted(sch.nets):
            if RF_NET_RE.search(nname):
                sch_rf_nets.add(nname)
        has_ublox = any(UBLOX_SYMBOL_RE.search(f"{s.value} {s.lib_id}") for s in logical_sch_syms if not s.is_dnp)
    else:
        has_ublox = False

    pcb_rf_nets: set[str] = set()
    usb_pairs: dict[str, dict[str, str]] = {}
    eth_pairs: dict[str, dict[str, str]] = {}
    if pcb is not None:
        all_pcb_nets = {s.net for s in pcb.segments if s.net} | set(pcb.nets.values())
        for n in sorted(all_pcb_nets):
            if not n:
                continue
            if RF_NET_RE.search(n):
                pcb_rf_nets.add(n)
            mu = USB_PAIR_RE.match(n)
            if mu:
                tok = (mu.group(2) or mu.group(3)).upper()
                pol = "P" if tok in ("DP", "D+", "P", "+") else "N"
                usb_pairs.setdefault(mu.group(1), {})[pol] = n
            me = ETH_PAIR_RE.match(n)
            if me:
                sub = me.group(2)
                key = f"{me.group(1)}_{sub.upper()}" if sub else me.group(1)
                pol = "P" if me.group(3).upper() in ("P", "+") else "N"
                eth_pairs.setdefault(key, {})[pol] = n

    if not sch_rf_nets and not pcb_rf_nets and not usb_pairs and not eth_pairs and not has_ublox:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    rf_fail_mm = float(thresholds["rf_switching_fail_mm"])
    rf_caution_mm = float(thresholds["rf_switching_caution_mm"])
    imp_tol = float(thresholds["impedance_tol_pct"])
    usb_skew_max = float(thresholds["usb_skew_max_mm"])
    eth_skew_max = float(thresholds["eth_skew_max_mm"])

    fails = 0
    cautions = 0
    checks = 0
    imp_metrics: dict[str, Any] = {}

    # Schematic ESD checks
    if sch is not None and sch_rf_nets:
        for rnet in sorted(sch_rf_nets):
            low_cap_esd: list[str] = []
            high_cap_tvs: list[str] = []
            for sym in logical_sch_syms:
                if sym.is_dnp or sym.is_power:
                    continue
                cnets = _symbol_connected_nets(sym)
                if rnet not in cnets:
                    continue
                blob = f"{sym.value} {sym.lib_id}"
                if HIGH_CAP_TVS_RE.search(blob):
                    high_cap_tvs.append(sym.ref)
                elif LOW_CAP_ESD_RE.search(blob) and any(_is_gnd_net(x) for x in cnets):
                    low_cap_esd.append(sym.ref)
            checks += 1
            if high_cap_tvs:
                fails += 1
                findings.append(
                    _make_finding(
                        "RF_GNSS_HIGH_CAP_ESD_PART",
                        "rf_gnss_esd_impedance",
                        "FAIL",
                        "sch",
                        f"RF/GNSS net '{rnet}' uses high-capacitance TVS part(s) {sorted(high_cap_tvs)} that will detune/attenuate RF.",
                        "Replace with ultra-low-capacitance RF ESD diode (e.g., PESD0402-140, ~0.25 pF).",
                        "verified_reference",
                        "u-blox ZED-F9P UBX-18010802 §8.9",
                        net=rnet,
                        references=sorted(high_cap_tvs),
                    )
                )
            elif not low_cap_esd:
                cautions += 1
                findings.append(
                    _make_finding(
                        "RF_GNSS_MISSING_ESD_PROTECTION",
                        "rf_gnss_esd_impedance",
                        "CAUTION",
                        "sch",
                        f"RF/GNSS net '{rnet}' has no low-capacitance RF ESD diode to GND.",
                        "Add ultra-low-capacitance ESD protection (e.g., PESD0402-140, 0.25 pF) near the antenna connector.",
                        "verified_reference",
                        "u-blox ZED-F9P UBX-18010802 §8.9",
                        net=rnet,
                    )
                )

    # PCB noise separation & impedance / skew checks
    if pcb is not None:
        noisy_by_layer: dict[str, list[tuple[str, Any, tuple[float, float, float, float]]]] = {}
        for s in pcb.segments:
            if _is_copper_layer(s.layer) and _is_noisy_net_name(s.net, power_nets_cfg):
                noisy_by_layer.setdefault(s.layer, []).append(("seg", s, _feature_aabb("seg", s)))
        for v in pcb.vias:
            if not _is_noisy_net_name(v.net, power_nets_cfg):
                continue
            vbox = _feature_aabb("via", v)
            for lyr in _expand_via_layers(v.layers, pcb.copper_layers):
                noisy_by_layer.setdefault(lyr, []).append(("via", v, vbox))
        for fp in pcb.footprints:
            for p in fp.pads:
                if not _is_noisy_net_name(p.net, power_nets_cfg):
                    continue
                pbox = _feature_aabb("pad", p)
                for lyr in _pad_effective_copper_layers(p, pcb.copper_layers):
                    noisy_by_layer.setdefault(lyr, []).append(("pad", p, pbox))
        noisy_grids: dict[str, _SpatialGrid] = {
            lyr: _SpatialGrid([item[2] for item in items], cell_size=max(5.0, rf_caution_mm))
            for lyr, items in noisy_by_layer.items()
        }
        for rnet in sorted(pcb_rf_nets):
            rf_segs = [s for s in pcb.segments if s.net == rnet and _is_copper_layer(s.layer)]
            if not rf_segs:
                continue
            best_d = float("inf")
            best_loc = (0.5 * (rf_segs[0].x1 + rf_segs[0].x2), 0.5 * (rf_segs[0].y1 + rf_segs[0].y2))
            best_noise_net = ""
            best_lyr = rf_segs[0].layer
            rf_with_boxes = [(rs, _feature_aabb("seg", rs)) for rs in rf_segs]
            for rs, rbox in rf_with_boxes:
                items = noisy_by_layer.get(rs.layer)
                if not items:
                    continue
                grid = noisy_grids[rs.layer]
                for idx in grid.query_radius(rbox, rf_caution_mm):
                    nkind, nfeat, nbox = items[idx]
                    if _aabb_min_dist(rbox, nbox) >= best_d:
                        continue
                    d, mx, my = _pair_edge_distance("seg", rs, nkind, nfeat)
                    if d < best_d:
                        best_d, best_loc, best_noise_net, best_lyr = d, (mx, my), nfeat.net, rs.layer
            if not best_noise_net:
                # Fallback: AABB-pruned exact minimum distance when all noisy nets lie beyond rf_caution_mm
                for rs, rbox in rf_with_boxes:
                    items = noisy_by_layer.get(rs.layer)
                    if not items:
                        continue
                    for nkind, nfeat, nbox in items:
                        if _aabb_min_dist(rbox, nbox) >= best_d:
                            continue
                        d, mx, my = _pair_edge_distance("seg", rs, nkind, nfeat)
                        if d < best_d:
                            best_d, best_loc, best_noise_net, best_lyr = d, (mx, my), nfeat.net, rs.layer
            if best_noise_net:
                checks += 1
                if best_d < rf_fail_mm - 1e-9:
                    fails += 1
                    findings.append(
                        _make_finding(
                            "RF_TOO_CLOSE_TO_SWITCHING_NOISE",
                            "rf_gnss_esd_impedance",
                            "FAIL",
                            "pcb",
                            f"RF net '{rnet}' is only {best_d:.3f} mm from noisy net '{best_noise_net}' on {best_lyr} (< {rf_fail_mm:.3f} mm).",
                            f"Route RF/GNSS traces >= {rf_caution_mm:.1f} mm away from switching/power nodes with solid ground shielding.",
                            "initial_estimate",
                            "UBX-18010802 §8.9 isolation heuristic",
                            net=rnet,
                            references=[best_noise_net],
                            location_mm=best_loc,
                            layer=best_lyr,
                            measured=best_d,
                            limit=rf_fail_mm,
                            unit="mm",
                        )
                    )
                elif best_d < rf_caution_mm - 1e-9:
                    cautions += 1
                    findings.append(
                        _make_finding(
                            "RF_MARGINAL_SEPARATION_FROM_NOISE",
                            "rf_gnss_esd_impedance",
                            "CAUTION",
                            "pcb",
                            f"RF net '{rnet}' clearance {best_d:.3f} mm from noisy net '{best_noise_net}' on {best_lyr} is below {rf_caution_mm:.3f} mm.",
                            f"Increase separation from high di/dt traces to >= {rf_caution_mm:.1f} mm.",
                            "initial_estimate",
                            "UBX-18010802 §8.9 isolation heuristic",
                            net=rnet,
                            references=[best_noise_net],
                            location_mm=best_loc,
                            layer=best_lyr,
                            measured=best_d,
                            limit=rf_caution_mm,
                            unit="mm",
                        )
                    )

        has_hs_nets = bool(pcb_rf_nets or usb_pairs or eth_pairs)
        h_mm = pcb.stackup.dielectric_thickness_mm
        eps_r = pcb.stackup.epsilon_r
        if has_hs_nets and (h_mm is None or eps_r is None):
            checks += 1
            cautions += 1
            findings.append(
                _make_finding(
                    "STACKUP_MISSING_IMPEDANCE_DATA",
                    "rf_gnss_esd_impedance",
                    "CAUTION",
                    "pcb",
                    "PCB has RF/USB/Ethernet nets but (setup (stackup ...)) lacks dielectric thickness or epsilon_r.",
                    "Define dielectric thickness and epsilon_r in KiCad stackup to enable 50/90/100 ohm checks (DS-010).",
                    "verified_reference",
                    "DS-010 Pixhawk Autopilot Bus Standard",
                )
            )
        elif has_hs_nets and h_mm is not None and eps_r is not None:
            for rnet in sorted(pcb_rf_nets):
                rf_segs = [s for s in pcb.segments if s.net == rnet and s.layer in ("F.Cu", "B.Cu")]
                if not rf_segs:
                    continue
                t_mm = pcb.stackup.copper_thickness_mm.get(rf_segs[0].layer, 0.035)
                w_mm = min(s.width for s in rf_segs)
                z0, ood, reason = _ipc2141_microstrip_z0(w_mm, h_mm, t_mm, eps_r)
                checks += 1
                if ood or z0 is None:
                    cautions += 1
                    imp_metrics[rnet] = {
                        "target_ohm": 50.0,
                        "width_mm": _round_clean(w_mm, 4),
                        "z_calc_ohm": None,
                        "out_of_validity_domain": True,
                        "reason": reason,
                    }
                    findings.append(
                        _make_finding(
                            "IMPEDANCE_OUT_OF_MODEL_DOMAIN",
                            "rf_gnss_esd_impedance",
                            "CAUTION",
                            "pcb",
                            f"RF net '{rnet}' geometry is outside IPC-2141 first-order validity domain: {reason}",
                            "Verify controlled 50 ohm impedance with a 2D field solver (e.g., KiCad calculator / Polar Si9000).",
                            "initial_estimate",
                            "IPC-2141 domain guard",
                            net=rnet,
                            layer=rf_segs[0].layer,
                            measured=w_mm,
                            unit="mm",
                        )
                    )
                else:
                    dev_pct = abs(z0 - 50.0) / 50.0 * 100.0
                    imp_metrics[rnet] = {
                        "target_ohm": 50.0,
                        "width_mm": _round_clean(w_mm, 4),
                        "z_calc_ohm": _round_clean(z0, 2),
                        "deviation_pct": _round_clean(dev_pct, 2),
                        "out_of_validity_domain": False,
                    }
                    if dev_pct > imp_tol:
                        cautions += 1
                        findings.append(
                            _make_finding(
                                "IMPEDANCE_OUT_OF_TOLERANCE",
                                "rf_gnss_esd_impedance",
                                "CAUTION",
                                "pcb",
                                f"RF net '{rnet}' estimated Z0={z0:.1f} ohm deviates {dev_pct:.1f}% from DS-010 50 ohm target (> {imp_tol:.1f}%).",
                                "Adjust RF trace width/stackup dielectric height for 50 ohm single-ended impedance.",
                                "verified_reference",
                                "DS-010 (50 ohm target) + IPC-2141 1st-order",
                                net=rnet,
                                layer=rf_segs[0].layer,
                                measured=z0,
                                limit=50.0,
                                unit="ohm",
                            )
                        )

            for label, pairs, z_target in (("USB", usb_pairs, 90.0), ("ETH", eth_pairs, 100.0)):
                for pname, pnets in sorted(pairs.items()):
                    if "P" not in pnets or "N" not in pnets:
                        continue
                    psegs = [s for s in pcb.segments if s.net == pnets["P"] and s.layer in ("F.Cu", "B.Cu")]
                    nsegs = [s for s in pcb.segments if s.net == pnets["N"] and s.layer in ("F.Cu", "B.Cu")]
                    if not psegs or not nsegs:
                        continue
                    t_mm = pcb.stackup.copper_thickness_mm.get(psegs[0].layer, 0.035)
                    w_mm = min(min(s.width for s in psegs), min(s.width for s in nsegs))
                    # Estimate edge-to-edge gap between pair segments on same layer
                    best_gap = float("inf")
                    for ps in psegs:
                        for ns in nsegs:
                            if ps.layer == ns.layer:
                                d, _, _ = _pair_edge_distance("seg", ps, "seg", ns)
                                if d < best_gap:
                                    best_gap = d
                    z0, ood, reason = _ipc2141_microstrip_z0(w_mm, h_mm, t_mm, eps_r)
                    checks += 1
                    if ood or z0 is None or not math.isfinite(best_gap) or best_gap <= 1e-6:
                        cautions += 1
                        imp_metrics[pname] = {
                            "target_ohm": z_target,
                            "width_mm": _round_clean(w_mm, 4),
                            "z_calc_ohm": None,
                            "out_of_validity_domain": True,
                            "reason": reason or "Differential pair gap not measurable on same external layer.",
                        }
                        findings.append(
                            _make_finding(
                                "IMPEDANCE_OUT_OF_MODEL_DOMAIN",
                                "rf_gnss_esd_impedance",
                                "CAUTION",
                                "pcb",
                                f"{label} pair '{pname}' outside IPC-2141 first-order validity domain: {reason or 'gap unavailable'}",
                                f"Verify {z_target:.0f} ohm differential impedance with a 2D field solver.",
                                "initial_estimate",
                                "IPC-2141 domain guard",
                                net=pname,
                                measured=w_mm,
                                unit="mm",
                            )
                        )
                    else:
                        z_diff = 2.0 * z0 * (1.0 - 0.48 * math.exp(-0.96 * best_gap / h_mm))
                        dev_pct = abs(z_diff - z_target) / z_target * 100.0
                        imp_metrics[pname] = {
                            "target_ohm": z_target,
                            "width_mm": _round_clean(w_mm, 4),
                            "gap_mm": _round_clean(best_gap, 4),
                            "z_calc_ohm": _round_clean(z_diff, 2),
                            "deviation_pct": _round_clean(dev_pct, 2),
                            "out_of_validity_domain": False,
                        }
                        if dev_pct > imp_tol:
                            cautions += 1
                            findings.append(
                                _make_finding(
                                    "IMPEDANCE_OUT_OF_TOLERANCE",
                                    "rf_gnss_esd_impedance",
                                    "CAUTION",
                                    "pcb",
                                    f"{label} pair '{pname}' estimated Z_diff={z_diff:.1f} ohm deviates {dev_pct:.1f}% from {z_target:.0f} ohm target.",
                                    f"Tune trace width/spacing for {z_target:.0f} ohm differential impedance (DS-010).",
                                    "verified_reference",
                                    f"DS-010 ({z_target:.0f} ohm diff) + IPC-2141 1st-order",
                                    net=pname,
                                    measured=z_diff,
                                    limit=z_target,
                                    unit="ohm",
                                )
                            )

        # Differential pair skew checks
        for pname, pnets in sorted(usb_pairs.items()):
            if "P" in pnets and "N" in pnets:
                skew = abs(_net_total_length_mm(pcb, pnets["P"]) - _net_total_length_mm(pcb, pnets["N"]))
                checks += 1
                if skew > usb_skew_max:
                    cautions += 1
                    findings.append(
                        _make_finding(
                            "DIFF_PAIR_SKEW_EXCEEDED",
                            "rf_gnss_esd_impedance",
                            "CAUTION",
                            "pcb",
                            f"USB pair '{pname}' intra-pair length skew is {skew:.3f} mm (> {usb_skew_max:.3f} mm).",
                            f"Length-match USB pair within {usb_skew_max:.2f} mm.",
                            "initial_estimate",
                            "USB 2.0 routing guideline",
                            net=pname,
                            measured=skew,
                            limit=usb_skew_max,
                            unit="mm",
                        )
                    )
        for pname, pnets in sorted(eth_pairs.items()):
            if "P" in pnets and "N" in pnets:
                skew = abs(_net_total_length_mm(pcb, pnets["P"]) - _net_total_length_mm(pcb, pnets["N"]))
                checks += 1
                if skew > eth_skew_max:
                    cautions += 1
                    findings.append(
                        _make_finding(
                            "DIFF_PAIR_SKEW_EXCEEDED",
                            "rf_gnss_esd_impedance",
                            "CAUTION",
                            "pcb",
                            f"Ethernet pair '{pname}' intra-pair length skew is {skew:.3f} mm (> {eth_skew_max:.3f} mm).",
                            f"Length-match Ethernet pair within {eth_skew_max:.2f} mm.",
                            "initial_estimate",
                            "100BASE-TX routing guideline",
                            net=pname,
                            measured=skew,
                            limit=eth_skew_max,
                            unit="mm",
                        )
                    )

    return {
        "status": _category_status(fails, cautions, True),
        "checks_evaluated": checks,
        "fail_count": fails,
        "caution_count": cautions,
        "metrics": {
            "sch_rf_nets": sorted(sch_rf_nets),
            "pcb_rf_nets": sorted(pcb_rf_nets),
            "impedance": imp_metrics,
        },
    }


def _is_mounting_or_shield_pin(pin: SchPinInstance) -> bool:
    """Anchored match for mechanical/mounting/shield connector pins (never matches SDA/SCL/SWDIO/SHDN)."""
    return bool(
        MOUNT_PIN_NUM_RE.fullmatch(pin.number.strip())
        or MOUNT_PIN_NAME_RE.fullmatch(pin.name.strip())
    )


def _audit_can_connectors_buses(
    sch: Schematic | None,
    pcb: PcbBoard | None,
    thresholds: dict[str, Any],
    findings: list[dict[str, Any]],
) -> dict[str, Any]:
    can_pairs_sch: dict[str, dict[str, str]] = {}
    can_pairs_pcb: dict[str, dict[str, str]] = {}
    jst_gh_syms: list[SchSymbol] = []
    vbat_max = float(thresholds["vbat_max_v"])
    can_skew_max = float(thresholds["can_skew_max_mm"])

    if sch is not None:
        for nname in sorted(sch.nets):
            if nname.startswith("__net_"):
                continue
            mc = CAN_NET_RE.match(nname)
            if mc:
                pol = "H" if mc.group(3).upper() in ("H", "HIGH", "P") else "L"
                can_pairs_sch.setdefault(f"{mc.group(1)}CAN{mc.group(2)}", {})[pol] = nname
        for sym in _merge_multi_unit_symbols(sch.symbols):
            if sym.is_dnp or sym.is_power:
                continue
            blob = f"{sym.footprint} {sym.value} {sym.lib_id}"
            if JST_GH_RE.search(blob):
                jst_gh_syms.append(sym)

    if pcb is not None:
        for nname in sorted({s.net for s in pcb.segments if s.net}):
            mc = CAN_NET_RE.match(nname)
            if mc:
                pol = "H" if mc.group(3).upper() in ("H", "HIGH", "P") else "L"
                can_pairs_pcb.setdefault(f"{mc.group(1)}CAN{mc.group(2)}", {})[pol] = nname

    if not can_pairs_sch and not can_pairs_pcb and not jst_gh_syms:
        return {"status": "NOT_APPLICABLE", "checks_evaluated": 0, "fail_count": 0, "caution_count": 0, "metrics": {}}

    fails = 0
    cautions = 0
    checks = 0
    dnp_ignored: list[str] = []
    can_metrics: dict[str, Any] = {}

    if sch is not None:
        for bus_key, pnets in sorted(can_pairs_sch.items()):
            if "H" not in pnets or "L" not in pnets:
                continue
            nh, nl = pnets["H"], pnets["L"]
            term_values: list[float] = []
            term_details: list[dict[str, Any]] = []
            term_refs: list[str] = []

            # Split termination adjacency: intermediate net -> resistors to nh / nl
            mid_to_h: dict[str, list[tuple[str, float]]] = {}
            mid_to_l: dict[str, list[tuple[str, float]]] = {}

            for sym in sch.symbols:
                if not _is_resistor_sym(sym):
                    continue
                pair = _symbol_two_pin_nets(sym)
                if pair is None:
                    continue
                a, b = pair
                if sym.is_dnp:
                    if nh in (a, b) or nl in (a, b):
                        dnp_ignored.append(sym.ref)
                    continue
                r_ohm = parse_resistance_ohm(sym.value)
                if r_ohm is None:
                    continue
                # Direct 120 ohm (110..130 ohm) or over-terminated (< 90 ohm) resistor between CAN_H and CAN_L
                if {a, b} == {nh, nl} and (110.0 <= r_ohm <= 130.0 or 0.0 < r_ohm < 90.0):
                    term_values.append(r_ohm)
                    term_refs.append(sym.ref)
                    term_details.append({"kind": "direct", "refs": [sym.ref], "r_eq_ohm": _round_clean(r_ohm, 2)})
                    continue
                # Split termination legs (55..65 ohm each) to an intermediate non-rail/non-GND net
                if 55.0 <= r_ohm <= 65.0:
                    if nh in (a, b) and nl not in (a, b):
                        mid = b if a == nh else a
                        if not _is_gnd_net(mid) and not _is_supply_net(mid, vbat_max):
                            mid_to_h.setdefault(mid, []).append((sym.ref, r_ohm))
                    elif nl in (a, b) and nh not in (a, b):
                        mid = b if a == nl else a
                        if not _is_gnd_net(mid) and not _is_supply_net(mid, vbat_max):
                            mid_to_l.setdefault(mid, []).append((sym.ref, r_ohm))

            # Pair up split legs per intermediate node N_mid (preserving nodes that also have split cap to GND)
            for mid in sorted(set(mid_to_h) & set(mid_to_l)):
                h_legs = sorted(mid_to_h[mid], key=lambda item: item[0])
                l_legs = sorted(mid_to_l[mid], key=lambda item: item[0])
                pair_count = min(len(h_legs), len(l_legs))
                for idx in range(pair_count):
                    r_a_ref, r_a = h_legs[idx]
                    r_b_ref, r_b = l_legs[idx]
                    r_split = r_a + r_b
                    term_values.append(r_split)
                    term_refs.extend([r_a_ref, r_b_ref])
                    term_details.append({
                        "kind": "split",
                        "mid_net": mid,
                        "refs": [r_a_ref, r_b_ref],
                        "r_eq_ohm": _round_clean(r_split, 2),
                    })

            r_eq = (1.0 / sum(1.0 / r for r in term_values)) if term_values else None
            can_metrics[bus_key] = {
                "can_h": nh,
                "can_l": nl,
                "termination_count": len(term_values),
                "terminations": term_details,
                "r_eq_ohm": _round_clean(r_eq, 2) if r_eq is not None else None,
            }
            checks += 1
            if not term_values:
                cautions += 1
                findings.append(
                    _make_finding(
                        "CAN_NO_TERMINATION_DETECTED",
                        "can_connectors_buses",
                        "CAUTION",
                        "sch",
                        f"CAN bus '{bus_key}' has no 120 ohm (or 60+60 ohm split) termination detected on this board.",
                        "Confirm bus termination exists at both physical ends of the linear DroneCAN bus.",
                        "verified_reference",
                        "DS-009 / drone-bus-specs.md",
                        net=bus_key,
                    )
                )
            elif len(term_values) > 1 or (r_eq is not None and r_eq < 90.0):
                fails += 1
                findings.append(
                    _make_finding(
                        "CAN_DOUBLE_TERMINATION",
                        "can_connectors_buses",
                        "FAIL",
                        "sch",
                        f"CAN bus '{bus_key}' has {len(term_values)} termination network(s) in parallel (R_eq = {r_eq:.2f} ohm < 90 ohm).",
                        "Keep only one 120 ohm (or 60+60 ohm split) termination at each physical bus end.",
                        "verified_reference",
                        "DS-009 / drone-bus-specs.md",
                        net=bus_key,
                        references=sorted(set(term_refs)),
                        measured=r_eq,
                        limit=90.0,
                        unit="ohm",
                    )
                )

        # JST-GH Pixhawk connector polarity check (skip DEBUG/SWD and mechanical/shield pins)
        for sym in jst_gh_syms:
            signal_pins = [p for p in sym.pins if not _is_mounting_or_shield_pin(p)]
            label_blob = f"{sym.value} {sym.props.get('Description', '')} {' '.join(p.net for p in signal_pins)}".upper()
            if "DEBUG" in label_blob or "SWD" in label_blob:
                continue
            pin_map = {p.number: p.net for p in signal_pins}
            num_pins = len(signal_pins)
            if num_pins not in (4, 6, 10):
                continue
            p1_net = pin_map.get("1", "")
            last_net = pin_map.get(str(num_pins), "")
            if not p1_net and not last_net:
                continue
            checks += 1
            p1_is_gnd = _is_gnd_net(p1_net)
            last_is_5v = (_supply_voltage_v(last_net, vbat_max) or 0.0) >= 4.5
            if p1_is_gnd or last_is_5v:
                fails += 1
                findings.append(
                    _make_finding(
                        "JST_GH_PIN1_POLARITY_SWAP",
                        "can_connectors_buses",
                        "FAIL",
                        "sch",
                        f"JST-GH {num_pins}P connector '{sym.ref}' appears reversed (Pin 1='{p1_net}', Pin {num_pins}='{last_net}').",
                        "Verify Pixhawk DS-009 convention: Pin 1 is +5V and last pin is GND on TELEM/CAN/I2C/GPS JST-GH ports.",
                        "verified_reference",
                        "DS-009 Pixhawk Connector Standard / drone-bus-specs.md",
                        net=p1_net or last_net,
                        references=[sym.ref],
                        location_mm=(sym.x, sym.y),
                    )
                )

    if pcb is not None:
        for bus_key, pnets in sorted(can_pairs_pcb.items()):
            if "H" in pnets and "L" in pnets:
                skew = abs(_net_total_length_mm(pcb, pnets["H"]) - _net_total_length_mm(pcb, pnets["L"]))
                checks += 1
                if skew > can_skew_max:
                    cautions += 1
                    findings.append(
                        _make_finding(
                            "CAN_PAIR_SKEW_EXCEEDED",
                            "can_connectors_buses",
                            "CAUTION",
                            "pcb",
                            f"CAN pair '{bus_key}' intra-pair length skew is {skew:.3f} mm (> {can_skew_max:.3f} mm).",
                            f"Length-match CAN_H and CAN_L within {can_skew_max:.1f} mm.",
                            "initial_estimate",
                            "DroneCAN / CAN FD routing heuristic",
                            net=bus_key,
                            measured=skew,
                            limit=can_skew_max,
                            unit="mm",
                        )
                    )

    return {
        "status": _category_status(fails, cautions, True),
        "checks_evaluated": checks,
        "fail_count": fails,
        "caution_count": cautions,
        "metrics": {
            "can_buses": can_metrics,
            "jst_gh_connectors": sorted(s.ref for s in jst_gh_syms),
            "dnp_ignored_references": sorted(set(dnp_ignored)),
        },
    }


# ---------------------------------------------------------------------------
# Config Loading, Top-Level Audit, Inspect & Formatting
# ---------------------------------------------------------------------------


def _load_config(config_path: str | None) -> dict[str, Any]:
    if not config_path:
        return {}
    raw = _read_limited_text(config_path, MAX_FILE_MB_DEFAULT, "config")
    def _reject_const(tok: str) -> Any:
        raise AuditError(f"Non-finite JSON constant in config: {tok}")
    try:
        data = json.loads(raw, parse_constant=_reject_const)
    except json.JSONDecodeError as exc:
        raise AuditError(f"Invalid JSON in config '{config_path}': {exc}") from exc
    if not isinstance(data, dict):
        raise AuditError("Config JSON root must be an object")
    unknown = sorted(set(data.keys()) - CONFIG_ALLOWED_KEYS)
    if unknown:
        raise AuditError(f"Unknown config key(s): {', '.join(unknown)}")
    if "thresholds" in data:
        th = data["thresholds"]
        if not isinstance(th, dict):
            raise AuditError("Config 'thresholds' must be an object")
        bad_th = sorted(set(th.keys()) - set(THRESHOLD_SPECS.keys()))
        if bad_th:
            raise AuditError(f"Unknown threshold key(s) in config: {', '.join(bad_th)}")
        strictly_positive_keys = (
            "vbat_current_a",
            "temp_rise_c",
            "via_amp_a",
            "i2c_vdd_v",
            "i2c_bus_cap_pf",
            "i2c_iol_ma",
            "autopilot_i2c_pullup_ohm",
            "impedance_tol_pct",
        )
        parsed_th: dict[str, Any] = {}
        for k, v in th.items():
            if k == "strict_vdda_ferrite":
                if not isinstance(v, bool):
                    raise AuditError(f"Threshold '{k}' must be a boolean")
                parsed_th[k] = v
            else:
                num = _parse_finite_float(v, f"thresholds.{k}")
                if num < 0.0 or (k in strictly_positive_keys and num == 0.0):
                    raise AuditError(f"Threshold '{k}' out of valid range: {num}")
                if k == "hv_tight_margin_factor" and num <= 1.0:
                    raise AuditError(f"Threshold 'hv_tight_margin_factor' must be > 1.0 (got {num})")
                if k == "i2c_asymmetry_pct" and num > 100.0:
                    raise AuditError(f"Threshold 'i2c_asymmetry_pct' must be in [0, 100] (got {num})")
                parsed_th[k] = num
        eff_carbon_fail = float(parsed_th.get("carbon_mounting_fail_mm", THRESHOLD_SPECS["carbon_mounting_fail_mm"]["default"]))
        eff_carbon_caut = float(parsed_th.get("carbon_mounting_caution_mm", THRESHOLD_SPECS["carbon_mounting_caution_mm"]["default"]))
        if eff_carbon_caut < eff_carbon_fail:
            raise AuditError(
                f"Config carbon_mounting_caution_mm ({eff_carbon_caut}) must be >= carbon_mounting_fail_mm ({eff_carbon_fail})"
            )
        eff_rf_fail = float(parsed_th.get("rf_switching_fail_mm", THRESHOLD_SPECS["rf_switching_fail_mm"]["default"]))
        eff_rf_caut = float(parsed_th.get("rf_switching_caution_mm", THRESHOLD_SPECS["rf_switching_caution_mm"]["default"]))
        if eff_rf_caut < eff_rf_fail:
            raise AuditError(
                f"Config rf_switching_caution_mm ({eff_rf_caut}) must be >= rf_switching_fail_mm ({eff_rf_fail})"
            )
        eff_i2c_vdd = float(parsed_th.get("i2c_vdd_v", THRESHOLD_SPECS["i2c_vdd_v"]["default"]))
        eff_i2c_vol = float(parsed_th.get("i2c_vol_max_v", THRESHOLD_SPECS["i2c_vol_max_v"]["default"]))
        if eff_i2c_vdd <= eff_i2c_vol:
            raise AuditError(
                f"Config i2c_vdd_v ({eff_i2c_vdd}) must be > i2c_vol_max_v ({eff_i2c_vol})"
            )
    if "power_nets" in data:
        pn = data["power_nets"]
        if not isinstance(pn, dict):
            raise AuditError("Config 'power_nets' must be an object")
        for nname, spec in pn.items():
            if not isinstance(spec, dict):
                raise AuditError(f"power_nets.{nname} must be an object")
            bad_pk = sorted(set(spec.keys()) - {"current_a", "v_max_v"})
            if bad_pk:
                raise AuditError(f"Unknown key(s) in power_nets.{nname}: {', '.join(bad_pk)}")
            if "current_a" in spec and _parse_finite_float(spec["current_a"], f"power_nets.{nname}.current_a") <= 0.0:
                raise AuditError(f"power_nets.{nname}.current_a must be > 0")
            if "v_max_v" in spec and _parse_finite_float(spec["v_max_v"], f"power_nets.{nname}.v_max_v") < 0.0:
                raise AuditError(f"power_nets.{nname}.v_max_v must be >= 0")
    if "copper_oz" in data and data["copper_oz"] is not None:
        if _parse_finite_float(data["copper_oz"], "copper_oz") <= 0.0:
            raise AuditError("Config 'copper_oz' must be > 0")
    if "mcu" in data and data["mcu"] not in VALID_MCU_VALUES:
        raise AuditError(f"Invalid config 'mcu': {data['mcu']!r}")
    if "bus_standard" in data and data["bus_standard"] not in VALID_BUS_STANDARDS:
        raise AuditError(f"Invalid config 'bus_standard': {data['bus_standard']!r}")
    if "schema_version" in data and not isinstance(data["schema_version"], str):
        raise AuditError("Config 'schema_version' must be a string")
    if "coated" in data and not isinstance(data["coated"], bool):
        raise AuditError("Config 'coated' must be a boolean")
    if "carbon_frame" in data and not isinstance(data["carbon_frame"], bool):
        raise AuditError("Config 'carbon_frame' must be a boolean")
    return data


def _build_thresholds(cfg: dict[str, Any], args: argparse.Namespace) -> tuple[dict[str, Any], dict[str, Any]]:
    effective: dict[str, Any] = {k: spec["default"] for k, spec in THRESHOLD_SPECS.items()}
    mode_default_iol = I2C_MODE_SPECS[args.i2c_mode][1]
    cfg_th = cfg.get("thresholds", {}) if isinstance(cfg.get("thresholds"), dict) else {}
    for k, v in cfg_th.items():
        effective[k] = v if isinstance(v, bool) else _parse_finite_float(v, k)
    if args.i2c_iol_ma is None and "i2c_iol_ma" not in cfg_th:
        effective["i2c_iol_ma"] = mode_default_iol

    cli_map = {
        "vbat_current_a": args.vbat_current_a,
        "vbat_max_v": args.vbat_max_v,
        "temp_rise_c": args.temp_rise_c,
        "via_amp_a": args.via_amp_a,
        "i2c_vdd_v": args.i2c_vdd,
        "i2c_bus_cap_pf": args.i2c_bus_cap_pf,
        "i2c_vol_max_v": args.i2c_vol_max,
        "i2c_iol_ma": args.i2c_iol_ma,
        "autopilot_i2c_pullup_ohm": args.autopilot_i2c_pullup_ohm,
        "carbon_mounting_fail_mm": args.carbon_clearance_mm,
    }
    for k, val in cli_map.items():
        if val is not None:
            effective[k] = val

    if float(effective["i2c_vdd_v"]) <= float(effective["i2c_vol_max_v"]):
        raise AuditError(
            f"i2c_vdd_v ({effective['i2c_vdd_v']}) must be > i2c_vol_max_v ({effective['i2c_vol_max_v']})"
        )
    if args.carbon_clearance_mm is not None and float(effective["carbon_mounting_caution_mm"]) < float(effective["carbon_mounting_fail_mm"]):
        effective["carbon_mounting_caution_mm"] = float(effective["carbon_mounting_fail_mm"])

    used: dict[str, Any] = {}
    for k, spec in THRESHOLD_SPECS.items():
        val = effective[k]
        dflt = mode_default_iol if k == "i2c_iol_ma" else spec["default"]
        used[k] = {
            "value": val,
            "default": dflt,
            "overridden": val != dflt,
            "unit": spec["unit"],
            "formula": spec["formula"],
            "provenance": spec["provenance"],
            "source": spec["source"],
            "override_key": spec["override_key"],
        }
    return effective, used


def _load_inputs(
    pcb_arg: str | None,
    sch_arg: str | None,
    max_file_mb: float,
    max_depth: int,
    fmt: str,
) -> tuple[PcbBoard | None, Schematic | None]:
    if not pcb_arg and not sch_arg:
        raise AuditError("Provide at least one of --pcb or --sch")
    if pcb_arg == "-" and sch_arg == "-":
        raise AuditError("Cannot read both --pcb and --sch from stdin ('-') simultaneously")

    pcb: PcbBoard | None = None
    sch: Schematic | None = None

    if pcb_arg:
        text = _read_limited_text(pcb_arg, max_file_mb, "pcb")
        tree = parse_sexpr(text, max_depth=max_depth)
        if fmt == "sch":
            raise AuditError("--format sch conflicts with --pcb")
        if pcb_arg == "-" and fmt == "auto":
            kind = _detect_root_kind(tree)
            if kind != "pcb":
                raise AuditError(f"Expected root tag 'kicad_pcb' on --pcb -, got 'kicad_sch'")
        pcb = parse_pcb(tree)

    if sch_arg:
        text = _read_limited_text(sch_arg, max_file_mb, "sch")
        tree = parse_sexpr(text, max_depth=max_depth)
        if fmt == "pcb":
            raise AuditError("--format pcb conflicts with --sch")
        if sch_arg == "-" and fmt == "auto":
            kind = _detect_root_kind(tree)
            if kind != "sch":
                raise AuditError(f"Expected root tag 'kicad_sch' on --sch -, got 'kicad_pcb'")
        sch = parse_sch(tree)

    return pcb, sch


def run_audit(args: argparse.Namespace) -> dict[str, Any]:
    cfg = _load_config(args.config)
    pcb, sch = _load_inputs(args.pcb, args.sch, args.max_file_mb, args.max_depth, args.format)

    thresholds, thresholds_used = _build_thresholds(cfg, args)
    power_nets_cfg = dict(cfg.get("power_nets", {})) if isinstance(cfg.get("power_nets"), dict) else {}
    if args.copper_oz is not None or cfg.get("copper_oz") is not None:
        power_nets_cfg["_explicit_copper_oz"] = True

    mcu_req = args.mcu if args.mcu is not None else cfg.get("mcu", "auto")
    mcu_det = _detect_mcu_family(sch)
    mcu_eff = mcu_det if mcu_req == "auto" else mcu_req

    bus_std = args.bus_standard if args.bus_standard is not None else cfg.get("bus_standard", "auto")
    coated = bool(args.coated) if args.coated else bool(cfg.get("coated", False))
    if args.carbon_frame is not None:
        carbon_frame = bool(args.carbon_frame)
    else:
        carbon_frame = bool(cfg.get("carbon_frame", True))

    copper_oz, copper_src = _detect_copper_oz(pcb, args.copper_oz, cfg.get("copper_oz"))
    include_ap = bool(args.include_autopilot_i2c_pullup) or (args.autopilot_i2c_pullup_ohm is not None)

    findings: list[dict[str, Any]] = []
    notes: list[str] = [
        "Read-only static S-expression audit; does not replace full KiCad ERC/DRC (kicad-cli).",
    ]
    if sch is not None and sch.unlinked_symbols:
        notes.append(f"Symbols missing lib_symbols definitions (no pins inferred): {', '.join(sch.unlinked_symbols)}")
    if sch is not None and sch.sheets:
        sheet_labels = [s.file or s.name or f"sheet_{i + 1}" for i, s in enumerate(sch.sheets)]
        notes.append(
            f"Schematic contains {len(sch.sheets)} hierarchical child sheet(s) ({', '.join(sheet_labels)}) "
            "not traversed by single-file audit; audit each sub-sheet individually."
        )
        findings.append(
            _make_finding(
                "SCH_HIERARCHICAL_SHEETS_UNAUDITED",
                "schematic_hierarchy",
                "CAUTION",
                "sch",
                f"Schematic references {len(sch.sheets)} hierarchical child sheet(s) ({', '.join(sheet_labels)}) that were not audited in this single-file pass.",
                "Run kicad_audit.py on each child .kicad_sch file (or flatten/export hierarchy) to avoid unverified sub-circuits.",
                "verified_reference",
                "KiCad hierarchical schematic format",
                references=sheet_labels,
            )
        )

    categories: dict[str, Any] = {
        "power_traces_vias": _audit_power_traces_vias(pcb, copper_oz, thresholds, power_nets_cfg, findings),
        "hv_clearance_mounting": _audit_hv_clearance_mounting(
            pcb, copper_oz, coated, carbon_frame, thresholds, power_nets_cfg, findings
        ),
        "i2c_pullups": _audit_i2c_pullups(sch, bus_std, include_ap, args.i2c_mode, thresholds, findings),
        "mcu_decoupling_an4488": _audit_mcu_decoupling_an4488(sch, mcu_req, mcu_eff, thresholds, findings, notes),
        "rf_gnss_esd_impedance": _audit_rf_gnss_esd_impedance(sch, pcb, thresholds, power_nets_cfg, findings),
        "can_connectors_buses": _audit_can_connectors_buses(sch, pcb, thresholds, findings),
    }

    sev_rank = {"FAIL": 0, "CAUTION": 1}
    findings.sort(
        key=lambda f: (
            sev_rank.get(f["severity"], 9),
            f["category"],
            f["rule_id"],
            f["net"] or "",
            tuple(f["references"]),
            f["location_mm"]["x"] if f["location_mm"] else 0.0,
            f["location_mm"]["y"] if f["location_mm"] else 0.0,
        )
    )

    fail_count = sum(1 for f in findings if f["severity"] == "FAIL")
    caution_count = sum(1 for f in findings if f["severity"] == "CAUTION")
    by_cat = {k: categories[k]["status"] for k in CATEGORY_ORDER}
    cat_pass = sum(1 for s in by_cat.values() if s == "PASS")
    cat_caut = sum(1 for s in by_cat.values() if s == "CAUTION")
    cat_fail = sum(1 for s in by_cat.values() if s == "FAIL")
    cat_na = sum(1 for s in by_cat.values() if s == "NOT_APPLICABLE")

    if fail_count > 0:
        verdict = "FAIL"
    elif caution_count > 0:
        verdict = "CAUTION"
    else:
        verdict = "PASS"

    return _sanitize_json({
        "schema_version": SCHEMA_VERSION,
        "phase_scope": PHASE_SCOPE,
        "verdict": verdict,
        "inputs": {
            "pcb_path": args.pcb,
            "pcb_version": pcb.version if pcb else None,
            "sch_path": args.sch,
            "sch_version": sch.version if sch else None,
            "sch_sheet_count": len(sch.sheets) if sch else 0,
            "mcu_requested": mcu_req,
            "mcu_detected": mcu_det,
            "mcu_effective": mcu_eff,
            "bus_standard": bus_std,
            "copper_oz_effective": _round_clean(copper_oz, 4),
            "copper_oz_source": copper_src,
            "carbon_frame": carbon_frame,
            "coated": coated,
        },
        "summary": {
            "total_findings": len(findings),
            "fail_count": fail_count,
            "caution_count": caution_count,
            "categories_passed": cat_pass,
            "categories_caution": cat_caut,
            "categories_fail": cat_fail,
            "categories_not_applicable": cat_na,
            "by_category": by_cat,
        },
        "categories": categories,
        "findings": findings,
        "thresholds_used": thresholds_used,
        "notes": notes,
    })


def run_inspect(args: argparse.Namespace) -> dict[str, Any]:
    pcb, sch = _load_inputs(args.pcb, args.sch, args.max_file_mb, args.max_depth, "auto")
    copper_oz, copper_src = _detect_copper_oz(pcb, None, None)
    mcu_det = _detect_mcu_family(sch)
    out: dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "phase_scope": PHASE_SCOPE,
        "pcb": None,
        "sch": None,
    }
    if pcb is not None:
        out["pcb"] = {
            "version": pcb.version,
            "net_count": len(pcb.nets),
            "segment_count": len(pcb.segments),
            "via_count": len(pcb.vias),
            "zone_count": len(pcb.zones),
            "filled_polygon_count": sum(z.filled_polygon_count for z in pcb.zones),
            "footprint_count": len(pcb.footprints),
            "mounting_hole_count": sum(1 for fp in pcb.footprints if fp.is_mounting_hole),
            "copper_oz_detected": _round_clean(copper_oz, 4),
            "copper_oz_source": copper_src,
            "copper_thickness_mm": pcb.stackup.copper_thickness_mm,
            "dielectric_thickness_mm": pcb.stackup.dielectric_thickness_mm,
            "epsilon_r": pcb.stackup.epsilon_r,
            "nets": sorted(n for n in pcb.nets.values() if n),
        }
    if sch is not None:
        named_nets = sorted(n for n in sch.nets if not n.startswith("__net_"))
        out["sch"] = {
            "version": sch.version,
            "mcu_detected": mcu_det,
            "symbol_count": len(sch.symbols),
            "wire_count": len(sch.wires),
            "junction_count": len(sch.junctions),
            "label_count": len(sch.labels),
            "named_net_count": len(named_nets),
            "named_nets": named_nets,
            "dnp_symbols": sch.dnp_symbols,
            "unlinked_symbols": sch.unlinked_symbols,
            "sheet_count": len(sch.sheets),
            "child_sheets": [{"name": s.name, "file": s.file} for s in sch.sheets],
        }
    return _sanitize_json(out)


def _example_config() -> dict[str, Any]:
    return {
        "schema_version": SCHEMA_VERSION,
        "mcu": "auto",
        "bus_standard": "auto",
        "copper_oz": None,
        "coated": False,
        "carbon_frame": True,
        "power_nets": {
            "VBAT": {"current_a": 30.0, "v_max_v": 25.5},
        },
        "thresholds": {
            k: spec["default"]
            for k, spec in THRESHOLD_SPECS.items()
            if spec["override_key"] is not None
        },
    }


def format_audit_report(res: dict[str, Any]) -> str:
    inp = res["inputs"]
    sm = res["summary"]
    lines = [
        f"=== KiCad S-Expression Audit (Phase 7) — Verdict: {res['verdict']} ===",
        f"MCU Effective : {inp['mcu_effective']} (detected: {inp['mcu_detected']})",
        f"Copper Weight : {inp['copper_oz_effective']} oz ({inp['copper_oz_source']}) | Carbon Frame: {inp['carbon_frame']} | Coated: {inp['coated']}",
        f"Findings      : {sm['total_findings']} total ({sm['fail_count']} FAIL, {sm['caution_count']} CAUTION)",
        "",
        "Categories:",
    ]
    for cat in CATEGORY_ORDER:
        lines.append(f"  - {cat:24s}: {sm['by_category'][cat]}")
    if res["findings"]:
        lines.append("")
        lines.append("Findings:")
        for f in res["findings"]:
            loc_str = ""
            if f["location_mm"] is not None:
                loc_str = f" @ ({f['location_mm']['x']}, {f['location_mm']['y']}) mm"
            net_str = f" [{f['net']}]" if f["net"] else ""
            lines.append(f"  [{f['severity']}] {f['rule_id']}{net_str}{loc_str}: {f['message']}")
    if res["notes"]:
        lines.append("")
        lines.append("Notes:")
        for n in res["notes"]:
            lines.append(f"  - {n}")
    return "\n".join(lines)


def format_inspect_report(res: dict[str, Any]) -> str:
    lines = ["=== KiCad S-Expression Inspect (Phase 7) ==="]
    if res["pcb"] is not None:
        p = res["pcb"]
        lines.extend([
            f"PCB Version   : {p['version']}",
            f"PCB Elements  : {p['footprint_count']} footprints ({p['mounting_hole_count']} mounting holes), {p['segment_count']} segments, {p['via_count']} vias, {p['zone_count']} zones",
            f"PCB Copper    : {p['copper_oz_detected']} oz ({p['copper_oz_source']})",
        ])
    if res["sch"] is not None:
        s = res["sch"]
        lines.extend([
            f"SCH Version   : {s['version']}",
            f"SCH MCU       : {s['mcu_detected']}",
            f"SCH Elements  : {s['symbol_count']} symbols, {s['wire_count']} wires, {s['label_count']} labels, {s['named_net_count']} named nets, {s['sheet_count']} child sheets",
        ])
    return "\n".join(lines)


def format_thresholds_report(specs: dict[str, Any]) -> str:
    lines = ["=== KiCad Audit Thresholds & Provenance ==="]
    for k, s in specs.items():
        ovr = s["override_key"] if s["override_key"] is not None else "fixed"
        lines.append(f"  {k:28s}: {s['default']} {s['unit']} [{s['provenance']}] (override: {ovr})")
    return "\n".join(lines)


def _validate_cli_args(args: argparse.Namespace) -> None:
    for key, val in vars(args).items():
        if isinstance(val, float) and not math.isfinite(val):
            raise AuditError(f"Argument '{key}' must be finite")
    if hasattr(args, "max_file_mb") and args.max_file_mb <= 0.0:
        raise AuditError("--max-file-mb must be > 0")
    if hasattr(args, "max_depth") and args.max_depth < 2:
        raise AuditError("--max-depth must be >= 2")
    if args.cmd == "audit":
        if [args.pcb, args.sch, getattr(args, "config", None)].count("-") > 1:
            raise AuditError("Only one of --pcb, --sch, or --config may read from stdin ('-') simultaneously.")
        if args.copper_oz is not None and args.copper_oz <= 0.0:
            raise AuditError("--copper-oz must be > 0")
        if args.temp_rise_c is not None and args.temp_rise_c <= 0.0:
            raise AuditError("--temp-rise-c must be > 0")
        if args.vbat_current_a is not None and args.vbat_current_a <= 0.0:
            raise AuditError("--vbat-current-a must be > 0")
        if args.vbat_max_v is not None and args.vbat_max_v < 0.0:
            raise AuditError("--vbat-max-v must be >= 0")
        if args.via_amp_a is not None and args.via_amp_a <= 0.0:
            raise AuditError("--via-amp-a must be > 0")
        if args.i2c_vdd is not None and args.i2c_vdd <= 0.0:
            raise AuditError("--i2c-vdd must be > 0")
        if args.i2c_bus_cap_pf is not None and args.i2c_bus_cap_pf <= 0.0:
            raise AuditError("--i2c-bus-cap-pf must be > 0")
        if args.i2c_vol_max is not None and args.i2c_vol_max < 0.0:
            raise AuditError("--i2c-vol-max must be >= 0")
        if args.i2c_iol_ma is not None and args.i2c_iol_ma <= 0.0:
            raise AuditError("--i2c-iol-ma must be > 0")
        if args.autopilot_i2c_pullup_ohm is not None and args.autopilot_i2c_pullup_ohm <= 0.0:
            raise AuditError("--autopilot-i2c-pullup-ohm must be > 0")
        if args.carbon_clearance_mm is not None and args.carbon_clearance_mm < 0.0:
            raise AuditError("--carbon-clearance-mm must be >= 0")


class _CleanArgumentParser(argparse.ArgumentParser):
    def error(self, message: str) -> None:
        raise AuditError(message)


def build_parser() -> argparse.ArgumentParser:
    parser = _CleanArgumentParser(
        description="Read-only pure-stdlib KiCad 6/7/8/9 S-expression auditor (Phase 7 — Module E)."
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    pa = sub.add_parser("audit", help="Run all 6 hardware audit categories on .kicad_pcb and/or .kicad_sch.")
    pa.add_argument("--pcb", help="Path to .kicad_pcb file (or '-' for stdin).")
    pa.add_argument("--sch", help="Path to .kicad_sch file (or '-' for stdin).")
    pa.add_argument("--config", help="Optional JSON configuration & threshold overrides.")
    pa.add_argument("--mcu", choices=VALID_MCU_VALUES)
    pa.add_argument("--bus-standard", choices=VALID_BUS_STANDARDS)
    pa.add_argument("--include-autopilot-i2c-pullup", action="store_true")
    pa.add_argument("--autopilot-i2c-pullup-ohm", type=float)
    pa.add_argument("--i2c-vdd", type=float)
    pa.add_argument("--i2c-mode", choices=tuple(I2C_MODE_SPECS.keys()), default="fast")
    pa.add_argument("--i2c-bus-cap-pf", type=float)
    pa.add_argument("--i2c-vol-max", type=float)
    pa.add_argument("--i2c-iol-ma", type=float)
    pa.add_argument("--vbat-current-a", type=float)
    pa.add_argument("--vbat-max-v", type=float)
    pa.add_argument("--copper-oz", type=float)
    pa.add_argument("--temp-rise-c", type=float)
    pa.add_argument("--via-amp-a", type=float)
    pa.add_argument("--coated", action="store_true")
    cg = pa.add_mutually_exclusive_group()
    cg.add_argument("--carbon-frame", dest="carbon_frame", action="store_true", default=None)
    cg.add_argument("--no-carbon-frame", dest="carbon_frame", action="store_false", default=None)
    pa.add_argument("--carbon-clearance-mm", type=float)
    pa.add_argument("--max-file-mb", type=float, default=MAX_FILE_MB_DEFAULT)
    pa.add_argument("--max-depth", type=int, default=MAX_DEPTH_DEFAULT)
    pa.add_argument("--format", choices=("auto", "pcb", "sch"), default="auto")
    pa.add_argument("--json", action="store_true")

    pi = sub.add_parser("inspect", help="Inspect KiCad file version, stackup, detected MCU, and element counts.")
    pi.add_argument("--pcb", help="Path to .kicad_pcb file (or '-' for stdin).")
    pi.add_argument("--sch", help="Path to .kicad_sch file (or '-' for stdin).")
    pi.add_argument("--max-file-mb", type=float, default=MAX_FILE_MB_DEFAULT)
    pi.add_argument("--max-depth", type=int, default=MAX_DEPTH_DEFAULT)
    pi.add_argument("--json", action="store_true")

    pt = sub.add_parser("thresholds", help="Print audit thresholds, formulas, units, and provenance.")
    pt.add_argument("--json", action="store_true")

    sub.add_parser("example", help="Print a template JSON configuration for --config.")
    return parser


def main() -> int:
    try:
        parser = build_parser()
        args = parser.parse_args()
        _validate_cli_args(args)

        if args.cmd == "example":
            print(json.dumps(_sanitize_json(_example_config()), indent=2, allow_nan=False))
            return 0
        if args.cmd == "thresholds":
            if args.json:
                print(json.dumps(_sanitize_json(THRESHOLD_SPECS), indent=2, allow_nan=False))
            else:
                print(format_thresholds_report(THRESHOLD_SPECS))
            return 0
        if args.cmd == "inspect":
            res = run_inspect(args)
            if args.json:
                print(json.dumps(res, indent=2, allow_nan=False))
            else:
                print(format_inspect_report(res))
            return 0
        res = run_audit(args)
        if args.json:
            print(json.dumps(res, indent=2, allow_nan=False))
        else:
            print(format_audit_report(res))
        return 0
    except (
        AuditError,
        ValueError,
        OverflowError,
        ZeroDivisionError,
        KeyError,
        IndexError,
        AttributeError,
        TypeError,
        OSError,
        UnicodeDecodeError,
        RecursionError,
        json.JSONDecodeError,
    ) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
