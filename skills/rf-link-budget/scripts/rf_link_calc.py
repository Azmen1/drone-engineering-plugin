#!/usr/bin/env python3
"""Pure-stdlib RF link budget, Fresnel zone, radio horizon & GNSS coexistence calculator."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

SCHEMA_VERSION = "1.0"
MAX_JSON_BYTES = 10 * 1024 * 1024

# Fundamental exact physical & geodetic constants
C_LIGHT = 299_792_458.0  # m/s (exact SI)
K_BOLTZMANN = 1.380649e-23  # J/K (exact SI 2019)
EARTH_RADIUS_M = 6_371_000.0  # m (IUGG mean Earth radius)
DEFAULT_EARTH_K_FACTOR = 4.0 / 3.0
FSPL_CONST_KM_MHZ = 20.0 * math.log10(4.0 * math.pi * 1.0e9 / C_LIGHT)  # 32.447783... dB

# GNSS reference bands (MHz) and typical received signal level (dBm)
GNSS_BANDS_MHZ: dict[str, float] = {
    "L1": 1575.42,
    "L2": 1227.60,
    "L5": 1176.45,
}
DEFAULT_GNSS_SIGNAL_DBM = -166.0  # [-167, -165] dBm (analise-referencias.md §3.4)

POLARIZATION_MODES = ("matched", "linear_circular", "linear_angle", "custom")
ENVIRONMENTS = ("rural", "suburban", "urban", "maritime")
REGIONS = ("fcc", "ce", "anatel", "none")

# Non-binding advisory ISM/SRD EIRP reference limits (dBm) per sub-band (MHz).
# Frequencies outside these sub-bands return None (never borrowing another band's limit).
REGULATORY_SUBBANDS: dict[str, list[tuple[float, float, str, float, str]]] = {
    "fcc": [
        (902.0, 928.0, "ISM_900_FCC", 36.0, "FCC Part 15.247 FHSS/DTS advisory reference (30 dBm cond. + 6 dBi)."),
        (2400.0, 2483.5, "ISM_2400_FCC", 36.0, "FCC Part 15.247 advisory reference (30 dBm cond. + 6 dBi)."),
        (5725.0, 5850.0, "ISM_5800_FCC", 36.0, "FCC Part 15.247 / U-NII-3 advisory reference (check exact mode)."),
    ],
    "ce": [
        (863.0, 870.0, "SRD_868_CE", 14.0, "ETSI EN 300 220 advisory SRD 868 MHz reference (25 mW EIRP)."),
        (2400.0, 2483.5, "ISM_2400_CE", 20.0, "ETSI EN 300 328 advisory 2.4 GHz reference (100 mW EIRP)."),
        (5725.0, 5875.0, "SRD_5800_CE", 14.0, "ETSI EN 300 440 advisory 5.8 GHz SRD reference (25 mW EIRP)."),
    ],
    "anatel": [
        (902.0, 907.5, "ISM_900_LOW_ANATEL", 36.0, "Anatel 902-907.5 MHz advisory reference (check current Ato/Resolução)."),
        (915.0, 928.0, "ISM_900_HIGH_ANATEL", 36.0, "Anatel 915-928 MHz advisory reference (check current Ato/Resolução)."),
        (2400.0, 2483.5, "ISM_2400_ANATEL", 36.0, "Anatel 2.4 GHz advisory reference (check current Ato/Resolução)."),
        (5725.0, 5850.0, "ISM_5800_ANATEL", 36.0, "Anatel 5.8 GHz advisory reference (check current Ato/Resolução)."),
    ],
}

# Built-in radio profiles with explicit provenance separating verified references
# from initial estimates requiring manufacturer datasheet verification.
PROFILES: dict[str, dict[str, Any]] = {
    "elrs_915_50hz": {
        "profile_id": "elrs_915_50hz",
        "name": "ExpressLRS 915 MHz (50 Hz LoRa)",
        "regime": "C2 / RC 915 MHz LoRa",
        "freq_mhz": 915.0,
        "tx_power_dbm": 20.0,
        "rx_sensitivity_dbm": -120.0,
        "bandwidth_hz": None,
        "default_distance_km": 10.0,
        "default_tx_height_m": 4.0,
        "default_rx_height_m": 120.0,
        "default_region": "fcc",
        "provenance": {
            "tx_power_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [10.0, 30.0],
                "source": "100 mW nominal starting value; ELRS TX modules support 10 mW to 1 W+ depending on hardware/region.",
            },
            "rx_sensitivity_dbm": {
                "status": "verified_reference",
                "unit": "dBm",
                "physical_range": [-123.0, -111.0],
                "source": "docs/roadmap-melhorias.md Phase 5 (-120 dBm @ 50 Hz); ELRS 915 MHz range in docs/analise-referencias.md §3.4.",
            },
            "bandwidth_hz": {
                "status": "not_specified",
                "unit": "Hz",
                "physical_range": [100000.0, 500000.0],
                "source": "Omitted by default; pass --bandwidth-hz to compute kTB noise floor.",
            },
        },
    },
    "elrs_2400_50hz": {
        "profile_id": "elrs_2400_50hz",
        "name": "ExpressLRS 2.4 GHz (50 Hz LoRa)",
        "regime": "C2 / RC 2.4 GHz LoRa",
        "freq_mhz": 2440.0,
        "tx_power_dbm": 20.0,
        "rx_sensitivity_dbm": -115.0,
        "bandwidth_hz": None,
        "default_distance_km": 5.0,
        "default_tx_height_m": 2.0,
        "default_rx_height_m": 120.0,
        "default_region": "fcc",
        "provenance": {
            "tx_power_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [10.0, 30.0],
                "source": "100 mW nominal starting value; verify TX module and local EIRP limits.",
            },
            "rx_sensitivity_dbm": {
                "status": "verified_reference",
                "unit": "dBm",
                "physical_range": [-115.0, -101.0],
                "source": "Long-range endpoint of ELRS 2.4 GHz table (-115 to -101 dBm) in docs/analise-referencias.md §3.4.",
            },
            "bandwidth_hz": {
                "status": "not_specified",
                "unit": "Hz",
                "physical_range": [200000.0, 1625000.0],
                "source": "Omitted by default; pass --bandwidth-hz to compute kTB noise floor.",
            },
        },
    },
    "pmddl2450_4mhz_bpsk": {
        "profile_id": "pmddl2450_4mhz_bpsk",
        "name": "Microhard pMDDL2450 (4 MHz BPSK 1/2)",
        "regime": "Industrial Datalink 2.4 GHz",
        "freq_mhz": 2450.0,
        "tx_power_dbm": 30.0,
        "rx_sensitivity_dbm": -102.5,
        "bandwidth_hz": 4_000_000.0,
        "default_distance_km": 5.0,
        "default_tx_height_m": 2.0,
        "default_rx_height_m": 120.0,
        "default_region": "fcc",
        "provenance": {
            "tx_power_dbm": {
                "status": "verified_reference",
                "unit": "dBm",
                "physical_range": [10.0, 30.0],
                "source": "02-Benchmarks / docs/roadmap-melhorias.md Phase 5 (+30 dBm max conducted TX).",
            },
            "rx_sensitivity_dbm": {
                "status": "verified_reference",
                "unit": "dBm",
                "physical_range": [-105.0, -80.0],
                "source": "02-Benchmarks / docs/roadmap-melhorias.md Phase 5 (-102.5 dBm @ 4 MHz BPSK 1/2).",
            },
            "bandwidth_hz": {
                "status": "verified_reference",
                "unit": "Hz",
                "physical_range": [4_000_000.0, 8_000_000.0],
                "source": "02-Benchmarks / docs/roadmap-melhorias.md Phase 5 (4 MHz channel).",
            },
        },
    },
    "doodle_rm2450": {
        "profile_id": "doodle_rm2450",
        "name": "Doodle Labs RM-2450 (MIMO IP Datalink)",
        "regime": "Industrial IP Datalink 2.4 GHz",
        "freq_mhz": 2450.0,
        "tx_power_dbm": 30.0,
        "rx_sensitivity_dbm": -98.0,
        "bandwidth_hz": 3_000_000.0,
        "default_distance_km": 3.0,
        "default_tx_height_m": 2.0,
        "default_rx_height_m": 120.0,
        "default_region": "fcc",
        "provenance": {
            "tx_power_dbm": {
                "status": "verified_reference",
                "unit": "dBm",
                "physical_range": [10.0, 30.0],
                "source": "02-Benchmarks / docs/roadmap-melhorias.md Phase 5 (+30 dBm).",
            },
            "rx_sensitivity_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [-105.0, -85.0],
                "source": "Initial conceptual estimate; verify exact MCS/bandwidth sensitivity in Doodle Labs datasheet.",
            },
            "bandwidth_hz": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "Hz",
                "physical_range": [3_000_000.0, 20_000_000.0],
                "source": "Initial narrowband channel estimate; verify active channel width in radio configuration.",
            },
        },
    },
    "crossfire_915": {
        "profile_id": "crossfire_915",
        "name": "TBS Crossfire 915 MHz (reference estimate)",
        "regime": "C2 / RC 915 MHz",
        "freq_mhz": 915.0,
        "tx_power_dbm": 20.0,
        "rx_sensitivity_dbm": -120.0,
        "bandwidth_hz": None,
        "default_distance_km": 10.0,
        "default_tx_height_m": 4.0,
        "default_rx_height_m": 120.0,
        "default_region": "fcc",
        "provenance": {
            "tx_power_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [10.0, 30.0],
                "source": "Initial 100 mW estimate; verify TX power mode and regional regulations in TBS Crossfire datasheet.",
            },
            "rx_sensitivity_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [-130.0, -110.0],
                "source": "Initial conceptual estimate; verify exact RF mode (50 Hz / 150 Hz) in TBS datasheet.",
            },
            "bandwidth_hz": {
                "status": "not_specified",
                "unit": "Hz",
                "physical_range": [100000.0, 500000.0],
                "source": "Omitted by default; pass --bandwidth-hz to compute kTB noise floor.",
            },
        },
    },
    "rfd900x": {
        "profile_id": "rfd900x",
        "name": "RFDesign RFD900x (MAVLink Telemetry)",
        "regime": "Telemetry 915 MHz FHSS",
        "freq_mhz": 915.0,
        "tx_power_dbm": 30.0,
        "rx_sensitivity_dbm": -110.0,
        "bandwidth_hz": None,
        "default_distance_km": 10.0,
        "default_tx_height_m": 4.0,
        "default_rx_height_m": 120.0,
        "default_region": "fcc",
        "provenance": {
            "tx_power_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [0.0, 30.0],
                "source": "Initial 1 W estimate; verify configured TX power and local EIRP limits in RFDesign datasheet.",
            },
            "rx_sensitivity_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [-121.0, -95.0],
                "source": "Initial conceptual estimate; depends strongly on air data rate (verify RFDesign RFD900x datasheet).",
            },
            "bandwidth_hz": {
                "status": "not_specified",
                "unit": "Hz",
                "physical_range": [20000.0, 500000.0],
                "source": "Omitted by default; pass --bandwidth-hz to compute kTB noise floor.",
            },
        },
    },
    "dji_o3_5800": {
        "profile_id": "dji_o3_5800",
        "name": "DJI O3 Air Unit 5.8 GHz (reference estimate)",
        "regime": "Digital Video 5.8 GHz",
        "freq_mhz": 5800.0,
        "tx_power_dbm": 25.0,
        "rx_sensitivity_dbm": -90.0,
        "bandwidth_hz": 20_000_000.0,
        "default_distance_km": 2.0,
        "default_tx_height_m": 2.0,
        "default_rx_height_m": 120.0,
        "default_region": "fcc",
        "provenance": {
            "tx_power_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [14.0, 30.0],
                "source": "Initial estimate; regional FCC/CE/Anatel output varies roughly 14-30 dBm (verify DJI O3 docs).",
            },
            "rx_sensitivity_dbm": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "dBm",
                "physical_range": [-96.0, -82.0],
                "source": "Initial conceptual estimate; verify exact bandwidth/modulation mode (manufacturer does not publish full table).",
            },
            "bandwidth_hz": {
                "status": "initial_estimate_verify_datasheet",
                "unit": "Hz",
                "physical_range": [10_000_000.0, 40_000_000.0],
                "source": "Initial 20 MHz channel estimate; override via --bandwidth-hz.",
            },
        },
    },
}

DEFAULT_PROFILE_ID = "pmddl2450_4mhz_bpsk"


class InputError(ValueError):
    """Domain or CLI validation error resulting in clean exit code 2."""


class _StrictArgumentParser(argparse.ArgumentParser):
    def error(self, message: str) -> None:  # type: ignore[override]
        raise InputError(message)


def _normalize_zero(obj: Any) -> Any:
    """Recursively replace -0.0 with 0.0 and assert all floats are finite."""
    if isinstance(obj, bool) or obj is None or isinstance(obj, (str, int)):
        return obj
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise InputError(f"Non-finite numeric value produced: {obj!r}")
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, dict):
        return {k: _normalize_zero(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_normalize_zero(v) for v in obj]
    if isinstance(obj, tuple):
        return [_normalize_zero(v) for v in obj]
    return obj


def _dump_json(data: Any) -> str:
    return json.dumps(_normalize_zero(data), indent=2, allow_nan=False)


def _fmt(val: float | None, decimals: int = 2) -> str:
    if val is None:
        return "N/A"
    v = 0.0 if val == 0.0 else val
    text = f"{v:.{decimals}f}"
    # Guard against rounded negative zero like "-0.00"
    if float(text) == 0.0 and text.startswith("-"):
        return text[1:]
    return text


def _parse_finite_float(raw: str) -> float:
    try:
        val = float(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float value: {raw!r}") from exc
    if not math.isfinite(val):
        raise argparse.ArgumentTypeError(f"non-finite float rejected: {raw!r}")
    return 0.0 if val == 0.0 else val


def _parse_int(raw: str) -> int:
    try:
        if "." in raw or "e" in raw.lower():
            raise ValueError("not an integer")
        return int(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid integer value: {raw!r}") from exc


def _require_num(val: Any, name: str, *, allow_none: bool = False) -> float | None:
    if val is None:
        if allow_none:
            return None
        raise InputError(f"Missing required numeric field '{name}'.")
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise InputError(f"Field '{name}' must be a number, got {type(val).__name__}.")
    fval = float(val)
    if not math.isfinite(fval):
        raise InputError(f"Field '{name}' must be finite, got {val!r}.")
    return 0.0 if fval == 0.0 else fval


def _require_str(val: Any, name: str, allowed: tuple[str, ...] | None = None) -> str:
    if not isinstance(val, str) or not val.strip():
        raise InputError(f"Field '{name}' must be a non-empty string.")
    s = val.strip()
    if allowed is not None and s not in allowed:
        raise InputError(f"Field '{name}' must be one of {list(allowed)}, got {s!r}.")
    return s


def _validate_json_finite(obj: Any, path: str = "$") -> None:
    if isinstance(obj, bool) or obj is None or isinstance(obj, str):
        return
    if isinstance(obj, (int, float)):
        if not math.isfinite(float(obj)):
            raise InputError(f"Non-finite number at {path}: {obj!r}")
        return
    if isinstance(obj, dict):
        for k, v in obj.items():
            _validate_json_finite(v, f"{path}.{k}")
        return
    if isinstance(obj, list):
        for idx, item in enumerate(obj):
            _validate_json_finite(item, f"{path}[{idx}]")
        return
    raise InputError(f"Unsupported JSON value type at {path}: {type(obj).__name__}")


def _load_json_config(source: str) -> dict[str, Any]:
    try:
        if source == "-":
            buf = getattr(sys.stdin, "buffer", None)
            if buf is not None:
                raw_bytes = buf.read(MAX_JSON_BYTES + 1)
                if len(raw_bytes) > MAX_JSON_BYTES:
                    raise InputError(f"JSON input exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
                raw = raw_bytes.decode("utf-8")
            else:
                raw = sys.stdin.read(MAX_JSON_BYTES + 1)
                if len(raw.encode("utf-8")) > MAX_JSON_BYTES:
                    raise InputError(f"JSON input exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
        else:
            p = Path(source)
            if not p.is_file():
                raise InputError(f"Config file not found: {source}")
            if p.stat().st_size > MAX_JSON_BYTES:
                raise InputError(f"JSON file '{source}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
            with p.open("rb") as f:
                raw_bytes = f.read(MAX_JSON_BYTES + 1)
            if len(raw_bytes) > MAX_JSON_BYTES:
                raise InputError(f"JSON file '{source}' exceeds maximum allowed size ({MAX_JSON_BYTES} bytes).")
            raw = raw_bytes.decode("utf-8")
    except InputError:
        raise
    except (OSError, UnicodeDecodeError) as exc:
        raise InputError(f"Unable to read config input '{source}': {exc}") from exc

    def _reject_const(tok: str) -> Any:
        raise InputError(f"Non-finite JSON constant rejected: {tok}")

    try:
        data = json.loads(raw, parse_constant=_reject_const)
    except (json.JSONDecodeError, RecursionError) as exc:
        raise InputError(f"Invalid JSON input: {exc}") from exc
    if not isinstance(data, dict):
        raise InputError(f"Config JSON root must be an object, got {type(data).__name__}.")
    _validate_json_finite(data)
    return data


def _build_preset_config(profile_id: str) -> dict[str, Any]:
    if profile_id not in PROFILES:
        raise InputError(
            f"Unknown preset '{profile_id}'. Available: {', '.join(sorted(PROFILES.keys()))}"
        )
    p = PROFILES[profile_id]
    return {
        "schema_version": SCHEMA_VERSION,
        "name": p["name"],
        "profile_id": p["profile_id"],
        "radio": {
            "freq_mhz": p["freq_mhz"],
            "tx_power_dbm": p["tx_power_dbm"],
            "rx_sensitivity_dbm": p["rx_sensitivity_dbm"],
            "bandwidth_hz": p["bandwidth_hz"],
            "rx_noise_figure_db": None,
            "noise_temp_k": 290.0,
        },
        "antennas": {
            "tx_gain_dbi": 2.0,
            "rx_gain_dbi": 2.0,
            "tx_cable_loss_db": 0.5,
            "tx_connector_loss_db": 0.5,
            "rx_cable_loss_db": 0.5,
            "rx_connector_loss_db": 0.5,
        },
        "losses": {
            "polarization_mode": "matched",
            "polarization_angle_deg": 0.0,
            "polarization_loss_db": None,
            "pointing_loss_db": 0.0,
            "misc_env_loss_db": 0.0,
            "implementation_loss_db": 0.0,
            "atmospheric_loss_db_per_km": 0.0,
        },
        "path": {
            "distance_km": p["default_distance_km"],
            "tx_height_m": p["default_tx_height_m"],
            "rx_height_m": p["default_rx_height_m"],
            "obstacle_distance_km": None,
            "obstacle_height_m": 0.0,
            "min_fresnel_clearance_fraction": 0.6,
            "earth_k_factor": DEFAULT_EARTH_K_FACTOR,
            "environment": "rural",
        },
        "margins_and_regulatory": {
            "target_fade_margin_db": 20.0,
            "min_fade_margin_db": 15.0,
            "region": p["default_region"],
            "eirp_limit_dbm_override": None,
        },
    }


def _apply_cli_overrides(cfg: dict[str, Any], args: argparse.Namespace) -> None:
    radio = cfg["radio"]
    ant = cfg["antennas"]
    losses = cfg["losses"]
    path = cfg["path"]
    reg = cfg["margins_and_regulatory"]

    mapping: list[tuple[str, dict[str, Any], str]] = [
        ("freq_mhz", radio, "freq_mhz"),
        ("tx_power_dbm", radio, "tx_power_dbm"),
        ("rx_sensitivity_dbm", radio, "rx_sensitivity_dbm"),
        ("bandwidth_hz", radio, "bandwidth_hz"),
        ("rx_noise_figure_db", radio, "rx_noise_figure_db"),
        ("noise_temp_k", radio, "noise_temp_k"),
        ("tx_gain_dbi", ant, "tx_gain_dbi"),
        ("rx_gain_dbi", ant, "rx_gain_dbi"),
        ("tx_cable_loss_db", ant, "tx_cable_loss_db"),
        ("tx_conn_loss_db", ant, "tx_connector_loss_db"),
        ("rx_cable_loss_db", ant, "rx_cable_loss_db"),
        ("rx_conn_loss_db", ant, "rx_connector_loss_db"),
        ("polarization_mode", losses, "polarization_mode"),
        ("polarization_angle_deg", losses, "polarization_angle_deg"),
        ("polarization_loss_db", losses, "polarization_loss_db"),
        ("pointing_loss_db", losses, "pointing_loss_db"),
        ("misc_env_loss_db", losses, "misc_env_loss_db"),
        ("impl_loss_db", losses, "implementation_loss_db"),
        ("atm_loss_db_per_km", losses, "atmospheric_loss_db_per_km"),
        ("distance_km", path, "distance_km"),
        ("tx_height_m", path, "tx_height_m"),
        ("rx_height_m", path, "rx_height_m"),
        ("obstacle_distance_km", path, "obstacle_distance_km"),
        ("obstacle_height_m", path, "obstacle_height_m"),
        ("min_fresnel_clearance", path, "min_fresnel_clearance_fraction"),
        ("earth_k_factor", path, "earth_k_factor"),
        ("environment", path, "environment"),
        ("target_margin_db", reg, "target_fade_margin_db"),
        ("min_margin_db", reg, "min_fade_margin_db"),
        ("region", reg, "region"),
        ("eirp_limit_dbm", reg, "eirp_limit_dbm_override"),
    ]
    for attr, section, key in mapping:
        val = getattr(args, attr, None)
        if val is not None:
            section[key] = val
    # G-07a: auto-select linear_angle when --polarization-angle-deg > 0 without explicit --polarization-mode
    pol_ang_cli = getattr(args, "polarization_angle_deg", None)
    pol_mode_cli = getattr(args, "polarization_mode", None)
    if pol_ang_cli is not None and pol_ang_cli > 0.0:
        if pol_mode_cli is None:
            losses["polarization_mode"] = "linear_angle"
        elif pol_mode_cli != "linear_angle":
            raise InputError(
                f"--polarization-angle-deg ({pol_ang_cli}) conflicts with --polarization-mode '{pol_mode_cli}' "
                "(use --polarization-mode linear_angle or omit --polarization-mode)."
            )


def _validate_and_normalize_config(
    raw_cfg: dict[str, Any],
    *,
    sweep_max_distance_km: float | None = None,
) -> dict[str, Any]:
    for sec in ("radio", "antennas", "losses", "path", "margins_and_regulatory"):
        if sec not in raw_cfg or not isinstance(raw_cfg[sec], dict):
            raise InputError(f"Config missing required object section '{sec}'.")

    radio_in = raw_cfg["radio"]
    ant_in = raw_cfg["antennas"]
    losses_in = raw_cfg["losses"]
    path_in = raw_cfg["path"]
    reg_in = raw_cfg["margins_and_regulatory"]

    freq_mhz = _require_num(radio_in.get("freq_mhz"), "radio.freq_mhz")
    assert freq_mhz is not None
    freq_mhz = _validate_freq_mhz(freq_mhz, "radio.freq_mhz")

    tx_power_dbm = _require_num(radio_in.get("tx_power_dbm"), "radio.tx_power_dbm")
    rx_sensitivity_dbm = _require_num(radio_in.get("rx_sensitivity_dbm"), "radio.rx_sensitivity_dbm")
    bandwidth_hz = _require_num(radio_in.get("bandwidth_hz"), "radio.bandwidth_hz", allow_none=True)
    if bandwidth_hz is not None and bandwidth_hz <= 0.0:
        raise InputError("radio.bandwidth_hz must be > 0 when provided.")

    rx_noise_figure_db = _require_num(
        radio_in.get("rx_noise_figure_db"), "radio.rx_noise_figure_db", allow_none=True
    )
    if rx_noise_figure_db is not None and rx_noise_figure_db < 0.0:
        raise InputError("radio.rx_noise_figure_db must be >= 0 when provided.")

    noise_temp_k = _require_num(radio_in.get("noise_temp_k", 290.0), "radio.noise_temp_k")
    assert noise_temp_k is not None
    if noise_temp_k <= 0.0:
        raise InputError("radio.noise_temp_k must be > 0.")

    tx_gain_dbi = _require_num(ant_in.get("tx_gain_dbi", 2.0), "antennas.tx_gain_dbi")
    rx_gain_dbi = _require_num(ant_in.get("rx_gain_dbi", 2.0), "antennas.rx_gain_dbi")
    tx_cable_loss_db = _require_num(ant_in.get("tx_cable_loss_db", 0.5), "antennas.tx_cable_loss_db")
    tx_conn_loss_db = _require_num(ant_in.get("tx_connector_loss_db", 0.5), "antennas.tx_connector_loss_db")
    rx_cable_loss_db = _require_num(ant_in.get("rx_cable_loss_db", 0.5), "antennas.rx_cable_loss_db")
    rx_conn_loss_db = _require_num(ant_in.get("rx_connector_loss_db", 0.5), "antennas.rx_connector_loss_db")
    for label, val in (
        ("antennas.tx_cable_loss_db", tx_cable_loss_db),
        ("antennas.tx_connector_loss_db", tx_conn_loss_db),
        ("antennas.rx_cable_loss_db", rx_cable_loss_db),
        ("antennas.rx_connector_loss_db", rx_conn_loss_db),
    ):
        assert val is not None
        if val < 0.0:
            raise InputError(f"{label} must be >= 0.")

    pol_mode = _require_str(losses_in.get("polarization_mode", "matched"), "losses.polarization_mode", POLARIZATION_MODES)
    pol_angle_deg = _require_num(losses_in.get("polarization_angle_deg", 0.0), "losses.polarization_angle_deg")
    pol_loss_custom = _require_num(
        losses_in.get("polarization_loss_db"), "losses.polarization_loss_db", allow_none=True
    )
    assert pol_angle_deg is not None
    if pol_mode != "custom" and pol_loss_custom is not None:
        raise InputError("polarization_loss_db is only valid when polarization_mode is 'custom'.")
    if pol_mode == "custom":
        if pol_loss_custom is None:
            raise InputError("polarization_loss_db must be specified when polarization_mode is 'custom'.")
        if pol_loss_custom < 0.0:
            raise InputError("losses.polarization_loss_db must be >= 0.")
    if pol_mode == "linear_angle":
        if pol_angle_deg < 0.0 or pol_angle_deg >= 85.0:
            raise InputError("losses.polarization_angle_deg must satisfy 0 <= angle < 85 deg.")
    elif pol_angle_deg < 0.0 or pol_angle_deg >= 85.0:
        raise InputError("losses.polarization_angle_deg must satisfy 0 <= angle < 85 deg.")

    pointing_loss_db = _require_num(losses_in.get("pointing_loss_db", 0.0), "losses.pointing_loss_db")
    misc_env_loss_db = _require_num(losses_in.get("misc_env_loss_db", 0.0), "losses.misc_env_loss_db")
    impl_loss_db = _require_num(losses_in.get("implementation_loss_db", 0.0), "losses.implementation_loss_db")
    atm_loss_db_per_km = _require_num(
        losses_in.get("atmospheric_loss_db_per_km", 0.0), "losses.atmospheric_loss_db_per_km"
    )
    for label, val in (
        ("losses.pointing_loss_db", pointing_loss_db),
        ("losses.misc_env_loss_db", misc_env_loss_db),
        ("losses.implementation_loss_db", impl_loss_db),
        ("losses.atmospheric_loss_db_per_km", atm_loss_db_per_km),
    ):
        assert val is not None
        if val < 0.0:
            raise InputError(f"{label} must be >= 0.")

    distance_km = _require_num(path_in.get("distance_km"), "path.distance_km")
    assert distance_km is not None
    if distance_km <= 0.0:
        raise InputError("path.distance_km must be > 0.")

    tx_height_m = _require_num(path_in.get("tx_height_m", 2.0), "path.tx_height_m")
    rx_height_m = _require_num(path_in.get("rx_height_m", 120.0), "path.rx_height_m")
    obstacle_height_m = _require_num(path_in.get("obstacle_height_m", 0.0), "path.obstacle_height_m")
    assert tx_height_m is not None and rx_height_m is not None and obstacle_height_m is not None
    if tx_height_m < 0.0:
        raise InputError("path.tx_height_m must be >= 0.")
    if rx_height_m < 0.0:
        raise InputError("path.rx_height_m must be >= 0.")
    if obstacle_height_m < 0.0:
        raise InputError("path.obstacle_height_m must be >= 0.")

    obstacle_distance_km = _require_num(
        path_in.get("obstacle_distance_km"), "path.obstacle_distance_km", allow_none=True
    )
    if obstacle_distance_km is not None:
        max_obs_dist = max(distance_km, sweep_max_distance_km) if sweep_max_distance_km is not None else distance_km
        if obstacle_distance_km <= 0.0 or obstacle_distance_km >= max_obs_dist:
            raise InputError(
                f"path.obstacle_distance_km ({obstacle_distance_km}) must satisfy 0 < d1 < distance_km ({max_obs_dist})."
            )

    min_fresnel_clearance = _require_num(
        path_in.get("min_fresnel_clearance_fraction", 0.6), "path.min_fresnel_clearance_fraction"
    )
    assert min_fresnel_clearance is not None
    if min_fresnel_clearance <= 0.0 or min_fresnel_clearance > 1.0:
        raise InputError("path.min_fresnel_clearance_fraction must satisfy 0 < frac <= 1.")

    earth_k_factor = _require_num(path_in.get("earth_k_factor", DEFAULT_EARTH_K_FACTOR), "path.earth_k_factor")
    assert earth_k_factor is not None
    if earth_k_factor <= 0.0:
        raise InputError("path.earth_k_factor must be > 0.")

    environment = _require_str(path_in.get("environment", "rural"), "path.environment", ENVIRONMENTS)

    target_margin_db = _require_num(
        reg_in.get("target_fade_margin_db", 20.0), "margins_and_regulatory.target_fade_margin_db"
    )
    min_margin_db = _require_num(
        reg_in.get("min_fade_margin_db", 15.0), "margins_and_regulatory.min_fade_margin_db"
    )
    assert target_margin_db is not None and min_margin_db is not None
    if min_margin_db < 0.0:
        raise InputError("margins_and_regulatory.min_fade_margin_db must be >= 0.")
    if min_margin_db > target_margin_db:
        raise InputError("margins_and_regulatory.min_fade_margin_db must be <= target_fade_margin_db.")

    region = _require_str(reg_in.get("region", "fcc"), "margins_and_regulatory.region", REGIONS)
    eirp_limit_override = _require_num(
        reg_in.get("eirp_limit_dbm_override"), "margins_and_regulatory.eirp_limit_dbm_override", allow_none=True
    )

    profile_id = raw_cfg.get("profile_id")
    if profile_id is not None and not isinstance(profile_id, str):
        raise InputError("profile_id must be a string or null.")
    name = raw_cfg.get("name", "Custom RF Link")
    if not isinstance(name, str) or not name.strip():
        raise InputError("name must be a non-empty string.")

    return {
        "schema_version": SCHEMA_VERSION,
        "name": name.strip(),
        "profile_id": profile_id,
        "radio": {
            "freq_mhz": freq_mhz,
            "tx_power_dbm": tx_power_dbm,
            "rx_sensitivity_dbm": rx_sensitivity_dbm,
            "bandwidth_hz": bandwidth_hz,
            "rx_noise_figure_db": rx_noise_figure_db,
            "noise_temp_k": noise_temp_k,
        },
        "antennas": {
            "tx_gain_dbi": tx_gain_dbi,
            "rx_gain_dbi": rx_gain_dbi,
            "tx_cable_loss_db": tx_cable_loss_db,
            "tx_connector_loss_db": tx_conn_loss_db,
            "rx_cable_loss_db": rx_cable_loss_db,
            "rx_connector_loss_db": rx_conn_loss_db,
        },
        "losses": {
            "polarization_mode": pol_mode,
            "polarization_angle_deg": pol_angle_deg,
            "polarization_loss_db": pol_loss_custom,
            "pointing_loss_db": pointing_loss_db,
            "misc_env_loss_db": misc_env_loss_db,
            "implementation_loss_db": impl_loss_db,
            "atmospheric_loss_db_per_km": atm_loss_db_per_km,
        },
        "path": {
            "distance_km": distance_km,
            "tx_height_m": tx_height_m,
            "rx_height_m": rx_height_m,
            "obstacle_distance_km": obstacle_distance_km,
            "obstacle_height_m": obstacle_height_m,
            "min_fresnel_clearance_fraction": min_fresnel_clearance,
            "earth_k_factor": earth_k_factor,
            "environment": environment,
        },
        "margins_and_regulatory": {
            "target_fade_margin_db": target_margin_db,
            "min_fade_margin_db": min_margin_db,
            "region": region,
            "eirp_limit_dbm_override": eirp_limit_override,
        },
    }


MAX_FREQ_MHZ = 1.0e6


def _validate_freq_mhz(freq_mhz: float, label: str = "freq_mhz") -> float:
    if not math.isfinite(freq_mhz) or freq_mhz <= 0.0 or freq_mhz > MAX_FREQ_MHZ:
        raise InputError(f"{label} must be in (0, {MAX_FREQ_MHZ:g}] MHz, got {freq_mhz!r}.")
    wavelength_m = C_LIGHT / (freq_mhz * 1.0e6)
    if not math.isfinite(wavelength_m) or wavelength_m <= 0.0:
        raise InputError(f"{label} produces invalid wavelength ({wavelength_m!r} m), got {freq_mhz!r}.")
    return float(freq_mhz)


def compute_fspl_db(distance_km: float, freq_mhz: float) -> float:
    """Exact Friis / ITU-R P.525 Free-Space Path Loss in dB."""
    _validate_freq_mhz(freq_mhz, "freq_mhz")
    wavelength_m = C_LIGHT / (freq_mhz * 1.0e6)
    arg = 4.0 * math.pi * (distance_km * 1000.0) / wavelength_m
    if not math.isfinite(arg) or arg <= 0.0:
        raise InputError(
            f"FSPL input out of IEEE-754 range (distance_km={distance_km!r}, freq_mhz={freq_mhz!r})."
        )
    return 20.0 * math.log10(arg)


def compute_polarization_loss_db(mode: str, angle_deg: float, custom_db: float | None) -> float:
    if mode == "matched":
        return 0.0
    if mode == "linear_circular":
        return 10.0 * math.log10(2.0)
    if mode == "linear_angle":
        return -20.0 * math.log10(math.cos(math.radians(angle_deg)))
    if mode == "custom":
        assert custom_db is not None
        return custom_db
    raise InputError(f"Unsupported polarization mode: {mode}")


def solve_max_range_km(
    mapl_db: float,
    freq_mhz: float,
    atm_loss_db_per_km: float,
) -> float:
    """Invert FSPL (+ linear atmospheric attenuation) for maximum range in km.

    Uses closed-form inversion when atm_loss_db_per_km == 0, and dynamically
    bracketed bisection in log10(distance_km) when atm_loss_db_per_km > 0.
    """
    base_loss = 20.0 * math.log10(freq_mhz) + FSPL_CONST_KM_MHZ
    if atm_loss_db_per_km == 0.0:
        log10_d = (mapl_db - base_loss) / 20.0
        if log10_d > 300.0:
            raise InputError(
                f"Computed theoretical free-space range overflows IEEE-754 float64 (log10(d_km)={log10_d:.2f})."
            )
        if log10_d < -300.0:
            return 0.0
        return 10.0 ** log10_d

    log_atm = math.log10(atm_loss_db_per_km)

    def g(log_d: float) -> float:
        if log_atm + log_d > 300.0:
            return float("inf")
        d_val = 10.0 ** log_d if log_d >= -300.0 else 0.0
        return 20.0 * log_d + base_loss + atm_loss_db_per_km * d_val - mapl_db

    # Dynamic bracketing: start from the FSPL upper bound (clamped before overflow/underflow).
    log_fspl = (mapl_db - base_loss) / 20.0
    if log_fspl < -300.0:
        return 0.0
    max_safe_log = min(300.0, 300.0 - log_atm)
    log_hi = max(-300.0, min(log_fspl, max_safe_log))
    for _ in range(400):
        if g(log_hi) >= 0.0:
            break
        if log_hi >= max_safe_log:
            raise InputError("Unable to bracket maximum range under atmospheric attenuation (overflow).")
        nxt_hi = min(log_hi + 2.0, max_safe_log)
        if nxt_hi == log_hi:
            raise InputError("Unable to bracket maximum range under atmospheric attenuation (precision limit).")
        log_hi = nxt_hi
    else:
        raise InputError("Unable to bracket maximum range under atmospheric attenuation (iteration limit).")

    log_lo = max(-300.0, log_hi - 1.0)
    for _ in range(400):
        if g(log_lo) <= 0.0:
            break
        if log_lo <= -300.0:
            return 0.0
        nxt_lo = max(log_lo - 2.0, -300.0)
        if nxt_lo == log_lo:
            return 0.0
        log_lo = nxt_lo
    else:
        return 0.0

    # Up to 150 iterations ensures convergence even across wide dynamic brackets.
    for _ in range(150):
        mid = 0.5 * (log_lo + log_hi)
        if log_hi - log_lo < 1e-13:
            break
        if g(mid) > 0.0:
            log_hi = mid
        else:
            log_lo = mid
    log_sol = 0.5 * (log_lo + log_hi)
    if log_sol < -300.0:
        return 0.0
    return 10.0 ** log_sol


def compute_fresnel(
    *,
    freq_mhz: float,
    distance_km: float,
    d1_km: float | None,
    tx_height_m: float,
    rx_height_m: float,
    obstacle_height_m: float,
    clearance_fraction: float,
    earth_k_factor: float,
) -> dict[str, Any]:
    _validate_freq_mhz(freq_mhz, "freq_mhz")
    wavelength_m = C_LIGHT / (freq_mhz * 1.0e6)
    d_total_m = distance_km * 1000.0
    r_eff_m = earth_k_factor * EARTH_RADIUS_M

    if d1_km is None:
        d1_eval_km = 0.5 * distance_km
        eval_point_type = "midpoint"
    else:
        if d1_km <= 0.0 or d1_km >= distance_km:
            raise InputError(f"d1_km ({d1_km}) must satisfy 0 < d1_km < distance_km ({distance_km}).")
        d1_eval_km = d1_km
        eval_point_type = "obstacle"
    d2_eval_km = distance_km - d1_eval_km

    d_mid_m = 0.5 * d_total_m
    f1_mid_m = math.sqrt(wavelength_m * d_mid_m * d_mid_m / d_total_m)
    fresnel_req_mid_m = clearance_fraction * f1_mid_m

    d1_m = d1_eval_km * 1000.0
    d2_m = d2_eval_km * 1000.0
    f1_eval_m = math.sqrt(wavelength_m * d1_m * d2_m / d_total_m)
    fresnel_req_eval_m = clearance_fraction * f1_eval_m
    earth_bulge_eval_m = (d1_m * d2_m) / (2.0 * r_eff_m)
    los_height_eval_m = tx_height_m + (rx_height_m - tx_height_m) * (d1_m / d_total_m)
    clearance_eval_m = los_height_eval_m - obstacle_height_m - earth_bulge_eval_m
    if not all(
        math.isfinite(v)
        for v in (d_total_m, f1_mid_m, f1_eval_m, earth_bulge_eval_m, los_height_eval_m, clearance_eval_m)
    ) or f1_eval_m <= 0.0:
        raise InputError(
            f"Fresnel geometry out of finite range (distance_km={distance_km!r}, freq_mhz={freq_mhz!r})."
        )
    clearance_eval_fraction = clearance_eval_m / f1_eval_m
    min_required_los_height_eval_m = obstacle_height_m + earth_bulge_eval_m + fresnel_req_eval_m
    if not (math.isfinite(clearance_eval_fraction) and math.isfinite(min_required_los_height_eval_m)):
        raise InputError(
            f"Fresnel clearance out of finite range (distance_km={distance_km!r}, freq_mhz={freq_mhz!r})."
        )

    if clearance_eval_m <= 0.0:
        clearance_status = "BLOCKED"
    elif clearance_eval_fraction < clearance_fraction:
        clearance_status = "MARGINAL"
    else:
        clearance_status = "OK"

    radio_horizon_km = (
        math.sqrt(2.0 * r_eff_m * tx_height_m) + math.sqrt(2.0 * r_eff_m * rx_height_m)
    ) / 1000.0
    if not math.isfinite(radio_horizon_km):
        raise InputError("Radio horizon calculation overflowed to non-finite value.")
    horizon_status = "BEYOND_HORIZON" if distance_km > radio_horizon_km else "OK"

    # Ground grazing check over flat earth (obstacle_height_m = 0)
    if tx_height_m == 0.0 or rx_height_m == 0.0:
        if tx_height_m == 0.0 and rx_height_m == 0.0:
            worst_d1_km = 0.0
            note = "Both TX and RX antennas are at 0.0 m AGL; immediate ground grazing and severe two-ray multipath risk."
        elif tx_height_m == 0.0:
            worst_d1_km = 0.0
            note = "TX antenna is at 0.0 m AGL; immediate ground grazing and two-ray multipath risk at TX."
        else:
            worst_d1_km = distance_km
            note = "RX antenna is at 0.0 m AGL; immediate ground grazing and two-ray multipath risk at RX."
        ground_grazing_check: dict[str, Any] = {
            "worst_d1_km": worst_d1_km,
            "f1_m": 0.0,
            "earth_bulge_m": 0.0,
            "clearance_m": 0.0,
            "clearance_fraction": 0.0,
            "grazing_warning": True,
            "note": note,
        }
    else:
        # Exact 1D minimization over curved Earth (k = earth_k_factor) via coarse grid + golden-section search
        def _grazing_frac(u: float) -> float:
            d1_u = u * d_total_m
            d2_u = (1.0 - u) * d_total_m
            f1_u = math.sqrt(wavelength_m * d1_u * d2_u / d_total_m)
            bulge_u = (d1_u * d2_u) / (2.0 * r_eff_m)
            los_u = tx_height_m + (rx_height_m - tx_height_m) * u
            return (los_u - bulge_u) / f1_u

        eps_u = 1e-9
        u_flat = max(eps_u, min(1.0 - eps_u, tx_height_m / (tx_height_m + rx_height_m)))
        samples = sorted(set([eps_u + (1.0 - 2.0 * eps_u) * (i / 63.0) for i in range(64)] + [u_flat]))
        best_i = min(range(len(samples)), key=lambda i: _grazing_frac(samples[i]))
        a_u = samples[max(0, best_i - 1)]
        b_u = samples[min(len(samples) - 1, best_i + 1)]
        inv_phi = (math.sqrt(5.0) - 1.0) * 0.5
        c_u = b_u - inv_phi * (b_u - a_u)
        d_u = a_u + inv_phi * (b_u - a_u)
        fc_u = _grazing_frac(c_u)
        fd_u = _grazing_frac(d_u)
        for _ in range(80):
            if b_u - a_u < 1e-12:
                break
            if fc_u < fd_u:
                b_u, d_u, fd_u = d_u, c_u, fc_u
                c_u = b_u - inv_phi * (b_u - a_u)
                fc_u = _grazing_frac(c_u)
            else:
                a_u, c_u, fc_u = c_u, d_u, fd_u
                d_u = a_u + inv_phi * (b_u - a_u)
                fd_u = _grazing_frac(d_u)
        u_star = 0.5 * (a_u + b_u)
        d1_g_m = u_star * d_total_m
        d2_g_m = (1.0 - u_star) * d_total_m
        f1_g_m = math.sqrt(wavelength_m * d1_g_m * d2_g_m / d_total_m)
        bulge_g_m = (d1_g_m * d2_g_m) / (2.0 * r_eff_m)
        los_g_m = tx_height_m + (rx_height_m - tx_height_m) * u_star
        clear_g_m = los_g_m - bulge_g_m
        if not all(math.isfinite(v) for v in (f1_g_m, bulge_g_m, los_g_m, clear_g_m)) or f1_g_m <= 0.0:
            raise InputError("Ground-grazing Fresnel check out of finite range.")
        frac_g = clear_g_m / f1_g_m
        if not math.isfinite(frac_g):
            raise InputError("Ground-grazing Fresnel clearance fraction is non-finite.")
        grazing_warn = frac_g < clearance_fraction
        ground_grazing_check = {
            "worst_d1_km": d1_g_m / 1000.0,
            "f1_m": f1_g_m,
            "earth_bulge_m": bulge_g_m,
            "clearance_m": clear_g_m,
            "clearance_fraction": frac_g,
            "grazing_warning": grazing_warn,
            "note": (
                "Ground grazing < required Fresnel fraction; two-ray reflection risk near lower antenna (arXiv:1707.04621)."
                if grazing_warn
                else f"Curved-earth (k={earth_k_factor:.3g}) ground grazing clearance meets the required 1st Fresnel fraction."
            ),
        }

    return {
        "schema_version": SCHEMA_VERSION,
        "wavelength_m": wavelength_m,
        "earth_k_factor": earth_k_factor,
        "effective_earth_radius_m": r_eff_m,
        "min_fresnel_clearance_fraction": clearance_fraction,
        "d1_eval_km": d1_eval_km,
        "d2_eval_km": d2_eval_km,
        "eval_point_type": eval_point_type,
        "f1_mid_m": f1_mid_m,
        "fresnel_req_mid_m": fresnel_req_mid_m,
        "f1_eval_m": f1_eval_m,
        "fresnel_req_eval_m": fresnel_req_eval_m,
        "earth_bulge_eval_m": earth_bulge_eval_m,
        "los_height_eval_m": los_height_eval_m,
        "obstacle_height_m": obstacle_height_m,
        "clearance_eval_m": clearance_eval_m,
        "clearance_eval_fraction": clearance_eval_fraction,
        "min_required_los_height_eval_m": min_required_los_height_eval_m,
        "clearance_status": clearance_status,
        "radio_horizon_km": radio_horizon_km,
        "horizon_status": horizon_status,
        "ground_grazing_check": ground_grazing_check,
    }


def _evaluate_regulatory(
    *,
    region: str,
    freq_mhz: float,
    eirp_dbm: float,
    tx_plus_gain_dbm: float,
    eirp_limit_override: float | None,
) -> dict[str, Any]:
    disclaimer = (
        "Advisory engineering check only; always verify legal power, duty cycle, modulation, "
        "and licensing rules with local spectrum authorities (FCC / ETSI-CE / Anatel)."
    )
    if eirp_limit_override is not None:
        exceeds = eirp_dbm > eirp_limit_override
        upper_exceeds = tx_plus_gain_dbm > eirp_limit_override
        advisory = (
            f"Using user-supplied EIRP limit override ({_fmt(eirp_limit_override, 2)} dBm)."
        )
        return {
            "region": region,
            "ism_band_matched": "CUSTOM_OVERRIDE",
            "tx_plus_gain_dbm": tx_plus_gain_dbm,
            "eirp_dbm": eirp_dbm,
            "reference_eirp_limit_dbm": eirp_limit_override,
            "exceeds_reference_limit": exceeds,
            "tx_plus_gain_exceeds_limit": upper_exceeds,
            "band_advisory": advisory,
            "disclaimer": disclaimer,
        }

    if region == "none":
        return {
            "region": "none",
            "ism_band_matched": None,
            "tx_plus_gain_dbm": tx_plus_gain_dbm,
            "eirp_dbm": eirp_dbm,
            "reference_eirp_limit_dbm": None,
            "exceeds_reference_limit": False,
            "tx_plus_gain_exceeds_limit": False,
            "band_advisory": "Regional EIRP reference check disabled (--region none).",
            "disclaimer": disclaimer,
        }

    for f_lo, f_hi, band_name, limit_dbm, note in REGULATORY_SUBBANDS.get(region, []):
        if f_lo <= freq_mhz <= f_hi:
            exceeds = eirp_dbm > limit_dbm
            upper_exceeds = tx_plus_gain_dbm > limit_dbm
            return {
                "region": region,
                "ism_band_matched": band_name,
                "tx_plus_gain_dbm": tx_plus_gain_dbm,
                "eirp_dbm": eirp_dbm,
                "reference_eirp_limit_dbm": limit_dbm,
                "exceeds_reference_limit": exceeds,
                "tx_plus_gain_exceeds_limit": upper_exceeds,
                "band_advisory": note,
                "disclaimer": disclaimer,
            }

    return {
        "region": region,
        "ism_band_matched": None,
        "tx_plus_gain_dbm": tx_plus_gain_dbm,
        "eirp_dbm": eirp_dbm,
        "reference_eirp_limit_dbm": None,
        "exceeds_reference_limit": False,
        "tx_plus_gain_exceeds_limit": False,
        "band_advisory": (
            f"Frequency {freq_mhz:.2f} MHz is outside the built-in {region.upper()} ISM/SRD sub-band table; "
            "no foreign-band limit was applied. Provide --eirp-limit-dbm to enforce a specific cap."
        ),
        "disclaimer": disclaimer,
    }


def _build_assumptions_provenance(cfg: dict[str, Any]) -> dict[str, Any]:
    pid = cfg.get("profile_id")
    prof_prov = PROFILES[pid]["provenance"] if pid in PROFILES else {}
    return {
        "c_light_m_s": {
            "value": C_LIGHT,
            "unit": "m/s",
            "origin": "Exact SI definition",
            "physical_range": [C_LIGHT, C_LIGHT],
            "override": "fundamental constant",
        },
        "k_boltzmann_j_k": {
            "value": K_BOLTZMANN,
            "unit": "J/K",
            "origin": "Exact SI 2019 definition",
            "physical_range": [K_BOLTZMANN, K_BOLTZMANN],
            "override": "fundamental constant",
        },
        "earth_radius_m": {
            "value": EARTH_RADIUS_M,
            "unit": "m",
            "origin": "IUGG mean Earth radius",
            "physical_range": [EARTH_RADIUS_M, EARTH_RADIUS_M],
            "override": "geodetic constant",
        },
        "earth_k_factor": {
            "value": cfg["path"]["earth_k_factor"],
            "unit": "dimensionless",
            "origin": "ITU standard atmospheric refractivity (4/3)",
            "physical_range": [0.67, 2.0],
            "override": "--earth-k-factor / path.earth_k_factor",
        },
        "min_fresnel_clearance_fraction": {
            "value": cfg["path"]["min_fresnel_clearance_fraction"],
            "unit": "dimensionless",
            "origin": "docs/roadmap-melhorias.md Phase 5 / Modulo-C (60% 1st Fresnel zone)",
            "physical_range": [0.6, 1.0],
            "override": "--min-fresnel-clearance / path.min_fresnel_clearance_fraction",
        },
        "tx_power_dbm": {
            "value": cfg["radio"]["tx_power_dbm"],
            "unit": "dBm",
            "origin": prof_prov.get("tx_power_dbm", {}).get("source", "user config/CLI"),
            "status": prof_prov.get("tx_power_dbm", {}).get("status", "user_supplied"),
            "physical_range": prof_prov.get("tx_power_dbm", {}).get("physical_range", [0.0, 40.0]),
            "override": "--tx-power-dbm / radio.tx_power_dbm",
        },
        "rx_sensitivity_dbm": {
            "value": cfg["radio"]["rx_sensitivity_dbm"],
            "unit": "dBm",
            "origin": prof_prov.get("rx_sensitivity_dbm", {}).get("source", "user config/CLI"),
            "status": prof_prov.get("rx_sensitivity_dbm", {}).get("status", "user_supplied"),
            "physical_range": prof_prov.get("rx_sensitivity_dbm", {}).get("physical_range", [-140.0, -50.0]),
            "override": "--rx-sensitivity-dbm / radio.rx_sensitivity_dbm",
        },
        "tx_gain_dbi": {
            "value": cfg["antennas"]["tx_gain_dbi"],
            "unit": "dBi",
            "origin": "Initial omni/dipole UAV antenna estimate",
            "physical_range": [-3.0, 24.0],
            "override": "--tx-gain-dbi / antennas.tx_gain_dbi",
        },
        "rx_gain_dbi": {
            "value": cfg["antennas"]["rx_gain_dbi"],
            "unit": "dBi",
            "origin": "Initial omni/dipole UAV antenna estimate",
            "physical_range": [-3.0, 24.0],
            "override": "--rx-gain-dbi / antennas.rx_gain_dbi",
        },
        "tx_cable_loss_db": {
            "value": cfg["antennas"]["tx_cable_loss_db"],
            "unit": "dB",
            "origin": "Initial short pigtail (u.FL/SMA) estimate",
            "physical_range": [0.1, 6.0],
            "override": "--tx-cable-loss-db / antennas.tx_cable_loss_db",
        },
        "tx_connector_loss_db": {
            "value": cfg["antennas"]["tx_connector_loss_db"],
            "unit": "dB",
            "origin": "Initial 1-2 SMA/RP-SMA connector estimate",
            "physical_range": [0.1, 2.0],
            "override": "--tx-conn-loss-db / antennas.tx_connector_loss_db",
        },
        "rx_cable_loss_db": {
            "value": cfg["antennas"]["rx_cable_loss_db"],
            "unit": "dB",
            "origin": "Initial short pigtail (u.FL/SMA) estimate",
            "physical_range": [0.1, 6.0],
            "override": "--rx-cable-loss-db / antennas.rx_cable_loss_db",
        },
        "rx_connector_loss_db": {
            "value": cfg["antennas"]["rx_connector_loss_db"],
            "unit": "dB",
            "origin": "Initial 1-2 SMA/RP-SMA connector estimate",
            "physical_range": [0.1, 2.0],
            "override": "--rx-conn-loss-db / antennas.rx_connector_loss_db",
        },
        "atmospheric_loss_db_per_km": {
            "value": cfg["losses"]["atmospheric_loss_db_per_km"],
            "unit": "dB/km",
            "origin": "Neutral default (no unreferenced ITU-R P.838/P.676 regression; sub-6 GHz dry air typically < 0.05 dB/km)",
            "physical_range": [0.0, 5.0],
            "override": "--atm-loss-db-per-km / losses.atmospheric_loss_db_per_km",
        },
        "noise_temp_k": {
            "value": cfg["radio"]["noise_temp_k"],
            "unit": "K",
            "origin": "IEEE standard reference noise temperature (290 K)",
            "physical_range": [50.0, 500.0],
            "override": "--noise-temp-k / radio.noise_temp_k",
        },
        "target_fade_margin_db": {
            "value": cfg["margins_and_regulatory"]["target_fade_margin_db"],
            "unit": "dB",
            "origin": "docs/roadmap-melhorias.md Phase 5 target fade margin band (15-25 dB)",
            "physical_range": [10.0, 30.0],
            "override": "--target-margin-db / margins_and_regulatory.target_fade_margin_db",
        },
        "min_fade_margin_db": {
            "value": cfg["margins_and_regulatory"]["min_fade_margin_db"],
            "unit": "dB",
            "origin": "docs/roadmap-melhorias.md Phase 5 minimum fade margin (15 dB)",
            "physical_range": [10.0, 25.0],
            "override": "--min-margin-db / margins_and_regulatory.min_fade_margin_db",
        },
    }


def analyze_link(cfg: dict[str, Any]) -> dict[str, Any]:
    radio = cfg["radio"]
    ant = cfg["antennas"]
    losses = cfg["losses"]
    path = cfg["path"]
    reg = cfg["margins_and_regulatory"]

    freq_mhz = radio["freq_mhz"]
    distance_km = path["distance_km"]
    wavelength_m = C_LIGHT / (freq_mhz * 1.0e6)
    fspl_db = compute_fspl_db(distance_km, freq_mhz)

    tx_feed_loss_db = ant["tx_cable_loss_db"] + ant["tx_connector_loss_db"]
    rx_feed_loss_db = ant["rx_cable_loss_db"] + ant["rx_connector_loss_db"]
    tx_plus_gain_dbm = radio["tx_power_dbm"] + ant["tx_gain_dbi"]
    eirp_dbm = radio["tx_power_dbm"] - tx_feed_loss_db + ant["tx_gain_dbi"]
    if not math.isfinite(eirp_dbm) or abs(eirp_dbm) > 3000.0:
        raise InputError(f"Computed EIRP ({eirp_dbm!r} dBm) is out of finite range [-3000, 3000] dBm.")
    eirp_mw = 10.0 ** (eirp_dbm / 10.0)
    eirp_w = eirp_mw / 1000.0

    pol_loss_db = compute_polarization_loss_db(
        losses["polarization_mode"],
        losses["polarization_angle_deg"],
        losses["polarization_loss_db"],
    )
    extra_fixed_losses_db = (
        pol_loss_db
        + losses["pointing_loss_db"]
        + losses["misc_env_loss_db"]
        + losses["implementation_loss_db"]
    )
    atm_loss_db = losses["atmospheric_loss_db_per_km"] * distance_km
    total_path_and_system_loss_db = (
        fspl_db + atm_loss_db + tx_feed_loss_db + rx_feed_loss_db + extra_fixed_losses_db
    )

    rx_power_dbm = (
        eirp_dbm
        + ant["rx_gain_dbi"]
        - rx_feed_loss_db
        - fspl_db
        - atm_loss_db
        - extra_fixed_losses_db
    )
    fade_margin_db = rx_power_dbm - radio["rx_sensitivity_dbm"]
    link_closes = fade_margin_db >= 0.0

    if fade_margin_db >= reg["target_fade_margin_db"]:
        margin_status = "OK"
    elif fade_margin_db >= reg["min_fade_margin_db"]:
        margin_status = "MARGINAL"
    else:
        margin_status = "FAIL"

    base_mapl_zero = (
        eirp_dbm
        + ant["rx_gain_dbi"]
        - rx_feed_loss_db
        - extra_fixed_losses_db
        - radio["rx_sensitivity_dbm"]
    )
    mapl_target_db = base_mapl_zero - reg["target_fade_margin_db"]
    mapl_min_db = base_mapl_zero - reg["min_fade_margin_db"]
    mapl_zero_margin_db = base_mapl_zero

    max_range_target_km = solve_max_range_km(
        mapl_target_db, freq_mhz, losses["atmospheric_loss_db_per_km"]
    )
    max_range_min_km = solve_max_range_km(
        mapl_min_db, freq_mhz, losses["atmospheric_loss_db_per_km"]
    )
    max_range_zero_margin_km = solve_max_range_km(
        mapl_zero_margin_db, freq_mhz, losses["atmospheric_loss_db_per_km"]
    )

    thermal_noise: dict[str, Any] | None = None
    if radio["bandwidth_hz"] is not None:
        ktb_arg = K_BOLTZMANN * radio["noise_temp_k"] * radio["bandwidth_hz"] * 1000.0
        if not math.isfinite(ktb_arg) or ktb_arg <= 0.0:
            raise InputError(
                f"Thermal noise kTB argument out of finite range (bandwidth_hz={radio['bandwidth_hz']!r}, "
                f"noise_temp_k={radio['noise_temp_k']!r})."
            )
        ktb_dbm = 10.0 * math.log10(ktb_arg)
        nf_db = radio["rx_noise_figure_db"]
        if nf_db is not None:
            eff_nf_floor_dbm: float | None = ktb_dbm + nf_db
            snr_eff_db: float | None = rx_power_dbm - eff_nf_floor_dbm
            implied_min_snr_eff_db: float | None = radio["rx_sensitivity_dbm"] - eff_nf_floor_dbm
        else:
            eff_nf_floor_dbm = None
            snr_eff_db = None
            implied_min_snr_eff_db = None
        thermal_noise = {
            "bandwidth_hz": radio["bandwidth_hz"],
            "noise_temp_k": radio["noise_temp_k"],
            "rx_noise_figure_db": nf_db,
            "ktb_noise_floor_dbm": ktb_dbm,
            "snr_vs_ktb_db": rx_power_dbm - ktb_dbm,
            "implied_min_snr_plus_nf_db": radio["rx_sensitivity_dbm"] - ktb_dbm,
            "effective_noise_floor_dbm": eff_nf_floor_dbm,
            "snr_effective_db": snr_eff_db,
            "implied_min_snr_effective_db": implied_min_snr_eff_db,
        }

    fresnel = compute_fresnel(
        freq_mhz=freq_mhz,
        distance_km=distance_km,
        d1_km=path["obstacle_distance_km"],
        tx_height_m=path["tx_height_m"],
        rx_height_m=path["rx_height_m"],
        obstacle_height_m=path["obstacle_height_m"],
        clearance_fraction=path["min_fresnel_clearance_fraction"],
        earth_k_factor=path["earth_k_factor"],
    )

    regulatory = _evaluate_regulatory(
        region=reg["region"],
        freq_mhz=freq_mhz,
        eirp_dbm=eirp_dbm,
        tx_plus_gain_dbm=tx_plus_gain_dbm,
        eirp_limit_override=reg["eirp_limit_dbm_override"],
    )

    warnings: list[str] = []
    if margin_status == "FAIL":
        warnings.append(
            f"Fade margin ({_fmt(fade_margin_db, 2)} dB) is below minimum ({_fmt(reg['min_fade_margin_db'], 2)} dB)."
        )
    elif margin_status == "MARGINAL":
        warnings.append(
            f"Fade margin ({_fmt(fade_margin_db, 2)} dB) is between minimum ({_fmt(reg['min_fade_margin_db'], 2)} dB) "
            f"and target ({_fmt(reg['target_fade_margin_db'], 2)} dB)."
        )

    if fresnel["horizon_status"] == "BEYOND_HORIZON":
        warnings.append(
            f"Distance ({distance_km:.2f} km) exceeds k={path['earth_k_factor']:.2f} radio horizon "
            f"({fresnel['radio_horizon_km']:.2f} km)."
        )
    if fresnel["clearance_status"] == "BLOCKED":
        warnings.append(
            f"Line-of-sight is blocked at eval point ({_fmt(fresnel['clearance_eval_m'], 2)} m clearance)."
        )
    elif fresnel["clearance_status"] == "MARGINAL":
        warnings.append(
            f"1st Fresnel clearance ({fresnel['clearance_eval_fraction']*100:.1f}%) is below required "
            f"{path['min_fresnel_clearance_fraction']*100:.0f}%."
        )
    if fresnel["ground_grazing_check"]["grazing_warning"]:
        warnings.append(fresnel["ground_grazing_check"]["note"])

    urban_margin_warning = path["environment"] == "urban" and fade_margin_db < 25.0
    if urban_margin_warning:
        warnings.append(
            "Urban environment with fade margin < 25.0 dB: tall scatterers severely perturb two-ray "
            "propagation beyond ideal FSPL (qualitative finding in Khawaja et al., arXiv:1707.04621; "
            "mmWave coefficients are not numerically extrapolated to sub-6 GHz)."
        )
    elif path["environment"] in ("suburban", "maritime"):
        warnings.append(
            f"{path['environment'].capitalize()} A2G links experience two-ray multipath fluctuations "
            "versus altitude beyond ideal FSPL (qualitative guidance from arXiv:1707.04621)."
        )

    if regulatory["exceeds_reference_limit"]:
        warnings.append(
            f"EIRP ({_fmt(eirp_dbm, 2)} dBm) exceeds {regulatory['region'].upper()} advisory reference "
            f"({_fmt(regulatory['reference_eirp_limit_dbm'], 2)} dBm for {regulatory['ism_band_matched']})."
        )
    elif regulatory["tx_plus_gain_exceeds_limit"]:
        warnings.append(
            f"Upper bound TX+Gain without feed loss ({_fmt(tx_plus_gain_dbm, 2)} dBm) exceeds "
            f"{_fmt(regulatory['reference_eirp_limit_dbm'], 2)} dBm reference; verify actual conducted power & pigtail loss."
        )
    if regulatory["region"] != "none" and regulatory["reference_eirp_limit_dbm"] is None:
        warnings.append(regulatory["band_advisory"])

    # Flag any profile values marked as initial estimates needing datasheet check.
    pid = cfg.get("profile_id")
    if pid in PROFILES:
        est_fields = [
            k
            for k, meta in PROFILES[pid]["provenance"].items()
            if meta.get("status") == "initial_estimate_verify_datasheet"
        ]
        if est_fields:
            warnings.append(
                f"Preset '{pid}' uses initial estimate(s) for {', '.join(est_fields)}; verify against manufacturer datasheet."
            )

    warnings.append(
        "GNSS coexistence reminder: onboard RF transmitters/DC-DC converters can desense GNSS receivers "
        f"(~{DEFAULT_GNSS_SIGNAL_DBM:.0f} dBm; u-blox ZED-F9P UBX-18010802 / Spanghero et al. arXiv:2405.07611). "
        "Run the 'coexistence' subcommand."
    )

    # Verdict determination
    if (
        margin_status == "FAIL"
        or fresnel["horizon_status"] == "BEYOND_HORIZON"
        or fresnel["clearance_status"] == "BLOCKED"
    ):
        verdict = "REDESIGN"
        feasible = False
    elif (
        margin_status == "MARGINAL"
        or fresnel["clearance_status"] == "MARGINAL"
        or fresnel["ground_grazing_check"]["grazing_warning"]
        or urban_margin_warning
        or regulatory["exceeds_reference_limit"]
    ):
        verdict = "CAUTION"
        feasible = True
    else:
        verdict = "PASS"
        feasible = True

    return {
        "schema_version": SCHEMA_VERSION,
        "profile_id": pid,
        "name": cfg["name"],
        "verdict": verdict,
        "feasible": feasible,
        "inputs": cfg,
        "link_budget": {
            "wavelength_m": wavelength_m,
            "fspl_db": fspl_db,
            "atmospheric_loss_db": atm_loss_db,
            "tx_feed_loss_db": tx_feed_loss_db,
            "rx_feed_loss_db": rx_feed_loss_db,
            "polarization_loss_db": pol_loss_db,
            "extra_fixed_losses_db": extra_fixed_losses_db,
            "total_path_and_system_loss_db": total_path_and_system_loss_db,
            "tx_plus_gain_dbm": tx_plus_gain_dbm,
            "eirp_dbm": eirp_dbm,
            "eirp_w": eirp_w,
            "eirp_mw": eirp_mw,
            "rx_power_dbm": rx_power_dbm,
            "rx_sensitivity_dbm": radio["rx_sensitivity_dbm"],
            "fade_margin_db": fade_margin_db,
            "link_closes": link_closes,
            "margin_status": margin_status,
            "mapl_target_db": mapl_target_db,
            "mapl_min_db": mapl_min_db,
            "mapl_zero_margin_db": mapl_zero_margin_db,
            "max_range_target_km": max_range_target_km,
            "max_range_min_km": max_range_min_km,
            "max_range_zero_margin_km": max_range_zero_margin_km,
        },
        "thermal_noise": thermal_noise,
        "fresnel": fresnel,
        "regulatory": regulatory,
        "assumptions_provenance": _build_assumptions_provenance(cfg),
        "warnings": warnings,
    }


def run_range_sweep(
    cfg: dict[str, Any],
    *,
    d_min_km: float | None,
    d_max_km: float | None,
    steps: int | None,
    step_km: float | None,
) -> dict[str, Any]:
    if steps is not None and step_km is not None:
        raise InputError("Specify at most one of --steps or --step-km.")

    lo = 0.5 if d_min_km is None else d_min_km
    hi = max(20.0, 2.0 * cfg["path"]["distance_km"]) if d_max_km is None else d_max_km
    if lo <= 0.0:
        raise InputError("d_min_km must be > 0.")
    if hi <= lo:
        raise InputError(f"d_max_km ({hi}) must be > d_min_km ({lo}).")

    distances: list[float] = []
    if step_km is not None:
        if step_km <= 0.0:
            raise InputError("step_km must be > 0.")
        count = 0
        while True:
            d = lo + count * step_km
            if d > hi + 1e-12:
                break
            distances.append(min(d, hi))
            count += 1
            if count > 10_000:
                raise InputError("Range sweep exceeds 10,000 points; increase --step-km.")
        if not distances or distances[-1] < hi - 1e-12:
            distances.append(hi)
    else:
        n = 10 if steps is None else steps
        if n < 2:
            raise InputError("steps must be >= 2.")
        if n > 10_000:
            raise InputError("steps must be <= 10,000.")
        span = hi - lo
        for i in range(n):
            distances.append(lo + span * (i / (n - 1)))

    # Base analysis summary (independent of obstacle distance)
    base_obs = cfg["path"]["obstacle_distance_km"]
    rows: list[dict[str, Any]] = []
    for d in distances:
        pt_cfg = json.loads(json.dumps(cfg))
        pt_cfg["path"]["distance_km"] = d
        if base_obs is not None and base_obs >= d:
            pt_cfg["path"]["obstacle_distance_km"] = None
            pt_cfg["path"]["obstacle_height_m"] = 0.0
        res = analyze_link(pt_cfg)
        lb = res["link_budget"]
        fr = res["fresnel"]
        rows.append({
            "distance_km": d,
            "fspl_db": lb["fspl_db"],
            "atmospheric_loss_db": lb["atmospheric_loss_db"],
            "rx_power_dbm": lb["rx_power_dbm"],
            "fade_margin_db": lb["fade_margin_db"],
            "margin_status": lb["margin_status"],
            "f1_mid_m": fr["f1_mid_m"],
            "fresnel_req_mid_m": fr["fresnel_req_mid_m"],
            "earth_bulge_eval_m": fr["earth_bulge_eval_m"],
            "clearance_eval_fraction": fr["clearance_eval_fraction"],
            "clearance_status": fr["clearance_status"],
            "horizon_status": fr["horizon_status"],
            "verdict": res["verdict"],
        })

    ref_cfg = json.loads(json.dumps(cfg))
    if base_obs is not None and base_obs >= ref_cfg["path"]["distance_km"]:
        ref_cfg["path"]["obstacle_distance_km"] = None
        ref_cfg["path"]["obstacle_height_m"] = 0.0
    ref = analyze_link(ref_cfg)
    return {
        "schema_version": SCHEMA_VERSION,
        "profile_id": cfg["profile_id"],
        "name": cfg["name"],
        "freq_mhz": cfg["radio"]["freq_mhz"],
        "eirp_dbm": ref["link_budget"]["eirp_dbm"],
        "rx_sensitivity_dbm": cfg["radio"]["rx_sensitivity_dbm"],
        "radio_horizon_km": ref["fresnel"]["radio_horizon_km"],
        "max_range_target_km": ref["link_budget"]["max_range_target_km"],
        "max_range_min_km": ref["link_budget"]["max_range_min_km"],
        "max_range_zero_margin_km": ref["link_budget"]["max_range_zero_margin_km"],
        "sweep_bounds_km": {"d_min_km": lo, "d_max_km": hi, "points": len(rows)},
        "rows": rows,
    }


def analyze_coexistence(
    *,
    tx_freq_mhz: float,
    tx_power_dbm: float,
    tx2_freq_mhz: float | None,
    separation_m: float,
    tx_side_gain_dbi: float,
    victim_oob_gain_dbi: float,
    tx_spur_gain_dbi: float,
    gnss_inband_gain_dbi: float,
    filter_rejection_db: float,
    spurious_rejection_db: float,
    harmonic_guard_mhz: float,
    gnss_signal_dbm: float,
    gnss_jam_threshold_dbm: float,
    gnss_oob_blocking_dbm: float,
    max_ant_dim_m: float,
    profile_id: str | None = None,
) -> dict[str, Any]:
    _validate_freq_mhz(tx_freq_mhz, "tx_freq_mhz")
    if tx2_freq_mhz is not None:
        _validate_freq_mhz(tx2_freq_mhz, "tx2_freq_mhz")
    if separation_m <= 0.0:
        raise InputError("separation_m must be > 0.")
    if filter_rejection_db < 0.0:
        raise InputError("filter_rejection_db must be >= 0.")
    if spurious_rejection_db < 0.0:
        raise InputError("spurious_rejection_db must be >= 0.")
    if harmonic_guard_mhz <= 0.0:
        raise InputError("harmonic_guard_mhz must be > 0.")
    if max_ant_dim_m <= 0.0:
        raise InputError("max_ant_dim_m must be > 0.")

    # Near-field / Fraunhofer check across TX and optional TX2 (worst-case boundary)
    nf_freqs = [tx_freq_mhz] + ([tx2_freq_mhz] if tx2_freq_mhz is not None else [])
    nf_lambdas = [C_LIGHT / (f * 1.0e6) for f in nf_freqs]
    lambda_tx_m = nf_lambdas[0]
    d_reactive_m = max(lam / (2.0 * math.pi) for lam in nf_lambdas)
    d_fraunhofer_m = max((2.0 * max_ant_dim_m * max_ant_dim_m) / lam for lam in nf_lambdas)
    d_far_field_2lambda_m = max(2.0 * lam for lam in nf_lambdas)
    near_field_boundary_m = max(d_fraunhofer_m, d_far_field_2lambda_m)
    near_field_warning = separation_m < near_field_boundary_m

    # Isolation & coupled levels (far-field Friis approximation, clamped >= 0 dB to forbid passive gain)
    sep_km = separation_m / 1000.0
    raw_iso_tx_db = compute_fspl_db(sep_km, tx_freq_mhz)
    iso_tx_db = max(0.0, raw_iso_tx_db)
    p_oob_coupled_dbm = (
        tx_power_dbm + tx_side_gain_dbi + victim_oob_gain_dbi - iso_tx_db - filter_rejection_db
    )
    oob_blocking_margin_db = gnss_oob_blocking_dbm - p_oob_coupled_dbm

    gnss_ref_freq_mhz = GNSS_BANDS_MHZ["L5"]
    raw_iso_gnss_db = compute_fspl_db(sep_km, gnss_ref_freq_mhz)
    iso_gnss_db = max(0.0, raw_iso_gnss_db)
    fspl_clamped_near_field = (raw_iso_tx_db < 0.0) or (raw_iso_gnss_db < 0.0)
    p_spur_inband_dbm = (
        tx_power_dbm
        - spurious_rejection_db
        + tx_spur_gain_dbi
        + gnss_inband_gain_dbi
        - iso_gnss_db
    )
    inband_desense_margin_db = gnss_jam_threshold_dbm - p_spur_inband_dbm

    # Harmonic, IMD2 and IMD3 collision checks against GNSS L1/L2/L5
    collisions: list[dict[str, Any]] = []

    def _check_product(kind: str, expr: str, freq_prod_mhz: float, critical: bool) -> None:
        for band_name, band_freq in GNSS_BANDS_MHZ.items():
            offset = freq_prod_mhz - band_freq
            if abs(offset) <= harmonic_guard_mhz:
                collisions.append({
                    "kind": kind,
                    "expression": expr,
                    "product_freq_mhz": freq_prod_mhz,
                    "gnss_band": band_name,
                    "gnss_freq_mhz": band_freq,
                    "offset_mhz": offset,
                    "severity": "CRITICAL" if critical else "CAUTION",
                })

    for n in range(1, 6):
        kind = "fundamental" if n == 1 else f"harmonic_{n}"
        _check_product(kind, f"{n}*f1", n * tx_freq_mhz, critical=(n <= 3))

    if tx2_freq_mhz is not None:
        for n in range(1, 6):
            kind = "tx2_fundamental" if n == 1 else f"tx2_harmonic_{n}"
            _check_product(kind, f"{n}*f2", n * tx2_freq_mhz, critical=(n <= 3))

        # IMD2: |f1 - f2| and f1 + f2
        _check_product("imd2", "|f1 - f2|", abs(tx_freq_mhz - tx2_freq_mhz), critical=True)
        _check_product("imd2", "f1 + f2", tx_freq_mhz + tx2_freq_mhz, critical=True)

        # IMD3: difference and sum products (|2*f1 - f2|, |2*f2 - f1|, 2*f1 + f2, 2*f2 + f1)
        _check_product("imd3", "|2*f1 - f2|", abs(2.0 * tx_freq_mhz - tx2_freq_mhz), critical=True)
        _check_product("imd3", "|2*f2 - f1|", abs(2.0 * tx2_freq_mhz - tx_freq_mhz), critical=True)
        _check_product("imd3", "2*f1 + f2", 2.0 * tx_freq_mhz + tx2_freq_mhz, critical=True)
        _check_product("imd3", "2*f2 + f1", 2.0 * tx2_freq_mhz + tx_freq_mhz, critical=True)

    critical_collision = any(c["severity"] == "CRITICAL" for c in collisions)
    non_critical_collision = any(c["severity"] == "CAUTION" for c in collisions)

    warnings: list[str] = []
    if critical_collision:
        warnings.append(
            "Critical RF spectral collision (fundamental/2nd/3rd harmonic/IMD2/IMD3) falls within "
            f"+/-{harmonic_guard_mhz:.1f} MHz of a GNSS band (L1/L2/L5)."
        )
    elif non_critical_collision:
        warnings.append(
            "Higher-order harmonic (4th/5th) falls within GNSS guard window; verify TX harmonic filtering."
        )
    if near_field_warning:
        warnings.append(
            f"Antenna separation ({separation_m:.3f} m) is inside reactive/Fraunhofer near-field boundary "
            f"({near_field_boundary_m:.3f} m); far-field Friis isolation is NOT conservative."
        )
    if fspl_clamped_near_field:
        warnings.append(
            "Far-field FSPL formula returned < 0 dB at this separation; clamped to 0.0 dB (near-field breakdown — "
            "measure S21 isolation on a VNA)."
        )
    if p_oob_coupled_dbm >= gnss_oob_blocking_dbm:
        warnings.append(
            f"Coupled OOB power ({_fmt(p_oob_coupled_dbm, 2)} dBm) meets/exceeds GNSS OOB blocking threshold "
            f"({_fmt(gnss_oob_blocking_dbm, 2)} dBm)."
        )
    elif oob_blocking_margin_db < 10.0:
        warnings.append(
            f"OOB blocking margin ({_fmt(oob_blocking_margin_db, 2)} dB) is below 10 dB target."
        )
    if p_spur_inband_dbm >= gnss_jam_threshold_dbm:
        warnings.append(
            f"In-band GNSS spurious power ({_fmt(p_spur_inband_dbm, 2)} dBm) meets/exceeds GNSS desense/jamming "
            f"threshold ({_fmt(gnss_jam_threshold_dbm, 2)} dBm)."
        )
    elif inband_desense_margin_db < 10.0:
        warnings.append(
            f"In-band GNSS desense margin ({_fmt(inband_desense_margin_db, 2)} dB) is below 10 dB target."
        )

    if (
        critical_collision
        or p_oob_coupled_dbm >= gnss_oob_blocking_dbm
        or p_spur_inband_dbm >= gnss_jam_threshold_dbm
    ):
        verdict = "REDESIGN"
        feasible = False
    elif (
        non_critical_collision
        or near_field_warning
        or oob_blocking_margin_db < 10.0
        or inband_desense_margin_db < 10.0
    ):
        verdict = "CAUTION"
        feasible = True
    else:
        verdict = "PASS"
        feasible = True

    checklist = [
        "Monitor UBX-MON-RF (jamming state, broadband noise, CW indicator, AGC) during bench and flight TX sweeps (u-blox ZED-F9P UBX-18010802).",
        "Place low-capacitance RF ESD protection (e.g., PESD0402-140, 0.25 pF) on external GNSS antenna feed with 50 Ohm controlled impedance (UBX-18010802 §8.9).",
        "Separate GNSS patch/mast physically from VTX, telemetry, ESC power cables, unshielded DC-DC inductors, and USB3 companion links (Spanghero et al., arXiv:2405.07611).",
        "Use ground-plane shielding/choke/notch filtering where 900/1250/2400 MHz TX harmonics or IMD2/IMD3 overlap GNSS L1/L2/L5.",
        f"Remember GNSS signal vulnerability: nominal received power is ~{gnss_signal_dbm:.0f} dBm (verify LNA/SAW filter specs in GNSS datasheet).",
    ]

    return {
        "schema_version": SCHEMA_VERSION,
        "profile_id": profile_id,
        "verdict": verdict,
        "feasible": feasible,
        "inputs": {
            "tx_freq_mhz": tx_freq_mhz,
            "tx_power_dbm": tx_power_dbm,
            "tx2_freq_mhz": tx2_freq_mhz,
            "separation_m": separation_m,
            "tx_side_gain_dbi": tx_side_gain_dbi,
            "victim_oob_gain_dbi": victim_oob_gain_dbi,
            "tx_spur_gain_dbi": tx_spur_gain_dbi,
            "gnss_inband_gain_dbi": gnss_inband_gain_dbi,
            "filter_rejection_db": filter_rejection_db,
            "spurious_rejection_db": spurious_rejection_db,
            "harmonic_guard_mhz": harmonic_guard_mhz,
            "gnss_signal_dbm": gnss_signal_dbm,
            "gnss_jam_threshold_dbm": gnss_jam_threshold_dbm,
            "gnss_oob_blocking_dbm": gnss_oob_blocking_dbm,
            "max_ant_dim_m": max_ant_dim_m,
        },
        "near_field": {
            "wavelength_tx_m": lambda_tx_m,
            "d_reactive_m": d_reactive_m,
            "d_fraunhofer_m": d_fraunhofer_m,
            "d_far_field_2lambda_m": d_far_field_2lambda_m,
            "near_field_boundary_m": near_field_boundary_m,
            "near_field_warning": near_field_warning,
        },
        "coupling": {
            "isolation_fspl_tx_freq_db": iso_tx_db,
            "p_oob_coupled_dbm": p_oob_coupled_dbm,
            "gnss_oob_blocking_dbm": gnss_oob_blocking_dbm,
            "oob_blocking_margin_db": oob_blocking_margin_db,
            "gnss_ref_freq_mhz": gnss_ref_freq_mhz,
            "isolation_fspl_gnss_freq_db": iso_gnss_db,
            "p_spur_inband_dbm": p_spur_inband_dbm,
            "gnss_jam_threshold_dbm": gnss_jam_threshold_dbm,
            "inband_desense_margin_db": inband_desense_margin_db,
            "gnss_signal_dbm": gnss_signal_dbm,
            "spurious_to_gnss_signal_db": p_spur_inband_dbm - gnss_signal_dbm,
        },
        "spectral_collisions": collisions,
        "assumptions_provenance": {
            "gnss_signal_dbm": {
                "value": gnss_signal_dbm,
                "unit": "dBm",
                "status": "verified_reference",
                "physical_range": [-167.0, -165.0],
                "origin": "docs/analise-referencias.md §3.4 / docs/roadmap-melhorias.md Phase 5.",
                "override": "--gnss-signal-dbm",
            },
            "gnss_jam_threshold_dbm": {
                "value": gnss_jam_threshold_dbm,
                "unit": "dBm",
                "status": "initial_estimate_verify_datasheet",
                "physical_range": [-140.0, -110.0],
                "origin": "Initial CW in-band desense threshold estimate; verify in GNSS receiver datasheet.",
                "override": "--gnss-jam-threshold-dbm",
            },
            "gnss_oob_blocking_dbm": {
                "value": gnss_oob_blocking_dbm,
                "unit": "dBm",
                "status": "initial_estimate_verify_datasheet",
                "physical_range": [-30.0, 0.0],
                "origin": "Initial out-of-band LNA compression/blocking threshold estimate; verify in GNSS datasheet.",
                "override": "--gnss-oob-blocking-dbm",
            },
            "spurious_rejection_db": {
                "value": spurious_rejection_db,
                "unit": "dB",
                "status": "initial_estimate_verify_datasheet",
                "physical_range": [30.0, 80.0],
                "origin": "Initial TX spurious/harmonic emission suppression estimate; verify TX compliance report.",
                "override": "--spurious-rejection-db",
            },
            "tx_spur_gain_dbi": {
                "value": tx_spur_gain_dbi,
                "unit": "dBi",
                "status": "initial_estimate_verify_datasheet",
                "physical_range": [-10.0, 10.0],
                "origin": "Initial isotropic OOB antenna gain estimate at GNSS frequency.",
                "override": "--tx-spur-gain-dbi",
            },
            "gnss_inband_gain_dbi": {
                "value": gnss_inband_gain_dbi,
                "unit": "dBi",
                "status": "initial_estimate_verify_datasheet",
                "physical_range": [-5.0, 6.0],
                "origin": "Initial isotropic GNSS antenna side-lobe gain estimate.",
                "override": "--gnss-inband-gain-dbi",
            },
        },
        "warnings": warnings,
        "checklist": checklist,
    }


def _format_profiles_text() -> str:
    lines = ["Built-in RF Profiles (verify initial estimates against manufacturer datasheets):", ""]
    lines.append(f"{'Profile ID':<22} {'Freq(MHz)':>10} {'TX(dBm)':>8} {'Sens(dBm)':>10} {'BW(MHz)':>8}  Regime")
    lines.append("-" * 88)
    for pid, p in PROFILES.items():
        bw = "N/A" if p["bandwidth_hz"] is None else _fmt(p["bandwidth_hz"] / 1.0e6, 2)
        lines.append(
            f"{pid:<22} {_fmt(p['freq_mhz'], 1):>10} {_fmt(p['tx_power_dbm'], 1):>8} "
            f"{_fmt(p['rx_sensitivity_dbm'], 1):>10} {bw:>8}  {p['regime']}"
        )
    return "\n".join(lines)


def _format_analyze_text(res: dict[str, Any]) -> str:
    lb = res["link_budget"]
    fr = res["fresnel"]
    reg = res["regulatory"]
    tn = res["thermal_noise"]
    lines = [
        f"RF Link Budget: {res['name']}",
        f"Verdict: {res['verdict']} (feasible={res['feasible']})",
        "",
        f"  Frequency:         {_fmt(res['inputs']['radio']['freq_mhz'], 2)} MHz  (lambda = {_fmt(lb['wavelength_m'], 4)} m)",
        f"  Distance:          {_fmt(res['inputs']['path']['distance_km'], 3)} km",
        f"  TX+Gain (no feed): {_fmt(lb['tx_plus_gain_dbm'], 2)} dBm",
        f"  EIRP:              {_fmt(lb['eirp_dbm'], 2)} dBm  ({_fmt(lb['eirp_mw'], 1)} mW / {_fmt(lb['eirp_w'], 3)} W)",
        f"  FSPL (ITU-R P.525):{_fmt(lb['fspl_db'], 2)} dB",
        f"  Feed + Extra Loss: TX {_fmt(lb['tx_feed_loss_db'], 2)} + RX {_fmt(lb['rx_feed_loss_db'], 2)} + Extra {_fmt(lb['extra_fixed_losses_db'], 2)} + Atm {_fmt(lb['atmospheric_loss_db'], 2)} dB",
        f"  RX Power:          {_fmt(lb['rx_power_dbm'], 2)} dBm  (Sens: {_fmt(lb['rx_sensitivity_dbm'], 2)} dBm)",
        f"  Fade Margin:       {_fmt(lb['fade_margin_db'], 2)} dB  [{lb['margin_status']}, link_closes={lb['link_closes']}]",
        f"  Max Range (target):{_fmt(lb['max_range_target_km'], 2)} km  (min: {_fmt(lb['max_range_min_km'], 2)} km, 0 dB: {_fmt(lb['max_range_zero_margin_km'], 2)} km)",
    ]
    if tn is not None:
        lines.append(
            f"  Thermal Noise:     kTB = {_fmt(tn['ktb_noise_floor_dbm'], 2)} dBm @ {_fmt(tn['bandwidth_hz']/1e6, 2)} MHz "
            f"(SNR vs kTB = {_fmt(tn['snr_vs_ktb_db'], 2)} dB)"
        )
        if tn["rx_noise_figure_db"] is not None:
            lines.append(
                f"  Effective Noise:   N_eff = {_fmt(tn['effective_noise_floor_dbm'], 2)} dBm (NF={_fmt(tn['rx_noise_figure_db'], 2)} dB, "
                f"SNR_eff = {_fmt(tn['snr_effective_db'], 2)} dB)"
            )
    lines.extend([
        "",
        f"  Fresnel 1st Zone:  F1_mid = {_fmt(fr['f1_mid_m'], 2)} m  (req {int(round(fr['min_fresnel_clearance_fraction']*100))}% = {_fmt(fr['fresnel_req_mid_m'], 2)} m)",
        f"  Eval Point ({fr['eval_point_type']}): d1={_fmt(fr['d1_eval_km'], 3)} km, clear={_fmt(fr['clearance_eval_m'], 2)} m ({_fmt(fr['clearance_eval_fraction']*100, 1)}%) [{fr['clearance_status']}]",
        f"  Earth Bulge / LOS: bulge={_fmt(fr['earth_bulge_eval_m'], 2)} m, horizon={_fmt(fr['radio_horizon_km'], 2)} km (k={_fmt(fr['earth_k_factor'], 2)}) [{fr['horizon_status']}]",
        f"  Ground Grazing:    clear_frac={_fmt(fr['ground_grazing_check']['clearance_fraction']*100, 1)}% warning={fr['ground_grazing_check']['grazing_warning']}",
        "",
        f"  Regulatory ({reg['region'].upper()}): band={reg['ism_band_matched'] or 'UNMAPPED'}, "
        f"limit={'N/A' if reg['reference_eirp_limit_dbm'] is None else _fmt(reg['reference_eirp_limit_dbm'], 1) + ' dBm'}, "
        f"exceeds={reg['exceeds_reference_limit']}",
    ])
    if res["warnings"]:
        lines.append("")
        lines.append("Warnings:")
        for w in res["warnings"]:
            lines.append(f"  - {w}")
    return "\n".join(lines)


def _format_range_sweep_text(res: dict[str, Any]) -> str:
    lines = [
        f"RF Range Sweep: {res['name']} ({_fmt(res['freq_mhz'], 1)} MHz, EIRP={_fmt(res['eirp_dbm'], 2)} dBm, Horizon={_fmt(res['radio_horizon_km'], 2)} km)",
        f"Max Range: target={_fmt(res['max_range_target_km'], 2)} km | min={_fmt(res['max_range_min_km'], 2)} km | 0 dB={_fmt(res['max_range_zero_margin_km'], 2)} km",
        "",
        f"{'Dist(km)':>9} {'FSPL(dB)':>9} {'Prx(dBm)':>9} {'Margin':>8} {'F1mid(m)':>9} {'Clr(%)':>8}  Status",
        "-" * 74,
    ]
    for r in res["rows"]:
        lines.append(
            f"{_fmt(r['distance_km'], 2):>9} {_fmt(r['fspl_db'], 2):>9} {_fmt(r['rx_power_dbm'], 2):>9} "
            f"{_fmt(r['fade_margin_db'], 2):>8} {_fmt(r['f1_mid_m'], 2):>9} {_fmt(r['clearance_eval_fraction']*100, 1):>8}  {r['verdict']}"
        )
    return "\n".join(lines)


def _format_fresnel_text(fr: dict[str, Any]) -> str:
    return "\n".join([
        f"1st Fresnel Zone & Radio Horizon (k={_fmt(fr['earth_k_factor'], 2)})",
        f"  Eval Point ({fr['eval_point_type']}): d1={_fmt(fr['d1_eval_km'], 3)} km, d2={_fmt(fr['d2_eval_km'], 3)} km",
        f"  F1 (midpoint):     {_fmt(fr['f1_mid_m'], 2)} m  (req={_fmt(fr['fresnel_req_mid_m'], 2)} m)",
        f"  F1 (eval point):   {_fmt(fr['f1_eval_m'], 2)} m  (req={_fmt(fr['fresnel_req_eval_m'], 2)} m)",
        f"  Earth Bulge:       {_fmt(fr['earth_bulge_eval_m'], 2)} m",
        f"  LOS Height:        {_fmt(fr['los_height_eval_m'], 2)} m  (min required={_fmt(fr['min_required_los_height_eval_m'], 2)} m)",
        f"  Clearance:         {_fmt(fr['clearance_eval_m'], 2)} m ({_fmt(fr['clearance_eval_fraction']*100, 1)}%) [{fr['clearance_status']}]",
        f"  Radio Horizon:     {_fmt(fr['radio_horizon_km'], 2)} km [{fr['horizon_status']}]",
        f"  Ground Grazing:    clear_frac={_fmt(fr['ground_grazing_check']['clearance_fraction']*100, 1)}% warning={fr['ground_grazing_check']['grazing_warning']}",
    ])


def _format_coexistence_text(res: dict[str, Any]) -> str:
    nf = res["near_field"]
    cp = res["coupling"]
    lines = [
        f"RF / GNSS Coexistence Audit — Verdict: {res['verdict']} (feasible={res['feasible']})",
        f"  TX: {_fmt(res['inputs']['tx_freq_mhz'], 2)} MHz @ {_fmt(res['inputs']['tx_power_dbm'], 1)} dBm, separation={_fmt(res['inputs']['separation_m'], 3)} m",
        f"  Near-Field Bound:  {_fmt(nf['near_field_boundary_m'], 3)} m  (warning={nf['near_field_warning']})",
        f"  OOB Coupled:       {_fmt(cp['p_oob_coupled_dbm'], 2)} dBm vs {_fmt(cp['gnss_oob_blocking_dbm'], 2)} dBm (margin={_fmt(cp['oob_blocking_margin_db'], 2)} dB)",
        f"  In-Band Spurious:  {_fmt(cp['p_spur_inband_dbm'], 2)} dBm vs {_fmt(cp['gnss_jam_threshold_dbm'], 2)} dBm (margin={_fmt(cp['inband_desense_margin_db'], 2)} dB)",
        f"  Collisions Found:  {len(res['spectral_collisions'])}",
    ]
    for c in res["spectral_collisions"]:
        lines.append(
            f"    - [{c['severity']}] {c['kind']} ({c['expression']}) = {_fmt(c['product_freq_mhz'], 2)} MHz "
            f"vs {c['gnss_band']} ({_fmt(c['gnss_freq_mhz'], 2)} MHz, offset={_fmt(c['offset_mhz'], 2)} MHz)"
        )
    if res["warnings"]:
        lines.append("Warnings:")
        for w in res["warnings"]:
            lines.append(f"  - {w}")
    lines.append("Checklist:")
    for item in res["checklist"]:
        lines.append(f"  - {item}")
    return "\n".join(lines)


def _add_link_override_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--preset", type=str, default=None, help="Built-in radio profile preset.")
    p.add_argument("--config", type=str, default=None, help="JSON config file path or '-' for stdin.")
    p.add_argument("--freq-mhz", type=_parse_finite_float, default=None)
    p.add_argument("--distance-km", type=_parse_finite_float, default=None)
    p.add_argument("--tx-power-dbm", type=_parse_finite_float, default=None)
    p.add_argument("--tx-gain-dbi", type=_parse_finite_float, default=None)
    p.add_argument("--rx-gain-dbi", type=_parse_finite_float, default=None)
    p.add_argument("--rx-sensitivity-dbm", type=_parse_finite_float, default=None)
    p.add_argument("--tx-cable-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--tx-conn-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--rx-cable-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--rx-conn-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--polarization-mode", choices=POLARIZATION_MODES, default=None)
    p.add_argument("--polarization-angle-deg", type=_parse_finite_float, default=None)
    p.add_argument("--polarization-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--pointing-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--misc-env-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--impl-loss-db", type=_parse_finite_float, default=None)
    p.add_argument("--atm-loss-db-per-km", type=_parse_finite_float, default=None)
    p.add_argument("--bandwidth-hz", type=_parse_finite_float, default=None)
    p.add_argument("--rx-noise-figure-db", type=_parse_finite_float, default=None)
    p.add_argument("--noise-temp-k", type=_parse_finite_float, default=None)
    p.add_argument("--target-margin-db", type=_parse_finite_float, default=None)
    p.add_argument("--min-margin-db", type=_parse_finite_float, default=None)
    p.add_argument("--tx-height-m", type=_parse_finite_float, default=None)
    p.add_argument("--rx-height-m", type=_parse_finite_float, default=None)
    p.add_argument("--obstacle-distance-km", type=_parse_finite_float, default=None)
    p.add_argument("--obstacle-height-m", type=_parse_finite_float, default=None)
    p.add_argument("--min-fresnel-clearance", type=_parse_finite_float, default=None)
    p.add_argument("--earth-k-factor", type=_parse_finite_float, default=None)
    p.add_argument("--environment", choices=ENVIRONMENTS, default=None)
    p.add_argument("--region", choices=REGIONS, default=None)
    p.add_argument("--eirp-limit-dbm", type=_parse_finite_float, default=None)


def _load_effective_config(args: argparse.Namespace) -> dict[str, Any]:
    if args.preset is not None and args.config is not None:
        raise InputError("Specify at most one of --preset or --config.")
    if args.config is not None:
        raw_cfg = _load_json_config(args.config)
        # Ensure all sections exist before applying CLI overrides
        for sec in ("radio", "antennas", "losses", "path", "margins_and_regulatory"):
            if sec not in raw_cfg or not isinstance(raw_cfg[sec], dict):
                raise InputError(f"Config missing required object section '{sec}'.")
        cfg = json.loads(json.dumps(raw_cfg))
    else:
        cfg = _build_preset_config(args.preset or DEFAULT_PROFILE_ID)
    _apply_cli_overrides(cfg, args)
    sweep_max_d = getattr(args, "d_max_km", None) if getattr(args, "command", None) == "range-sweep" else None
    return _validate_and_normalize_config(cfg, sweep_max_distance_km=sweep_max_d)


def build_parser() -> _StrictArgumentParser:
    parser = _StrictArgumentParser(
        prog="rf_link_calc.py",
        description="Pure-stdlib UAV RF link budget, Fresnel zone, radio horizon & GNSS coexistence calculator.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_prof = sub.add_parser("profiles", help="List built-in RF profiles with provenance.")
    p_prof.add_argument("--json", action="store_true")

    p_ex = sub.add_parser("example", help="Print an editable JSON config for a preset.")
    p_ex.add_argument("--preset", type=str, default=DEFAULT_PROFILE_ID)

    p_an = sub.add_parser("analyze", help="Run full RF link budget, Fresnel, horizon & regulatory analysis.")
    _add_link_override_args(p_an)
    p_an.add_argument("--json", action="store_true")

    p_sw = sub.add_parser("range-sweep", help="Sweep distance and report margin/Fresnel/horizon.")
    _add_link_override_args(p_sw)
    p_sw.add_argument("--d-min-km", type=_parse_finite_float, default=None)
    p_sw.add_argument("--d-max-km", type=_parse_finite_float, default=None)
    p_sw.add_argument("--steps", type=_parse_int, default=None)
    p_sw.add_argument("--step-km", type=_parse_finite_float, default=None)
    p_sw.add_argument("--json", action="store_true")

    p_fr = sub.add_parser("fresnel", help="Compute 1st Fresnel zone clearance and 4/3 Earth radio horizon.")
    p_fr.add_argument("--freq-mhz", type=_parse_finite_float, required=True)
    p_fr.add_argument("--distance-km", type=_parse_finite_float, required=True)
    p_fr.add_argument("--d1-km", type=_parse_finite_float, default=None)
    p_fr.add_argument("--tx-height-m", type=_parse_finite_float, default=2.0)
    p_fr.add_argument("--rx-height-m", type=_parse_finite_float, default=120.0)
    p_fr.add_argument("--obstacle-height-m", type=_parse_finite_float, default=0.0)
    p_fr.add_argument("--clearance-fraction", type=_parse_finite_float, default=0.6)
    p_fr.add_argument("--earth-k-factor", type=_parse_finite_float, default=DEFAULT_EARTH_K_FACTOR)
    p_fr.add_argument("--json", action="store_true")

    p_co = sub.add_parser("coexistence", help="Audit onboard RF coexistence and GNSS desense risk.")
    p_co.add_argument("--preset", type=str, default=None)
    p_co.add_argument("--tx-freq-mhz", type=_parse_finite_float, default=None)
    p_co.add_argument("--tx-power-dbm", type=_parse_finite_float, default=None)
    p_co.add_argument("--tx2-freq-mhz", type=_parse_finite_float, default=None)
    p_co.add_argument("--separation-m", type=_parse_finite_float, default=0.20)
    p_co.add_argument("--tx-side-gain-dbi", type=_parse_finite_float, default=0.0)
    p_co.add_argument("--victim-oob-gain-dbi", type=_parse_finite_float, default=0.0)
    p_co.add_argument("--tx-spur-gain-dbi", type=_parse_finite_float, default=0.0)
    p_co.add_argument("--gnss-inband-gain-dbi", type=_parse_finite_float, default=0.0)
    p_co.add_argument("--filter-rejection-db", type=_parse_finite_float, default=0.0)
    p_co.add_argument("--spurious-rejection-db", type=_parse_finite_float, default=50.0)
    p_co.add_argument("--harmonic-guard-mhz", type=_parse_finite_float, default=25.0)
    p_co.add_argument("--gnss-signal-dbm", type=_parse_finite_float, default=DEFAULT_GNSS_SIGNAL_DBM)
    p_co.add_argument("--gnss-jam-threshold-dbm", type=_parse_finite_float, default=-130.0)
    p_co.add_argument("--gnss-oob-blocking-dbm", type=_parse_finite_float, default=-20.0)
    p_co.add_argument("--max-ant-dim-m", type=_parse_finite_float, default=0.05)
    p_co.add_argument("--json", action="store_true")

    return parser


def main(argv: list[str] | None = None) -> int:
    try:
        parser = build_parser()
        args = parser.parse_args(argv)

        if args.command == "profiles":
            if args.json:
                print(_dump_json({"schema_version": SCHEMA_VERSION, "profiles": list(PROFILES.values())}))
            else:
                print(_format_profiles_text())
            return 0

        if args.command == "example":
            cfg = _build_preset_config(args.preset)
            print(_dump_json(cfg))
            return 0

        if args.command == "analyze":
            cfg = _load_effective_config(args)
            res = _normalize_zero(analyze_link(cfg))
            print(_dump_json(res) if args.json else _format_analyze_text(res))
            return 0

        if args.command == "range-sweep":
            cfg = _load_effective_config(args)
            res = _normalize_zero(
                run_range_sweep(
                    cfg,
                    d_min_km=args.d_min_km,
                    d_max_km=args.d_max_km,
                    steps=args.steps,
                    step_km=args.step_km,
                )
            )
            print(_dump_json(res) if args.json else _format_range_sweep_text(res))
            return 0

        if args.command == "fresnel":
            if args.freq_mhz <= 0.0:
                raise InputError("freq_mhz must be > 0.")
            if args.distance_km <= 0.0:
                raise InputError("distance_km must be > 0.")
            if args.tx_height_m < 0.0 or args.rx_height_m < 0.0 or args.obstacle_height_m < 0.0:
                raise InputError("Heights must be >= 0.")
            if args.clearance_fraction <= 0.0 or args.clearance_fraction > 1.0:
                raise InputError("clearance_fraction must satisfy 0 < frac <= 1.")
            if args.earth_k_factor <= 0.0:
                raise InputError("earth_k_factor must be > 0.")
            fr = _normalize_zero(
                compute_fresnel(
                    freq_mhz=args.freq_mhz,
                    distance_km=args.distance_km,
                    d1_km=args.d1_km,
                    tx_height_m=args.tx_height_m,
                    rx_height_m=args.rx_height_m,
                    obstacle_height_m=args.obstacle_height_m,
                    clearance_fraction=args.clearance_fraction,
                    earth_k_factor=args.earth_k_factor,
                )
            )
            print(_dump_json(fr) if args.json else _format_fresnel_text(fr))
            return 0

        if args.command == "coexistence":
            pid = args.preset
            if pid is not None:
                if pid not in PROFILES:
                    raise InputError(
                        f"Unknown preset '{pid}'. Available: {', '.join(sorted(PROFILES.keys()))}"
                    )
                base_freq = PROFILES[pid]["freq_mhz"]
                base_tx = PROFILES[pid]["tx_power_dbm"]
            else:
                base_freq = 2450.0
                base_tx = 30.0
            tx_freq = base_freq if args.tx_freq_mhz is None else args.tx_freq_mhz
            tx_pwr = base_tx if args.tx_power_dbm is None else args.tx_power_dbm
            res = _normalize_zero(
                analyze_coexistence(
                    tx_freq_mhz=tx_freq,
                    tx_power_dbm=tx_pwr,
                    tx2_freq_mhz=args.tx2_freq_mhz,
                    separation_m=args.separation_m,
                    tx_side_gain_dbi=args.tx_side_gain_dbi,
                    victim_oob_gain_dbi=args.victim_oob_gain_dbi,
                    tx_spur_gain_dbi=args.tx_spur_gain_dbi,
                    gnss_inband_gain_dbi=args.gnss_inband_gain_dbi,
                    filter_rejection_db=args.filter_rejection_db,
                    spurious_rejection_db=args.spurious_rejection_db,
                    harmonic_guard_mhz=args.harmonic_guard_mhz,
                    gnss_signal_dbm=args.gnss_signal_dbm,
                    gnss_jam_threshold_dbm=args.gnss_jam_threshold_dbm,
                    gnss_oob_blocking_dbm=args.gnss_oob_blocking_dbm,
                    max_ant_dim_m=args.max_ant_dim_m,
                    profile_id=pid,
                )
            )
            print(_dump_json(res) if args.json else _format_coexistence_text(res))
            return 0

        raise InputError(f"Unknown command: {args.command}")
    except (
        InputError,
        ZeroDivisionError,
        OverflowError,
        ValueError,
        TypeError,
        KeyError,
        AttributeError,
        IndexError,
        OSError,
        UnicodeDecodeError,
        RecursionError,
    ) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
