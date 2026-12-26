"""Verification checks for read-only KiCad 6/7/8/9 S-expression auditor (Phase 7)."""

from __future__ import annotations

import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

from .common import ROOT, parse_strict_json, run_cmd


def check_kicad_audit() -> None:
    """Phase 7: pure-stdlib KiCad 6/7/8/9 S-expression auditor (KA01-KA11)."""
    py = [sys.executable, "-B"]
    ka_script = str(ROOT / "skills/pcb-hardware-review/scripts/kicad_audit.py")
    pt_script = str(ROOT / "skills/pcb-hardware-review/scripts/pcb_trace_calc.py")
    neg_zero_re = re.compile(r"(?<![0-9A-Za-z_])-0\.0+(?![0-9])")

    def parse_strict(raw: str, label: str) -> Any:
        assert not neg_zero_re.search(raw), f"{label}: found -0.0 in JSON output"

        def _reject(tok: str) -> Any:
            raise AssertionError(f"{label}: non-finite JSON token {tok}")

        return json.loads(raw, parse_constant=_reject)

    def run_ka(args: list[str], stdin_text: str | None = None) -> subprocess.CompletedProcess[str]:
        return run_cmd([*py, ka_script, *args], stdin_text=stdin_text)

    def run_json(args: list[str], label: str, stdin_text: str | None = None) -> dict[str, Any]:
        proc = run_ka(args, stdin_text=stdin_text)
        assert proc.returncode == 0, f"{label}: exit {proc.returncode}\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        return parse_strict(proc.stdout, label)

    def assert_bad(args: list[str], err_hint: str = "", stdin_text: str | None = None) -> None:
        proc = run_ka(args, stdin_text=stdin_text)
        assert proc.returncode == 2, f"Expected exit 2 for {args}, got {proc.returncode}\nSTDOUT:{proc.stdout}\nSTDERR:{proc.stderr}"
        assert "Error:" in proc.stderr, f"Missing 'Error:' in stderr for {args}: {proc.stderr!r}"
        assert "Traceback" not in proc.stderr, f"Raw traceback leaked for {args}: {proc.stderr!r}"
        if err_hint:
            assert err_hint.lower() in proc.stderr.lower(), f"Expected {err_hint!r} in stderr for {args}: {proc.stderr!r}"

    # KA01: thresholds & example JSON hygiene + provenance metadata
    th = run_json(["thresholds", "--json"], "KA01_thresholds")
    for k, spec in th.items():
        for req in ("default", "unit", "formula", "provenance", "source", "override_key"):
            assert req in spec, f"KA01: missing {req} in threshold {k}"
        assert spec["provenance"] in ("verified_reference", "initial_estimate"), (k, spec["provenance"])
    ex_cfg = run_json(["example"], "KA01_example")
    assert "thresholds" in ex_cfg and "power_nets" in ex_cfg

    # Synthetic KiCad S-expression builders (generated purely in TemporaryDirectory)
    def lib_2pin(lib_id: str, pin1_xy: tuple[float, float] = (0.0, 3.81), pin2_xy: tuple[float, float] = (0.0, -3.81)) -> str:
        return (
            f'(symbol "{lib_id}" (symbol "{lib_id.split(":")[-1]}_1_1"\n'
            f'  (pin passive line (at {pin1_xy[0]} {pin1_xy[1]} 270) (length 1.27) (name "1") (number "1"))\n'
            f'  (pin passive line (at {pin2_xy[0]} {pin2_xy[1]} 90) (length 1.27) (name "2") (number "2"))))\n'
        )

    def lib_asym_2pin(lib_id: str) -> str:
        return (
            f'(symbol "{lib_id}" (symbol "{lib_id.split(":")[-1]}_1_1"\n'
            f'  (pin passive line (at 2.54 5.08 0) (length 1.27) (name "1") (number "1"))\n'
            f'  (pin passive line (at -2.54 -5.08 180) (length 1.27) (name "2") (number "2"))))\n'
        )

    def lib_mcu(lib_id: str, vdd_count: int = 2, include_vcap: bool = True, include_pa0: bool = True) -> str:
        pins = []
        num = 1
        for i in range(vdd_count):
            pins.append(f'(pin power_in line (at -10 {10 - i * 5} 0) (length 2.54) (name "VDD") (number "{num}"))')
            num += 1
        pins.append(f'(pin power_in line (at -10 -10 0) (length 2.54) (name "VDDA") (number "{num}"))')
        num += 1
        if include_vcap:
            pins.append(f'(pin passive line (at 10 10 180) (length 2.54) (name "VCAP1") (number "{num}"))')
            num += 1
        if include_pa0:
            pins.append(f'(pin bidirectional line (at 10 0 180) (length 2.54) (name "PA0") (number "{num}"))')
            num += 1
        return f'(symbol "{lib_id}" (symbol "{lib_id.split(":")[-1]}_1_1"\n  ' + "\n  ".join(pins) + "))\n"

    def lib_conn(lib_id: str, npins: int) -> str:
        pins = [
            f'(pin passive line (at 0 {i * 2.54:.2f} 0) (length 2.54) (name "Pin_{i + 1}") (number "{i + 1}"))'
            for i in range(npins)
        ]
        return f'(symbol "{lib_id}" (symbol "{lib_id.split(":")[-1]}_1_1"\n  ' + "\n  ".join(pins) + "))\n"

    def sch_sym(
        lib_id: str,
        ref: str,
        val: str,
        x: float,
        y: float,
        rot: float = 0.0,
        mirror: str | None = None,
        dnp: bool = False,
        extra_props: dict[str, str] | None = None,
    ) -> str:
        mir = f' (mirror {mirror})' if mirror else ""
        dnp_s = " (dnp yes)" if dnp else ""
        props = f'(property "Reference" "{ref}") (property "Value" "{val}")'
        if extra_props:
            for pk, pv in extra_props.items():
                props += f' (property "{pk}" "{pv}")'
        return f'(symbol (lib_id "{lib_id}") (at {x} {y} {rot}){mir}{dnp_s} {props})\n'

    def sch_lbl(name: str, x: float, y: float, kind: str = "global_label") -> str:
        return f'({kind} "{name}" (at {x} {y} 0))\n'

    def make_sch(version: int, libs: str, body: str) -> str:
        return f'(kicad_sch (version {version}) (generator "eeschema")\n(lib_symbols\n{libs})\n{body})\n'

    def make_pcb(
        version: int,
        nets: list[tuple[int, str]],
        body: str,
        cu_mm: float = 0.035,
        diel_mm: float | None = 0.20,
        eps_r: float | None = 4.5,
    ) -> str:
        net_str = "\n".join(f'  (net {i} "{n}")' for i, n in nets)
        stack_layers = f'      (layer "F.Cu" (type "copper") (thickness {cu_mm}))\n'
        if diel_mm is not None and eps_r is not None:
            stack_layers += f'      (layer "dielectric 1" (type "prepreg") (thickness {diel_mm}) (epsilon_r {eps_r}))\n'
        stack_layers += f'      (layer "B.Cu" (type "copper") (thickness {cu_mm}))\n'
        return (
            f'(kicad_pcb (version {version}) (generator "pcbnew")\n'
            f'  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))\n'
            f'  (setup (stackup\n{stack_layers}  ))\n'
            f'{net_str}\n{body})\n'
        )

    def standard_libs(mcu_lib: str = "MCU:STM32F405", vdd_count: int = 2, include_vcap: bool = True) -> str:
        return (
            lib_2pin("Device:R")
            + lib_2pin("Device:C")
            + lib_2pin("Device:FerriteBead")
            + lib_2pin("Device:D_ESD")
            + lib_asym_2pin("Device:R_ASYM")
            + lib_mcu(mcu_lib, vdd_count=vdd_count, include_vcap=include_vcap)
            + lib_conn("Connector:JST_GH_4P", 4)
        )

    def build_nominal_sch(
        mcu_val: str = "STM32F405RGT6",
        mcu_lib: str = "MCU:STM32F405",
        include_vcap: bool = True,
        with_vcap_cap: bool = True,
        with_ferrite: bool = True,
        vdda_1uf_val: str = "1uF",
        vdda_1uf_dnp: bool = False,
        i2c_pullups: list[tuple[str, str, str, bool]] | None = None,
        esd_val: str | None = "PESD0402-140",
        can_terms: list[tuple[str, str, str, str, str]] | None = None,
        jst_reversed: bool = False,
    ) -> str:
        # Place MCU at (100, 100):
        # VDD1 (-10, 10) -> (90, 90); VDD2 (-10, 5) -> (90, 95); VDDA (-10, -10) -> (90, 110)
        # VCAP1 (10, 10) -> (110, 90); PA0 (10, 0) -> (110, 100)
        parts = [
            sch_sym(mcu_lib, "U1", mcu_val, 100, 100),
            sch_lbl("+3V3", 90, 90),
            sch_lbl("+3V3", 90, 95),
            sch_lbl("VDDA", 90, 110),
        ]
        if include_vcap:
            parts.append(sch_lbl("VCAP1", 110, 90))
            if with_vcap_cap:
                parts.extend([
                    sch_sym("Device:C", "C_VCAP1", "2u2", 130, 90),
                    sch_lbl("VCAP1", 130, 86.19),
                    sch_lbl("GND", 130, 93.81),
                ])
        parts.append(sch_lbl("SIG_PA0", 110, 100))

        # Decoupling caps: include "100 nF" (space before nF) to verify regex does NOT flag as DNP!
        parts.extend([
            sch_sym("Device:C", "C1", "100 nF", 20, 20),
            sch_lbl("+3V3", 20, 16.19),
            sch_lbl("GND", 20, 23.81),
            sch_sym("Device:C", "C2", "100nF", 30, 20),
            sch_lbl("+3V3", 30, 16.19),
            sch_lbl("GND", 30, 23.81),
            sch_sym("Device:C", "C_BULK", "10uF", 40, 20),
            sch_lbl("+3V3", 40, 16.19),
            sch_lbl("GND", 40, 23.81),
            sch_sym("Device:C", "C_VDDA1", "100 nF", 50, 20),
            sch_lbl("VDDA", 50, 16.19),
            sch_lbl("GND", 50, 23.81),
            sch_sym("Device:C", "C_VDDA2", vdda_1uf_val, 60, 20, dnp=vdda_1uf_dnp),
            sch_lbl("VDDA", 60, 16.19),
            sch_lbl("GND", 60, 23.81),
        ])
        if with_ferrite:
            # Rotated 90 deg ferrite bead: pin1 (-3.81, 0), pin2 (+3.81, 0)
            parts.extend([
                sch_sym("Device:FerriteBead", "FB1", "600R@100MHz", 75, 20, rot=90),
                sch_lbl("+3V3", 71.19, 20),
                sch_lbl("VDDA", 78.81, 20),
            ])

        # I2C pull-ups: default single 1.5k on SCL and SDA (within [966.67, 1770.33] ohm @ 200 pF)
        # Include an asymmetric 2-pin symbol rotated 90 deg + (mirror x) to test exact transform order!
        if i2c_pullups is None:
            parts.extend([
                sch_sym("Device:R_ASYM", "R_I2C_SCL", "1k5", 20, 60, rot=90, mirror="x"),
                # pin1 (2.54, 5.08) -> rot90 (-5.08, 2.54) -> Y-down (-5.08, -2.54) -> mirror x (-5.08, +2.54) -> (14.92, 62.54)
                # pin2 (-2.54, -5.08) -> rot90 (5.08, -2.54) -> Y-down (5.08, +2.54) -> mirror x (5.08, -2.54) -> (25.08, 57.46)
                sch_lbl("+3V3", 14.92, 62.54),
                sch_lbl("I2C1_SCL", 25.08, 57.46),
                sch_sym("Device:R_ASYM", "R_I2C_SDA", "1.5k", 40, 60, rot=0, mirror="y"),
                # pin1 (2.54, 5.08) -> Y-down (2.54, -5.08) -> mirror y (-2.54, -5.08) -> (37.46, 54.92)
                # pin2 (-2.54, -5.08) -> Y-down (-2.54, 5.08) -> mirror y (+2.54, +5.08) -> (42.54, 65.08)
                sch_lbl("+3V3", 37.46, 54.92),
                sch_lbl("I2C1_SDA", 42.54, 65.08),
            ])
        else:
            for idx, (net, val, rail, is_dnp) in enumerate(i2c_pullups):
                px = 20 + idx * 12
                parts.extend([
                    sch_sym("Device:R", f"R_I2C_{idx}", val, px, 60, dnp=is_dnp),
                    sch_lbl(rail, px, 56.19),
                    sch_lbl(net, px, 63.81),
                ])

        # RF / GNSS net + ESD
        parts.extend([
            sch_sym("Device:R", "R_RF_TIE", "0R", 20, 120),
            sch_lbl("GNSS_RF", 20, 116.19),
            sch_lbl("GNSS_RF", 20, 123.81),
        ])
        if esd_val is not None:
            parts.extend([
                sch_sym("Device:D_ESD", "D1", esd_val, 32, 120),
                sch_lbl("GNSS_RF", 32, 116.19),
                sch_lbl("GND", 32, 123.81),
            ])

        # DroneCAN termination(s)
        if can_terms is None:
            parts.extend([
                sch_sym("Device:R", "R_CAN1", "120R", 60, 120),
                sch_lbl("CAN1_H", 60, 116.19),
                sch_lbl("CAN1_L", 60, 123.81),
            ])
        else:
            for idx, (ref, val, n1, n2, extra) in enumerate(can_terms):
                px = 60 + idx * 12
                sym_lib = "Device:C" if ref.startswith("C") else "Device:R"
                parts.extend([
                    sch_sym(sym_lib, ref, val, px, 120, dnp=(extra == "dnp")),
                    sch_lbl(n1, px, 116.19),
                    sch_lbl(n2, px, 123.81),
                ])

        # JST-GH 4P I2C connector (Pin 1 = +5V, Pin 4 = GND unless reversed)
        p1 = "GND" if jst_reversed else "+5V"
        p4 = "+5V" if jst_reversed else "GND"
        parts.extend([
            sch_sym("Connector:JST_GH_4P", "J1", "JST_GH_4P_I2C", 150, 120, extra_props={"Footprint": "Connector_JST:JST_GH_BM04B-GHS-TBT"}),
            sch_lbl(p1, 150, 120.00),
            sch_lbl("I2C1_SCL", 150, 117.46),
            sch_lbl("I2C1_SDA", 150, 114.92),
            sch_lbl(p4, 150, 112.38),
        ])

        return make_sch(20231120, standard_libs(mcu_lib=mcu_lib, include_vcap=include_vcap), "".join(parts))

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)

        def write_txt(name: str, content: str) -> str:
            p = td / name
            p.write_text(content, encoding="utf-8")
            return str(p)

        # Compute exact reference width for 5 A, 2 oz, dT=20 C via pcb_trace_calc.py (used in KA03)
        ref_5a = json.loads(run_cmd([*py, pt_script, "trace", "--current-a", "5", "--temp-rise-c", "20", "--copper-oz", "2", "--v-max", "25.5", "--json"]).stdout)
        nom_vbat_w = max(float(ref_5a["min_width_mm"]) + 0.5, 2.0)

        nom_nets = [(0, ""), (1, "VBAT"), (2, "GND"), (3, "GNSS_RF"), (4, "BUCK_SW"), (5, "CAN1_H"), (6, "CAN1_L")]
        nom_vias = "\n".join(
            f'  (via (at {10 + i * 2} 10) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))'
            for i in range(ref_5a["min_stitching_vias"])
        )
        nom_pcb_body = (
            f'  (segment (start 0 10) (end 20 10) (width {nom_vbat_w:.3f}) (layer "F.Cu") (net 1))\n'
            f'  (zone (net 1) (net_name "VBAT") (layers "F.Cu" "B.Cu") (polygon (pts (xy 0 5) (xy 20 5) (xy 20 15) (xy 0 15))) (filled_polygon (pts (xy 0 5) (xy 20 5) (xy 20 15) (xy 0 15))))\n'
            f'{nom_vias}\n'
            f'  (segment (start 0 30) (end 20 30) (width 0.32) (layer "F.Cu") (net 3))\n'
            f'  (segment (start 0 40) (end 20 40) (width 0.30) (layer "F.Cu") (net 4))\n'
            f'  (segment (start 0 50) (end 20 50) (width 0.25) (layer "F.Cu") (net 5))\n'
            f'  (segment (start 0 50.6) (end 20 50.6) (width 0.25) (layer "F.Cu") (net 6))\n'
            f'  (footprint "MountingHole:MountingHole_3.2mm_M3" (at 80 80 0) (property "Reference" "H1") (property "Value" "M3") (pad "1" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu")))\n'
        )
        nom_pcb = write_txt("nom.kicad_pcb", make_pcb(20240108, nom_nets, nom_pcb_body, cu_mm=0.070, diel_mm=0.20, eps_r=4.5))
        nom_sch = write_txt("nom.kicad_sch", build_nominal_sch())

        # KA02: inspect (KiCad 8/9, 0.070 mm -> 2.0 oz, stm32f4)
        ins = run_json(["inspect", "--pcb", nom_pcb, "--sch", nom_sch, "--json"], "KA02_inspect")
        assert ins["pcb"]["version"] == 20240108
        assert abs(ins["pcb"]["copper_oz_detected"] - 2.0) < 1e-6
        assert ins["pcb"]["zone_count"] == 1 and ins["pcb"]["filled_polygon_count"] == 1
        assert ins["pcb"]["mounting_hole_count"] == 1
        assert ins["sch"]["version"] == 20231120
        assert ins["sch"]["mcu_detected"] == "stm32f4"

        # KA03: Nominal PASS (rotated + mirrored symbols + "100 nF" NOT DNP)
        # Note: cu_mm=0.070 gives Z0 on h=0.20, w=0.32 -> check with exact w for 50 ohm at 2 oz:
        # 5.98*0.20/(0.8*0.29+0.070)=3.96 -> 87/sqrt(5.91)*ln(3.96)=49.3 ohm
        nom_pcb_50 = write_txt("nom50.kicad_pcb", make_pcb(20240108, nom_nets, nom_pcb_body.replace("(width 0.32)", "(width 0.29)"), cu_mm=0.070, diel_mm=0.20, eps_r=4.5))
        ka3 = run_json(
            ["audit", "--pcb", nom_pcb_50, "--sch", nom_sch, "--vbat-current-a", "5", "--temp-rise-c", "20", "--json"],
            "KA03_nominal",
        )
        assert ka3["verdict"] == "PASS", ka3["findings"]
        assert ka3["summary"]["fail_count"] == 0 and ka3["summary"]["caution_count"] == 0
        for cstatus in ka3["summary"]["by_category"].values():
            assert cstatus == "PASS", ka3["summary"]["by_category"]
        # Confirm zone/filled_polygon recorded in power_traces_vias metrics
        vb_m = ka3["categories"]["power_traces_vias"]["metrics"]["by_net"]["VBAT"]
        assert vb_m["uses_copper_pour"] is True
        assert vb_m["zone_count"] == 1 and vb_m["filled_polygon_count"] == 1
        assert vb_m["routing_style"] == "pour_and_traces"

        # KA04: I2C cumulative pull-ups, DNP, and equivalence with pcb_trace_calc.py
        ref_i2c = json.loads(run_cmd([*py, pt_script, "i2c", "--vdd", "3.3", "--bus-cap-pf", "200", "--mode", "fast", "--existing-pullups-ohm", "1500,1500", "--json"]).stdout)
        assert ref_i2c["existing_parallel_ohm"] == 750.0 and ref_i2c["existing_in_window"] is False
        sch_i2c_dup = write_txt(
            "i2c_dup.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "1.5k", "+3V3", False),
                ("I2C1_SCL", "1.5k", "+3V3", False),
                ("I2C1_SDA", "1.5k", "+3V3", False),
                ("I2C1_SDA", "1.5k", "+3V3", False),
            ]),
        )
        ka4a = run_json(["audit", "--sch", sch_i2c_dup, "--json"], "KA04a")
        f4a = [f for f in ka4a["findings"] if f["rule_id"] == "I2C_PULLUP_BELOW_RP_MIN"]
        assert len(f4a) == 2 and abs(f4a[0]["measured"] - 750.0) < 1e-6 and abs(f4a[0]["limit"] - 966.6667) < 0.01

        sch_i2c_ap = write_txt(
            "i2c_ap.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "1.5k", "+3V3", False),
                ("I2C1_SDA", "1.5k", "+3V3", False),
            ]),
        )
        ka4b = run_json(["audit", "--sch", sch_i2c_ap, "--bus-standard", "ds009", "--json"], "KA04b")
        assert any(f["rule_id"] == "I2C_PULLUP_BELOW_RP_MIN" for f in ka4b["findings"])

        sch_i2c_high = write_txt(
            "i2c_high.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "10k", "+3V3", False),
                ("I2C1_SDA", "10k", "+3V3", False),
            ]),
        )
        ka4c = run_json(["audit", "--sch", sch_i2c_high, "--json"], "KA04c")
        assert any(f["rule_id"] == "I2C_PULLUP_ABOVE_RP_MAX" for f in ka4c["findings"])

        sch_i2c_5v = write_txt(
            "i2c_5v.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "1.5k", "+5V", False),
                ("I2C1_SDA", "1.5k", "+3V3", False),
            ]),
        )
        ka4d = run_json(["audit", "--sch", sch_i2c_5v, "--json"], "KA04d")
        assert any(f["rule_id"] == "I2C_PULLUP_VOLTAGE_DOMAIN_MISMATCH" for f in ka4d["findings"])

        sch_i2c_dnp = write_txt(
            "i2c_dnp.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "1.5k", "+3V3", False),
                ("I2C1_SCL", "1.5k", "+3V3", True),
                ("I2C1_SDA", "1.5k", "+3V3", False),
                ("I2C1_SDA", "1.5k DNP", "+3V3", False),
            ]),
        )
        ka4e = run_json(["audit", "--sch", sch_i2c_dnp, "--json"], "KA04e")
        assert ka4e["categories"]["i2c_pullups"]["status"] == "PASS"
        assert len(ka4e["categories"]["i2c_pullups"]["metrics"]["dnp_ignored_references"]) == 2

        # KA05: AN4488 decoupling & STM32F4 scoping (Locked Decision #5)
        sch_no_1uf = write_txt("no1uf.kicad_sch", build_nominal_sch(vdda_1uf_val="10pF"))
        ka5a = run_json(["audit", "--sch", sch_no_1uf, "--json"], "KA05a")
        assert any(f["rule_id"] == "MCU_VDDA_MISSING_DECOUPLING" for f in ka5a["findings"])

        sch_dnp_1uf = write_txt("dnp1uf.kicad_sch", build_nominal_sch(vdda_1uf_val="1uF", vdda_1uf_dnp=True))
        ka5dnp = run_json(["audit", "--sch", sch_dnp_1uf, "--json"], "KA05_dnp")
        assert any(f["rule_id"] == "MCU_VDDA_MISSING_DECOUPLING" for f in ka5dnp["findings"])

        sch_no_fb = write_txt("nofb.kicad_sch", build_nominal_sch(with_ferrite=False))
        ka5b = run_json(["audit", "--sch", sch_no_fb, "--json"], "KA05b")
        assert any(f["rule_id"] == "MCU_VDDA_NO_FERRITE_BEAD" and f["severity"] == "CAUTION" for f in ka5b["findings"])

        sch_f4_novcap = write_txt("f4_novcap.kicad_sch", build_nominal_sch(include_vcap=False))
        ka5c = run_json(["audit", "--sch", sch_f4_novcap, "--json"], "KA05c")
        # Rebuild F4 with VCAP pin declared but no cap attached
        f4_vcap_unconnected = build_nominal_sch(include_vcap=True, with_vcap_cap=False)
        ka5c2 = run_json(["audit", "--sch", write_txt("f4_uv.kicad_sch", f4_vcap_unconnected), "--json"], "KA05c2")
        assert any(f["rule_id"] == "STM32F4_VCAP_MISSING_CAP" for f in ka5c2["findings"])

        h7_uv = build_nominal_sch(mcu_val="STM32H743IIT6", mcu_lib="MCU:STM32H743", include_vcap=True, with_vcap_cap=False)
        ka5h7 = run_json(["audit", "--sch", write_txt("h7.kicad_sch", h7_uv), "--json"], "KA05_h7")
        assert not any(f["rule_id"] == "STM32F4_VCAP_MISSING_CAP" for f in ka5h7["findings"])

        rt_uv = build_nominal_sch(mcu_val="MIMXRT1176", mcu_lib="MCU:MIMXRT1176", include_vcap=True, with_vcap_cap=False)
        ka5rt = run_json(["audit", "--sch", write_txt("rt.kicad_sch", rt_uv), "--json"], "KA05_rt")
        assert not any(f["rule_id"] == "STM32F4_VCAP_MISSING_CAP" for f in ka5rt["findings"])
        # Force STM32F4 override
        ka5ovr = run_json(["audit", "--sch", write_txt("rt2.kicad_sch", rt_uv), "--mcu", "stm32f4", "--json"], "KA05_ovr")
        assert any(f["rule_id"] == "STM32F4_VCAP_MISSING_CAP" for f in ka5ovr["findings"])
        assert ka5c["categories"]["mcu_decoupling_an4488"]["status"] == "PASS"

        # KA06: Power traces/vias + exact equivalence with pcb_trace_calc.py
        ref_30 = json.loads(run_cmd([*py, pt_script, "trace", "--current-a", "30", "--temp-rise-c", "10", "--copper-oz", "1", "--json"]).stdout)
        mid_w = 0.5 * (float(ref_30["ipc2152_plane_width_mm"]) + float(ref_30["min_width_mm"]))
        pcb_pwr = write_txt(
            "pwr.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "VBAT")],
                f'  (segment (start 0 10) (end 10 10) (width 0.5) (layer "F.Cu") (net 1))\n'
                f'  (segment (start 10 10) (end 20 10) (width {mid_w:.3f}) (layer "F.Cu") (net 1))\n'
                f'  (segment (start 0 20) (end 10 20) (width 0.5) (layer "B.Cu") (net 1))\n'
                f'  (via (at 5 10) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))\n'
                f'  (via (at 8 10) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))\n',
                cu_mm=0.035,
            ),
        )
        ka6 = run_json(["audit", "--pcb", pcb_pwr, "--json"], "KA06")
        assert any(f["rule_id"] == "PWR_TRACE_UNDER_IPC2152" and f["location_mm"] == {"x": 5.0, "y": 10.0} for f in ka6["findings"])
        assert any(f["rule_id"] == "PWR_TRACE_BETWEEN_IPC2152_AND_IPC2221" for f in ka6["findings"])
        assert any(f["rule_id"] == "PWR_INSUFFICIENT_STITCHING_VIAS" for f in ka6["findings"])
        m6 = ka6["categories"]["power_traces_vias"]["metrics"]["by_net"]["VBAT"]
        assert abs(m6["ipc2221_external_width_mm"] - ref_30["min_width_mm"]) < 1e-9
        assert abs(m6["ipc2152_external_width_mm"] - ref_30["ipc2152_plane_width_mm"]) < 1e-9
        assert m6["min_stitching_vias"] == ref_30["min_stitching_vias"]
        assert m6["routing_style"] == "discrete_traces_only"

        # KA07: HV clearance (all 3 levels at 60 V) + rotated footprint pad near MountingHole
        pcb_hv_015 = write_txt(
            "hv015.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "VBAT"), (2, "GND")],
                '  (segment (start 0 10) (end 20 10) (width 1.0) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 11.15) (end 20 11.15) (width 1.0) (layer "F.Cu") (net 2))\n',
            ),
        )
        pcb_hv_020 = write_txt(
            "hv020.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "VBAT"), (2, "GND")],
                '  (segment (start 0 10) (end 20 10) (width 1.0) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 11.20) (end 20 11.20) (width 1.0) (layer "F.Cu") (net 2))\n',
            ),
        )
        ka7_unc = run_json(["audit", "--pcb", pcb_hv_015, "--vbat-current-a", "0.5", "--vbat-max-v", "60", "--json"], "KA07_unc")
        assert any(f["rule_id"] == "HV_CLEARANCE_VIOLATION" for f in ka7_unc["findings"])
        ka7_coat_caut = run_json(["audit", "--pcb", pcb_hv_015, "--vbat-current-a", "0.5", "--vbat-max-v", "60", "--coated", "--json"], "KA07_coat_caut")
        assert any(f["rule_id"] == "HV_CLEARANCE_TIGHT_MARGIN" and f["severity"] == "CAUTION" for f in ka7_coat_caut["findings"])
        assert not any(f["rule_id"] == "HV_CLEARANCE_VIOLATION" for f in ka7_coat_caut["findings"])
        ka7_coat_pass = run_json(["audit", "--pcb", pcb_hv_020, "--vbat-current-a", "0.5", "--vbat-max-v", "60", "--coated", "--json"], "KA07_coat_pass")
        assert ka7_coat_pass["categories"]["hv_clearance_mounting"]["status"] == "PASS", ka7_coat_pass["findings"]

        # Rotated footprint (frot=90) with board-absolute pad angle (prot=0) -> exact 0.80 mm edge gap
        pcb_mh = write_txt(
            "mh.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "VBAT")],
                '  (footprint "MountingHole:MountingHole_3.2mm_M3" (at 50 50 0) (property "Reference" "H1") (property "Value" "M3")\n'
                '    (pad "1" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu")))\n'
                '  (footprint "Power:Pad" (at 50 50 90) (property "Reference" "J_BAT") (property "Value" "VBAT_PAD")\n'
                '    (pad "1" smd rect (at 0 3.0 0) (size 1.2 0.6) (layers "F.Cu") (net 1)))\n',
            ),
        )
        ka7_mh = run_json(["audit", "--pcb", pcb_mh, "--vbat-current-a", "0.5", "--json"], "KA07_mh")
        f_mh = [f for f in ka7_mh["findings"] if f["rule_id"] == "CARBON_MOUNTING_HOLE_VBAT_CLEARANCE"]
        assert len(f_mh) == 1 and abs(f_mh[0]["measured"] - 0.8) < 1e-6, f_mh
        ka7_nocfrp = run_json(["audit", "--pcb", pcb_mh, "--vbat-current-a", "0.5", "--no-carbon-frame", "--json"], "KA07_nocfrp")
        assert not any(f["rule_id"] == "CARBON_MOUNTING_HOLE_VBAT_CLEARANCE" for f in ka7_nocfrp["findings"])

        # KA08: RF/GNSS ESD, noise separation, IPC-2141 impedance & out-of-domain guard
        ka8_no_esd = run_json(["audit", "--sch", write_txt("rf_noesd.kicad_sch", build_nominal_sch(esd_val=None)), "--json"], "KA08_noesd")
        assert any(f["rule_id"] == "RF_GNSS_MISSING_ESD_PROTECTION" for f in ka8_no_esd["findings"])
        ka8_bad_tvs = run_json(["audit", "--sch", write_txt("rf_tvs.kicad_sch", build_nominal_sch(esd_val="SMBJ28A")), "--json"], "KA08_tvs")
        assert any(f["rule_id"] == "RF_GNSS_HIGH_CAP_ESD_PART" for f in ka8_bad_tvs["findings"])

        pcb_rf = write_txt(
            "rf.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "GNSS_RF"), (2, "BUCK_SW")],
                '  (segment (start 0 10) (end 20 10) (width 0.10) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 11.2) (end 20 11.2) (width 0.30) (layer "F.Cu") (net 2))\n',
                cu_mm=0.035,
                diel_mm=0.5,
                eps_r=4.5,
            ),
        )
        ka8_pcb = run_json(["audit", "--pcb", pcb_rf, "--json"], "KA08_pcb")
        assert any(f["rule_id"] == "RF_TOO_CLOSE_TO_SWITCHING_NOISE" for f in ka8_pcb["findings"])
        assert any(f["rule_id"] == "IMPEDANCE_OUT_OF_TOLERANCE" for f in ka8_pcb["findings"])

        pcb_rf_ood = write_txt(
            "rf_ood.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "GNSS_RF")],
                '  (segment (start 0 10) (end 20 10) (width 2.0) (layer "F.Cu") (net 1))\n',
                cu_mm=0.035,
                diel_mm=0.2,
                eps_r=4.5,
            ),
        )
        ka8_ood = run_json(["audit", "--pcb", pcb_rf_ood, "--json"], "KA08_ood")
        assert any(f["rule_id"] == "IMPEDANCE_OUT_OF_MODEL_DOMAIN" for f in ka8_ood["findings"])
        assert ka8_ood["categories"]["rf_gnss_esd_impedance"]["metrics"]["impedance"]["GNSS_RF"]["out_of_validity_domain"] is True

        # KA09: DroneCAN direct / split / combined double termination & JST-GH polarity
        sch_can_split = write_txt(
            "can_split.kicad_sch",
            build_nominal_sch(can_terms=[
                ("R_CS1", "60R", "CAN1_H", "CAN1_MID", ""),
                ("R_CS2", "60R", "CAN1_MID", "CAN1_L", ""),
                ("C_CS", "4.7nF", "CAN1_MID", "GND", ""),
            ]),
        )
        ka9_sp = run_json(["audit", "--sch", sch_can_split, "--json"], "KA09_split")
        assert ka9_sp["categories"]["can_connectors_buses"]["status"] == "PASS"
        assert ka9_sp["categories"]["can_connectors_buses"]["metrics"]["can_buses"]["CAN1"]["termination_count"] == 1

        sch_can_combo = write_txt(
            "can_combo.kicad_sch",
            build_nominal_sch(can_terms=[
                ("R_CD", "120R", "CAN1_H", "CAN1_L", ""),
                ("R_CS1", "60R", "CAN1_H", "CAN1_MID", ""),
                ("R_CS2", "60R", "CAN1_MID", "CAN1_L", ""),
                ("C_CS", "4.7nF", "CAN1_MID", "GND", ""),
            ]),
        )
        ka9_cb = run_json(["audit", "--sch", sch_can_combo, "--json"], "KA09_combo")
        f9_cb = [f for f in ka9_cb["findings"] if f["rule_id"] == "CAN_DOUBLE_TERMINATION"]
        assert len(f9_cb) == 1 and abs(f9_cb[0]["measured"] - 60.0) < 1e-6

        sch_can_dbl = write_txt(
            "can_dbl.kicad_sch",
            build_nominal_sch(can_terms=[
                ("R_C1", "120R", "CAN1_H", "CAN1_L", ""),
                ("R_C2", "120R", "CAN1_H", "CAN1_L", ""),
            ]),
        )
        ka9_db = run_json(["audit", "--sch", sch_can_dbl, "--json"], "KA09_dbl")
        assert any(f["rule_id"] == "CAN_DOUBLE_TERMINATION" for f in ka9_db["findings"])

        sch_jst_bad = write_txt("jst_bad.kicad_sch", build_nominal_sch(jst_reversed=True))
        ka9_jst = run_json(["audit", "--sch", sch_jst_bad, "--json"], "KA09_jst")
        assert any(f["rule_id"] == "JST_GH_PIN1_POLARITY_SWAP" for f in ka9_jst["findings"])

        # KA10: KiCad 6 fp_text, European R/C values (10m vs 1M), --config overrides, stdin, text report hygiene
        k6_pcb = write_txt(
            "k6.kicad_pcb",
            make_pcb(
                20211014,
                [(0, ""), (1, "VBAT")],
                '  (footprint "MountingHole:MountingHole_3.2mm_M3" (at 50 50 0)\n'
                '    (fp_text reference "H1") (fp_text value "M3")\n'
                '    (pad "1" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu")))\n',
            ),
        )
        cfg_file = write_txt("ovr.json", json.dumps({"thresholds": {"vbat_current_a": 12.0}}))
        ka10_cfg = run_json(["audit", "--pcb", k6_pcb, "--config", cfg_file, "--json"], "KA10_cfg")
        assert ka10_cfg["thresholds_used"]["vbat_current_a"]["overridden"] is True
        assert ka10_cfg["inputs"]["pcb_version"] == 20211014
        ka10_stdin = run_json(["audit", "--pcb", "-", "--json"], "KA10_stdin", stdin_text=Path(k6_pcb).read_text(encoding="utf-8"))
        assert ka10_stdin["inputs"]["pcb_version"] == 20211014
        txt_proc = run_ka(["audit", "--pcb", nom_pcb_50, "--sch", nom_sch, "--vbat-current-a", "5", "--temp-rise-c", "20"])
        assert txt_proc.returncode == 0
        assert "None" not in txt_proc.stdout and not neg_zero_re.search(txt_proc.stdout)
        assert not re.search(r"\b(?:nan|inf|infinity)\b", txt_proc.stdout, flags=re.IGNORECASE)

        # Positive stress test: escaped quotes & multiline strings in S-expr
        esc_pcb = write_txt(
            "esc.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "GND")],
                '  (footprint "Test:FP" (at 10 10 0) (property "Reference" "R\\"1\\nline2\\\\end") (property "Value" "10m"))\n',
            ),
        )
        ka10_esc = run_json(["inspect", "--pcb", esc_pcb, "--json"], "KA10_esc")
        assert ka10_esc["pcb"]["footprint_count"] == 1

        # Case-sensitive R parser check (10m = 0.01 ohm vs 1M = 1e6 ohm) via module import
        sys.path.insert(0, str(ROOT / "skills/pcb-hardware-review/scripts"))
        import kicad_audit as ka_mod  # noqa: E402
        assert abs(ka_mod.parse_resistance_ohm("10m") - 0.01) < 1e-12
        assert abs(ka_mod.parse_resistance_ohm("1M") - 1e6) < 1e-6
        assert abs(ka_mod.parse_resistance_ohm("4k7") - 4700.0) < 1e-9
        assert abs(ka_mod.parse_resistance_ohm("0R01") - 0.01) < 1e-12
        assert abs(ka_mod.parse_capacitance_f("2u2") - 2.2e-6) < 1e-12
        assert abs(ka_mod.parse_capacitance_f("100 nF") - 100e-9) < 1e-15
        assert ka_mod._is_value_dnp("100 nF") is False
        assert ka_mod._is_value_dnp("100nF") is False
        assert ka_mod._is_value_dnp("10k NF") is True

        # KA11: Fail-closed rejection matrix
        deep_sexpr = "(" * 500 + "a" + ")" * 500
        bad_cases: list[tuple[list[str], str, str | None]] = [
            (["audit", "--pcb", write_txt("b_open.kicad_pcb", "(kicad_pcb (version 20240108)")], "Unclosed", None),
            (["audit", "--pcb", write_txt("b_extra.kicad_pcb", "(kicad_pcb (version 20240108)))")], "Unmatched", None),
            (["audit", "--pcb", write_txt("b_str.kicad_pcb", '(kicad_pcb (version 20240108) (note "unterminated))')], "Unterminated", None),
            (["audit", "--pcb", write_txt("b_trail.kicad_pcb", "(kicad_pcb (version 20240108)) (extra)")], "trailing", None),
            (["audit", "--pcb", write_txt("b_empty.kicad_pcb", "   \n  ")], "Empty", None),
            (["audit", "--pcb", write_txt("b_depth.kicad_pcb", deep_sexpr), "--max-depth", "4"], "depth", None),
            (["audit", "--pcb", write_txt("b_deep500.kicad_pcb", deep_sexpr)], "depth", None),
            (["audit", "--pcb", nom_pcb, "--max-file-mb", "0.0001"], "max-file-mb", None),
            (["audit", "--pcb", str(td / "b_nul.kicad_pcb")], "NUL", None),
            (["audit", "--pcb", str(td / "b_utf8.kicad_pcb")], "UTF-8", None),
            (["audit", "--pcb", nom_sch], "kicad_pcb", None),
            (["audit", "--pcb", write_txt("b_old.kicad_pcb", "(kicad_pcb (version 20200101))")], "legacy", None),
            (["audit", "--sch", write_txt("b_old.kicad_sch", "(kicad_sch (version 20200101))")], "legacy", None),
            (["audit", "--pcb", "-", "--sch", "-"], "simultaneously", ""),
            (["audit", "--pcb", write_txt("b_nan.kicad_pcb", '(kicad_pcb (version 20240108) (segment (start nan 0) (end 1 0) (width 1) (layer "F.Cu") (net 0)))')], "Non-finite", None),
            (["audit", "--pcb", nom_pcb, "--max-depth", "1"], "max-depth", None),
            (["audit", "--pcb", nom_pcb, "--max-file-mb", "0"], "max-file-mb", None),
            (["audit", "--pcb", nom_pcb, "--copper-oz", "0"], "copper-oz", None),
            (["audit", "--pcb", nom_pcb, "--temp-rise-c", "0"], "temp-rise-c", None),
            (["audit", "--pcb", nom_pcb, "--vbat-current-a", "nan"], "finite", None),
            (["audit", "--pcb", nom_pcb, "--config", write_txt("b_cfg.json", "{bad")], "Invalid JSON", None),
            (["audit", "--pcb", nom_pcb, "--config", write_txt("b_cfgk.json", '{"unknown_key": 1}')], "Unknown config key", None),
            (["audit"], "at least one", None),
        ]
        (td / "b_nul.kicad_pcb").write_bytes(b"(kicad_pcb\x00(version 20240108))")
        (td / "b_utf8.kicad_pcb").write_bytes(b"\xff\xfe(kicad_pcb)")
        for bargs, hint, stxt in bad_cases:
            assert_bad(bargs, hint, stdin_text=stxt)

        # KA12 (Pre-v2.0.0 hardening): +BATT/BAT_MAIN/V_PACK power nets, hierarchical (sheet ...), spatial grid equivalence
        pwr_ext_pcb = write_txt(
            "pwr_ext.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "+BATT"), (2, "BAT_MAIN"), (3, "V_PACK"), (4, "GND")],
                '  (segment (start 0 0) (end 10 0) (width 0.5) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 5) (end 10 5) (width 0.5) (layer "F.Cu") (net 2))\n'
                '  (segment (start 0 10) (end 10 10) (width 0.5) (layer "F.Cu") (net 3))\n',
            ),
        )
        ka12_pwr = run_json(["audit", "--pcb", pwr_ext_pcb, "--json"], "KA12_pwr")
        by_net = ka12_pwr["categories"]["power_traces_vias"]["metrics"]["by_net"]
        hv_nets = set(ka12_pwr["categories"]["hv_clearance_mounting"]["metrics"]["hv_nets"])
        for n in ("+BATT", "BAT_MAIN", "V_PACK"):
            assert n in by_net, f"Missing {n} in power_traces_vias: {list(by_net)}"
            assert n in hv_nets, f"Missing {n} in hv_nets: {hv_nets}"

        hier_sch = write_txt(
            "hier.kicad_sch",
            '(kicad_sch (version 20240108) (generator eeschema)\n'
            '  (sheet (at 20 20) (size 30 20)\n'
            '    (property "Sheetname" "PowerStage")\n'
            '    (property "Sheetfile" "power_stage.kicad_sch"))\n)\n',
        )
        ka12_ins = run_json(["inspect", "--sch", hier_sch, "--json"], "KA12_ins")
        assert ka12_ins["sch"]["sheet_count"] == 1
        assert ka12_ins["sch"]["child_sheets"] == [{"name": "PowerStage", "file": "power_stage.kicad_sch"}]
        ka12_aud = run_json(["audit", "--sch", hier_sch, "--json"], "KA12_aud")
        assert ka12_aud["verdict"] == "CAUTION", ka12_aud["verdict"]
        assert ka12_aud["summary"]["caution_count"] == 1
        assert any(f["rule_id"] == "SCH_HIERARCHICAL_SHEETS_UNAUDITED" for f in ka12_aud["findings"])
        assert set(ka12_aud["summary"]["by_category"].keys()) == set(ka_mod.CATEGORY_ORDER)

        # Spatial grid exact equivalence check on RF far-field metric + HV distance
        far_rf_pcb = write_txt(
            "far_rf.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "GNSS_RF"), (2, "BUCK_SW"), (3, "GND")],
                '  (segment (start 0 0) (end 10 0) (width 0.35) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 25) (end 10 25) (width 0.4) (layer "F.Cu") (net 2))\n',
            ),
        )
        ka12_far = run_json(["audit", "--pcb", far_rf_pcb, "--json"], "KA12_far")
        assert ka12_far["categories"]["rf_gnss_esd_impedance"]["status"] == "PASS", ka12_far["findings"]
        boxes_t = [(0.0, 0.0, 2.0, 2.0), (10.0, 10.0, 12.0, 12.0), (4.0, 4.0, 5.0, 5.0)]
        g_t = ka_mod._SpatialGrid(boxes_t, cell_size=5.0)
        q_hits = set(g_t.query_radius((0.0, 0.0, 2.0, 2.0), 3.0))
        bf_hits = {i for i, b in enumerate(boxes_t) if ka_mod._aabb_min_dist((0.0, 0.0, 2.0, 2.0), b) <= 3.0 + 1e-9}
        assert q_hits == bf_hits, (q_hits, bf_hits)

        # Wave 1 regressions (P0-05, P0-06, P0-10, P1-20)
        for bad_seg in (
            '(kicad_pcb (version 20240108) (segment (start 0 0) (end 1 1) (width) (layer "F.Cu")))',
            '(kicad_pcb (version 20240108) (arc (start 0 0) (mid 1 1) (end 2 0) (width 0.2) (layer)))',
        ):
            bp = run_cmd([*py, ka_script, "audit", "--pcb", "-"], stdin_text=bad_seg)
            assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bp.returncode, bp.stderr)

        huge_pcb = write_txt(
            "huge_grid.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "VBAT"), (2, "GND")],
                '  (segment (start 0 0) (end 10 0) (width 1) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 0.5) (end 10 0.5) (width 0.2) (layer "F.Cu") (net 2))\n'
                '  (segment (start 0 0) (end 100000 100000) (width 1) (layer "F.Cu") (net 2))\n',
            ),
        )
        t0 = time.monotonic()
        hg_res = run_json(["audit", "--pcb", huge_pcb, "--vbat-max-v", "60", "--json"], "W1_huge_grid")
        assert time.monotonic() - t0 < 1.0, "SpatialGrid oversized test took too long"
        assert hg_res["categories"]["hv_clearance_mounting"]["status"] == "FAIL", hg_res["categories"]["hv_clearance_mounting"]

        # Exact equivalence of _SpatialGrid with oversized box
        ov_boxes = [(0.0, 0.0, 2.0, 2.0), (0.0, 0.0, 100000.0, 100000.0), (50.0, 50.0, 52.0, 52.0)]
        g_ov = ka_mod._SpatialGrid(ov_boxes, cell_size=2.0)
        assert g_ov.oversized == [1], g_ov.oversized
        assert set(g_ov.query_radius((0.0, 0.0, 1.0, 1.0), 1.0)) == {0, 1}

        for extra_args, extra_stdin in (
            (["--pcb", huge_pcb, "--vbat-current-a", "1e-300"], None),
            (["--pcb", huge_pcb, "--config", "-"], '{"copper_oz": true}'),
            (["--pcb", huge_pcb, "--config", "-"], '{"coated": "false"}'),
            (["--pcb", huge_pcb, "--config", "-"], '{"carbon_frame": "false"}'),
        ):
            bp = run_cmd([*py, ka_script, "audit", *extra_args], stdin_text=extra_stdin)
            assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (extra_args, bp.returncode, bp.stderr)
        for i2c_bad in (
            ["--sch", sch_i2c_dup, "--i2c-bus-cap-pf", "1e-315"],
            ["--sch", sch_i2c_dup, "--i2c-iol-ma", "1e-322"],
        ):
            bp_i2c = run_cmd([*py, ka_script, "audit", *i2c_bad])
            assert bp_i2c.returncode == 2 and "Error:" in bp_i2c.stderr and "Traceback" not in bp_i2c.stderr, (
                i2c_bad, bp_i2c.returncode, bp_i2c.stderr
            )

        # --- Wave 3b regressions (P1-13..P1-18 + KiCad 6-9 P2 edges) ---

        # W3b_P1_13a: Sensor U1 (ICM-42688-P) with VDD pin before U2 (STM32F405RGT6) must NOT hijack MCU audit
        lib_imu = (
            '(symbol "Sensor_Motion:ICM-42688-P" (symbol "ICM-42688-P_1_1"\n'
            '  (pin power_in line (at -5 0 0) (length 2.54) (name "VDD") (number "1"))\n'
            '  (pin power_in line (at 5 0 180) (length 2.54) (name "GND") (number "2"))))\n'
        )
        sch_hijack = write_txt(
            "w3b_hijack.kicad_sch",
            make_sch(
                20231120,
                standard_libs() + lib_imu,
                sch_sym("Sensor_Motion:ICM-42688-P", "U1", "ICM-42688-P", 20, 20)
                + sch_lbl("+3V3", 15, 20)
                + sch_lbl("GND", 25, 20)
                + sch_sym("Device:C", "C1", "100nF", 20, 40)
                + sch_lbl("+3V3", 20, 36.19)
                + sch_lbl("GND", 20, 43.81)
                + sch_sym("Device:C", "C_B", "10uF", 30, 40)
                + sch_lbl("+3V3", 30, 36.19)
                + sch_lbl("GND", 30, 43.81)
                + sch_sym("MCU:STM32F405", "U2", "STM32F405RGT6", 100, 100)
                + sch_lbl("VDD_MCU", 90, 90)
                + sch_lbl("VDD_MCU", 90, 95)
                + sch_lbl("VDDA_MCU", 90, 110)
                + sch_lbl("VCAP_MCU", 110, 90)
                + sch_lbl("SIG_PA0", 110, 100),
            ),
        )
        w3b_13a = run_json(["audit", "--sch", sch_hijack, "--json"], "W3b_P1_13a")
        m_13a = w3b_13a["categories"]["mcu_decoupling_an4488"]
        assert m_13a["status"] == "FAIL" and m_13a["metrics"]["mcu_ref"] == "U2", m_13a
        f_13a_rules = {f["rule_id"]: f["references"] for f in w3b_13a["findings"]}
        for req_r in ("MCU_VDD_INSUFFICIENT_100NF_DECOUPLING", "MCU_VDDA_MISSING_DECOUPLING", "STM32F4_VCAP_MISSING_CAP"):
            assert req_r in f_13a_rules and "U2" in f_13a_rules[req_r] and "U1" not in f_13a_rules[req_r], (req_r, f_13a_rules)

        # W3b_P1_13b: Dual-MCU (U1=STM32H743 decoupled, U2=STM32F405 missing VCAP1 cap on separate rail)
        sch_dual_mcu = write_txt(
            "w3b_dual_mcu.kicad_sch",
            make_sch(
                20231120,
                standard_libs() + lib_mcu("MCU:STM32H743", vdd_count=2, include_vcap=True),
                sch_sym("MCU:STM32H743", "U1", "STM32H743IIT6", 60, 100)
                + sch_lbl("VDD_H7", 50, 90)
                + sch_lbl("VDD_H7", 50, 95)
                + sch_lbl("VDDA_H7", 50, 110)
                + sch_lbl("VCAP_H7", 70, 90)
                + sch_lbl("SIG_H7", 70, 100)
                + sch_sym("Device:C", "C1", "100nF", 20, 20) + sch_lbl("VDD_H7", 20, 16.19) + sch_lbl("GND", 20, 23.81)
                + sch_sym("Device:C", "C2", "100nF", 30, 20) + sch_lbl("VDD_H7", 30, 16.19) + sch_lbl("GND", 30, 23.81)
                + sch_sym("Device:C", "C3", "10uF", 40, 20) + sch_lbl("VDD_H7", 40, 16.19) + sch_lbl("GND", 40, 23.81)
                + sch_sym("Device:C", "C4", "100nF", 50, 20) + sch_lbl("VDDA_H7", 50, 16.19) + sch_lbl("GND", 50, 23.81)
                + sch_sym("Device:C", "C5", "1uF", 60, 20) + sch_lbl("VDDA_H7", 60, 16.19) + sch_lbl("GND", 60, 23.81)
                + sch_sym("Device:FerriteBead", "FB1", "600R", 70, 20, rot=90) + sch_lbl("VDD_H7", 66.19, 20) + sch_lbl("VDDA_H7", 73.81, 20)
                + sch_sym("MCU:STM32F405", "U2", "STM32F405RGT6", 140, 100)
                + sch_lbl("VDD_F4", 130, 90)
                + sch_lbl("VDD_F4", 130, 95)
                + sch_lbl("VDDA_F4", 130, 110)
                + sch_lbl("VCAP_F4", 150, 90)
                + sch_lbl("SIG_F4", 150, 100)
                + sch_sym("Device:C", "C6", "100nF", 90, 20) + sch_lbl("VDD_F4", 90, 16.19) + sch_lbl("GND", 90, 23.81)
                + sch_sym("Device:C", "C7", "100nF", 100, 20) + sch_lbl("VDD_F4", 100, 16.19) + sch_lbl("GND", 100, 23.81)
                + sch_sym("Device:C", "C8", "10uF", 110, 20) + sch_lbl("VDD_F4", 110, 16.19) + sch_lbl("GND", 110, 23.81)
                + sch_sym("Device:C", "C9", "100nF", 120, 20) + sch_lbl("VDDA_F4", 120, 16.19) + sch_lbl("GND", 120, 23.81)
                + sch_sym("Device:C", "C10", "1uF", 130, 20) + sch_lbl("VDDA_F4", 130, 16.19) + sch_lbl("GND", 130, 23.81)
                + sch_sym("Device:FerriteBead", "FB2", "600R", 140, 20, rot=90) + sch_lbl("VDD_F4", 136.19, 20) + sch_lbl("VDDA_F4", 143.81, 20),
            ),
        )
        w3b_13b = run_json(["audit", "--sch", sch_dual_mcu, "--json"], "W3b_P1_13b")
        mm_13b = w3b_13b["categories"]["mcu_decoupling_an4488"]["metrics"]
        assert mm_13b["mcu_count"] == 2, mm_13b
        assert mm_13b["f4_rules_applied"] is True, mm_13b
        assert mm_13b["mcus"][0]["mcu_ref"] == "U1" and mm_13b["mcus"][0]["f4_rules_applied"] is False, mm_13b
        assert mm_13b["mcus"][1]["mcu_ref"] == "U2" and mm_13b["mcus"][1]["f4_rules_applied"] is True, mm_13b
        f_vcap_13b = [f for f in w3b_13b["findings"] if f["rule_id"] == "STM32F4_VCAP_MISSING_CAP"]
        assert len(f_vcap_13b) == 1 and f_vcap_13b[0]["references"] == ["U2"], f_vcap_13b

        # W3b_P1_13c: Dual-MCU sharing +3V3 (4 VDD pins total, only 2x 100nF caps -> aggregate FAIL)
        sch_shared_vdd = write_txt(
            "w3b_shared_vdd.kicad_sch",
            make_sch(
                20231120,
                standard_libs() + lib_mcu("MCU:STM32H743", vdd_count=2, include_vcap=False),
                sch_sym("MCU:STM32H743", "U1", "STM32H743IIT6", 60, 100)
                + sch_lbl("+3V3", 50, 90) + sch_lbl("+3V3", 50, 95) + sch_lbl("VDDA", 50, 110) + sch_lbl("SIG1", 70, 100)
                + sch_sym("MCU:STM32F405", "U2", "STM32F405RGT6", 140, 100)
                + sch_lbl("+3V3", 130, 90) + sch_lbl("+3V3", 130, 95) + sch_lbl("VDDA", 130, 110) + sch_lbl("VCAP_F4", 150, 90) + sch_lbl("SIG2", 150, 100)
                + sch_sym("Device:C", "C1", "100nF", 20, 20) + sch_lbl("+3V3", 20, 16.19) + sch_lbl("GND", 20, 23.81)
                + sch_sym("Device:C", "C2", "100nF", 30, 20) + sch_lbl("+3V3", 30, 16.19) + sch_lbl("GND", 30, 23.81)
                + sch_sym("Device:C", "C3", "10uF", 40, 20) + sch_lbl("+3V3", 40, 16.19) + sch_lbl("GND", 40, 23.81)
                + sch_sym("Device:C", "C4", "100nF", 50, 20) + sch_lbl("VDDA", 50, 16.19) + sch_lbl("GND", 50, 23.81)
                + sch_sym("Device:C", "C5", "1uF", 60, 20) + sch_lbl("VDDA", 60, 16.19) + sch_lbl("GND", 60, 23.81)
                + sch_sym("Device:C", "C6", "2u2", 70, 20) + sch_lbl("VCAP_F4", 70, 16.19) + sch_lbl("GND", 70, 23.81)
                + sch_sym("Device:FerriteBead", "FB1", "600R", 80, 20, rot=90) + sch_lbl("+3V3", 76.19, 20) + sch_lbl("VDDA", 83.81, 20),
            ),
        )
        w3b_13c = run_json(["audit", "--sch", sch_shared_vdd, "--json"], "W3b_P1_13c")
        f_agg = [f for f in w3b_13c["findings"] if f["rule_id"] == "MCU_VDD_INSUFFICIENT_100NF_DECOUPLING"]
        assert len(f_agg) == 1 and f_agg[0]["measured"] == 2.0 and f_agg[0]["limit"] == 4.0, f_agg
        assert "U1" in f_agg[0]["references"] and "U2" in f_agg[0]["references"], f_agg

        # W3b_P1_14: USB/ETH distinct pairs, active-low control exclusion & PYTHONHASHSEED determinism
        pcb_diff = write_txt(
            "w3b_diff.kicad_pcb",
            make_pcb(
                20240108,
                [
                    (0, ""), (1, "USB1_DP"), (2, "USB1_DM"), (3, "USB2_DP"), (4, "USB2_DM"),
                    (5, "ETH_TX_P"), (6, "ETH_TX_N"), (7, "ETH_RX_P"), (8, "ETH_RX_N"),
                    (9, "USB_EN"), (10, "USB_RST_N"), (11, "USB_OC_N"), (12, "ETH_RST_N"),
                ],
                '  (segment (start 0 0) (end 10 0) (width 0.2) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 0.4) (end 10 0.4) (width 0.2) (layer "F.Cu") (net 2))\n'
                '  (segment (start 0 5) (end 10 5) (width 0.2) (layer "F.Cu") (net 3))\n'
                '  (segment (start 0 5.4) (end 13 5.4) (width 0.2) (layer "F.Cu") (net 4))\n'
                '  (segment (start 0 10) (end 10 10) (width 0.2) (layer "F.Cu") (net 5))\n'
                '  (segment (start 0 10.4) (end 10 10.4) (width 0.2) (layer "F.Cu") (net 6))\n'
                '  (segment (start 0 15) (end 10 15) (width 0.2) (layer "F.Cu") (net 7))\n'
                '  (segment (start 0 15.4) (end 12 15.4) (width 0.2) (layer "F.Cu") (net 8))\n'
                '  (segment (start 0 20) (end 20 20) (width 0.2) (layer "F.Cu") (net 9))\n'
                '  (segment (start 0 21) (end 25 21) (width 0.2) (layer "F.Cu") (net 10))\n'
                '  (segment (start 0 22) (end 30 22) (width 0.2) (layer "F.Cu") (net 11))\n'
                '  (segment (start 0 23) (end 35 23) (width 0.2) (layer "F.Cu") (net 12))\n',
            ),
        )
        p_seed1 = subprocess.run(
            [*py, ka_script, "audit", "--pcb", pcb_diff, "--json"],
            env={**os.environ, "PYTHONHASHSEED": "1"},
            text=True, capture_output=True, check=False,
        )
        p_seed2 = subprocess.run(
            [*py, ka_script, "audit", "--pcb", pcb_diff, "--json"],
            env={**os.environ, "PYTHONHASHSEED": "999999"},
            text=True, capture_output=True, check=False,
        )
        assert p_seed1.returncode == 0 and p_seed2.returncode == 0, (p_seed1.stderr, p_seed2.stderr)
        assert p_seed1.stdout == p_seed2.stdout, "Output changed between PYTHONHASHSEED=1 and 999999"
        w3b_14 = parse_strict(p_seed1.stdout, "W3b_P1_14")
        skew_nets = sorted(f["net"] for f in w3b_14["findings"] if f["rule_id"] == "DIFF_PAIR_SKEW_EXCEEDED")
        assert skew_nets == ["ETH_RX", "USB2"], (skew_nets, w3b_14["findings"])
        imp_keys = set(w3b_14["categories"]["rf_gnss_esd_impedance"]["metrics"]["impedance"].keys())
        for ctrl in ("USB_EN", "USB_RST", "USB_OC", "ETH_RST"):
            assert not any(ctrl in k for k in imp_keys), imp_keys

        # W3b_P1_15: 4-layer KiCad 9 IDs (B.Cu=2, In1.Cu=4, In2.Cu=6) — through-hole via, THT pad & noisy via on inner layers
        pcb_4l = write_txt(
            "w3b_4l_k9.kicad_pcb",
            '(kicad_pcb (version 20240108) (generator "pcbnew")\n'
            '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal))\n'
            '  (setup (stackup\n'
            '    (layer "F.Cu" (type "copper") (thickness 0.035))\n'
            '    (layer "dielectric 1" (type "prepreg") (thickness 0.20) (epsilon_r 4.5))\n'
            '    (layer "In1.Cu" (type "copper") (thickness 0.035))\n'
            '    (layer "dielectric 2" (type "core") (thickness 0.80) (epsilon_r 4.5))\n'
            '    (layer "In2.Cu" (type "copper") (thickness 0.035))\n'
            '    (layer "dielectric 3" (type "prepreg") (thickness 0.20) (epsilon_r 4.5))\n'
            '    (layer "B.Cu" (type "copper") (thickness 0.035))\n'
            '  ))\n'
            '  (net 0 "") (net 1 "VBAT") (net 2 "GND") (net 3 "BUCK_SW") (net 4 "GNSS_RF")\n'
            '  (via (at 10 10) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))\n'
            '  (segment (start 0 10) (end 20 10) (width 0.3) (layer "In1.Cu") (net 2))\n'
            '  (footprint "Conn:THT_1" (at 30 10 0) (property "Reference" "J1") (property "Value" "BAT")\n'
            '    (pad "1" thru_hole circle (at 0 0) (size 2.0 2.0) (drill 1.0) (layers "*.Cu") (net 1)))\n'
            '  (segment (start 25 10) (end 35 10) (width 0.3) (layer "In2.Cu") (net 2))\n'
            '  (via (at 50 50) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 3))\n'
            '  (segment (start 45 50.5) (end 55 50.5) (width 0.3) (layer "In1.Cu") (net 4))\n'
            ')\n',
        )
        w3b_15 = run_json(["audit", "--pcb", pcb_4l, "--vbat-current-a", "0.5", "--vbat-max-v", "60", "--json"], "W3b_P1_15")
        hv_inner = {(f["layer"], f["measured"]) for f in w3b_15["findings"] if f["rule_id"] == "HV_CLEARANCE_VIOLATION"}
        assert ("In1.Cu", 0.0) in hv_inner and ("In2.Cu", 0.0) in hv_inner, (hv_inner, w3b_15["findings"])
        assert any(
            f["rule_id"] == "RF_TOO_CLOSE_TO_SWITCHING_NOISE" and f["layer"] == "In1.Cu"
            for f in w3b_15["findings"]
        ), w3b_15["findings"]

        # W3b_P1_16: --i2c-mode fast_plus uses 20.0 mA (NXP UM10204) with parity to pcb_trace_calc.py
        sch_i2c_fmp = write_txt(
            "w3b_i2c_fmp.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "470R", "+3V3", False),
                ("I2C1_SDA", "470R", "+3V3", False),
            ]),
        )
        w3b_16 = run_json(["audit", "--sch", sch_i2c_fmp, "--i2c-mode", "fast_plus", "--json"], "W3b_P1_16")
        i2c_m16 = w3b_16["categories"]["i2c_pullups"]["metrics"]
        assert w3b_16["categories"]["i2c_pullups"]["status"] == "PASS", w3b_16["findings"]
        assert i2c_m16["rp_min_ohm"] == 145.0 and abs(i2c_m16["rp_max_ohm"] - 708.13) < 0.02, i2c_m16
        assert i2c_m16["i2c_iol_ma"] == 20.0
        assert w3b_16["thresholds_used"]["i2c_iol_ma"]["value"] == 20.0
        assert w3b_16["thresholds_used"]["i2c_iol_ma"]["overridden"] is False
        pt_fmp = json.loads(run_cmd([
            *py, pt_script, "i2c", "--vdd", "3.3", "--bus-cap-pf", "200",
            "--mode", "fast_plus", "--existing-pullups-ohm", "470", "--json",
        ]).stdout)
        assert pt_fmp["rp_min_ohm"] == 145.0 and pt_fmp["rp_max_ohm"] == 708.0 and pt_fmp["existing_in_window"] is True, pt_fmp
        w3b_16_ovr = run_json(
            ["audit", "--sch", sch_i2c_fmp, "--i2c-mode", "fast_plus", "--i2c-iol-ma", "3.0", "--json"],
            "W3b_P1_16_ovr",
        )
        assert any(f["rule_id"] == "I2C_PULLUP_BELOW_RP_MIN" for f in w3b_16_ovr["findings"])
        assert w3b_16_ovr["thresholds_used"]["i2c_iol_ma"]["overridden"] is True

        # W3b_P1_17: --config domain closure (hv_tight_margin_factor > 1.0, cross-field bounds)
        for bad_cfg in (
            '{"thresholds": {"hv_tight_margin_factor": 0.0}}',
            '{"thresholds": {"hv_tight_margin_factor": 0.5}}',
            '{"thresholds": {"hv_tight_margin_factor": 1.0}}',
            '{"thresholds": {"hv_tight_margin_factor": true}}',
            '{"thresholds": {"vbat_current_a": true}}',
            '{"thresholds": {"impedance_tol_pct": 0}}',
            '{"thresholds": {"i2c_asymmetry_pct": 150}}',
            '{"thresholds": {"i2c_vdd_v": 0.3, "i2c_vol_max_v": 0.4}}',
            '{"thresholds": {"carbon_mounting_fail_mm": 4.0, "carbon_mounting_caution_mm": 2.0}}',
            '{"thresholds": {"rf_switching_fail_mm": 6.0, "rf_switching_caution_mm": 3.0}}',
        ):
            bp = run_cmd([*py, ka_script, "audit", "--pcb", pcb_hv_015, "--config", "-"], stdin_text=bad_cfg)
            assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_cfg, bp.returncode, bp.stderr)
        pcb_hv_018 = write_txt(
            "w3b_hv018.kicad_pcb",
            make_pcb(
                20240108,
                [(0, ""), (1, "VBAT"), (2, "GND")],
                '  (segment (start 0 10) (end 20 10) (width 1.0) (layer "F.Cu") (net 1))\n'
                '  (segment (start 0 11.18) (end 20 11.18) (width 1.0) (layer "F.Cu") (net 2))\n',
            ),
        )
        w3b_17_def = run_json(["audit", "--pcb", pcb_hv_018, "--vbat-current-a", "0.5", "--vbat-max-v", "60", "--coated", "--json"], "W3b_P1_17_def")
        assert w3b_17_def["categories"]["hv_clearance_mounting"]["status"] == "PASS"
        w3b_17_15 = run_json(
            ["audit", "--pcb", pcb_hv_018, "--vbat-current-a", "0.5", "--vbat-max-v", "60", "--coated", "--config", "-", "--json"],
            "W3b_P1_17_15",
            stdin_text='{"thresholds": {"hv_tight_margin_factor": 1.5}}',
        )
        assert any(f["rule_id"] == "HV_CLEARANCE_TIGHT_MARGIN" for f in w3b_17_15["findings"]), w3b_17_15["findings"]

        # W3b_P1_18: Multi-unit (unit N) symbols & *_MountingPin connectors + anchored pin matching
        lib_mu_f4 = (
            '(symbol "MCU:STM32F405_MU"\n'
            '  (symbol "STM32F405_MU_1_1"\n'
            '    (pin bidirectional line (at 10 0 180) (length 2.54) (name "PA0") (number "14")))\n'
            '  (symbol "STM32F405_MU_2_1"\n'
            '    (pin power_in line (at -10 10 0) (length 2.54) (name "VDD") (number "1"))\n'
            '    (pin power_in line (at -10 5 0) (length 2.54) (name "VDD") (number "2"))\n'
            '    (pin power_in line (at -10 -10 0) (length 2.54) (name "VDDA") (number "3"))\n'
            '    (pin passive line (at 10 10 180) (length 2.54) (name "VCAP1") (number "4"))))\n'
        )
        lib_jst_mp = (
            '(symbol "Connector_Generic_MountingPin:Conn_01x04_MountingPin"\n'
            '  (symbol "Conn_01x04_MountingPin_1_1"\n'
            '    (pin passive line (at 0 0 0) (length 2.54) (name "+5V") (number "1"))\n'
            '    (pin passive line (at 0 2.54 0) (length 2.54) (name "SDA") (number "2"))\n'
            '    (pin passive line (at 0 5.08 0) (length 2.54) (name "SCL") (number "3"))\n'
            '    (pin passive line (at 0 7.62 0) (length 2.54) (name "GND") (number "4"))\n'
            '    (pin passive line (at 0 10.16 0) (length 2.54) (name "MountPin") (number "MP"))))\n'
        )

        def build_mu_sch(pa0_net: str, jst_rev: bool) -> str:
            p1 = "GND" if jst_rev else "+5V"
            p4 = "+5V" if jst_rev else "GND"
            return make_sch(
                20231120,
                standard_libs() + lib_mu_f4 + lib_jst_mp,
                f'(symbol (lib_id "MCU:STM32F405_MU") (at 60 100 0) (unit 1) (property "Reference" "U1") (property "Value" "STM32F405RGT6"))\n'
                + sch_lbl(pa0_net, 70, 100)
                + f'(symbol (lib_id "MCU:STM32F405_MU") (at 120 100 0) (unit 2) (property "Reference" "U1") (property "Value" "STM32F405RGT6"))\n'
                + sch_lbl("+3V3", 110, 90) + sch_lbl("+3V3", 110, 95) + sch_lbl("VDDA", 110, 110) + sch_lbl("VCAP1", 130, 90)
                + sch_sym("Device:C", "C1", "100nF", 20, 20) + sch_lbl("+3V3", 20, 16.19) + sch_lbl("GND", 20, 23.81)
                + sch_sym("Device:C", "C2", "100nF", 30, 20) + sch_lbl("+3V3", 30, 16.19) + sch_lbl("GND", 30, 23.81)
                + sch_sym("Device:C", "C3", "10uF", 40, 20) + sch_lbl("+3V3", 40, 16.19) + sch_lbl("GND", 40, 23.81)
                + sch_sym("Device:C", "C4", "100nF", 50, 20) + sch_lbl("VDDA", 50, 16.19) + sch_lbl("GND", 50, 23.81)
                + sch_sym("Device:C", "C5", "1uF", 60, 20) + sch_lbl("VDDA", 60, 16.19) + sch_lbl("GND", 60, 23.81)
                + sch_sym("Device:C", "C6", "2u2", 70, 20) + sch_lbl("VCAP1", 70, 16.19) + sch_lbl("GND", 70, 23.81)
                + sch_sym("Device:FerriteBead", "FB1", "600R", 80, 20, rot=90) + sch_lbl("+3V3", 76.19, 20) + sch_lbl("VDDA", 83.81, 20)
                + sch_sym(
                    "Connector_Generic_MountingPin:Conn_01x04_MountingPin", "J1", "JST_GH_4P_I2C", 160, 100,
                    extra_props={"Footprint": "Connector_JST:JST_GH_BM04B-GHS-TBT"},
                )
                + sch_lbl(p1, 160, 100.00) + sch_lbl("I2C1_SDA", 160, 97.46) + sch_lbl("I2C1_SCL", 160, 94.92) + sch_lbl(p4, 160, 92.38) + sch_lbl("GND", 160, 89.84),
            )

        w3b_18_ok = run_json(["audit", "--sch", write_txt("w3b_mu_ok.kicad_sch", build_mu_sch("SIG_PA0", False)), "--json"], "W3b_P1_18_ok")
        assert w3b_18_ok["categories"]["mcu_decoupling_an4488"]["status"] == "PASS", w3b_18_ok["findings"]
        assert w3b_18_ok["categories"]["can_connectors_buses"]["status"] == "PASS", w3b_18_ok["findings"]
        w3b_18_bad = run_json(["audit", "--sch", write_txt("w3b_mu_bad.kicad_sch", build_mu_sch("+3V3", True)), "--json"], "W3b_P1_18_bad")
        assert any(f["rule_id"] == "STM32F4_PA0_DIRECT_SUPPLY_TIE" and f["references"] == ["U1"] for f in w3b_18_bad["findings"]), w3b_18_bad["findings"]
        assert any(f["rule_id"] == "JST_GH_PIN1_POLARITY_SWAP" and f["references"] == ["J1"] for f in w3b_18_bad["findings"]), w3b_18_bad["findings"]
        # Anchored mounting-pin matching must NOT drop signal pins named SDA/SCL/SWDIO/SHDN/S
        assert ka_mod._is_mounting_or_shield_pin(ka_mod.SchPinInstance("MP", "MountPin", "passive", 0, 0)) is True
        assert ka_mod._is_mounting_or_shield_pin(ka_mod.SchPinInstance("S1", "Shield", "passive", 0, 0)) is True
        for sig_num, sig_name in (("1", "SDA"), ("2", "SCL"), ("3", "SWDIO"), ("4", "SHDN"), ("4", "S")):
            assert ka_mod._is_mounting_or_shield_pin(ka_mod.SchPinInstance(sig_num, sig_name, "passive", 0, 0)) is False, (sig_num, sig_name)

        # W3b_P2: (drill oval), (addsublayer), 2-hop (extends), hierarchical nets & exclusions, value/DNP, THT single-layer, HV global min dedup
        pcb_p2 = write_txt(
            "w3b_p2.kicad_pcb",
            '(kicad_pcb (version 20240108) (generator "pcbnew")\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))\n'
            '  (setup (stackup\n'
            '    (layer "F.Cu" (type "copper") (thickness 0.035))\n'
            '    (layer "dielectric 1" (type "prepreg") (thickness 0.10) (epsilon_r 4.5)\n'
            '      (addsublayer (thickness 0.10) (epsilon_r 4.5)))\n'
            '    (layer "B.Cu" (type "copper") (thickness 0.035))\n'
            '  ))\n'
            '  (net 0 "") (net 1 "/VBAT") (net 2 "//BUCK_SW") (net 3 "/Power/+BATT") (net 4 "/Power/GND")\n'
            '  (net 5 "VBAT_SENSE") (net 6 "BAT_ADC") (net 7 "VIN_3V3") (net 8 "SW1")\n'
            '  (footprint "Mech:SlotHole" (at 50 50 0) (property "Reference" "H1") (property "Value" "SLOT")\n'
            '    (pad "1" np_thru_hole oval (at 0 0) (size 3.2 5.0) (drill oval 3.2 5.0) (layers "*.Cu")))\n'
            '  (segment (start 0 0) (end 10 0) (width 1.0) (layer "F.Cu") (net 1))\n'
            '  (segment (start 0 1.15) (end 5 1.15) (width 1.0) (layer "F.Cu") (net 4))\n'
            '  (segment (start 6 0.0) (end 10 0.0) (width 1.0) (layer "F.Cu") (net 4))\n'
            '  (segment (start 0 10) (end 10 10) (width 0.5) (layer "F.Cu") (net 3))\n'
            '  (footprint "Conn:THT_PWR" (at 2 10 0) (property "Reference" "J2") (property "Value" "PWR")\n'
            '    (pad "1" thru_hole circle (at 0 0) (size 2.0 2.0) (drill 1.0) (layers "*.Cu") (net 3)))\n'
            '  (segment (start 0 20) (end 10 20) (width 0.3) (layer "F.Cu") (net 5))\n'
            '  (segment (start 0 22) (end 10 22) (width 0.3) (layer "F.Cu") (net 6))\n'
            '  (segment (start 0 24) (end 10 24) (width 0.3) (layer "F.Cu") (net 7))\n'
            '  (segment (start 0 26) (end 10 26) (width 0.3) (layer "F.Cu") (net 8))\n'
            '  (segment (start 47 50) (end 48 50) (width 0.4) (layer "F.Cu") (net 1))\n'
            ')\n',
        )
        p2_ins = run_json(["inspect", "--pcb", pcb_p2, "--json"], "W3b_P2_ins")
        assert p2_ins["pcb"]["mounting_hole_count"] == 1, p2_ins["pcb"]
        assert abs(p2_ins["pcb"]["dielectric_thickness_mm"] - 0.2) < 1e-9, p2_ins["pcb"]
        assert abs(p2_ins["pcb"]["epsilon_r"] - 4.5) < 1e-9, p2_ins["pcb"]
        p2_aud = run_json(["audit", "--pcb", pcb_p2, "--vbat-current-a", "0.5", "--vbat-max-v", "60", "--coated", "--json"], "W3b_P2_aud")
        p2_by_net = p2_aud["categories"]["power_traces_vias"]["metrics"]["by_net"]
        assert "/VBAT" in p2_by_net and "/Power/+BATT" in p2_by_net, p2_by_net
        for non_pwr in ("VBAT_SENSE", "BAT_ADC", "VIN_3V3", "SW1"):
            assert non_pwr not in p2_by_net, p2_by_net
        # Single-layer F.Cu trace connected to THT pad (*.Cu) must NOT emit PWR_INSUFFICIENT_STITCHING_VIAS
        assert not any(f["rule_id"] == "PWR_INSUFFICIENT_STITCHING_VIAS" and f["net"] == "/Power/+BATT" for f in p2_aud["findings"]), p2_aud["findings"]
        # Global min deduplication: (F.Cu, /VBAT, /Power/GND) must emit ONLY the 0.0 mm FAIL, NOT the 0.15 mm CAUTION
        hv_pair_f = [f for f in p2_aud["findings"] if f["category"] == "hv_clearance_mounting" and f["net"] == "/VBAT" and f["references"] == ["/Power/GND"]]
        assert len(hv_pair_f) == 1 and hv_pair_f[0]["rule_id"] == "HV_CLEARANCE_VIOLATION" and hv_pair_f[0]["measured"] == 0.0, hv_pair_f
        assert any(f["rule_id"] == "CARBON_MOUNTING_HOLE_VBAT_CLEARANCE" for f in p2_aud["findings"]), p2_aud["findings"]
        assert ka_mod._is_noisy_net_name("//BUCK_SW") is True
        assert ka_mod._is_noisy_net_name("SW1") is False

        # 2-hop (extends ...) preserving library prefix
        lib_2hop = (
            '(symbol "MCU:STM32F405_Base" (symbol "STM32F405_Base_1_1"\n'
            '  (pin power_in line (at -10 10 0) (length 2.54) (name "VDD") (number "1"))\n'
            '  (pin power_in line (at -10 -10 0) (length 2.54) (name "VDDA") (number "2"))\n'
            '  (pin passive line (at 10 10 180) (length 2.54) (name "VCAP1") (number "3"))))\n'
            '(symbol "MCU:STM32F405RG" (extends "STM32F405_Base"))\n'
            '(symbol "MCU:STM32F405RGTx" (extends "STM32F405RG"))\n'
        )
        sch_2hop = write_txt(
            "w3b_2hop.kicad_sch",
            make_sch(
                20231120,
                lib_2hop,
                sch_sym("MCU:STM32F405RGTx", "U1", "STM32F405RGT6", 100, 100)
                + sch_lbl("+3V3", 90, 90) + sch_lbl("VDDA", 90, 110) + sch_lbl("VCAP1", 110, 90),
            ),
        )
        w3b_2hop = run_json(["audit", "--sch", sch_2hop, "--json"], "W3b_P2_2hop")
        assert any(f["rule_id"] == "STM32F4_VCAP_MISSING_CAP" and f["references"] == ["U1"] for f in w3b_2hop["findings"]), w3b_2hop["findings"]

        # Value & DNP parser unit checks + 0R pull-up I2C clean handling (D-19b: 100 NF / 120 NF are valid caps)
        assert ka_mod._is_value_dnp("120 NF") is False
        assert abs(ka_mod.parse_capacitance_f("120 NF") - 1.2e-7) < 1e-15
        assert ka_mod._is_value_dnp("100 NF") is False
        assert abs(ka_mod.parse_capacitance_f("100 NF") - 1.0e-7) < 1e-15
        assert ka_mod._is_value_dnp("120R NF") is True
        assert ka_mod._is_value_dnp("10k 0402 NF") is True
        assert ka_mod._is_value_dnp("100NF") is False
        assert ka_mod._is_value_dnp("100 nF") is False
        assert abs(ka_mod.parse_resistance_ohm("1.5kR") - 1500.0) < 1e-9
        assert abs(ka_mod.parse_capacitance_f(".1uF") - 1e-7) < 1e-15
        assert ka_mod.parse_resistance_ohm("0R") == 0.0
        assert ka_mod.parse_resistance_ohm("0R DNP") is None
        sch_i2c_0r = write_txt(
            "w3b_i2c_0r.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "0R", "+3V3", False),
                ("I2C1_SDA", "0R", "+3V3", False),
            ]),
        )
        w3b_0r = run_json(["audit", "--sch", sch_i2c_0r, "--json"], "W3b_P2_0r")
        f_0r = [f for f in w3b_0r["findings"] if f["rule_id"] == "I2C_PULLUP_BELOW_RP_MIN"]
        assert len(f_0r) == 2 and all(f["measured"] == 0.0 for f in f_0r), f_0r

        # Wave 4: 100% remaining KiCad rule coverage (11 rules) + CLI flag coverage (8 flags) + example schema_version
        assert ex_cfg.get("schema_version") == "1.0", ex_cfg
        ex_cfg_path = write_txt("w4_ka_example_cfg.json", json.dumps(ex_cfg))
        w4_ex_ok = run_json(["audit", "--sch", sch_i2c_0r, "--config", ex_cfg_path, "--json"], "W4_ka_ex_cfg")
        assert w4_ex_ok["schema_version"] == "1.0"

        # 1) CAN_NO_TERMINATION_DETECTED & I2C_NO_PULLUP_DETECTED & I2C_ASYMMETRIC_PULLUPS
        sch_can_none = write_txt(
            "w4_can_none.kicad_sch",
            make_sch(
                20231120,
                standard_libs(),
                sch_sym("Connector:JST_GH_4P", "J1", "CAN1", 200, 100)
                + sch_lbl("+5V", 200, 100.00)
                + sch_lbl("CAN1_H", 200, 97.46)
                + sch_lbl("CAN1_L", 200, 94.92)
                + sch_lbl("GND", 200, 92.38),
            ),
        )
        r_can_none = run_json(["audit", "--sch", sch_can_none, "--json"], "W4_can_none")
        assert any(f["rule_id"] == "CAN_NO_TERMINATION_DETECTED" for f in r_can_none["findings"]), r_can_none["findings"]

        sch_i2c_none = write_txt(
            "w4_i2c_none.kicad_sch",
            make_sch(
                20231120,
                standard_libs(),
                sch_sym("Connector:JST_GH_4P", "J2", "I2C1", 200, 100)
                + sch_lbl("+5V", 200, 100.00)
                + sch_lbl("I2C1_SCL", 200, 97.46)
                + sch_lbl("I2C1_SDA", 200, 94.92)
                + sch_lbl("GND", 200, 92.38),
            ),
        )
        r_i2c_none = run_json(["audit", "--sch", sch_i2c_none, "--format", "sch", "--json"], "W4_i2c_none")
        assert any(f["rule_id"] == "I2C_NO_PULLUP_DETECTED" for f in r_i2c_none["findings"]), r_i2c_none["findings"]

        # Test --include-autopilot-i2c-pullup, --autopilot-i2c-pullup-ohm, --i2c-vdd, --i2c-vol-max
        r_i2c_ap = run_json([
            "audit", "--sch", sch_i2c_none,
            "--include-autopilot-i2c-pullup", "--autopilot-i2c-pullup-ohm", "2200",
            "--i2c-vdd", "3.3", "--i2c-vol-max", "0.4", "--json",
        ], "W4_i2c_ap")
        assert not any(f["rule_id"] == "I2C_NO_PULLUP_DETECTED" for f in r_i2c_ap["findings"]), r_i2c_ap["findings"]

        sch_i2c_asym = write_txt(
            "w4_i2c_asym.kicad_sch",
            build_nominal_sch(i2c_pullups=[
                ("I2C1_SCL", "1.0k", "+3V3", False),
                ("I2C1_SDA", "4.7k", "+3V3", False),
            ]),
        )
        r_i2c_asym = run_json(["audit", "--sch", sch_i2c_asym, "--json"], "W4_i2c_asym")
        assert any(f["rule_id"] == "I2C_ASYMMETRIC_PULLUPS" for f in r_i2c_asym["findings"]), r_i2c_asym["findings"]

        # 2) MCU_VDD_NO_BULK_CAP & MCU_VREF_MISSING_DECOUPLING
        lib_mcu_vref = (
            lib_2pin("Device:C")
            + '(symbol "MCU:STM32F405_VREF" (symbol "STM32F405_VREF_1_1"\n'
            '  (pin power_in line (at -10 10 0) (length 2.54) (name "VDD") (number "1"))\n'
            '  (pin power_in line (at -10 0 0) (length 2.54) (name "VDDA") (number "2"))\n'
            '  (pin power_in line (at -10 -10 0) (length 2.54) (name "VREF+") (number "3"))))\n'
        )
        sch_mcu_vref = write_txt(
            "w4_mcu_vref.kicad_sch",
            make_sch(
                20231120,
                lib_mcu_vref,
                sch_sym("MCU:STM32F405_VREF", "U1", "STM32F405RGT6", 100, 100)
                + sch_lbl("+3V3", 90, 90)
                + sch_lbl("VDDA", 90, 100)
                + sch_lbl("VREF_EXT", 90, 110)
                + sch_sym("Device:C", "C1", "100nF", 130, 90)
                + sch_lbl("+3V3", 130, 86.19)
                + sch_lbl("GND", 130, 93.81),
            ),
        )
        r_mcu_vref = run_json(["audit", "--sch", sch_mcu_vref, "--json"], "W4_mcu_vref")
        rids_vref = {f["rule_id"] for f in r_mcu_vref["findings"]}
        assert "MCU_VDD_NO_BULK_CAP" in rids_vref, rids_vref
        assert "MCU_VREF_MISSING_DECOUPLING" in rids_vref, rids_vref

        # 3) PCB rules: CAN_PAIR_SKEW_EXCEEDED, CARBON_MOUNTING_HOLE_STANDOFF_MARGIN, MOUNTING_HOLE_ON_HV_NET,
        #    PWR_VIA_DRILL_OR_ANNULAR_SMALL (drill + annular), RF_MARGINAL_SEPARATION_FROM_NOISE, STACKUP_MISSING_IMPEDANCE_DATA
        pcb_w4_body = (
            '(segment (start 0 0) (end 10 0) (width 1.0) (layer "F.Cu") (net 1))\n'
            '(via (at 2 0) (size 0.6) (drill 0.20) (layers "F.Cu" "B.Cu") (net 1))\n'
            '(via (at 4 0) (size 0.5) (drill 0.35) (layers "F.Cu" "B.Cu") (net 1))\n'
            '(segment (start 0 20) (end 20 20) (width 0.2) (layer "F.Cu") (net 2))\n'
            '(segment (start 0 22) (end 10 22) (width 0.2) (layer "F.Cu") (net 3))\n'
            '(segment (start 0 40) (end 10 40) (width 0.25) (layer "F.Cu") (net 4))\n'
            '(segment (start 0 44) (end 10 44) (width 0.25) (layer "F.Cu") (net 5))\n'
            '(footprint "MountingHole:MountingHole_3.2mm_M3" (layer "F.Cu") (at 30 0)\n'
            '  (property "Reference" "H1")\n'
            '  (pad "1" thru_hole circle (at 0 0) (size 6.0 6.0) (drill 3.2) (layers "*.Cu") (net 1 "VBAT")))\n'
            '(footprint "MountingHole:MountingHole_3.2mm_M3" (layer "F.Cu") (at 5 4.5)\n'
            '  (property "Reference" "H2")\n'
            '  (pad "1" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu")))\n'
        )
        pcb_w4 = write_txt(
            "w4_all_pcb.kicad_pcb",
            make_pcb(
                20240108,
                [(1, "VBAT"), (2, "CAN1_H"), (3, "CAN1_L"), (4, "RF_ANT"), (5, "BUCK_SW")],
                pcb_w4_body,
                diel_mm=None,
                eps_r=None,
            ),
        )
        r_pcb_w4 = run_json([
            "audit", "--pcb", pcb_w4, "--format", "pcb",
            "--carbon-frame", "--carbon-clearance-mm", "2.0", "--via-amp-a", "2.0", "--json",
        ], "W4_all_pcb")
        rids_pcb = {f["rule_id"] for f in r_pcb_w4["findings"]}
        for expected_rid in (
            "CAN_PAIR_SKEW_EXCEEDED",
            "CARBON_MOUNTING_HOLE_STANDOFF_MARGIN",
            "MOUNTING_HOLE_ON_HV_NET",
            "PWR_VIA_DRILL_OR_ANNULAR_SMALL",
            "RF_MARGINAL_SEPARATION_FROM_NOISE",
            "STACKUP_MISSING_IMPEDANCE_DATA",
        ):
            assert expected_rid in rids_pcb, (expected_rid, rids_pcb)
        via_msgs = [f["message"].lower() for f in r_pcb_w4["findings"] if f["rule_id"] == "PWR_VIA_DRILL_OR_ANNULAR_SMALL"]
        assert any("drill" in m for m in via_msgs) and any("annular" in m for m in via_msgs), via_msgs

        # --format conflict rejected cleanly (exit 2)
        assert_bad(["audit", "--pcb", pcb_w4, "--format", "sch"], "conflicts")

        # Wave 2 (v2.2): D-16, D-17a/b/c, D-19a..e, G-07d, 1.2c linear attach_to_wires
        # D-16: power:PWR_FLAG never shorts +3V3 and GND
        sch_pf = """(kicad_sch (version 20231120) (generator eeschema)
  (lib_symbols
    (symbol "Device:C" (pin_names (offset 0.254)) (symbol "C_1_1"
      (pin passive line (at 0 3.81 270) (length 2.54) (name "~" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
      (pin passive line (at 0 -3.81 90) (length 2.54) (name "~" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))))
    (symbol "power:+3V3" (power) (symbol "+3V3_1_1"
      (pin power_in line (at 0 0 90) (length 0) (name "+3V3" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))))
    (symbol "power:GND" (power) (symbol "GND_1_1"
      (pin power_in line (at 0 0 270) (length 0) (name "GND" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))))
    (symbol "power:PWR_FLAG" (power) (symbol "PWR_FLAG_1_1"
      (pin power_out line (at 0 0 90) (length 0) (name "pwr" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))))
  )
  (symbol (lib_id "Device:C") (at 100 100 0) (unit 1) (property "Reference" "C1") (property "Value" "100nF"))
  (symbol (lib_id "power:+3V3") (at 100 96.19 0) (unit 1) (property "Reference" "#PWR01") (property "Value" "+3V3"))
  (symbol (lib_id "power:PWR_FLAG") (at 100 96.19 0) (unit 1) (property "Reference" "#FLG01") (property "Value" "PWR_FLAG"))
  (symbol (lib_id "power:GND") (at 100 103.81 0) (unit 1) (property "Reference" "#PWR02") (property "Value" "GND"))
  (symbol (lib_id "power:PWR_FLAG") (at 100 103.81 0) (unit 1) (property "Reference" "#FLG02") (property "Value" "PWR_FLAG"))
)"""
        parsed_pf = ka_mod.parse_sch(ka_mod.parse_sexpr(sch_pf, 128))
        assert "+3V3" in parsed_pf.nets and "GND" in parsed_pf.nets
        assert [(s.ref, p.number) for s, p in parsed_pf.nets["+3V3"]] == [("C1", "1")]
        assert [(s.ref, p.number) for s, p in parsed_pf.nets["GND"]] == [("C1", "2")]

        # D-17a: hierarchical /Power/VBAT matches power_nets["VBAT"]
        pcb_hier = write_txt("w2_hier.kicad_pcb", """(kicad_pcb (version 20240108) (generator pcbnew)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "/Power/VBAT") (net 2 "GND")
  (segment (start 0 0) (end 10 0) (width 2.0) (layer "F.Cu") (net 1))
  (segment (start 0 1.45) (end 10 1.45) (width 0.5) (layer "F.Cu") (net 2))
)""")
        cfg_hier = write_txt("w2_hier.json", json.dumps({"power_nets": {"VBAT": {"current_a": 80.0, "v_max_v": 50.4}}}))
        r_hier = run_json(["audit", "--pcb", pcb_hier, "--config", cfg_hier, "--json"], "D17a_hier")
        assert r_hier["categories"]["hv_clearance_mounting"]["status"] == "FAIL", r_hier["categories"]["hv_clearance_mounting"]

        # D-17b: supply voltage classification
        assert ka_mod._supply_voltage_v("VDD_5V_PERIPH", 25.5) == 5.0
        assert ka_mod._supply_voltage_v("VBAT_SENSE", 25.5) is None

        # D-17c: HV-to-HV clearance 0.01 mm FAIL
        pcb_hh = write_txt("w2_hvhv.kicad_pcb", """(kicad_pcb (version 20240108) (generator pcbnew)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "VBAT") (net 2 "ESC_PWR")
  (segment (start 0 0) (end 10 0) (width 2.0) (layer "F.Cu") (net 1))
  (segment (start 0 2.01) (end 10 2.01) (width 2.0) (layer "F.Cu") (net 2))
)""")
        cfg_hh = write_txt("w2_hvhv.json", json.dumps({"power_nets": {"VBAT": {"v_max_v": 50.4}, "ESC_PWR": {"v_max_v": 50.4}}}))
        r_hh = run_json(["audit", "--pcb", pcb_hh, "--config", cfg_hh, "--json"], "D17c_hvhv")
        assert r_hh["categories"]["hv_clearance_mounting"]["status"] == "FAIL"
        assert any(f["rule_id"] == "HV_CLEARANCE_VIOLATION" for f in r_hh["findings"])

        # D-19a: F&B.Cu expansion catches clearance violation
        pcb_fb = write_txt("w2_fb.kicad_pcb", """(kicad_pcb (version 20240108) (generator pcbnew)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "VBAT") (net 2 "GND")
  (footprint "FP:THT" (layer "F.Cu") (at 0 0 0)
    (pad "1" thru_hole circle (at 0 0) (size 2.0 2.0) (drill 1.0) (layers "F&B.Cu") (net 1 "VBAT")))
  (segment (start 0 1.30) (end 10 1.30) (width 0.5) (layer "F.Cu") (net 2))
)""")
        r_fb = run_json(["audit", "--pcb", pcb_fb, "--json"], "D19a_fb")
        assert r_fb["categories"]["hv_clearance_mounting"]["status"] == "FAIL"

        # D-19c: multi-unit _0_1 common VDD pins deduplicated
        sch_mu = """(kicad_sch (version 20231120) (generator eeschema)
  (lib_symbols
    (symbol "MCU:DUAL" (pin_names (offset 1.016))
      (symbol "DUAL_0_1"
        (pin power_in line (at 0 5.08 270) (length 2.54) (name "VDD" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
        (pin power_in line (at 2.54 5.08 270) (length 2.54) (name "VDD" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27))))))
      (symbol "DUAL_1_1"
        (pin input line (at -5.08 0 0) (length 2.54) (name "PA1" (effects (font (size 1.27 1.27)))) (number "3" (effects (font (size 1.27 1.27))))))
      (symbol "DUAL_2_1"
        (pin input line (at -5.08 0 0) (length 2.54) (name "PB1" (effects (font (size 1.27 1.27)))) (number "4" (effects (font (size 1.27 1.27)))))))
  )
  (symbol (lib_id "MCU:DUAL") (at 50 50 0) (unit 1) (property "Reference" "U1") (property "Value" "STM32H743"))
  (symbol (lib_id "MCU:DUAL") (at 100 50 0) (unit 2) (property "Reference" "U1") (property "Value" "STM32H743"))
)"""
        pmu = ka_mod.parse_sch(ka_mod.parse_sexpr(sch_mu, 128))
        u1 = [s for s in ka_mod._merge_multi_unit_symbols(pmu.symbols) if s.ref == "U1"][0]
        assert [p.number for p in u1.pins if p.name == "VDD"] == ["1", "2"]

        # D-19d: 4-layer 2 oz ext / 0.5 oz int uses 0.5 oz per layer
        pcb_4l = write_txt("w2_4l.kicad_pcb", """(kicad_pcb (version 20240108) (generator pcbnew)
  (setup (stackup
    (layer "F.Cu" (type "copper") (thickness 0.070))
    (layer "dielectric 1" (type "core") (thickness 0.20) (epsilon_r 4.5))
    (layer "In1.Cu" (type "copper") (thickness 0.0175))
    (layer "In2.Cu" (type "copper") (thickness 0.0175))
    (layer "B.Cu" (type "copper") (thickness 0.070))))
  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "VBAT")
  (segment (start 0 0) (end 20 0) (width 5.0) (layer "In1.Cu") (net 1))
)""")
        r_4l = run_json(["audit", "--pcb", pcb_4l, "--json"], "D19d_4l")
        assert abs(r_4l["inputs"]["copper_oz_effective"] - 0.5) < 1e-3, r_4l["inputs"]

        # D-19e: PcbZone near MountingHole & unfilled power zone CAUTION
        pcb_zn = write_txt("w2_zone.kicad_pcb", """(kicad_pcb (version 20240108) (generator pcbnew)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "VBAT") (net 2 "ESC_PWR")
  (footprint "MountingHole:MountingHole_3.2mm_M3" (layer "F.Cu") (at 10 10 0)
    (pad "" np_thru_hole circle (at 0 0) (size 3.2 3.2) (drill 3.2) (layers "*.Cu" "*.Mask")))
  (zone (net 1) (net_name "VBAT") (layer "F.Cu")
    (polygon (pts (xy 0 0) (xy 20 0) (xy 20 20) (xy 0 20)))
    (filled_polygon (layer "F.Cu") (pts (xy 11.8 8) (xy 15 8) (xy 15 12) (xy 11.8 12))))
  (zone (net 2) (net_name "ESC_PWR") (layer "F.Cu")
    (polygon (pts (xy 30 0) (xy 40 0) (xy 40 10) (xy 30 10))))
)""")
        r_zn = run_json(["audit", "--pcb", pcb_zn, "--json"], "D19e_zone")
        rids_zn = {f["rule_id"] for f in r_zn["findings"]}
        assert "CARBON_MOUNTING_HOLE_VBAT_CLEARANCE" in rids_zn, rids_zn
        assert "PWR_ZONE_UNFILLED" in rids_zn, rids_zn

        # D-19: I2C_NET_RE accepts _3V3 suffix
        assert ka_mod.I2C_NET_RE.match("I2C1_SCL_3V3") is not None

        # G-07d: reject double stdin
        assert_bad(["audit", "--pcb", "-", "--config", "-"], "Only one", stdin_text="{}")

        # 1.2c: attach_to_wires() spatial-grid linearity & < 40 ms for N=1000
        def _gen_wire_sch(n_items: int) -> str:
            parts = ['(kicad_sch (version 20231120) (generator eeschema) (lib_symbols)']
            for i in range(n_items):
                x = i * 5.0
                parts.append(f'(wire (pts (xy {x} 0) (xy {x + 2.5} 0)))')
                parts.append(f'(global_label "NET_{i}" (at {x} 0 0))')
            parts.append(')')
            return "\n".join(parts)

        import time as _time
        t0_s = _time.perf_counter()
        ka_mod.parse_sch(ka_mod.parse_sexpr(_gen_wire_sch(200), 128))
        dt_small = _time.perf_counter() - t0_s
        t0_b = _time.perf_counter()
        ka_mod.parse_sch(ka_mod.parse_sexpr(_gen_wire_sch(1000), 128))
        dt_big = _time.perf_counter() - t0_b
        assert dt_big < 0.25 and (dt_big / max(dt_small, 1e-6)) < 10.0, (dt_small, dt_big)

        # Wave 4: HV filled_polygon clearance checks (vs trace, vs HV zone, and per-filled_polygon layer scoping)
        pcb_zn_clr = write_txt("w4_zone_hv.kicad_pcb", """(kicad_pcb (version 20240108) (generator pcbnew)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "VBAT") (net 2 "SDA") (net 3 "ESC_PWR")
  (zone (net 1) (net_name "VBAT") (layers "F.Cu" "B.Cu")
    (polygon (pts (xy 0 0) (xy 10 0) (xy 10 10) (xy 0 10)))
    (filled_polygon (layer "F.Cu") (pts (xy 0 0) (xy 10 0) (xy 10 10) (xy 0 10))))
  (segment (start 10.1 2) (end 10.1 8) (width 0.2) (layer "F.Cu") (net 2))
  (segment (start 10.1 2) (end 10.1 8) (width 0.2) (layer "B.Cu") (net 2))
  (zone (net 3) (net_name "ESC_PWR") (layer "F.Cu")
    (polygon (pts (xy 10.05 0) (xy 15 0) (xy 15 10) (xy 10.05 10)))
    (filled_polygon (layer "F.Cu") (pts (xy 10.05 0) (xy 15 0) (xy 15 10) (xy 10.05 10))))
)""")
        r_zc = run_json(["audit", "--pcb", pcb_zn_clr, "--json"], "W4_hv_zone_clr")
        hv_viols = [f for f in r_zc["findings"] if f["rule_id"] == "HV_CLEARANCE_VIOLATION"]
        assert any(f.get("layer") == "F.Cu" and f.get("net") == "VBAT" and "SDA" in (f.get("references") or []) for f in hv_viols), hv_viols
        assert any(f.get("layer") == "F.Cu" and {f.get("net"), *(f.get("references") or [])} == {"VBAT", "ESC_PWR"} for f in hv_viols), hv_viols
        assert not any(f.get("layer") == "B.Cu" and "SDA" in (f.get("references") or []) for f in hv_viols), hv_viols


