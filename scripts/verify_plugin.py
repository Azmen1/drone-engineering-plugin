#!/usr/bin/env python3
"""Automated verification suite for the drone-engineering Antigravity plugin."""

from __future__ import annotations

import argparse
import json
import math
import os
import py_compile
import re
import stat
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent


def parse_frontmatter(md_path: Path) -> tuple[dict[str, Any], str]:
    text = md_path.read_text(encoding="utf-8")
    if not text.startswith("---\n"):
        raise AssertionError(f"{md_path}: missing YAML frontmatter")
    end = text.find("\n---\n", 4)
    if end == -1:
        raise AssertionError(f"{md_path}: unterminated YAML frontmatter")
    raw_yaml = text[4:end].splitlines()
    body = text[end + 5 :]

    data: dict[str, Any] = {}
    i = 0
    while i < len(raw_yaml):
        line = raw_yaml[i]
        if not line.strip() or line.strip().startswith("#"):
            i += 1
            continue
        m = re.match(r"^([A-Za-z0-9_]+):\s*(.*)$", line)
        if not m:
            raise AssertionError(f"{md_path}: unsupported YAML line: {line!r}")
        key, val = m.group(1), m.group(2).strip()
        if val in (">-", "|", ">", "|-" ):
            block_lines: list[str] = []
            i += 1
            while i < len(raw_yaml) and (raw_yaml[i].startswith("  ") or raw_yaml[i] == ""):
                block_lines.append(raw_yaml[i].strip())
                i += 1
            data[key] = " ".join(l for l in block_lines if l)
            continue
        if val == "":
            # Peek for YAML list
            items: list[str] = []
            i += 1
            while i < len(raw_yaml) and raw_yaml[i].lstrip().startswith("- "):
                items.append(raw_yaml[i].lstrip()[2:].strip())
                i += 1
            data[key] = items
            continue
        if val in ("true", "false"):
            data[key] = val == "true"
        elif (val.startswith('"') and val.endswith('"')) or (val.startswith("'") and val.endswith("'")):
            data[key] = val[1:-1]
        else:
            data[key] = val
        i += 1
    return data, body


def run_cmd(cmd: list[str], stdin_text: str | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        cmd,
        input=stdin_text,
        text=True,
        capture_output=True,
        check=False,
    )


def check_cli_validator() -> None:
    proc = run_cmd(["agy", "plugin", "validate", "--strict", "--json", str(ROOT)])
    assert proc.returncode == 0, f"agy plugin validate failed:\n{proc.stdout}\n{proc.stderr}"
    report = json.loads(proc.stdout)
    assert report.get("findings") == [], f"Unexpected validation findings: {report.get('findings')}"
    comps = report.get("components", {})
    assert comps.get("agents") == 5, f"Expected 5 agents, got {comps.get('agents')}"
    assert comps.get("skills") == 5, f"Expected 5 skills, got {comps.get('skills')}"
    assert comps.get("rules") == 3, f"Expected 3 rules, got {comps.get('rules')}"
    assert comps.get("hooks") == 1, f"Expected 1 hook, got {comps.get('hooks')}"


def check_manifest_and_files() -> None:
    manifest = json.loads((ROOT / "plugin.json").read_text(encoding="utf-8"))
    for req in ("name", "displayName", "version", "description", "author", "logo"):
        assert manifest.get(req), f"plugin.json missing required field '{req}'"
    assert (ROOT / manifest["logo"]).is_file(), f"Missing logo file: {manifest['logo']}"
    assert (ROOT / "LICENSE").is_file(), "Missing LICENSE file"
    assert len(manifest.get("suggestedPrompts", [])) <= 3, "suggestedPrompts must have <= 3 items"


def check_components_and_links() -> None:
    # Agents
    agent_files = sorted((ROOT / "agents").glob("*.md"))
    assert len(agent_files) == 5, f"Expected 5 agent files, found {len(agent_files)}"
    for af in agent_files:
        fm, _ = parse_frontmatter(af)
        assert fm.get("name") == af.stem, f"{af}: name {fm.get('name')!r} != {af.stem!r}"
        assert fm.get("description"), f"{af}: missing description"
        assert isinstance(fm.get("mainAgent"), bool), f"{af}: mainAgent must be boolean"
        assert isinstance(fm.get("subagent"), bool), f"{af}: subagent must be boolean"
        assert "tools" not in fm, f"{af}: do not specify unvalidated tools allowlist"

    # Skills & relative links
    skill_dirs = sorted(p for p in (ROOT / "skills").iterdir() if p.is_dir())
    assert len(skill_dirs) == 5, f"Expected 5 skill directories, found {len(skill_dirs)}"
    link_re = re.compile(r"\[[^\]]+\]\(((?:scripts|references|\.\./scripts)/[^)#]+)\)")
    for sd in skill_dirs:
        skill_md = sd / "SKILL.md"
        assert skill_md.is_file(), f"Missing {skill_md}"
        fm, body = parse_frontmatter(skill_md)
        assert fm.get("name") == sd.name, f"{skill_md}: name {fm.get('name')!r} != {sd.name!r}"
        desc = fm.get("description", "")
        assert 1 <= len(desc) <= 1024, f"{skill_md}: invalid description length {len(desc)}"

        for md in [skill_md, *sorted((sd / "references").glob("*.md"))]:
            content = md.read_text(encoding="utf-8")
            for target in link_re.findall(content):
                resolved = (md.parent / target).resolve()
                assert resolved.is_file(), f"{md}: broken relative link '{target}' -> {resolved}"

    # Rules (glob-only, no always_on pollution)
    assert not (ROOT / "rules" / "AGENTS.md").exists(), "Global rules/AGENTS.md must not exist"
    rule_files = sorted((ROOT / "rules").glob("*.md"))
    assert len(rule_files) == 3, f"Expected 3 rule files, found {len(rule_files)}"
    for rf in rule_files:
        fm, _ = parse_frontmatter(rf)
        assert fm.get("trigger") == "glob", f"{rf}: trigger must be 'glob', got {fm.get('trigger')!r}"
        assert isinstance(fm.get("globs"), str) and fm["globs"].strip(), (
            f"{rf}: globs must be a comma-separated string, got {type(fm.get('globs'))}"
        )


def check_python_scripts() -> None:
    py_files = sorted([*(ROOT / "scripts").glob("*.py"), *(ROOT / "skills").glob("*/scripts/*.py")])
    assert len(py_files) == 7, (
        f"Expected 7 python files (1 verify + 1 safety_hook + 5 calculators/simulators), found {len(py_files)}"
    )
    with tempfile.TemporaryDirectory() as tmpdir:
        for idx, pf in enumerate(py_files):
            mode = pf.stat().st_mode
            assert mode & stat.S_IXUSR, f"{pf} is not executable (chmod 0755 required)"
            py_compile.compile(str(pf), cfile=os.path.join(tmpdir, f"mod_{idx}.pyc"), doraise=True)


def check_hooks_and_safety_gate() -> None:
    hooks_path = ROOT / "hooks.json"
    assert hooks_path.is_file(), "Missing root hooks.json"
    hooks_cfg = json.loads(hooks_path.read_text(encoding="utf-8"))
    assert isinstance(hooks_cfg, dict), "hooks.json root must be an object"
    gate = hooks_cfg.get("flight-param-safety-gate")
    assert isinstance(gate, dict), "Missing 'flight-param-safety-gate' hook group"
    assert gate.get("enabled") is True, "flight-param-safety-gate must be enabled"
    pre_tool = gate.get("PreToolUse")
    assert isinstance(pre_tool, list) and len(pre_tool) == 1, "Expected 1 PreToolUse entry"
    entry = pre_tool[0]
    assert entry.get("matcher") == "edit_file|write_file", f"Unexpected matcher: {entry.get('matcher')!r}"
    handlers = entry.get("hooks")
    assert isinstance(handlers, list) and len(handlers) == 1, "Expected 1 hook handler"
    handler = handlers[0]
    assert handler.get("type") == "command"
    assert isinstance(handler.get("timeout"), int) and handler["timeout"] > 0
    cmd = handler.get("command", "")
    assert "./scripts/safety_hook.py" in cmd, f"Unexpected hook command: {cmd!r}"

    hook_script = ROOT / "scripts" / "safety_hook.py"
    assert hook_script.is_file(), "Missing scripts/safety_hook.py"
    assert hook_script.stat().st_mode & stat.S_IXUSR, "scripts/safety_hook.py must be executable (0755)"

    def invoke_hook(raw_stdin: str) -> dict[str, Any]:
        proc = run_cmd([sys.executable, "-B", str(hook_script)], stdin_text=raw_stdin)
        assert proc.returncode == 0, f"safety_hook must always exit 0, got {proc.returncode}: {proc.stderr}"
        out = proc.stdout.strip()
        assert out.startswith("{") and out.endswith("}"), f"stdout must be a single JSON object, got: {proc.stdout!r}"

        def _reject_const(tok: str) -> Any:
            raise AssertionError(f"Non-finite JSON constant in hook stdout: {tok}")

        data = json.loads(out, parse_constant=_reject_const)
        assert isinstance(data, dict), f"Hook stdout JSON must be object, got {type(data)}"
        assert data.get("decision") in ("allow", "deny", "ask", "force_ask"), data
        return data

    def call_payload(name: str, args: dict[str, Any]) -> str:
        return json.dumps({"toolCall": {"id": "test_1", "name": name, "args": args}})

    # Allowed vs force_ask functional cases
    cases: list[tuple[str, str, str]] = [
        # ArduPilot / plain text
        ("write_arming_0", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "ARMING_CHECK 0\n"}), "force_ask"),
        ("write_arming_0_props_off", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "# PROPS-OFF: bench test\nARMING_CHECK=0\n"}), "allow"),
        ("write_comment_only", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "# ARMING_CHECK 0\nMOT_SPIN_ARM 0.10\n"}), "allow"),
        ("write_non_param", call_payload("write_file", {"Path": "/tmp/README.md", "Content": "ARMING_CHECK 0\n"}), "allow"),
        # QGC 5-column TSV and space-separated
        ("qgc_tsv_cbrk", call_payload("write_file", {"Path": "/tmp/px4.params", "Content": "1\t1\tCBRK_SUPPLY_CHK\t894281\t6\n"}), "force_ask"),
        ("qgc_space_arming", call_payload("write_file", {"Path": "/tmp/px4.params", "Content": "1 1 ARMING_CHECK 0 6\n"}), "force_ask"),
        ("qgc_cbrk_safe_0", call_payload("write_file", {"Path": "/tmp/px4.params", "Content": "CBRK_SUPPLY_CHK 0\n"}), "allow"),
        # PX4 shell param set / param set-default with optional flags
        ("px4_param_set_flag", call_payload("write_file", {"Path": "/tmp/airframe.px4params", "Content": "param set -f ARMING_CHECK 0\n"}), "force_ask"),
        ("px4_param_set_default", call_payload("write_file", {"Path": "/tmp/airframe.px4params", "Content": "param set-default CBRK_SUPPLY_CHK 894281\n"}), "force_ask"),
        # edit_file single Replacement & deletion ("")
        ("edit_single_cbrk", call_payload("edit_file", {"Path": "/tmp/vtol.px4params", "Target": "a", "Replacement": "CBRK_IO_SAFETY 22027\n"}), "force_ask"),
        ("edit_delete_empty", call_payload("edit_file", {"Path": "/tmp/copter.parm", "Target": "ARMING_CHECK 0", "Replacement": ""}), "allow"),
        ("write_empty_content", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": ""}), "allow"),
        # edit_file batch Edits[] & per-snippet PROPS-OFF isolation
        ("edit_batch_hidden", call_payload("edit_file", {"Path": "/tmp/copter.parm", "Edits": [{"Target": "a", "Replacement": "MOT_SPIN_ARM 0.1"}, {"Target": "b", "Replacement": "ARMING_CHECK,0"}]}), "force_ask"),
        ("edit_batch_cross_waiver", call_payload("edit_file", {"Path": "/tmp/copter.parm", "Edits": [{"Target": "a", "Replacement": "# PROPS-OFF"}, {"Target": "b", "Replacement": "ARMING_CHECK 0"}]}), "force_ask"),
        # Prose matching must NOT bypass
        ("prose_props_off_bypass", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "# nota: PROPS-OFF não aplicável\nARMING_CHECK 0\n"}), "force_ask"),
        # Suspicious / non-finite / negative / lowercase
        ("arming_nan", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "ARMING_CHECK nan\n"}), "force_ask"),
        ("arming_inf", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "ARMING_CHECK inf\n"}), "force_ask"),
        ("cbrk_neg", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "CBRK_SUPPLY_CHK -1\n"}), "force_ask"),
        ("arming_lower", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": "arming_check 0\n"}), "force_ask"),
        # Fail-closed invalid inputs
        ("empty_stdin", "", "deny"),
        ("bad_json", "{bad json", "deny"),
        ("root_list", "[]", "deny"),
        ("empty_obj", "{}", "deny"),
        ("write_no_path", call_payload("write_file", {"Content": "x"}), "deny"),
        ("write_no_content", call_payload("write_file", {"Path": "/tmp/copter.parm"}), "deny"),
        ("write_bad_content_type", call_payload("write_file", {"Path": "/tmp/copter.parm", "Content": 123}), "deny"),
        ("edit_edits_not_list", call_payload("edit_file", {"Path": "/tmp/copter.parm", "Edits": "bad"}), "deny"),
        ("edit_edits_item_not_dict", call_payload("edit_file", {"Path": "/tmp/copter.parm", "Edits": ["bad"]}), "deny"),
        ("edit_edits_rep_not_str", call_payload("edit_file", {"Path": "/tmp/copter.parm", "Edits": [{"Target": "a", "Replacement": 123}]}), "deny"),
        ("edit_missing_rep_and_edits", call_payload("edit_file", {"Path": "/tmp/copter.parm", "Target": "a"}), "deny"),
    ]

    for label, raw, expected in cases:
        res = invoke_hook(raw)
        assert res["decision"] == expected, f"Hook case '{label}': expected {expected!r}, got {res!r}"
        if expected in ("deny", "force_ask"):
            assert isinstance(res.get("reason"), str) and res["reason"].strip(), (
                f"Hook case '{label}' missing non-empty reason: {res!r}"
            )


def run_calculator_smoke_tests() -> None:
    py = [sys.executable, "-B"]

    # 1. powertrain_calc.py
    pt_script = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")
    ex = run_cmd([*py, pt_script, "--example"])
    assert ex.returncode == 0, ex.stderr
    pt = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=ex.stdout)
    assert pt.returncode == 0, pt.stderr
    pt_res = json.loads(pt.stdout)
    assert pt_res["verdict"] in ("PASS", "CAUTION"), pt_res
    assert pt_res["propulsion"]["twr"] > 2.0
    assert pt_res["propulsion"]["disk_loading_g_dm2"] > 0.0
    assert pt_res["electrical"]["wire_v_drop_pct"] >= 0.0
    assert pt_res["endurance"]["hover_time_min"] > 10.0

    pt_cfg = json.loads(ex.stdout)
    pt_cfg["rotors"] = 6
    pt_cfg["environment"] = {"altitude_m": 2000.0, "temp_c": 30.0}
    pt_cfg["battery"]["pack_ir_ohm"] = 0.03
    pt_cfg["wiring"] = {"main_lead_length_m": 0.35}
    pt_hi = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_cfg))
    assert pt_hi.returncode == 0, pt_hi.stderr
    pt_hi_res = json.loads(pt_hi.stdout)
    assert pt_hi_res["environment"]["rho_kg_m3"] < 1.1
    assert pt_hi_res["propulsion"]["motor_out_twr"] > 1.0
    assert pt_hi_res["electrical"]["v_peak_sag_v"] < pt_hi_res["electrical"]["v_hover_sag_v"]
    assert pt_hi_res["electrical"]["hover_power_w"] > pt_res["electrical"]["hover_power_w"]

    # Coaxial disk loading uses half the rotor count (4 swept disks for X8)
    pt_8_std = json.loads(ex.stdout)
    pt_8_std["rotors"] = 8
    pt_8_std["coaxial"] = False
    pt_8_coax = json.loads(ex.stdout)
    pt_8_coax["rotors"] = 8
    pt_8_coax["coaxial"] = True
    dl_std = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_8_std)).stdout)["propulsion"]["disk_loading_g_dm2"]
    dl_coax = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_8_coax)).stdout)["propulsion"]["disk_loading_g_dm2"]
    assert abs(dl_coax / dl_std - 2.0) < 0.05, (dl_std, dl_coax)

    # Human-readable text report exposes environment, disk loading, sag, and wire drop
    pt_txt = run_cmd([*py, pt_script, "--config", "-"], stdin_text=json.dumps(pt_cfg))
    assert pt_txt.returncode == 0
    for marker in ("Alt =", "Disk Load =", "Motor-Out TWR =", "Sag =", "Wire Drop ="):
        assert marker in pt_txt.stdout, f"Missing '{marker}' in powertrain text report:\n{pt_txt.stdout}"

    # Estimated hover power altitude scaling matches 1/sqrt(rho/rho0)
    est0 = json.loads(ex.stdout)
    del est0["motor"]["hover_power_w"]
    est0["environment"] = {"altitude_m": 0.0, "temp_c": 15.0}
    est_hi = json.loads(json.dumps(est0))
    est_hi["environment"] = {"altitude_m": 2500.0, "temp_c": 15.0}
    r0 = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(est0)).stdout)
    rhi = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(est_hi)).stdout)
    expected_ratio = 1.0 / ((rhi["environment"]["rho_kg_m3"] / r0["environment"]["rho_kg_m3"]) ** 0.5)
    actual_ratio = rhi["electrical"]["hover_power_w"] / r0["electrical"]["hover_power_w"]
    assert abs(actual_ratio - expected_ratio) / expected_ratio < 0.02, (actual_ratio, expected_ratio)

    # Huge pack_ir must trigger REDESIGN and never produce negative sagged voltage
    pt_ir = json.loads(ex.stdout)
    pt_ir["battery"]["pack_ir_ohm"] = 1.0
    ir_res = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_ir)).stdout)
    assert ir_res["verdict"] == "REDESIGN" and ir_res["electrical"]["v_peak_sag_v"] >= 0.0, ir_res

    # Invalid powertrain inputs must exit 2 cleanly with no traceback
    for bad_mod in (
        lambda c: c["battery"].update({"cells_s": 0}),
        lambda c: c["motor"].update({"max_current_a": 0}),
        lambda c: c.update({"dry_mass_no_battery_g": -100}),
        lambda c: c.update({"mission_factor": -0.5}),
    ):
        bc = json.loads(ex.stdout)
        bad_mod(bc)
        bp = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bp.returncode, bp.stderr)

    pt_mrpm = json.loads(ex.stdout)
    pt_mrpm["propeller"]["max_rpm"] = -100
    bp_mrpm = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_mrpm))
    assert bp_mrpm.returncode == 2 and "Error:" in bp_mrpm.stderr and "Traceback" not in bp_mrpm.stderr
    bp_miss = run_cmd([*py, pt_script, "--config", "/nonexistent/pt.json"])
    assert bp_miss.returncode == 2 and "Error:" in bp_miss.stderr and "Traceback" not in bp_miss.stderr
    for bad_mod in (
        lambda c: c["esc"].update({"continuous_a": 50, "burst_a": 40}),
        lambda c: c["battery"].update({"c_rating_cont": 50, "c_rating_burst": 30}),
    ):
        bc = json.loads(ex.stdout)
        bad_mod(bc)
        bp = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr
    bc_nan = json.loads(ex.stdout)
    bc_nan["dry_mass_no_battery_g"] = float("nan")
    bp_nan = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc_nan, allow_nan=True))
    assert bp_nan.returncode == 2 and "Error:" in bp_nan.stderr and "Traceback" not in bp_nan.stderr
    bp_list = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text="[1,2,3]")
    assert bp_list.returncode == 2 and "Error:" in bp_list.stderr and "Traceback" not in bp_list.stderr

    # 2. arm_cg_calc.py
    arm_script = str(ROOT / "skills/structural-airframe-analysis/scripts/arm_cg_calc.py")
    cg_ex = run_cmd([*py, arm_script, "cg", "--example"])
    assert cg_ex.returncode == 0, cg_ex.stderr
    cg = run_cmd([*py, arm_script, "cg", "--config", "-", "--wheelbase-mm", "300", "--json"], stdin_text=cg_ex.stdout)
    assert cg.returncode == 0, cg.stderr
    cg_res = json.loads(cg.stdout)
    assert cg_res["total_mass_g"] == 1285.0
    assert cg_res["inertia_kg_m2"]["Izz"] > 0.005, cg_res["inertia_kg_m2"]

    arm = run_cmd([
        *py, arm_script, "arm",
        "--length-mm", "160",
        "--thrust-max-g", "1650",
        "--section", "tube",
        "--od-mm", "16",
        "--id-mm", "14",
        "--hover-rpm", "6000",
        "--max-rpm", "18000",
        "--motor-torque-nm", "0.42",
        "--json",
    ])
    assert arm.returncode == 0, arm.stderr
    arm_res = json.loads(arm.stdout)
    assert arm_res["safety_factor"] > 2.0
    assert arm_res["static_1x_deflection_mm"] < arm_res["tip_deflection_mm"]
    assert arm_res["safety_factor_vm"] > 0.0 and arm_res["torsional_shear_mpa"] > 0.0
    assert arm_res["natural_freq_hz"] > 50.0
    assert any("operating band" in w for w in arm_res["warnings"]), arm_res["warnings"]

    # Thin-wall tube buckling warning (D/t > 30)
    arm_thin = run_cmd([
        *py, arm_script, "arm",
        "--length-mm", "160",
        "--thrust-max-g", "1650",
        "--section", "tube",
        "--od-mm", "20",
        "--id-mm", "19.4",
        "--json",
    ])
    assert arm_thin.returncode == 0, arm_thin.stderr
    thin_res = json.loads(arm_thin.stdout)
    assert thin_res["d_over_t"] > 30.0
    assert any("D/t" in w for w in thin_res["warnings"]), thin_res["warnings"]
    thin_txt = run_cmd([*py, arm_script, "arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "20", "--id-mm", "19.4"])
    assert thin_txt.returncode == 0 and "Tube Wall" in thin_txt.stdout and "D/t=" in thin_txt.stdout
    arm_miss = run_cmd([*py, arm_script, "cg", "--config", "/nonexistent/cg.json"])
    assert arm_miss.returncode == 2 and "Error:" in arm_miss.stderr and "Traceback" not in arm_miss.stderr

    # Invalid arm & CG inputs must exit 2 cleanly with no traceback
    for bad_args, bad_in in [
        (["arm", "--length-mm", "-10", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "16"], None),
        (["arm", "--length-mm", "nan", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "16"], None),
        (["arm", "--length-mm", "1e200", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "16"], None),
        (["arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "16", "--hover-rpm", "18000", "--max-rpm", "6000"], None),
        (["arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "16", "--blades", "0"], None),
        (["arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "16", "--tip-mass-g", "-50"], None),
        (["cg", "--config", "-"], json.dumps([{"name": "bad", "mass_g": -50, "x_mm": 0, "y_mm": 0, "z_mm": 0}])),
        (["cg", "--config", "-"], json.dumps([{"name": "bad", "mass_g": 100, "x_mm": 0, "y_mm": 0, "z_mm": 0, "dims_mm": [10, 20]}])),
        (["cg", "--config", "-"], "{}"),
        (["cg", "--config", "-"], '["bad"]'),
    ]:
        bp = run_cmd([*py, arm_script, *bad_args], stdin_text=bad_in)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    # 3. pcb_trace_calc.py
    pcb_script = str(ROOT / "skills/pcb-hardware-review/scripts/pcb_trace_calc.py")
    tr = run_cmd([*py, pcb_script, "trace", "--current-a", "30", "--copper-oz", "2", "--v-max", "25.2", "--json"])
    assert tr.returncode == 0, tr.stderr
    tr_res = json.loads(tr.stdout)
    assert tr_res["min_width_mm"] > 1.0 and tr_res["voltage_drop_mv"] > 0.0
    assert tr_res["ipc2152_plane_width_mm"] < tr_res["min_width_mm"]
    assert tr_res["min_stitching_vias"] >= 20
    assert tr_res["clearance_uncoated_mm"] > 0.0

    tr_int = run_cmd([*py, pcb_script, "trace", "--current-a", "20", "--layer", "internal", "--v-max", "50.4", "--json"])
    assert tr_int.returncode == 0, tr_int.stderr
    assert json.loads(tr_int.stdout)["clearance_internal_mm"] == 0.1
    tr_txt = run_cmd([*py, pcb_script, "trace", "--current-a", "20", "--layer", "internal", "--v-max", "50.4"])
    assert tr_txt.returncode == 0 and "=== PCB Trace Check" in tr_txt.stdout and "Clearance (B1)" in tr_txt.stdout

    i2c = run_cmd([
        *py, pcb_script, "i2c",
        "--vdd", "3.3",
        "--bus-cap-pf", "100",
        "--mode", "fast",
        "--existing-pullups-ohm", "4700,4700",
        "--json",
    ])
    assert i2c.returncode == 0, i2c.stderr
    i2c_res = json.loads(i2c.stdout)
    assert i2c_res["rp_min_ohm"] < i2c_res["rp_max_ohm"]
    assert i2c_res["recommended_e24_ohm"] is not None
    assert abs(i2c_res["existing_parallel_ohm"] - 2350.0) < 1.0
    assert i2c_res["existing_in_window"] is True

    div = run_cmd([*py, pcb_script, "divider", "--cells-s", "6", "--r-top-ohm", "100000", "--r-bot-ohm", "10000", "--json"])
    assert div.returncode == 0, div.stderr
    div_res = json.loads(div.stdout)
    assert div_res["v_adc_max_v"] < 3.3
    assert div_res["scale_v_per_v"] == 11.0
    assert div_res["ardupilot_batt_volt_mult"] == 11.0
    assert div_res["px4_bat1_v_div"] == 11.0
    assert div_res["r_top_power_mw"] > 0.0

    sh = run_cmd([*py, pcb_script, "shunt", "--current-max-a", "80", "--shunt-mohm", "1.0", "--amp-gain", "20", "--json"])
    assert sh.returncode == 0, sh.stderr
    sh_res = json.loads(sh.stdout)
    assert sh_res["v_adc_max_v"] == 1.6 and sh_res["ardupilot_batt_amp_pervlt"] == 50.0
    sh_hot = json.loads(run_cmd([*py, pcb_script, "shunt", "--current-max-a", "120", "--shunt-mohm", "2.0", "--amp-gain", "10", "--json"]).stdout)
    assert any("3 W" in w for w in sh_hot["warnings"]), sh_hot
    tr_hot = json.loads(run_cmd([*py, pcb_script, "trace", "--current-a", "30", "--temp-rise-c", "120", "--json"]).stdout)
    assert any("FR-4 Tg" in w for w in tr_hot["warnings"]), tr_hot

    # I2C no-window text formatting & clean divider validation errors
    i2c_none = run_cmd([*py, pcb_script, "i2c", "--vdd", "3.3", "--bus-cap-pf", "1000", "--mode", "fast"])
    assert i2c_none.returncode == 0 and "no valid E24" in i2c_none.stdout and "None ohm" not in i2c_none.stdout
    for bad_pcb in [
        ["divider", "--r-top-ohm", "10000", "--r-bot-ohm", "1000", "--v-max", "-5"],
        ["divider", "--r-top-ohm", "10000", "--r-bot-ohm", "1000", "--cells-s", "6", "--v-max", "12.6"],
        ["i2c", "--existing-pullups-ohm", " , "],
        ["i2c", "--existing-pullups-ohm", "nan,4700"],
        ["i2c", "--existing-pullups-ohm", "inf,4700"],
        ["i2c", "--iol-ma", "0"],
        ["i2c", "--vol-max", "-1"],
        ["trace", "--current-a", "inf"],
    ]:
        bp = run_cmd([*py, pcb_script, *bad_pcb])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_pcb, bp.returncode, bp.stderr)

    # 4. frame_transform.py
    ft_script = str(ROOT / "skills/flight-software-sitl/scripts/frame_transform.py")
    vec = run_cmd([*py, ft_script, "vec", "--from", "ned", "--to", "enu", "--x", "10", "--y", "2", "--z", "-5", "--json"])
    assert vec.returncode == 0, vec.stderr
    assert json.loads(vec.stdout)["output"] == [2.0, 10.0, 5.0]

    q_in = [0.92388, 0.0, 0.0, 0.382683]
    q1 = run_cmd([*py, ft_script, "quat", "--from", "ned_frd", "--to", "enu_flu", "--q", *(str(v) for v in q_in), "--json"])
    assert q1.returncode == 0, q1.stderr
    q_mid = json.loads(q1.stdout)["quaternion"]
    q2 = run_cmd([*py, ft_script, "quat", "--from", "enu_flu", "--to", "ned_frd", "--q", *(str(v) for v in q_mid), "--json"])
    assert q2.returncode == 0, q2.stderr
    q_back = json.loads(q2.stdout)["quaternion"]
    for a, b in zip(q_in, q_back):
        assert abs(a - b) < 1e-4, f"Quaternion round-trip mismatch: {q_in} -> {q_back}"

    e1 = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--roll-deg", "12.5", "--pitch-deg", "-8.0", "--yaw-deg", "45.0", "--json"])
    assert e1.returncode == 0, e1.stderr
    qe = json.loads(e1.stdout)["quaternion"]
    e2 = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--q", *(str(v) for v in qe), "--json"])
    assert e2.returncode == 0, e2.stderr
    rpy_back = json.loads(e2.stdout)["euler_deg_zyx"]
    assert abs(rpy_back["roll"] - 12.5) < 0.05 and abs(rpy_back["pitch"] + 8.0) < 0.05 and abs(rpy_back["yaw"] - 45.0) < 0.05

    br = run_cmd([*py, ft_script, "board-rot", "--id", "4", "--json"])
    assert br.returncode == 0, br.stderr
    assert json.loads(br.stdout)["name"] == "ROTATION_YAW_180"
    assert json.loads(run_cmd([*py, ft_script, "board-rot", "--name", "YAW_45", "--json"]).stdout)["id"] == 1
    assert json.loads(run_cmd([*py, ft_script, "board-rot", "--name", "ROLL_180_YAW_180", "--json"]).stdout)["id"] == 12
    assert json.loads(run_cmd([*py, ft_script, "board-rot", "--id", "16", "--json"]).stdout)["name"] == "ROTATION_ROLL_90"
    for bad_ft in [
        ["euler", "--roll-deg", "10", "--pitch-deg", "0", "--yaw-deg", "0", "--q", "1", "0", "0", "0"],
        ["board-rot", "--id", "0", "--name", "YAW_90"],
        ["notch", "--rpm", "12000", "--hover-rpm", "-100"],
        ["notch", "--rpm", "10000", "--hover-rpm", "15000"],
        ["lla", "--lat0", "95", "--lon0", "0", "--alt0", "0", "--frame", "ned", "--to-local", "--lat", "95", "--lon", "0", "--alt", "0"],
        ["quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "0", "0", "0", "0"],
        ["quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "nan", "0", "0", "0"],
        ["vec", "--from", "ned", "--to", "enu", "--x", "nan", "--y", "0", "--z", "0"],
    ]:
        bp = run_cmd([*py, ft_script, *bad_ft])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_ft, bp.returncode, bp.stderr)
    # Antimeridian wrap check (+179.999 -> -179.999 = ~+222.6 m East)
    am1 = json.loads(run_cmd([
        *py, ft_script, "lla",
        "--lat0", "0", "--lon0", "179.999", "--alt0", "0",
        "--frame", "ned", "--to-local",
        "--lat", "0", "--lon", "-179.999", "--alt", "0", "--json",
    ]).stdout)
    assert 220.0 < am1["local_m"][1] < 226.0, am1
    am2 = json.loads(run_cmd([
        *py, ft_script, "lla",
        "--lat0", "0", "--lon0", "179.999", "--alt0", "0",
        "--frame", "ned", "--to-lla",
        "--x", str(am1["local_m"][0]), "--y", str(am1["local_m"][1]), "--z", str(am1["local_m"][2]), "--json",
    ]).stdout)
    assert abs(am2["lla"][1] - (-179.999)) < 1e-6, am2
    br_txt = run_cmd([*py, ft_script, "board-rot", "--id", "10"])
    assert br_txt.returncode == 0 and "=== Board Rotation [10]" in br_txt.stdout

    lla1 = run_cmd([
        *py, ft_script, "lla",
        "--lat0", "-23.55052", "--lon0", "-46.63331", "--alt0", "760.0",
        "--frame", "ned", "--to-local",
        "--lat", "-23.54962", "--lon", "-46.63233", "--alt", "785.0",
        "--json",
    ])
    assert lla1.returncode == 0, lla1.stderr
    loc = json.loads(lla1.stdout)["local_m"]
    lla2 = run_cmd([
        *py, ft_script, "lla",
        "--lat0", "-23.55052", "--lon0", "-46.63331", "--alt0", "760.0",
        "--frame", "ned", "--to-lla",
        "--x", str(loc[0]), "--y", str(loc[1]), "--z", str(loc[2]),
        "--json",
    ])
    assert lla2.returncode == 0, lla2.stderr
    lla_back = json.loads(lla2.stdout)["lla"]
    assert abs(lla_back[0] - (-23.54962)) < 1e-6 and abs(lla_back[1] - (-46.63233)) < 1e-6 and abs(lla_back[2] - 785.0) < 1e-3

    notch = run_cmd([*py, ft_script, "notch", "--rpm", "12000", "--hover-rpm", "6000", "--blades", "2", "--poles", "14", "--json"])
    assert notch.returncode == 0, notch.stderr
    n_res = json.loads(notch.stdout)
    assert n_res["motor_1x_hz"] == 200.0
    assert n_res["blade_pass_1x_hz"] == 400.0
    assert n_res["electrical_freq_hz"] == 1400.0
    assert n_res["ardupilot_params"]["INS_HNTCH_FREQ"] == 100.0
    assert n_res["px4_params"]["IMU_GYRO_NF0_FRQ"] == 100.0

    # 5. uav_physics_sim.py
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")

    # 5a. Symmetric quad hover trim
    qt = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--json"])
    assert qt.returncode == 0, qt.stderr
    qt_res = json.loads(qt.stdout)
    assert qt_res["feasible"] is True and qt_res["verdict"] == "PASS"
    assert abs(qt_res["summary"]["net_yaw_torque_nm"]) < 1e-4

    # 5b. Off-center front payload shifts load to front motors (M1_FR, M3_FL > M2_RL, M4_RR)
    qf = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--payload-g", "400", "--payload-x-mm", "90", "--json"])
    assert qf.returncode == 0, qf.stderr
    qf_res = json.loads(qf.stdout)
    assert qf_res["feasible"] is True
    by_id = {r["id"]: r for r in qf_res["rotors"]}
    assert by_id["M1_FR"]["thrust_g"] > by_id["M2_RL"]["thrust_g"]
    assert by_id["M1_FR"]["torque_nm"] > by_id["M2_RL"]["torque_nm"]

    # 5c. Tight rotor spacing increases wake interference factor kappa_wake
    q_ex = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    for r in q_ex["rotors"]:
        r["x_mm"] *= 0.85
        r["y_mm"] *= 0.85
    qt_tight = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(q_ex))
    assert qt_tight.returncode == 0, qt_tight.stderr
    qt_tight_res = json.loads(qt_tight.stdout)
    assert qt_tight_res["wake_interference"]["mean_kappa"] > qt_res["wake_interference"]["mean_kappa"]

    # 5d. Coaxial X8 wake interference: lower rotors incur higher kappa_wake than upper rotors
    coax = run_cmd([*py, sim_script, "trim", "--preset", "coax", "--json"])
    assert coax.returncode == 0, coax.stderr
    coax_res = json.loads(coax.stdout)
    assert coax_res["wake_interference"]["coaxial_pairs"] > 0
    coax_by_id = {r["id"]: r for r in coax_res["rotors"]}
    assert coax_by_id["L_FR"]["kappa_wake"] > coax_by_id["U_FR"]["kappa_wake"]

    # 5e. Motor-out redundancy: hex & coax balance yaw torque, quad cleanly reports infeasible
    hx_fail = run_cmd([*py, sim_script, "trim", "--preset", "hex", "--fail-rotor", "M1", "--json"])
    assert hx_fail.returncode == 0, hx_fail.stderr
    assert json.loads(hx_fail.stdout)["feasible"] is True
    coax_fail = run_cmd([*py, sim_script, "trim", "--preset", "coax", "--fail-rotor", "U_FR", "--json"])
    assert coax_fail.returncode == 0, coax_fail.stderr
    coax_fail_res = json.loads(coax_fail.stdout)
    assert coax_fail_res["feasible"] is True
    assert abs(coax_fail_res["summary"]["net_yaw_torque_nm"]) < 1e-3, coax_fail_res["summary"]
    q_fail = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--fail-rotor", "M1_FR", "--json"])
    assert q_fail.returncode == 0, q_fail.stderr
    assert json.loads(q_fail.stdout)["feasible"] is False

    # 5e2. Enforce motor current & battery C-rating limits
    q_lim = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    q_lim["motor"]["max_current_a"] = 5.0
    q_lim["battery"]["c_rating_cont"] = 1.0
    ql_proc = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(q_lim))
    assert ql_proc.returncode == 0, ql_proc.stderr
    ql_res = json.loads(ql_proc.stdout)
    assert ql_res["verdict"] == "REDESIGN", ql_res
    assert len(ql_res["warnings"]) >= 2

    # 5f. Payload sweep & speed sweep (incl. headwind groundspeed vs airspeed & skewed wake)
    ps = run_cmd([*py, sim_script, "payload-sweep", "--preset", "quad", "--max-payload-g", "1000", "--steps", "5", "--json"])
    assert ps.returncode == 0, ps.stderr
    ps_res = json.loads(ps.stdout)
    assert ps_res["max_safe_payload_g"] > 0.0
    assert ps_res["rows"][-1]["auw_g"] > ps_res["rows"][0]["auw_g"]

    ss = run_cmd([*py, sim_script, "speed-sweep", "--preset", "quad", "--max-speed-ms", "18", "--step-ms", "6", "--json"])
    assert ss.returncode == 0, ss.stderr
    ss_res = json.loads(ss.stdout)
    assert ss_res["max_range_km"] > 0.0
    assert ss_res["rows"][-1]["drag_n"] > ss_res["rows"][0]["drag_n"]
    assert ss_res["rows"][-1]["tilt_deg"] > ss_res["rows"][0]["tilt_deg"]

    ss_hw = run_cmd([*py, sim_script, "speed-sweep", "--preset", "quad", "--max-speed-ms", "16", "--step-ms", "4", "--headwind-ms", "5", "--json"])
    assert ss_hw.returncode == 0, ss_hw.stderr
    hw_rows = json.loads(ss_hw.stdout)["rows"]
    assert hw_rows[0]["groundspeed_ms"] == 0.0 and hw_rows[0]["air_rel_ms"] == 5.0 and hw_rows[0]["range_km"] == 0.0
    assert max(r["max_kappa_wake"] for r in hw_rows) > hw_rows[0]["max_kappa_wake"], hw_rows

    # 5g. 6-DOF gust simulation stability & instantaneous peak torque/current > hover
    sim6 = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "5.0", "--gust-ms", "15.0", "--json"])
    assert sim6.returncode == 0, sim6.stderr
    sim6_res = json.loads(sim6.stdout)
    assert sim6_res["stable"] is True
    assert sim6_res["max_alt_error_m"] < 1.0
    assert sim6_res["peak_motor_torque_nm"] > qt_res["summary"]["peak_motor_torque_nm"], sim6_res
    assert sim6_res["peak_motor_current_a"] > qt_res["summary"]["peak_motor_current_a"], sim6_res

    # 5h. 6-DOF payload-drop stability (standard + heavy off-center drop)
    sim_drop = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "8.0", "--gust-ms", "0.0", "--payload-drop-s", "2.0", "--json"])
    assert sim_drop.returncode == 0, sim_drop.stderr
    drop_res = json.loads(sim_drop.stdout)
    assert drop_res["stable"] is True, drop_res
    assert drop_res["max_tilt_deg"] < 25.0, drop_res
    assert drop_res["max_alt_error_m"] < 0.5, drop_res

    sim_heavy_drop = run_cmd([
        *py, sim_script, "sim",
        "--preset", "quad", "--payload-g", "500", "--payload-x-mm", "80",
        "--duration-s", "8.0", "--gust-ms", "0.0", "--payload-drop-s", "2.0", "--json",
    ])
    assert sim_heavy_drop.returncode == 0, sim_heavy_drop.stderr
    hd_res = json.loads(sim_heavy_drop.stdout)
    assert hd_res["stable"] is True, hd_res
    assert hd_res["max_tilt_deg"] < 35.0, hd_res

    # 5i. Unified groundspeed/airspeed semantics, exact diagonal tilt, critical sag & clean errors
    tr_gw = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--groundspeed-ms", "10", "--wind-ms", "5", "--json"])
    assert tr_gw.returncode == 0, tr_gw.stderr
    gw_aero = json.loads(tr_gw.stdout)["aero"]
    assert gw_aero["groundspeed_ms"] == 10.0 and gw_aero["airspeed_ms"] == 15.0 and gw_aero["air_rel_ms"] == 15.0

    d45 = json.loads(run_cmd([*py, sim_script, "trim", "--preset", "quad", "--wind-ms", "15", "--wind-dir-deg", "45", "--json"]).stdout)
    true_tilt = math.degrees(math.atan2(d45["aero"]["drag_n"], d45["mass"]["auw_kg"] * 9.80665))
    assert abs(d45["aero"]["tilt_deg"] - true_tilt) < 0.15, (d45["aero"]["tilt_deg"], true_tilt)

    q_sag = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    q_sag["battery"]["pack_ir_ohm"] = 0.5
    sag_res = json.loads(run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(q_sag)).stdout)
    assert sag_res["verdict"] == "REDESIGN", sag_res

    for bad_sim_args in [
        ["speed-sweep", "--preset", "quad", "--step-ms", "0"],
        ["payload-sweep", "--preset", "quad", "--steps", "0"],
        ["sim", "--preset", "quad", "--dt", "0"],
        ["sim", "--preset", "quad", "--duration-s", "-1"],
        ["sim", "--preset", "quad", "--duration-s", "0.001", "--dt", "0.005"],
        ["sim", "--preset", "quad", "--gust-duration-s", "-2"],
        ["sim", "--preset", "quad", "--payload-drop-s", "-1"],
        ["trim", "--preset", "quad", "--payload-g", "-50"],
        ["trim", "--preset", "quad", "--wind-ms", "-5"],
        ["trim", "--preset", "quad", "--wind-ms", "nan"],
        ["trim", "--preset", "quad", "--wind-ms", "inf"],
        ["trim", "--config", "/nonexistent/uav.json"],
    ]:
        bp = run_cmd([*py, sim_script, *bad_sim_args])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_sim_args, bp.returncode, bp.stderr)

    # Fuzz invalid config fields inside uav_physics_sim.py
    q_tpl = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    for mod in (
        lambda c: c["propeller"].update({"diameter_in": 0}),
        lambda c: c["propeller"].update({"max_rpm": 0}),
        lambda c: c["motor"].update({"kv": 0}),
        lambda c: c["esc"].update({"efficiency": 0}),
        lambda c: c["battery"].update({"cells_s": 0}),
        lambda c: c["battery"].update({"dod": 0}),
        lambda c: c["battery"].update({"pack_ir_ohm": -0.1}),
        lambda c: c.update({"rotors": []}),
        lambda c: c["rotors"][1].update({"id": c["rotors"][0]["id"]}),
        lambda c: c["rotors"][0].update({"spin": 0}),
    ):
        bc = json.loads(json.dumps(q_tpl))
        mod(bc)
        bp = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bp.returncode, bp.stderr)

    # All rotors disabled must cleanly return INFEASIBLE (rc=0, feasible=False)
    bc_off = json.loads(json.dumps(q_tpl))
    for r in bc_off["rotors"]:
        r["enabled"] = False
    off_proc = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(bc_off))
    assert off_proc.returncode == 0 and json.loads(off_proc.stdout)["feasible"] is False
    for raw_bad in ("[1,2,3]", "null"):
        bp = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=raw_bad)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (raw_bad, bp.returncode, bp.stderr)


def main() -> int:
    parser = argparse.ArgumentParser(description="Automated verification suite for drone-engineering plugin.")
    parser.add_argument("--skip-cli", action="store_true", help="Skip agy CLI strict validator (for CI runners without agy).")
    args = parser.parse_args()

    checks = []
    if not args.skip_cli:
        checks.append(("CLI strict validator", check_cli_validator))
    checks.extend([
        ("Manifest & license", check_manifest_and_files),
        ("Agents, skills, rules & links", check_components_and_links),
        ("Python permissions & syntax", check_python_scripts),
        ("Hooks & safety gate", check_hooks_and_safety_gate),
        ("Calculator numerical smoke tests", run_calculator_smoke_tests),
    ])
    for label, fn in checks:
        fn()
        print(f"[PASS] {label}")
    print("\nAll plugin verification checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
