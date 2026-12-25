#!/usr/bin/env python3
"""Automated verification suite for the drone-engineering Antigravity plugin."""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import py_compile
import re
import stat
import struct
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
_NEG_ZERO_STR_RE = re.compile(r"(?<![A-Za-z0-9_.\-])-0\.0+(?![0-9.])")


def _reject_json_constant(tok: str) -> Any:
    raise AssertionError(f"Non-finite JSON constant in output: {tok}")


def _assert_no_neg_zero(obj: Any, path: str = "root") -> None:
    if isinstance(obj, bool) or obj is None or isinstance(obj, int):
        return
    if isinstance(obj, float):
        assert not (obj == 0.0 and math.copysign(1.0, obj) < 0.0), f"Negative zero float at {path}"
        return
    if isinstance(obj, str):
        assert not _NEG_ZERO_STR_RE.search(obj), f"Negative zero formatted string at {path}: {obj!r}"
        return
    if isinstance(obj, dict):
        for k, v in obj.items():
            _assert_no_neg_zero(v, f"{path}.{k}")
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            _assert_no_neg_zero(v, f"{path}[{i}]")


def parse_strict_json(raw: str, label: str = "json") -> Any:
    data = json.loads(raw, parse_constant=_reject_json_constant)
    _assert_no_neg_zero(data, label)
    return data


def _strip_markdown_code(text: str) -> str:
    # Remove fenced code blocks (``` or ~~~) and inline code spans before link extraction.
    no_fenced = re.sub(r"(?ms)^[ \t]*(```|~~~).*?^[ \t]*\1[ \t]*$", "", text)
    return re.sub(r"`[^`\n]*`", "", no_fenced)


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
    assert comps.get("skills") == 8, f"Expected 8 skills, got {comps.get('skills')}"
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

    # Skills & relative links (README, agents, rules, skills, references)
    skill_dirs = sorted(p for p in (ROOT / "skills").iterdir() if p.is_dir())
    assert len(skill_dirs) == 8, f"Expected 8 skill directories, found {len(skill_dirs)}"
    md_to_check: list[Path] = [ROOT / "README.md", *agent_files]
    for sd in skill_dirs:
        skill_md = sd / "SKILL.md"
        assert skill_md.is_file(), f"Missing {skill_md}"
        fm, body = parse_frontmatter(skill_md)
        assert fm.get("name") == sd.name, f"{skill_md}: name {fm.get('name')!r} != {sd.name!r}"
        desc = fm.get("description", "")
        assert 1 <= len(desc) <= 1024, f"{skill_md}: invalid description length {len(desc)}"
        md_to_check.append(skill_md)
        md_to_check.extend(sorted((sd / "references").glob("*.md")))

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
        md_to_check.append(rf)

    md_link_re = re.compile(r"\[[^\]]+\]\(([^)]+)\)")
    for md in md_to_check:
        cleaned = _strip_markdown_code(md.read_text(encoding="utf-8"))
        for raw_target in md_link_re.findall(cleaned):
            target = raw_target.strip()
            if not target or target.startswith(("#", "http://", "https://", "mailto:")):
                continue
            target_no_title = target.split()[0].strip("<>")
            rel_part = target_no_title.split("#", 1)[0].split("?", 1)[0]
            if not rel_part:
                continue
            resolved = (md.parent / rel_part).resolve()
            assert resolved.is_relative_to(ROOT), f"{md}: link escapes repo root '{raw_target}' -> {resolved}"
            assert resolved.exists(), f"{md}: broken relative link '{raw_target}' -> {resolved}"


def check_python_scripts() -> None:
    py_files = sorted([*(ROOT / "scripts").glob("*.py"), *(ROOT / "skills").glob("*/scripts/*.py")])
    assert len(py_files) == 14, (
        f"Expected 14 python files (1 verify + 1 safety_hook + 12 calculators/simulators/exporters/optimizers/analyzers/decoders/auditors), found {len(py_files)}"
    )
    cli_files: list[Path] = []
    non_cli_names: list[str] = []
    with tempfile.TemporaryDirectory() as tmpdir:
        for idx, pf in enumerate(py_files):
            mode = pf.stat().st_mode
            assert mode & stat.S_IXUSR, f"{pf} is not executable (chmod 0755 required)"
            py_compile.compile(str(pf), cfile=os.path.join(tmpdir, f"mod_{idx}.pyc"), doraise=True)
            if "ArgumentParser" in pf.read_text(encoding="utf-8"):
                cli_files.append(pf)
            else:
                non_cli_names.append(pf.name)
    assert len(cli_files) == 12, f"Expected 12 CLI scripts with ArgumentParser, found {len(cli_files)}: {cli_files}"
    assert sorted(non_cli_names) == ["binary_log_decoders.py", "safety_hook.py"], non_cli_names
    for cli in cli_files:
        hp = run_cmd([sys.executable, "-B", str(cli), "--help"])
        assert hp.returncode == 0, f"{cli} --help failed (rc={hp.returncode}): {hp.stderr}"
        assert "usage:" in hp.stdout.lower(), f"{cli} --help missing usage line: {hp.stdout[:200]!r}"
        assert "Traceback" not in hp.stderr, f"{cli} --help emitted Traceback: {hp.stderr}"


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
    assert entry.get("matcher") == "edit_file|write_file|run_command", f"Unexpected matcher: {entry.get('matcher')!r}"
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

    # Pre-v2.0.0 hardening regressions (extensions, trailing space, symlink, quotes, partial edit, run_command)
    with tempfile.TemporaryDirectory() as htd:
        htd_p = Path(htd)
        real_parm = htd_p / "real.parm"
        real_parm.write_text("ARMING_CHECK 1\nMOT_SPIN_ARM 0.10\n", encoding="utf-8")
        sym_txt = htd_p / "notes.txt"
        sym_txt.symlink_to(real_parm)
        bin_parm = htd_p / "corrupt.parm"
        bin_parm.write_bytes(b"\xff\xfe\x00\x80")

        hardening_cases: list[tuple[str, str, str]] = [
            ("ext_dot_param", call_payload("write_file", {"Path": str(htd_p / "mp.param"), "Content": "ARMING_CHECK 0\n"}), "force_ask"),
            ("trailing_space_parm", call_payload("write_file", {"Path": str(htd_p / "sp.parm") + " ", "Content": "ARMING_CHECK 0\n"}), "force_ask"),
            ("symlink_txt_to_parm", call_payload("write_file", {"Path": str(sym_txt), "Content": "ARMING_CHECK 0\n"}), "force_ask"),
            ("quoted_param_name", call_payload("write_file", {"Path": str(htd_p / "q.parm"), "Content": '"ARMING_CHECK" 0\n'}), "force_ask"),
            ("partial_edit_disk_ctx", call_payload("edit_file", {"Path": str(real_parm), "Target": "1", "Replacement": "0"}), "force_ask"),
            ("partial_edit_synth", call_payload("edit_file", {"Path": str(htd_p / "missing.parm"), "Target": "ARMING_CHECK 1", "Replacement": "0"}), "force_ask"),
            ("partial_edit_binary_file", call_payload("edit_file", {"Path": str(bin_parm), "Target": "a", "Replacement": "MOT_SPIN_ARM 0.1"}), "force_ask"),
            ("run_cmd_heredoc_parm", call_payload("run_command", {"CommandLine": "cat <<EOF > flight.parm\nARMING_CHECK 0\nEOF"}), "force_ask"),
            ("run_cmd_sed_inplace", call_payload("run_command", {"CommandLine": "sed -i 's/ARMING_CHECK 1/ARMING_CHECK 0/' flight.parm"}), "force_ask"),
            ("run_cmd_python_write", call_payload("run_command", {"CommandLine": "python3 -c \"open('flight.parm','w').write('ARMING_CHECK 0\\n')\""}), "force_ask"),
            ("run_cmd_chained_write", call_payload("run_command", {"CommandLine": "cat flight.parm && echo 'ARMING_CHECK 0' > flight.parm"}), "force_ask"),
            ("run_cmd_read_only_cat", call_payload("run_command", {"CommandLine": "cat flight.parm"}), "allow"),
            ("run_cmd_read_only_grep", call_payload("run_command", {"CommandLine": "grep ARMING_CHECK flight.parm"}), "allow"),
            ("run_cmd_safe_write", call_payload("run_command", {"CommandLine": "echo 'MOT_THST_HOVER 0.35' >> flight.parm"}), "allow"),
            ("run_cmd_non_param_md", call_payload("run_command", {"CommandLine": "echo 'ARMING_CHECK 0' > README.md"}), "allow"),
            ("run_cmd_bad_type", call_payload("run_command", {"CommandLine": 123}), "deny"),
        ]
        for label, raw, expected in hardening_cases:
            res = invoke_hook(raw)
            assert res["decision"] == expected, f"Hook hardening '{label}': expected {expected!r}, got {res!r}"

        # Wave 1 (P0-01): 13 bypasses, empty-replacement delta, >512 KB, multi-edit composition, benign edits & rule glob
        commented_parm = htd_p / "commented.parm"
        commented_parm.write_text("# ARMING_CHECK 0\nMOT_SPIN_ARM 0.10\n", encoding="utf-8")
        ten_parm = htd_p / "ten.parm"
        ten_parm.write_text("ARMING_CHECK 10\nMOT_SPIN_ARM 0.10\n", encoding="utf-8")
        large_parm = htd_p / "large.parm"
        large_parm.write_text("MOT_SPIN_ARM 0.10\n" * 30000, encoding="utf-8")
        assert large_parm.stat().st_size > 512 * 1024
        split_parm = htd_p / "split.parm"
        split_parm.write_text("FOO 1\n", encoding="utf-8")
        benign_existing_zero = htd_p / "benign_ctx.parm"
        benign_existing_zero.write_text("# PROPS-OFF\nARMING_CHECK 0\nMOT_SPIN_ARM 0.10\n", encoding="utf-8")

        wave1_cases: list[tuple[str, str, str]] = [
            ("w1_uncomment_empty_rep", call_payload("edit_file", {"Path": str(commented_parm), "Target": "#", "Replacement": ""}), "force_ask"),
            ("w1_digit_del_empty_rep", call_payload("edit_file", {"Path": str(ten_parm), "Target": "1", "Replacement": ""}), "force_ask"),
            ("w1_large_file_edit", call_payload("edit_file", {"Path": str(large_parm), "Target": "0.10", "Replacement": "0.11"}), "force_ask"),
            ("w1_benign_edit_untouched_zero", call_payload("edit_file", {"Path": str(benign_existing_zero), "Target": "MOT_SPIN_ARM 0.10", "Replacement": "MOT_SPIN_ARM 0.12"}), "allow"),
            ("w1_write_append", call_payload("write_file", {"Path": str(real_parm), "Append": True, "Content": "0\n"}), "force_ask"),
            ("w1_write_append_bad_type", call_payload("write_file", {"Path": str(real_parm), "Append": "yes", "Content": "x\n"}), "deny"),
            ("w1_write_bom", call_payload("write_file", {"Path": str(htd_p / "bom.parm"), "Content": "\ufeffARMING_CHECK 0\n"}), "force_ask"),
            ("w1_param_set_quoted", call_payload("write_file", {"Path": str(htd_p / "pq.px4params"), "Content": 'param set "ARMING_CHECK" 0\n'}), "force_ask"),
            ("w1_prose_after_props_off", call_payload("write_file", {"Path": str(htd_p / "pao.parm"), "Content": "# PROPS-OFF not applicable (props installed)\nARMING_CHECK 0\n"}), "force_ask"),
            ("w1_arming_neg1", call_payload("write_file", {"Path": str(htd_p / "neg.parm"), "Content": "ARMING_CHECK -1\n"}), "force_ask"),
            ("w1_multi_edit_split_disk", call_payload("edit_file", {"Path": str(split_parm), "Edits": [{"Target": "FOO", "Replacement": "ARMING_CHECK"}, {"Target": "1", "Replacement": "0"}]}), "force_ask"),
            ("w1_multi_edit_split_missing", call_payload("edit_file", {"Path": str(htd_p / "nonexistent.parm"), "Edits": [{"Target": "FOO", "Replacement": "ARMING_CHECK"}, {"Target": "1", "Replacement": "0"}]}), "force_ask"),
            ("w1_echo_unquoted", call_payload("run_command", {"CommandLine": "echo ARMING_CHECK 0 > flight.parm"}), "force_ask"),
            ("w1_echo_unquoted_eq", call_payload("run_command", {"CommandLine": "echo ARMING_CHECK=0 > flight.parm"}), "force_ask"),
            ("w1_printf_split", call_payload("run_command", {"CommandLine": "printf '%s %d\\n' ARMING_CHECK 0 > flight.parm"}), "force_ask"),
            ("w1_sed_Ei", call_payload("run_command", {"CommandLine": "sed -Ei 's/ARMING_CHECK 1/ARMING_CHECK 0/' flight.parm"}), "force_ask"),
            ("w1_sed_ibak", call_payload("run_command", {"CommandLine": "sed -i.bak 's/ARMING_CHECK 1/ARMING_CHECK 0/' flight.parm"}), "force_ask"),
            ("w1_sed_i_empty", call_payload("run_command", {"CommandLine": "sed -i'' 's/ARMING_CHECK 1/ARMING_CHECK 0/' flight.parm"}), "force_ask"),
            ("w1_sed_inplace_long", call_payload("run_command", {"CommandLine": "sed --in-place 's/ARMING_CHECK 1/ARMING_CHECK 0/' flight.parm"}), "force_ask"),
            ("w1_gawk_inplace", call_payload("run_command", {"CommandLine": 'gawk -i inplace \'{sub(/ARMING_CHECK 1/,"ARMING_CHECK 0")}1\' flight.parm'}), "force_ask"),
            ("w1_cp_overwrite", call_payload("run_command", {"CommandLine": "cp /tmp/evil.txt flight.parm"}), "force_ask"),
            ("w1_shell_trailing_prose_deny", call_payload("run_command", {"CommandLine": "echo ARMING_CHECK 0 > flight.parm # PROPS-OFF not applicable"}), "force_ask"),
            ("w1_shell_trailing_strict_allow", call_payload("run_command", {"CommandLine": "echo ARMING_CHECK 0 > flight.parm # PROPS-OFF: bench test"}), "allow"),
            ("w1_shell_readonly_cat", call_payload("run_command", {"CommandLine": "cat flight.parm"}), "allow"),
            ("w1_shell_safe_param", call_payload("run_command", {"CommandLine": "echo 'ARMING_CHECK 1' > flight.parm"}), "allow"),
            ("w1_shell_non_param_md", call_payload("run_command", {"CommandLine": "sed -i 's/a/b/' README.md"}), "allow"),
        ]
        for label, raw, expected in wave1_cases:
            res = invoke_hook(raw)
            assert res["decision"] == expected, f"Hook wave1 '{label}': expected {expected!r}, got {res!r}"

        fw_rule_fm, _ = parse_frontmatter(ROOT / "rules" / "flight-firmware-safety.md")
        assert "**/*.param" in fw_rule_fm["globs"], fw_rule_fm["globs"]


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
        ["quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "inf", "0", "0", "0"],
        ["vec", "--from", "ned", "--to", "enu", "--x", "nan", "--y", "0", "--z", "0"],
    ]:
        bp = run_cmd([*py, ft_script, *bad_ft])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_ft, bp.returncode, bp.stderr)

    # Wave 2 regression (P1-06): overflow/underflow-safe quaternion normalization
    # Also test -inf directly (CLI argparse treats '-inf' as a flag token before reaching handler)
    spec_ft = importlib.util.spec_from_file_location("_w2_ft", ft_script)
    assert spec_ft is not None and spec_ft.loader is not None
    mod_ft = importlib.util.module_from_spec(spec_ft)
    spec_ft.loader.exec_module(mod_ft)
    for bad_q in (
        (0.0, 0.0, 0.0, 0.0),
        (math.inf, 0.0, 0.0, 0.0),
        (-math.inf, 0.0, 0.0, 0.0),
        (math.nan, 0.0, 0.0, 0.0),
    ):
        raised_q = False
        try:
            mod_ft.quat_wxyz_to_rot(*bad_q)
        except ValueError:
            raised_q = True
        assert raised_q, f"quat_wxyz_to_rot failed to reject {bad_q}"
    bp_neg_inf = run_cmd([*py, ft_script, "quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "-inf", "0", "0", "0"])
    assert bp_neg_inf.returncode == 2 and "Traceback" not in bp_neg_inf.stderr, bp_neg_inf.stderr
    q_ref_res = json.loads(q1.stdout)
    for scale_str in ("1e200", "1e-200"):
        q_scaled = [f"{v}{scale_str.lstrip('1')}" for v in q_in]
        qs_proc = run_cmd([*py, ft_script, "quat", "--from", "ned_frd", "--to", "enu_flu", "--q", *q_scaled, "--json"])
        assert qs_proc.returncode == 0, (scale_str, qs_proc.stderr)
        qs_res = json.loads(qs_proc.stdout)
        for a, b in zip(q_ref_res["quaternion"], qs_res["quaternion"]):
            assert abs(a - b) < 1e-6, (scale_str, q_ref_res, qs_res)
        es_proc = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--q", *q_scaled, "--json"])
        assert es_proc.returncode == 0, (scale_str, es_proc.stderr)
        es_rpy = json.loads(es_proc.stdout)["euler_deg_zyx"]
        assert abs(es_rpy["yaw"] - 45.0) < 0.05, (scale_str, es_rpy)
    q_max_proc = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--q", "1e308", "0", "0", "1e308", "--json"])
    assert q_max_proc.returncode == 0, q_max_proc.stderr
    assert abs(json.loads(q_max_proc.stdout)["euler_deg_zyx"]["yaw"] - 90.0) < 0.05, q_max_proc.stdout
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

    # Wave 1 regressions: P0-07, P0-09, P0-10, P0-11, P1-20 across Phase-1 calculators
    pt_tpl = json.loads(run_cmd([*py, pt_script, "--example"]).stdout)
    arm_script = str(ROOT / "skills/structural-airframe-analysis/scripts/arm_cg_calc.py")
    pcb_script = str(ROOT / "skills/pcb-hardware-review/scripts/pcb_trace_calc.py")

    fail_sim_res = run_cmd([*py, sim_script, "sim", "--fail-rotor", "M1_FR"])
    assert fail_sim_res.returncode == 0 and "feasible: False" in fail_sim_res.stdout and "Traceback" not in fail_sim_res.stderr, (
        fail_sim_res.returncode, fail_sim_res.stdout, fail_sim_res.stderr
    )
    w1_sim_cases: list[tuple[list[str], str | None]] = [
        (["trim", "--config", "-"], '{"rotors":[null]}'),
        (["speed-sweep", "--max-speed-ms", "100", "--step-ms", "1e-9"], None),
        (["payload-sweep", "--steps", "100000"], None),
        (["sim", "--duration-s", "10000", "--dt", "0.001"], None),
    ]
    for mut in (
        lambda c: c.__setitem__("esc", []),
        lambda c: c["propeller"].__setitem__("diameter_in", 1e-100),
        lambda c: c["battery"].__setitem__("cells_s", True),
        lambda c: c["airframe"].__setitem__("cd_area_front_m2", -0.5),
    ):
        bc = json.loads(json.dumps(q_tpl))
        mut(bc)
        w1_sim_cases.append((["trim", "--config", "-", "--json"], json.dumps(bc)))
    bc_div = json.loads(json.dumps(q_tpl))
    bc_div["airframe"]["cd_area_front_m2"] = 1e200
    w1_sim_res = run_cmd([*py, sim_script, "sim", "--config", "-", "--gust-ms", "1e100", "--gust-start-s", "0", "--json"], stdin_text=json.dumps(bc_div))
    assert w1_sim_res.returncode == 0 and math.isfinite(json.loads(w1_sim_res.stdout)["final_alt_m"]), (w1_sim_res.returncode, w1_sim_res.stdout, w1_sim_res.stderr)
    for bad_args, bad_in in w1_sim_cases:
        bp = run_cmd([*py, sim_script, *bad_args], stdin_text=bad_in)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    for mut in (
        lambda c: c.__setitem__("environment", None),
        lambda c: c.__setitem__("wiring", None),
        lambda c: c.__setitem__("battery", None),
        lambda c: c.__setitem__("rotors", True),
        lambda c: c["battery"].__setitem__("cells_s", True),
        lambda c: c.__setitem__("avionics_peak_a", -1000.0),
        lambda c: c["battery"].update({"capacity_mah": 1e308, "cells_s": 10000}),
    ):
        bc = json.loads(json.dumps(pt_tpl))
        mut(bc)
        bp = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bp.returncode, bp.stderr)

    for bad_args, bad_in in (
        (["arm", "--length-mm", "100", "--thrust-max-g", "1e-308", "--section", "rect", "--width-mm", "1e50", "--height-mm", "1e50", "--json"], None),
        (["arm", "--length-mm", "100", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "1e-100", "--id-mm", "0", "--json"], None),
        (["cg", "--config", "-", "--json"], json.dumps([{"name": "a", "mass_g": True, "x_mm": 0, "y_mm": 0, "z_mm": 0}])),
    ):
        bp = run_cmd([*py, arm_script, *bad_args], stdin_text=bad_in)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    for bad_args in (
        ["trace", "--current-a", "1e-250", "--json"],
        ["i2c", "--bus-cap-pf", "1e-315", "--json"],
        ["shunt", "--current-max-a", "10", "--shunt-mohm", "1e-300", "--amp-gain", "1e-20", "--json"],
        ["divider", "--r-top-ohm", "10000", "--r-bot-ohm", "1000", "--v-max", "25", "--adc-bits", "2000", "--json"],
    ):
        bp = run_cmd([*py, pcb_script, *bad_args])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    # Wave 2 regressions (P1-01, P1-02): 6-DOF inflow sign & quadratic/ellipsoidal drag invariance
    hw12_proc = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "5.0", "--wind-ms", "12.0", "--gust-ms", "0.0", "--json"])
    assert hw12_proc.returncode == 0, hw12_proc.stderr
    hw12_res = json.loads(hw12_proc.stdout)
    assert hw12_res["stable"] is True, hw12_res
    assert hw12_res["peak_motor_current_a"] < 4.50, hw12_res
    assert hw12_res["peak_motor_torque_nm"] < 0.0275, hw12_res

    spec_sim = importlib.util.spec_from_file_location("_w2_uav_sim", sim_script)
    assert spec_sim is not None and spec_sim.loader is not None
    mod_sim = importlib.util.module_from_spec(spec_sim)
    spec_sim.loader.exec_module(mod_sim)
    rot_pitch_down = mod_sim.euler_zyx_to_rot(0.0, math.radians(-11.5), 0.0)
    v_rel_b = mod_sim.mat_t_vec(rot_pitch_down, (12.0, 0.0, 0.0))
    assert v_rel_b[2] < 0.0, v_rel_b
    alpha_pos = math.atan2(max(0.0, -v_rel_b[2]), max(1e-3, math.hypot(v_rel_b[0], v_rel_b[1])))
    assert mod_sim.solve_glauert_vi(5.0, 12.0, alpha_pos) < mod_sim.solve_glauert_vi(5.0, 12.0, 0.0)

    hex_drags = {}
    for wdir in ("0", "45", "90"):
        hp = run_cmd([*py, sim_script, "trim", "--preset", "hex", "--wind-ms", "10", "--wind-dir-deg", wdir, "--json"])
        assert hp.returncode == 0, hp.stderr
        hex_drags[wdir] = json.loads(hp.stdout)["aero"]
    assert hex_drags["0"]["drag_n"] == hex_drags["45"]["drag_n"] == hex_drags["90"]["drag_n"] == 3.04, hex_drags
    assert hex_drags["0"]["tilt_deg"] == hex_drags["45"]["tilt_deg"] == hex_drags["90"]["tilt_deg"] == 6.6, hex_drags

    quad_drags = {}
    for wdir in ("0", "45", "90"):
        qp = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--wind-ms", "15", "--wind-dir-deg", wdir, "--json"])
        assert qp.returncode == 0, qp.stderr
        quad_drags[wdir] = json.loads(qp.stdout)["aero"]
    assert quad_drags["0"]["drag_n"] < quad_drags["45"]["drag_n"] < quad_drags["90"]["drag_n"], quad_drags
    assert quad_drags["0"]["tilt_deg"] < quad_drags["45"]["tilt_deg"] < quad_drags["90"]["tilt_deg"], quad_drags

    # Wave 4 regressions (P2-06 optional nulls & P3-01 strict JSON / anti -0.0 across all 5 Phase 1 calculators)
    null_sim = parse_strict_json(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout, "W4_sim_ex")
    null_sim["battery"]["c_rating_cont"] = None
    null_sim["battery"]["c_rating_burst"] = None
    null_sim["motor"]["tau_s"] = None
    null_sim["motor"]["max_torque_nm"] = None
    null_sim["airframe"]["wheelbase_mm"] = None
    null_sim["airframe"]["cd_area_front_m2"] = None
    null_sim["payload"] = None
    null_sim["environment"]["altitude_m"] = None
    null_sim["environment"]["temp_c"] = None
    ns_trim = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(null_sim))
    assert ns_trim.returncode == 0, ns_trim.stderr
    parse_strict_json(ns_trim.stdout, "W4_P2_06_trim")
    ns_sim = run_cmd([*py, sim_script, "sim", "--config", "-", "--duration-s", "0.5", "--json"], stdin_text=json.dumps(null_sim))
    assert ns_sim.returncode == 0, ns_sim.stderr
    parse_strict_json(ns_sim.stdout, "W4_P2_06_sim")

    # P3-01: frame_transform, arm_cg_calc, uav_physics_sim, powertrain_calc, pcb_trace_calc
    for ft_args in (
        ["vec", "--from", "ned", "--to", "enu", "--x", "0", "--y", "0", "--z", "0", "--json"],
        ["board-rot", "--id", "12", "--json"],
        ["lla", "--lat0", "0", "--lon0", "0", "--alt0", "100", "--to-local", "--lat", "0", "--lon", "0", "--alt", "100", "--json"],
    ):
        fp = run_cmd([*py, ft_script, *ft_args])
        assert fp.returncode == 0, (ft_args, fp.stderr)
        parse_strict_json(fp.stdout, f"W4_ft_{ft_args[0]}")

    arm_neg0 = run_cmd([*py, arm_script, "cg", "--config", "-", "--json"], stdin_text=json.dumps([
        {"name": "frame", "mass_g": 500.0, "x_mm": -1e-9, "y_mm": -1e-9, "z_mm": -1e-9}
    ]))
    assert arm_neg0.returncode == 0, arm_neg0.stderr
    parse_strict_json(arm_neg0.stdout, "W4_arm_neg0")

    sim_neg0 = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--airspeed-ms", "0.01", "--json"])
    assert sim_neg0.returncode == 0, sim_neg0.stderr
    parse_strict_json(sim_neg0.stdout, "W4_sim_neg0")

    pt_neg0_cfg = json.loads(json.dumps(pt_tpl))
    pt_neg0_cfg["environment"] = {"altitude_m": -0.0, "temp_c": -0.0}
    pt_neg0 = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_neg0_cfg))
    assert pt_neg0.returncode == 0, pt_neg0.stderr
    parse_strict_json(pt_neg0.stdout, "W4_pt_neg0")

    pcb_neg0 = run_cmd([*py, pcb_script, "i2c", "--vol-max", "-0.0", "--json"])
    assert pcb_neg0.returncode == 0, pcb_neg0.stderr
    parse_strict_json(pcb_neg0.stdout, "W4_pcb_neg0")

    # Strict parse of Phase 1 calculator outputs already obtained (parse_constant + anti -0.0)
    for raw_label, raw_out in (
        ("pt_res", pt.stdout), ("pt_hi", pt_hi.stdout), ("cg_res", cg.stdout),
        ("arm_res", arm.stdout), ("tr_res", tr.stdout), ("i2c_res", i2c.stdout),
        ("div_res", div.stdout), ("sh_res", sh.stdout), ("vec", vec.stdout),
        ("q1", q1.stdout), ("e1", e1.stdout), ("br", br.stdout), ("lla1", lla1.stdout),
        ("notch", notch.stdout), ("qt", qt.stdout), ("ps", ps.stdout), ("ss", ss.stdout),
        ("sim6", sim6.stdout),
    ):
        parse_strict_json(raw_out, raw_label)


def check_uav_exporter() -> None:
    py = [sys.executable, "-B"]
    exp_script = str(ROOT / "skills/flight-software-sitl/scripts/uav_export.py")
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    hook_script = str(ROOT / "scripts/safety_hook.py")

    def reject_const(tok: str) -> Any:
        raise AssertionError(f"Non-finite JSON constant in exporter output: {tok}")

    def parse_json_strict(raw: str) -> dict[str, Any]:
        return json.loads(raw, parse_constant=reject_const)

    def parse_px4_params(text: str) -> dict[str, float]:
        out: dict[str, float] = {}
        for line in text.splitlines():
            code = line.split("#", 1)[0].strip()
            if code.startswith("param set-default "):
                parts = code.split()
                assert len(parts) == 4, f"Unexpected PX4 param line: {line!r}"
                out[parts[2]] = float(parts[3])
        return out

    def parse_ardupilot_parm(text: str) -> dict[str, float]:
        out: dict[str, float] = {}
        for line in text.splitlines():
            code = line.split("#", 1)[0].strip()
            if not code:
                continue
            parts = code.split()
            assert len(parts) == 2, f"Unexpected ArduPilot param line: {line!r}"
            out[parts[0]] = float(parts[1])
        return out

    def assert_pd_triangle(ixx: float, iyy: float, izz: float, ixy: float, ixz: float, iyz: float, label: str) -> None:
        d1 = ixx
        d2 = ixx * iyy - ixy * ixy
        d3 = (
            ixx * (iyy * izz - iyz * iyz)
            - ixy * (ixy * izz - iyz * ixz)
            + ixz * (ixy * iyz - iyy * ixz)
        )
        assert d1 > 0.0 and d2 > 0.0 and d3 > 0.0, f"{label}: non-PD tensor ({d1}, {d2}, {d3})"
        assert ixx + iyy >= izz - 1e-12 and ixx + izz >= iyy - 1e-12 and iyy + izz >= ixx - 1e-12, (
            f"{label}: triangle inequality violated ({ixx}, {iyy}, {izz})"
        )

    def assert_no_bad_tokens(xml_text: str, label: str) -> None:
        assert not re.search(r"\b(?:nan|inf|infinity)\b", xml_text, flags=re.IGNORECASE), f"{label}: non-finite token"
        assert not re.search(r"-0\.0+(?:e[+-]?\d+)?\b", xml_text, flags=re.IGNORECASE), f"{label}: negative zero found"

    expected_frames = {"quad": (1, 1), "hex": (2, 0), "coax": (4, 1)}
    quad_px4_text = ""
    quad_parm_text = ""
    quad_sdf_text = ""

    # T1–T5 across quad, hex, coax presets
    for preset in ("quad", "hex", "coax"):
        cfg_proc = run_cmd([*py, sim_script, "example", "--preset", preset])
        assert cfg_proc.returncode == 0, cfg_proc.stderr
        cfg = json.loads(cfg_proc.stdout)
        trim_proc = run_cmd([*py, sim_script, "trim", "--preset", preset, "--json"])
        assert trim_proc.returncode == 0, trim_proc.stderr
        trim = json.loads(trim_proc.stdout)

        exp_proc = run_cmd([*py, exp_script, "--preset", preset, "--format", "all", "--json"])
        assert exp_proc.returncode == 0, exp_proc.stderr
        res = parse_json_strict(exp_proc.stdout)
        arts = res["artifacts"]
        sdf_txt, urdf_txt, px4_txt, parm_txt = arts["sdf"], arts["urdf"], arts["px4"], arts["parm"]
        if preset == "quad":
            quad_px4_text, quad_parm_text, quad_sdf_text = px4_txt, parm_txt, sdf_txt

        # T1: XML well-formedness & schema checks
        assert_no_bad_tokens(sdf_txt, f"{preset}.sdf")
        assert_no_bad_tokens(urdf_txt, f"{preset}.urdf")
        sdf_root = ET.fromstring(sdf_txt)
        urdf_root = ET.fromstring(urdf_txt)
        assert sdf_root.tag == "sdf" and sdf_root.attrib.get("version") == "1.9"
        assert urdf_root.tag == "robot"

        model_el = sdf_root.find("model")
        assert model_el is not None
        plugins = [
            p for p in model_el.findall("plugin")
            if p.attrib.get("name") == "gz::sim::systems::MulticopterMotorModel"
        ]
        active_rotors = [r for r in cfg["rotors"] if r.get("enabled", True)]
        n = len(active_rotors)
        assert len(plugins) == n, f"{preset}: expected {n} motor plugins, got {len(plugins)}"

        # URDF attribute syntax verification
        urdf_links = {lnk.attrib["name"]: lnk for lnk in urdf_root.findall("link")}
        urdf_joints = {jnt.attrib["name"]: jnt for jnt in urdf_root.findall("joint")}
        assert "base_link" in urdf_links and len(urdf_joints) == n
        for jnt in urdf_joints.values():
            assert jnt.attrib.get("type") == "continuous"
            assert jnt.find("origin") is not None and "xyz" in jnt.find("origin").attrib

        # T2: FRD mm -> FLU m conversion (< 1e-9 m)
        sdf_links = {lnk.attrib["name"]: lnk for lnk in model_el.findall("link")}
        for idx, r in enumerate(active_rotors):
            exp_flu = (r["x_mm"] / 1000.0, -r["y_mm"] / 1000.0, -r["z_mm"] / 1000.0)
            pose_el = sdf_links[f"rotor_{idx}"].find("pose")
            assert pose_el is not None and pose_el.attrib.get("relative_to") == "base_link"
            sdf_xyz = [float(v) for v in pose_el.text.split()[:3]]
            urdf_xyz = [float(v) for v in urdf_joints[f"rotor_{idx}_joint"].find("origin").attrib["xyz"].split()]
            for a, b, c in zip(exp_flu, sdf_xyz, urdf_xyz):
                assert abs(a - b) < 1e-9, f"{preset} rotor_{idx} SDF pose mismatch: {a} vs {b}"
                assert abs(a - c) < 1e-9, f"{preset} rotor_{idx} URDF origin mismatch: {a} vs {c}"

        # T3: Mass conservation, CG match, PD + triangle inequality, and full Steiner inertia reconstruction
        base_in = sdf_links["base_link"].find("inertial")
        m_base = float(base_in.findtext("mass"))
        r_base = tuple(float(v) for v in base_in.findtext("pose").split()[:3])
        bi_el = base_in.find("inertia")
        bi = {k: float(bi_el.findtext(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        assert_pd_triangle(bi["ixx"], bi["iyy"], bi["izz"], bi["ixy"], bi["ixz"], bi["iyz"], f"{preset}.sdf base_link")

        # Verify URDF base_link mass & inertia attributes match SDF
        u_base_in = urdf_links["base_link"].find("inertial")
        assert abs(float(u_base_in.find("mass").attrib["value"]) - m_base) < 1e-6
        u_bi = u_base_in.find("inertia").attrib
        assert abs(float(u_bi["ixx"]) - bi["ixx"]) < 1e-6 and abs(float(u_bi["izz"]) - bi["izz"]) < 1e-6

        total_mass = m_base
        weighted_cg = [m_base * r_base[k] for k in range(3)]
        rotor_data_for_steiner: list[tuple[float, tuple[float, float, float], dict[str, float]]] = []
        for idx in range(n):
            r_lnk = sdf_links[f"rotor_{idx}"]
            r_in = r_lnk.find("inertial")
            m_r = float(r_in.findtext("mass"))
            r_pos = tuple(float(v) for v in r_lnk.findtext("pose").split()[:3])
            ri_el = r_in.find("inertia")
            ri = {k: float(ri_el.findtext(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
            assert_pd_triangle(ri["ixx"], ri["iyy"], ri["izz"], ri["ixy"], ri["ixz"], ri["iyz"], f"{preset} rotor_{idx}")
            total_mass += m_r
            for k in range(3):
                weighted_cg[k] += m_r * r_pos[k]
            rotor_data_for_steiner.append((m_r, r_pos, ri))

        assert abs(total_mass - trim["mass"]["auw_kg"]) < 1e-6, (preset, total_mass, trim["mass"]["auw_kg"])
        cg_comp = tuple(weighted_cg[k] / total_mass for k in range(3))
        cg_ref_flu = (
            trim["mass"]["cg_mm"]["x"] / 1000.0,
            -trim["mass"]["cg_mm"]["y"] / 1000.0,
            -trim["mass"]["cg_mm"]["z"] / 1000.0,
        )
        for a, b in zip(cg_comp, cg_ref_flu):
            assert abs(a - b) < 1e-6, f"{preset} composite CG mismatch: {cg_comp} vs {cg_ref_flu}"

        def add_steiner(acc: dict[str, float], mass_k: float, pos_k: tuple[float, float, float], local_i: dict[str, float]) -> None:
            dx, dy, dz = pos_k[0] - cg_comp[0], pos_k[1] - cg_comp[1], pos_k[2] - cg_comp[2]
            acc["ixx"] += local_i["ixx"] + mass_k * (dy * dy + dz * dz)
            acc["iyy"] += local_i["iyy"] + mass_k * (dx * dx + dz * dz)
            acc["izz"] += local_i["izz"] + mass_k * (dx * dx + dy * dy)
            acc["ixy"] += local_i["ixy"] - mass_k * dx * dy
            acc["ixz"] += local_i["ixz"] - mass_k * dx * dz
            acc["iyz"] += local_i["iyz"] - mass_k * dy * dz

        i_comp = {"ixx": 0.0, "iyy": 0.0, "izz": 0.0, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0}
        add_steiner(i_comp, m_base, r_base, bi)
        for m_r, r_pos, ri in rotor_data_for_steiner:
            add_steiner(i_comp, m_r, r_pos, ri)

        ref_i = trim["mass"]["inertia_kg_m2"]
        assert abs(i_comp["ixx"] - ref_i["Ixx"]) < 1e-5, (preset, i_comp["ixx"], ref_i["Ixx"])
        assert abs(i_comp["iyy"] - ref_i["Iyy"]) < 1e-5, (preset, i_comp["iyy"], ref_i["Iyy"])
        assert abs(i_comp["izz"] - ref_i["Izz"]) < 1e-5, (preset, i_comp["izz"], ref_i["Izz"])
        assert max(abs(i_comp["ixy"]), abs(i_comp["ixz"]), abs(i_comp["iyz"])) < 1e-5, (preset, i_comp)

        # T4: CW/CCW turning direction & PX4 KM sign + hover yaw balance
        px4_p = parse_px4_params(px4_txt)
        assert int(px4_p["CA_ROTOR_COUNT"]) == n
        yaw_sum = 0.0
        for idx, (r, plug) in enumerate(zip(active_rotors, plugins)):
            tdir = plug.findtext("turningDirection")
            km_signed = px4_p[f"CA_ROTOR{idx}_KM"]
            km_sdf = float(plug.findtext("momentConstant"))
            if r["spin"] == 1:
                assert tdir == "ccw" and km_signed > 0.0, (preset, idx, tdir, km_signed)
            else:
                assert tdir == "cw" and km_signed < 0.0, (preset, idx, tdir, km_signed)
            assert abs(abs(km_signed) - km_sdf) < 1e-6
            yaw_sum += km_signed * trim["rotors"][idx]["thrust_n"]
        assert abs(yaw_sum) < 1e-3, f"{preset}: unbalanced yaw torque {yaw_sum}"

        # T5: Physical coherence (k_F, k_M, coax differential, PX4 V/cell, ArduPilot frame & MOT_THST_HOVER)
        p0 = plugins[0]
        k_f = float(p0.findtext("motorConstant"))
        k_m0 = float(p0.findtext("momentConstant"))
        t0 = trim["rotors"][0]["thrust_n"]
        q0 = trim["rotors"][0]["torque_nm"]
        w0 = trim["rotors"][0]["rpm"] * (2.0 * math.pi / 60.0)
        assert abs(k_f * w0 * w0 - t0) / t0 < 1e-2, (preset, k_f * w0 * w0, t0)
        assert abs(k_m0 - (q0 / t0)) < 1e-4, (preset, k_m0, q0 / t0)
        if preset == "coax":
            km_upper = float(plugins[0].findtext("momentConstant"))  # U_FR
            km_lower = float(plugins[4].findtext("momentConstant"))  # L_FR
            assert km_lower > km_upper, (km_upper, km_lower)

        assert 2.5 <= px4_p["BAT1_V_EMPTY"] < px4_p["BAT1_V_CHARGED"] <= 4.5, px4_p
        assert px4_p["BAT1_N_CELLS"] == cfg["battery"]["cells_s"]

        parm_p = parse_ardupilot_parm(parm_txt)
        assert (int(parm_p["FRAME_CLASS"]), int(parm_p["FRAME_TYPE"])) == expected_frames[preset]
        assert parm_p["ARMING_CHECK"] == 1.0
        t_max_local = res["derived_parameters"]["t_max_local_n"]
        mean_t = sum(rr["thrust_n"] for rr in trim["rotors"]) / n
        assert abs(parm_p["MOT_THST_HOVER"] - (mean_t / t_max_local)) < 1e-4, (preset, parm_p["MOT_THST_HOVER"], mean_t / t_max_local)

    # T5b: MOT_THST_HOVER invariance under shifted CG vs centered payload of same mass
    p_centered = parse_ardupilot_parm(
        run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--payload-g", "350", "--payload-x-mm", "0"]).stdout
    )
    p_shifted = parse_ardupilot_parm(
        run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--payload-g", "350", "--payload-x-mm", "80"]).stdout
    )
    assert abs(p_centered["MOT_THST_HOVER"] - p_shifted["MOT_THST_HOVER"]) < 1e-4, (p_centered, p_shifted)

    # T6: Locked-decision SDF comments & --hover-only mode
    p0_def = ET.fromstring(quad_sdf_text).find("model").find("plugin")
    assert float(p0_def.findtext("rotorDragCoefficient")) > 0.0
    assert float(p0_def.findtext("rollingMomentCoefficient")) > 0.0
    for marker in ("Initial estimate", "NASA-20250010439", "arXiv:2106.08015", "near-hover", "forward flight"):
        assert marker in quad_sdf_text, f"Missing comment marker {marker!r} in default SDF"

    hover_proc = run_cmd([*py, exp_script, "--preset", "quad", "--format", "sdf", "--hover-only"])
    assert hover_proc.returncode == 0, hover_proc.stderr
    assert_no_bad_tokens(hover_proc.stdout, "hover-only.sdf")
    p0_hov = ET.fromstring(hover_proc.stdout).find("model").find("plugin")
    assert float(p0_hov.findtext("rotorDragCoefficient")) == 0.0
    assert float(p0_hov.findtext("rollingMomentCoefficient")) == 0.0
    assert "hover-only" in hover_proc.stdout and "NASA-20250010439" in hover_proc.stdout

    # T7: --config - (stdin), --out-dir, and explicit CLI overrides
    quad_ex = run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout
    with tempfile.TemporaryDirectory() as tmpdir:
        ov_proc = run_cmd(
            [
                *py, exp_script,
                "--config", "-",
                "--model-name", "custom_quad_v2",
                "--format", "all",
                "--out-dir", tmpdir,
                "--motor-constant", "4.5e-6",
                "--moment-constant", "0.012",
                "--rotor-drag-coeff", "5.5e-5",
                "--rolling-moment-coeff", "6.2e-7",
                "--time-constant-up", "0.02",
                "--time-constant-down", "0.05",
                "--mot-thst-expo", "0.55",
                "--frame-class", "1",
                "--frame-type", "0",
            ],
            stdin_text=quad_ex,
        )
        assert ov_proc.returncode == 0, ov_proc.stderr
        for ext in (".sdf", ".urdf", ".px4params", ".parm"):
            assert (Path(tmpdir) / f"custom_quad_v2{ext}").is_file(), f"Missing exported file {ext}"

        ov_sdf = (Path(tmpdir) / "custom_quad_v2.sdf").read_text(encoding="utf-8")
        ov_p0 = ET.fromstring(ov_sdf).find("model").find("plugin")
        assert abs(float(ov_p0.findtext("motorConstant")) - 4.5e-6) < 1e-12
        assert abs(float(ov_p0.findtext("momentConstant")) - 0.012) < 1e-9
        assert abs(float(ov_p0.findtext("rotorDragCoefficient")) - 5.5e-5) < 1e-12
        assert abs(float(ov_p0.findtext("rollingMomentCoefficient")) - 6.2e-7) < 1e-13
        assert abs(float(ov_p0.findtext("timeConstantUp")) - 0.02) < 1e-9
        assert abs(float(ov_p0.findtext("timeConstantDown")) - 0.05) < 1e-9
        assert "CLI override" in ov_sdf

        ov_parm = parse_ardupilot_parm((Path(tmpdir) / "custom_quad_v2.parm").read_text(encoding="utf-8"))
        assert int(ov_parm["FRAME_CLASS"]) == 1 and int(ov_parm["FRAME_TYPE"]) == 0
        assert abs(ov_parm["MOT_THST_EXPO"] - 0.55) < 1e-6

    # T8: Phase 1 integration — exported .parm and .px4params must pass safety_hook.py with decision == "allow"
    for fname, content in (("quad.parm", quad_parm_text), ("quad.px4params", quad_px4_text)):
        payload = json.dumps({"toolCall": {"id": "t8", "name": "write_file", "args": {"Path": f"/tmp/{fname}", "Content": content}}})
        hp = run_cmd([*py, hook_script], stdin_text=payload)
        assert hp.returncode == 0, hp.stderr
        hres = parse_json_strict(hp.stdout)
        assert hres["decision"] == "allow", f"safety_hook blocked exported {fname}: {hres}"

    # T9: Clean error rejection (exit 2, no traceback), custom 5-rotor handling, and XML "--" sanitization
    quad_cfg = json.loads(quad_ex)
    quad_disabled = json.loads(quad_ex)
    for r in quad_disabled["rotors"]:
        r["enabled"] = False
    quad_nan = quad_ex.replace('"altitude_m": 100.0', '"altitude_m": NaN')

    five_rotor = json.loads(quad_ex)
    five_rotor["rotors"] = [
        {"id": f"M{i+1}", "x_mm": round(160.0 * math.cos(math.radians(i * 72.0)), 2), "y_mm": round(160.0 * math.sin(math.radians(i * 72.0)), 2), "z_mm": -18.0, "spin": 1 if i % 2 == 0 else -1, "enabled": True}
        for i in range(5)
    ]

    bad_cases: list[tuple[list[str], str | None]] = [
        (["--preset", "quad", "--hover-only", "--rotor-drag-coeff", "1e-5"], None),
        (["--preset", "quad", "--hover-only", "--rolling-moment-coeff", "1e-7"], None),
        (["--preset", "quad", "--rotor-drag-coeff", "nan"], None),
        (["--preset", "quad", "--motor-constant", "inf"], None),
        (["--preset", "quad", "--motor-constant", "0"], None),
        (["--preset", "quad", "--motor-constant", "-1"], None),
        (["--preset", "quad", "--mot-spin-arm", "0.10", "--mot-spin-min", "0.05"], None),
        (["--config", "/nonexistent/uav.json"], None),
        (["--config", "-"], quad_nan),
        (["--config", "-"], json.dumps(quad_disabled)),
        (["--config", "-", "--format", "parm"], json.dumps(five_rotor)),
    ]
    for bad_args, stdin_data in bad_cases:
        bp = run_cmd([*py, exp_script, *bad_args], stdin_text=stdin_data)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )

    # Custom 5-rotor succeeds for --format sdf and with explicit --frame-class/--frame-type
    five_sdf = run_cmd([*py, exp_script, "--config", "-", "--format", "sdf"], stdin_text=json.dumps(five_rotor))
    assert five_sdf.returncode == 0, five_sdf.stderr
    ET.fromstring(five_sdf.stdout)
    five_parm_ov = run_cmd(
        [*py, exp_script, "--config", "-", "--format", "parm", "--frame-class", "1", "--frame-type", "1"],
        stdin_text=json.dumps(five_rotor),
    )
    assert five_parm_ov.returncode == 0, five_parm_ov.stderr

    # XML comment sanitization for names containing "--"
    quad_dash = json.loads(json.dumps(quad_cfg))
    quad_dash["name"] = "Test -- Quad -- X4"
    dash_proc = run_cmd([*py, exp_script, "--config", "-", "--format", "all", "--json"], stdin_text=json.dumps(quad_dash))
    assert dash_proc.returncode == 0, dash_proc.stderr
    dash_arts = parse_json_strict(dash_proc.stdout)["artifacts"]
    ET.fromstring(dash_arts["sdf"])
    ET.fromstring(dash_arts["urdf"])

    # Pre-v2.0.0 hardening: reject bool & out-of-range altitude_m, zero -0.0 in JSON
    for bad_alt in (True, False, 1e308, -1e308, 60000.0, -1000.0):
        bcfg = json.loads(quad_ex)
        bcfg["environment"]["altitude_m"] = bad_alt
        bp = run_cmd([*py, exp_script, "--config", "-", "--format", "parm", "--json"], stdin_text=json.dumps(bcfg))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_alt, bp.returncode, bp.stderr)
    qjson = run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--json"])
    assert qjson.returncode == 0, qjson.stderr
    assert not re.search(r"(?<!\d)-0\.0+(?!\d)", qjson.stdout), f"Found -0.0 in uav_export JSON:\n{qjson.stdout[:400]}"

    # Wave 2 regression (P1-07): non-finite-like names allowed, newline injection neutralized, strict XML token checks
    for ok_name, ok_model, ok_rotor_id in (
        ("Infinity X4 Drone", None, None),
        ("Banana Quad", None, None),
        ("Infinity", "infinity", "Inf-1"),
    ):
        ncfg = json.loads(quad_ex)
        ncfg["name"] = ok_name
        if ok_rotor_id is not None:
            ncfg["rotors"][0]["id"] = ok_rotor_id
        cmd = [*py, exp_script, "--config", "-", "--format", "all", "--json"]
        if ok_model is not None:
            cmd.extend(["--model-name", ok_model])
        np_ = run_cmd(cmd, stdin_text=json.dumps(ncfg))
        assert np_.returncode == 0, (ok_name, np_.stderr)
        narts = parse_json_strict(np_.stdout)["artifacts"]
        ET.fromstring(narts["sdf"])
        ET.fromstring(narts["urdf"])

    for inj_name, inj_rotor in (
        ("Quad\nARMING_CHECK 0", None),
        ("Quad\r\nCBRK_SUPPLY_CHK 894281", None),
        ("Quad", "M1_FR\nARMING_CHECK 0"),
    ):
        icfg = json.loads(quad_ex)
        icfg["name"] = inj_name
        if inj_rotor is not None:
            icfg["rotors"][0]["id"] = inj_rotor
        ip = run_cmd([*py, exp_script, "--config", "-", "--format", "all", "--json"], stdin_text=json.dumps(icfg))
        assert ip.returncode == 0, (inj_name, inj_rotor, ip.stderr)
        iarts = parse_json_strict(ip.stdout)["artifacts"]
        iparm = parse_ardupilot_parm(iarts["parm"])
        assert iparm["ARMING_CHECK"] == 1.0, iparm
        parse_px4_params(iarts["px4"])
        for fname, content in (("inj.parm", iarts["parm"]), ("inj.px4params", iarts["px4"])):
            payload = json.dumps({"toolCall": {"id": "w2", "name": "write_file", "args": {"Path": f"/tmp/{fname}", "Content": content}}})
            hp = run_cmd([*py, hook_script], stdin_text=payload)
            assert hp.returncode == 0 and parse_json_strict(hp.stdout)["decision"] == "allow", (fname, hp.stdout, hp.stderr)

    spec_exp = importlib.util.spec_from_file_location("_w2_uav_export", exp_script)
    assert spec_exp is not None and spec_exp.loader is not None
    mod_exp = importlib.util.module_from_spec(spec_exp)
    spec_exp.loader.exec_module(mod_exp)
    for bad_xml in (
        "<sdf><mass>nan</mass></sdf>",
        "<sdf><mass>inf</mass></sdf>",
        "<sdf><pose>-0 0 0 0 0 0</pose></sdf>",
        "<sdf><pose>-0.000000 0 0 0 0 0</pose></sdf>",
        '<robot><mass value="inf"/></robot>',
    ):
        raised = False
        try:
            mod_exp._check_xml_clean(bad_xml, "unit")
        except ValueError:
            raised = True
        assert raised, f"_check_xml_clean failed to reject: {bad_xml}"


def check_battery_optimizer() -> None:
    py = [sys.executable, "-B"]
    bo_script = str(ROOT / "skills/powertrain-budget/scripts/battery_opt.py")
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    pt_script = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")

    def parse_strict(raw: str) -> dict[str, Any]:
        return parse_strict_json(raw, "battery_opt")

    # B1: Catalog & provenance
    ex_schema = parse_strict(run_cmd([*py, bo_script, "example"]).stdout)
    assert ex_schema.get("schema_version") == "1.0", ex_schema.get("schema_version")
    neg0_bo = parse_strict(run_cmd([*py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--temp-c", "-0.001", "--json"]).stdout)
    assert all("-0.0" not in w for w in neg0_bo["candidate"]["warnings"]), neg0_bo["candidate"]["warnings"]
    cat_proc = run_cmd([*py, bo_script, "catalog", "--json"])
    assert cat_proc.returncode == 0, cat_proc.stderr
    cat = parse_strict(cat_proc.stdout)
    cells = {c["id"]: c for c in cat["cells"]}
    expected_ids = {"p45b", "p50b", "p42a", "samsung_50s", "ampace_jp40", "murata_vtc6"}
    assert set(cells.keys()) == expected_ids, set(cells.keys())
    for cid, spec in cells.items():
        assert spec["gray_box_coeffs"] is None, cid
        assert spec["data_status"] == "nominal_reference", cid
        if cid in ("p45b", "p50b"):
            assert spec["provenance"] == "verified_in_roadmap_benchmarks", (cid, spec["provenance"])
        else:
            assert spec["provenance"] == "nominal_public_datasheet_reference", (cid, spec["provenance"])
    assert cells["p45b"]["capacity_mah"] == 4500.0 and cells["p45b"]["i_cont_max_a"] == 45.0
    assert cells["p45b"]["dcir_mohm_25c"] == 15.0 and cells["p45b"]["mass_g"] == 70.0
    assert cells["p50b"]["capacity_mah"] == 5000.0 and cells["p50b"]["i_cont_max_a"] == 60.0
    assert cells["p50b"]["dcir_mohm_25c"] == 12.8 and cells["p50b"]["mass_g"] == 71.0

    # B2: S x P sweep under high load rejects 1P violations and ranks feasible descending
    ex_cfg = parse_strict(run_cmd([*py, bo_script, "example"]).stdout)
    sw_cfg = json.loads(json.dumps(ex_cfg))
    sw_cfg["airframe"]["max_thrust_total_g"] = 12000.0
    sw_cfg["propulsion_power"]["hover_power_prop_ref_w"] = 340.0
    sw_cfg["propulsion_power"]["ref_auw_g"] = 2200.0
    sw_cfg["propulsion_power"]["peak_power_factor"] = 3.0
    sw_cfg["pack"]["s_values"] = [4, 5, 6]
    sw_cfg["pack"]["p_values"] = [1, 2, 3]
    sw_proc = run_cmd([*py, bo_script, "sweep", "--config", "-", "--cell", "p45b,p50b", "--json"], stdin_text=json.dumps(sw_cfg))
    assert sw_proc.returncode == 0, sw_proc.stderr
    sw_res = parse_strict(sw_proc.stdout)
    assert sw_res["model_mode"] == "dcir_fixed"
    assert sw_res["summary"]["evaluated_count"] == 18
    assert sw_res["summary"]["rejected_count"] > 0 and sw_res["summary"]["feasible_count"] > 0
    rej_1p = [c for c in sw_res["rejected_candidates"] if c["parallel_p"] == 1]
    assert len(rej_1p) > 0, "Expected 1P packs to be rejected under high load"
    for r in rej_1p:
        assert r["feasible"] is False and r["verdict"] == "INFEASIBLE" and len(r["rejection_reasons"]) >= 1
        assert r["provenance"] == "verified_in_roadmap_benchmarks"
    feas_times = [c["hover_time_min"] for c in sw_res["feasible_candidates"]]
    assert feas_times == sorted(feas_times, reverse=True), feas_times
    assert sw_res["best_pack"]["pack_id"] == sw_res["feasible_candidates"][0]["pack_id"]

    # B3: Exact electrical, sag, loss, and endurance identities
    ev_proc = run_cmd([
        *py, bo_script, "evaluate",
        "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
        "--temp-c", "25", "--interconnect-mohm", "0", "--json",
    ])
    assert ev_proc.returncode == 0, ev_proc.stderr
    c3 = parse_strict(ev_proc.stdout)["candidate"]
    assert abs(c3["r_pack_hover_ohm"] - 0.045) < 1e-9, c3["r_pack_hover_ohm"]
    assert abs(c3["v_load_hover_nom_v"] * c3["i_hover_nom_a"] - c3["p_hover_load_w"]) < 1e-2
    assert abs(c3["v_sag_hover_nom_v"] - c3["i_hover_nom_a"] * c3["r_pack_hover_ohm"]) < 1e-3
    assert abs(c3["p_loss_hover_w"] - (c3["i_hover_nom_a"] ** 2) * c3["r_pack_hover_ohm"]) < 1e-2
    t_alt = ((c3["capacity_eff_mah"] / 1000.0) * 0.80 / c3["i_hover_nom_a"]) * 60.0
    assert abs(c3["hover_time_min"] - t_alt) < 2e-2, (c3["hover_time_min"], t_alt)

    # B4: Thermal derating (25 C vs 0 C vs -20 C) + valid thermal_derating_override
    temps = {}
    for tc in (25, 0, -20):
        tp = run_cmd([*py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--temp-c", str(tc), "--json"])
        assert tp.returncode == 0, tp.stderr
        temps[tc] = parse_strict(tp.stdout)["candidate"]
    assert abs(temps[0]["capacity_eff_mah"] / temps[0]["capacity_nom_mah"] - 0.85) < 1e-3
    cap_ratio_cold = temps[-20]["capacity_eff_mah"] / temps[-20]["capacity_nom_mah"]
    assert 0.75 <= cap_ratio_cold <= 0.80, cap_ratio_cold
    assert temps[-20]["r_pack_hover_ohm"] / temps[25]["r_pack_hover_ohm"] >= 2.0
    assert temps[-20]["v_sag_hover_nom_v"] / temps[25]["v_sag_hover_nom_v"] >= 2.0
    assert temps[-20]["hover_time_min"] < temps[0]["hover_time_min"] < temps[25]["hover_time_min"]

    ov_cfg = json.loads(json.dumps(ex_cfg))
    ov_cfg["battery_model"]["thermal_derating_override"] = {"capacity_factor": 0.90, "dcir_multiplier": 1.80}
    ov_res = parse_strict(run_cmd([*py, bo_script, "evaluate", "--config", "-", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"], stdin_text=json.dumps(ov_cfg)).stdout)
    assert abs(ov_res["environment"]["thermal_capacity_factor"] - 0.90) < 1e-6
    assert abs(ov_res["environment"]["thermal_dcir_multiplier"] - 1.80) < 1e-6

    # B5: Gray-box (arXiv:2109.04741) vs DCIR fixed, separate hover/peak R, clamping & extrapolation
    gb_cfg = json.loads(json.dumps(ex_cfg))
    gb_cfg["pack"]["interconnect_mohm"] = 0.0
    gb_cfg["battery_model"]["gray_box"] = {
        "b0_ohm": 0.010,
        "b1_ohm_per_w": 0.0005,
        "b2_ohm_per_ah": -0.001,
        "r_min_ohm": 0.005,
        "calibration_source": "synthetic_verify_test",
        "calibrated_p_cell_range_w": [100.0, 200.0],
    }
    gb_res = parse_strict(run_cmd([*py, bo_script, "evaluate", "--config", "-", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"], stdin_text=json.dumps(gb_cfg)).stdout)
    gc = gb_res["candidate"]
    assert gb_res["model_mode"] == "gray_box_2109_04741"
    exp_rh = max(0.010 + 0.0005 * gc["p_cell_hover_w"] - 0.001 * 4.5, 0.005)
    exp_rp = max(0.010 + 0.0005 * gc["p_cell_peak_w"] - 0.001 * 4.5, 0.005)
    assert abs(gc["r_cell_hover_25c_ohm"] - exp_rh) < 1e-5, (gc["r_cell_hover_25c_ohm"], exp_rh)
    assert abs(gc["r_cell_peak_25c_ohm"] - exp_rp) < 1e-5, (gc["r_cell_peak_25c_ohm"], exp_rp)
    assert gc["r_pack_hover_ohm"] != gc["r_pack_peak_ohm"]
    assert gc["v_sag_hover_nom_v"] != c3["v_sag_hover_nom_v"]
    assert any("outside calibrated range" in w for w in gc["warnings"]), gc["warnings"]

    clamp_proc = run_cmd([
        *py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
        "--gb-b0", "0.002", "--gb-b1", "0.00001", "--gb-b2", "-0.001", "--gb-r-min", "0.008", "--json",
    ])
    assert clamp_proc.returncode == 0, clamp_proc.stderr
    cc = parse_strict(clamp_proc.stdout)["candidate"]
    assert cc["gray_box_clamped_hover"] is True and cc["gray_box_clamped_peak"] is True
    assert abs(cc["r_cell_hover_25c_ohm"] - 0.008) < 1e-6
    assert any("clamped" in w for w in cc["warnings"]), cc["warnings"]

    # B6: Mass fraction chi*(alpha) optimum & sensitivity
    mt_coupled = parse_strict(run_cmd([
        *py, bo_script, "mass-tradeoff",
        "--cell", "p45b", "--structural-mass-fraction", "0.50",
        "--avionics-power-w", "0", "--ideal-no-sag",
        "--chi-min", "0.05", "--chi-max", "0.48", "--steps", "87", "--json",
    ]).stdout)
    opt_c = mt_coupled["numerical_optimum"]["chi"]
    assert abs(mt_coupled["mass_fraction_analysis"]["chi_analytic_opt"] - (1.0 / 3.0)) < 1e-5
    assert abs(opt_c - (1.0 / 3.0)) <= 0.03, opt_c
    sens_c = mt_coupled["sensitivity_around_opt"]
    assert sens_c["minus_10pct"]["hover_time_min"] < sens_c["at_analytic_opt"]["hover_time_min"]
    assert sens_c["plus_10pct"]["hover_time_min"] < sens_c["at_analytic_opt"]["hover_time_min"]

    mt_fixed = parse_strict(run_cmd([
        *py, bo_script, "mass-tradeoff",
        "--cell", "p45b", "--structural-mass-fraction", "0.0",
        "--avionics-power-w", "0", "--ideal-no-sag",
        "--chi-min", "0.05", "--chi-max", "0.90", "--steps", "86", "--json",
    ]).stdout)
    opt_f = mt_fixed["numerical_optimum"]["chi"]
    assert abs(mt_fixed["mass_fraction_analysis"]["chi_analytic_opt"] - (2.0 / 3.0)) < 1e-5
    assert abs(opt_f - (2.0 / 3.0)) <= 0.03, opt_f
    knee_row = min(mt_fixed["rows"], key=lambda r: abs(r["chi"] - (1.0 / 3.0)))
    assert abs(knee_row["numerical_elasticity"] - 0.50) <= 0.03, knee_row

    # B7: Thermal violation & voltage collapse
    hot_proc = run_cmd([
        *py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "4", "--parallel-p", "1",
        "--cell-r-th-c-per-w", "80", "--hover-power-ref-w", "600", "--json",
    ])
    assert hot_proc.returncode == 0, hot_proc.stderr
    hc = parse_strict(hot_proc.stdout)["candidate"]
    assert hc["feasible"] is False and hc["est_cell_temp_c"] > 80.0
    assert any("temp" in r.lower() for r in hc["rejection_reasons"]), hc["rejection_reasons"]

    col_proc = run_cmd([
        *py, bo_script, "evaluate", "--cell", "murata_vtc6", "--cells-s", "3", "--parallel-p", "1",
        "--interconnect-mohm", "800", "--hover-power-ref-w", "800", "--json",
    ])
    assert col_proc.returncode == 0, col_proc.stderr
    clc = parse_strict(col_proc.stdout)["candidate"]
    assert clc["feasible"] is False and clc["verdict"] == "INFEASIBLE"
    assert clc["v_load_hover_nom_v"] >= 0.0
    assert any("collapse" in r.lower() for r in clc["rejection_reasons"]), clc["rejection_reasons"]

    # B8: Custom --cell-json (with chemistry fallback for max_temp_c) & text reports
    custom_cell = {
        "id": "custom_lipo_2200",
        "name": "Test Custom LiPo 2200",
        "chemistry": "lipo",
        "capacity_mah": 2200.0,
        "mass_g": 42.0,
        "i_cont_max_a": 55.0,
        "dcir_mohm_25c": 6.5,
        "source": "synthetic_bench_sheet",
    }
    with tempfile.NamedTemporaryFile("w", suffix=".json", encoding="utf-8", delete=False) as tf:
        json.dump(custom_cell, tf)
        custom_path = tf.name
    try:
        cj_proc = run_cmd([*py, bo_script, "evaluate", "--cell-json", custom_path, "--cells-s", "4", "--parallel-p", "1", "--json"])
        assert cj_proc.returncode == 0, cj_proc.stderr
        cj = parse_strict(cj_proc.stdout)["candidate"]
        assert cj["cell_max_temp_c"] == 60.0 and cj["provenance"] == "user_custom_cell"
        txt_proc = run_cmd([*py, bo_script, "evaluate", "--cell-json", custom_path, "--cells-s", "4", "--parallel-p", "1"])
        assert txt_proc.returncode == 0 and "DCIR Fixed" in txt_proc.stdout
        assert "None" not in txt_proc.stdout and not re.search(r"\b(?:nan|inf|infinity)\b", txt_proc.stdout, flags=re.IGNORECASE)
    finally:
        Path(custom_path).unlink(missing_ok=True)

    # B9: Bidirectional integration with uav_physics_sim.py & powertrain_calc.py (incl. -20 C)
    quad_raw = run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout
    quad_sim = json.loads(quad_raw)
    imp_proc = run_cmd(
        [*py, bo_script, "sweep", "--uav-sim-config", "-", "--cell", "p45b", "--p-min", "1", "--p-max", "3", "--json"],
        stdin_text=quad_raw,
    )
    assert imp_proc.returncode == 0, imp_proc.stderr
    imp_res = parse_strict(imp_proc.stdout)
    meta = imp_res["imported_uav_sim"]
    assert meta["excluded_battery_component"] == "6S 4500mAh LiPo"
    assert meta["excluded_battery_mass_g"] == 620.0
    assert 1.15 < meta["ref_rho_kg_m3"] < 1.21, meta["ref_rho_kg_m3"]
    best_imp = imp_res["best_pack"]
    assert best_imp is not None

    sim_inj = json.loads(quad_raw)
    sim_inj["battery"] = best_imp["compat_battery_blocks"]["uav_physics_sim"]
    for comp in sim_inj["components"]:
        if comp["name"] == "6S 4500mAh LiPo":
            comp["mass_g"] = best_imp["compat_battery_blocks"]["battery_mass_g"]
    trim_proc = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_inj))
    assert trim_proc.returncode == 0, trim_proc.stderr
    assert parse_strict(trim_proc.stdout)["feasible"] is True

    # Cold -20 C compat block validation in both uav_physics_sim.py and powertrain_calc.py
    imp_cold = parse_strict(run_cmd(
        [*py, bo_script, "sweep", "--uav-sim-config", "-", "--cell", "p50b,ampace_jp40", "--p-min", "2", "--p-max", "3", "--temp-c", "-20", "--json"],
        stdin_text=quad_raw,
    ).stdout)
    cold_best = imp_cold["best_pack"]
    assert cold_best is not None
    cblk = cold_best["compat_battery_blocks"]
    assert "k_C" in cblk["thermal_dod_note"] and cblk["uav_physics_sim"]["dod"] < 0.80

    sim_cold = json.loads(quad_raw)
    sim_cold["battery"] = cblk["uav_physics_sim"]
    for comp in sim_cold["components"]:
        if comp["name"] == "6S 4500mAh LiPo":
            comp["mass_g"] = cblk["battery_mass_g"]
    assert run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_cold)).returncode == 0

    pt_ex = json.loads(run_cmd([*py, pt_script, "--example"]).stdout)
    pt_ex["battery"] = cblk["powertrain_calc"]
    pt_ex["battery_mass_g"] = cblk["battery_mass_g"]
    pt_cold = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_ex))
    assert pt_cold.returncode == 0, pt_cold.stderr

    # B10: Strict error rejection (exit 2, Error: in stderr, no Traceback)
    bad_nan_cfg = json.dumps(ex_cfg).replace("820.0", "NaN", 1)
    bad_partial_gb = json.loads(json.dumps(ex_cfg))
    bad_partial_gb["battery_model"]["gray_box"] = {"b0_ohm": 0.01, "b1_ohm_per_w": 0.001}
    bad_rmin_gb = json.loads(json.dumps(ex_cfg))
    bad_rmin_gb["battery_model"]["gray_box"] = {"b0_ohm": 0.01, "b1_ohm_per_w": 0.0, "b2_ohm_per_ah": 0.0, "r_min_ohm": 0.0}
    bad_alpha_cfg = json.loads(json.dumps(ex_cfg))
    bad_alpha_cfg["airframe"]["structural_mass_fraction"] = 0.9
    bad_therm_partial = json.loads(json.dumps(ex_cfg))
    bad_therm_partial["battery_model"]["thermal_derating_override"] = {"capacity_factor": 0.8}
    bad_therm_rng = json.loads(json.dumps(ex_cfg))
    bad_therm_rng["battery_model"]["thermal_derating_override"] = {"capacity_factor": 1.2, "dcir_multiplier": 1.0}
    bad_no_bat_sim = json.loads(quad_raw)
    bad_no_bat_sim["components"] = [c for c in bad_no_bat_sim["components"] if c["name"] != "6S 4500mAh LiPo"]

    bad_cases: list[tuple[list[str], str | None]] = [
        (["evaluate", "--cell", "p45b", "--temp-c", "nan"], None),
        (["evaluate", "--cell", "p45b", "--temp-c", "inf"], None),
        (["evaluate", "--cell", "p45b", "--temp-c", "-100"], None),
        (["evaluate", "--cell", "p45b", "--dry-mass-g", "-10"], None),
        (["evaluate", "--cell", "p45b", "--dod", "1.5"], None),
        (["evaluate", "--cell", "nonexistent_cell"], None),
        (["evaluate", "--cell", "p45b", "--gb-b0", "0.01"], None),
        (["evaluate", "--cell", "p45b", "--gb-b0", "0.01", "--gb-b1", "0", "--gb-b2", "0", "--gb-r-min", "0"], None),
        (["sweep", "--s-min", "0", "--s-max", "4"], None),
        (["sweep", "--s-min", "6", "--s-max", "4"], None),
        (["sweep", "--config", "/nonexistent/battery.json"], None),
        (["sweep", "--config", "-"], bad_nan_cfg),
        (["sweep", "--config", "-"], "[]"),
        (["sweep", "--config", "-"], json.dumps(bad_partial_gb)),
        (["sweep", "--config", "-"], json.dumps(bad_rmin_gb)),
        (["sweep", "--config", "-"], json.dumps(bad_alpha_cfg)),
        (["sweep", "--config", "-"], json.dumps(bad_therm_partial)),
        (["sweep", "--config", "-"], json.dumps(bad_therm_rng)),
        (["sweep", "--uav-sim-config", "-"], json.dumps(bad_no_bat_sim)),
        (["mass-tradeoff", "--structural-mass-fraction", "-0.1"], None),
        (["mass-tradeoff", "--structural-mass-fraction", "0.9"], None),
        (["mass-tradeoff", "--structural-mass-fraction", "0.5", "--chi-min", "0.1", "--chi-max", "0.5"], None),
        (["mass-tradeoff", "--chi-min", "0.4", "--chi-max", "0.4"], None),
        # Wave 1 regressions (P0-10, P0-11, P1-20)
        (["sweep", "--s-min", "1", "--s-max", "100000000"], None),
        (["mass-tradeoff", "--steps", "100000000"], None),
        (
            ["evaluate", "--config", "-"],
            json.dumps({
                **ex_cfg,
                "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 1e-200, "coaxial": False, "prop_efficiency": 0.65},
            }),
        ),
        (
            ["evaluate", "--config", "-"],
            json.dumps({
                **ex_cfg,
                "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 7.0, "coaxial": "false", "prop_efficiency": 0.65},
            }),
        ),
        # Wave 4 (P2-05): switching from momentum_disk to reference_hover requires --ref-mass-g
        (
            ["evaluate", "--config", "-", "--hover-power-ref-w", "250"],
            json.dumps({
                **ex_cfg,
                "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 10.0, "coaxial": False, "prop_efficiency": 0.65},
            }),
        ),
    ]
    for bad_args, bad_stdin in bad_cases:
        bp = run_cmd([*py, bo_script, *bad_args], stdin_text=bad_stdin)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )

    # Wave 4 (P2-05): momentum_disk + --hover-power-ref-w WITH --ref-mass-g succeeds cleanly
    md_ok = run_cmd(
        [*py, bo_script, "evaluate", "--config", "-", "--hover-power-ref-w", "250", "--ref-mass-g", "5000", "--json"],
        stdin_text=json.dumps({
            **ex_cfg,
            "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 10.0, "coaxial": False, "prop_efficiency": 0.65},
        }),
    )
    assert md_ok.returncode == 0, md_ok.stderr
    parse_strict(md_ok.stdout)


def check_fixed_wing_vtol() -> None:
    py = [sys.executable, "-B"]
    fw_script = str(ROOT / "skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py")
    neg_zero_re = re.compile(r"-0\.0+(?:e[+-]?\d+)?\b", flags=re.IGNORECASE)

    def parse_strict(raw: str, label: str = "json") -> dict[str, Any]:
        return parse_strict_json(raw, label)

    # FW1: Closed-form analytical identities & stall-limit flags
    ratio_3_14 = 3.0 ** 0.25
    fw_ex_raw = run_cmd([*py, fw_script, "example", "--preset", "fixed_wing_mapping"]).stdout
    qp_ex_raw = run_cmd([*py, fw_script, "example", "--preset", "quadplane_mapping"]).stdout
    fw_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--json"]).stdout, "FW1_fw")
    qp_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--json"]).stdout, "FW1_qp")
    for label, res in (("fw", fw_res), ("qp", qp_res)):
        a = res["aerodynamics"]
        exp_cl_r = math.sqrt(a["cd0_eff"] / a["induced_k"])
        exp_cl_e = math.sqrt(3.0 * a["cd0_eff"] / a["induced_k"])
        exp_ld_max = 1.0 / (2.0 * math.sqrt(a["induced_k"] * a["cd0_eff"]))
        assert abs(a["cl_range"] - exp_cl_r) / exp_cl_r < 1e-4, (label, a["cl_range"], exp_cl_r)
        assert abs(a["cl_endurance"] - exp_cl_e) / exp_cl_e < 1e-4, (label, a["cl_endurance"], exp_cl_e)
        assert abs(a["ld_max"] - exp_ld_max) / exp_ld_max < 1e-4, (label, a["ld_max"], exp_ld_max)
        assert abs(a["ratio_v_ld_max_to_v_min_power"] - ratio_3_14) / ratio_3_14 < 1e-4, label
        assert abs(a["ratio_v_carson_to_v_ld_max"] - ratio_3_14) / ratio_3_14 < 1e-4, label
    assert fw_res["aerodynamics"]["min_power_stall_limited"] is False
    assert qp_res["aerodynamics"]["min_power_stall_limited"] is True

    # FW2: Paired comparison Fixed-Wing vs QuadPlane (same mass/wing/pack)
    cmp_proc = run_cmd([*py, fw_script, "compare", "--preset", "quadplane_mapping", "--json"])
    assert cmp_proc.returncode == 0, cmp_proc.stderr
    cmp_res = parse_strict(cmp_proc.stdout, "FW2")
    fw_c, qp_c = cmp_res["fixed_wing"], cmp_res["quadplane"]
    assert qp_c["aerodynamics"]["cd0_eff"] > fw_c["aerodynamics"]["cd0_eff"]
    assert qp_c["aerodynamics"]["ld_max"] < fw_c["aerodynamics"]["ld_max"]
    assert qp_c["aerodynamics"]["cruise"]["ld"] < fw_c["aerodynamics"]["cruise"]["ld"]
    assert qp_c["aerodynamics"]["cruise"]["p_elec_total_w"] > fw_c["aerodynamics"]["cruise"]["p_elec_total_w"]
    assert fw_c["energy_budget"]["phases_wh"]["hover_wh"] == 0.0
    assert fw_c["energy_budget"]["phases_wh"]["transition_wh"] == 0.0
    assert qp_c["energy_budget"]["phases_wh"]["hover_wh"] > 0.0
    assert qp_c["energy_budget"]["phases_wh"]["transition_wh"] > 0.0
    assert qp_c["energy_budget"]["max_range_km"] < fw_c["energy_budget"]["max_range_km"]
    assert qp_c["energy_budget"]["max_cruise_time_min"] < fw_c["energy_budget"]["max_cruise_time_min"]

    # Wave 4 (P2-04): explicit --hover-time-s 0 --transition-time-s 0 must NOT be overwritten
    for pr in ("quadplane_mapping", "fixed_wing_mapping"):
        cmp0_p = run_cmd([*py, fw_script, "compare", "--preset", pr, "--hover-time-s", "0", "--transition-time-s", "0", "--json"])
        assert cmp0_p.returncode == 0, cmp0_p.stderr
        cmp0 = parse_strict(cmp0_p.stdout, f"W4_P2_04_{pr}")
        assert cmp0["quadplane"]["energy_budget"]["phases_wh"]["hover_wh"] == 0.0, (pr, cmp0["quadplane"]["energy_budget"]["phases_wh"])
        assert cmp0["quadplane"]["energy_budget"]["phases_wh"]["transition_wh"] == 0.0, (pr, cmp0["quadplane"]["energy_budget"]["phases_wh"])
    cmp_fw_def = parse_strict(run_cmd([*py, fw_script, "compare", "--preset", "fixed_wing_mapping", "--json"]).stdout, "W4_P2_04_fw_def")
    assert cmp_fw_def["quadplane"]["energy_budget"]["phases_wh"]["hover_wh"] > 0.0
    assert cmp_fw_def["quadplane"]["energy_budget"]["phases_wh"]["transition_wh"] > 0.0

    # Wave 4 (P3-01): SM=-0.00% must format without negative sign
    sm_neg0_p = run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--x-cg-m", "0.101001", "--x-np-m", "0.101", "--json"])
    assert sm_neg0_p.returncode == 0, sm_neg0_p.stderr
    parse_strict(sm_neg0_p.stdout, "W4_P3_01_sm")

    # FW3: Benchmark QuadPlane (5.75 kg / 2.394 m class) + autopilot params & ROC
    assert qp_res["verdict"] == "PASS", qp_res
    assert qp_res["feasible"] is True
    qpa = qp_res["aerodynamics"]
    qpc = qpa["cruise"]
    qpp = qp_res["autopilot_params"]
    qp_blk = qp_res["quadplane"]
    assert 8.0 <= qpa["v_stall_ms"] <= 14.0, qpa["v_stall_ms"]
    assert qpc["airspeed_ms"] >= 1.25 * qpa["v_stall_ms"]
    assert qpp["px4"]["VT_ARSP_TRANS"] >= 1.20 * qpa["v_stall_ms"]
    assert qpp["px4"]["VT_ARSP_BLEND"] <= qpp["px4"]["VT_ARSP_TRANS"]
    assert qpa["v_stall_ms"] < qpp["ardupilot"]["Q_ASSIST_SPEED"] < qpp["px4"]["VT_ARSP_TRANS"]
    assert qpp["ardupilot"]["Q_ENABLE"] == 1
    assert abs(qpp["ardupilot"]["AIRSPEED_CRUISE"] - round(qpc["airspeed_ms"], 2)) < 1e-6
    assert qpp["ardupilot"]["Q_TRANS_FAIL"] > 15.0
    assert qp_blk["twr_hover"] >= 1.8
    exp_roc = (
        qp_res["cruise_power_check"]["p_prop_elec_max_w"] * qpc["eta_cruise_total"] - qpc["p_aero_w"]
    ) / qp_res["geometry"]["weight_n"]
    assert abs(qp_res["cruise_power_check"]["est_climb_rate_ms"] - exp_roc) < 1e-5
    for key in ("cd0_clean", "oswald_e", "cl_max", "delta_cd0_boom", "delta_cd0_lift_rotors", "ld_sensitivity_delta"):
        assert key in qp_res["assumptions_provenance"], key

    # FW4: Windmilling drag ordering (Mathur & Atkins arXiv:2301.12316)
    state_results = {}
    for st in ("stopped_aligned", "stopped_random", "windmilling"):
        sp = run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--lift-rotor-state", st, "--json"])
        assert sp.returncode == 0, sp.stderr
        state_results[st] = parse_strict(sp.stdout, f"FW4_{st}")
    al, rn, wm = state_results["stopped_aligned"], state_results["stopped_random"], state_results["windmilling"]
    assert al["aerodynamics"]["cd0_eff"] < rn["aerodynamics"]["cd0_eff"] < wm["aerodynamics"]["cd0_eff"]
    assert al["aerodynamics"]["cruise"]["p_elec_total_w"] < rn["aerodynamics"]["cruise"]["p_elec_total_w"] < wm["aerodynamics"]["cruise"]["p_elec_total_w"]
    assert al["aerodynamics"]["ld_max"] > rn["aerodynamics"]["ld_max"] > wm["aerodynamics"]["ld_max"]
    assert al["energy_budget"]["max_range_km"] > rn["energy_budget"]["max_range_km"] > wm["energy_budget"]["max_range_km"]
    assert any("windmilling" in w.lower() and "2301.12316" in w for w in wm["warnings"]), wm["warnings"]

    # FW5: +/-4 L/D sensitivity band & layouts (Westcott et al. arXiv:2609.07665) + clamp
    band = qp_blk["ld_sensitivity_band"]
    assert abs(band["ld_pessimistic"] - max(1.0, qpc["ld"] - 4.0)) < 1e-6
    assert abs(band["ld_optimistic"] - (qpc["ld"] + 4.0)) < 1e-6
    assert band["p_elec_cruise_pessimistic_w"] > band["p_elec_cruise_nominal_w"] > band["p_elec_cruise_optimistic_w"]
    assert band["max_range_km_pessimistic"] < band["max_range_km_nominal"] < band["max_range_km_optimistic"]

    furu_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--lift-rotor-layout", "furu_short_boom", "--json"]).stdout, "FW5_furu")
    assert any("cyclic" in w.lower() and "2609.07665" in w for w in furu_res["warnings"]), furu_res["warnings"]
    inv_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--lift-rotor-layout", "rear_inverted", "--json"]).stdout, "FW5_inv")
    assert any("-4 l/d" in w.lower() and "2609.07665" in w for w in inv_res["warnings"]), inv_res["warnings"]

    low_ld_cfg = json.loads(qp_ex_raw)
    low_ld_cfg["aerodynamics"]["cd0_clean"] = 0.25
    low_ld_cfg["quadplane"]["delta_cd0_boom"] = 0.08
    low_ld_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(low_ld_cfg)).stdout, "FW5_clamp")
    low_band = low_ld_res["quadplane"]["ld_sensitivity_band"]
    assert low_band["ld_pessimistic"] == 1.0 and low_band["ld_pessimistic_clamped"] is True

    # FW6: Exact 4-phase energy conservation across modes & reserve_mode
    def assert_energy_conserved(res: dict[str, Any], label: str) -> None:
        eb = res["energy_budget"]
        ph = eb["phases_wh"]
        s_phases = ph["hover_wh"] + ph["transition_wh"] + ph["cruise_wh"] + ph["reserve_wh"]
        assert abs(s_phases - eb["mission_total_wh"]) < 1e-6, (label, s_phases, eb["mission_total_wh"])
        assert abs((s_phases + eb["energy_margin_wh"]) - eb["pack_energy_usable_wh"]) < 1e-6, (label, s_phases, eb)
        pct_sum = sum(eb["phases_pct_of_mission"].values())
        assert abs(pct_sum - 100.0) < 1e-4, (label, pct_sum)

    for preset in ("fixed_wing_mapping", "quadplane_mapping"):
        base_raw = fw_ex_raw if preset == "fixed_wing_mapping" else qp_ex_raw
        for rmode in ("fraction", "time"):
            for target_spec in ({}, {"cruise_time_min": 20.0}, {"target_range_km": 15.0}):
                c6 = json.loads(base_raw)
                c6["mission"]["reserve_mode"] = rmode
                if rmode == "time":
                    c6["mission"]["reserve_cruise_min"] = 5.0
                    c6["mission"]["reserve_hover_s"] = 20.0 if preset == "quadplane_mapping" else 0.0
                c6["mission"].update(target_spec)
                r6 = parse_strict(
                    run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(c6)).stdout,
                    f"FW6_{preset}_{rmode}",
                )
                assert_energy_conserved(r6, f"{preset}_{rmode}_{target_spec}")

    over_res = parse_strict(
        run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--cruise-time-min", "200", "--json"]).stdout,
        "FW6_over",
    )
    assert over_res["verdict"] == "REDESIGN" and over_res["energy_budget"]["energy_margin_wh"] < 0.0
    assert_energy_conserved(over_res, "FW6_over")

    # FW7: Viability, safety, C-rate, headwind>=V_cruise, SM, V_ht/V_vt, low Re
    qp_minp = parse_strict(
        run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--cruise-mode", "min_power", "--json"]).stdout,
        "FW7_minp",
    )
    assert qp_minp["aerodynamics"]["min_power_stall_limited"] is True
    assert qp_minp["verdict"] == "REDESIGN" and qp_minp["feasible"] is False

    sm_low = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--x-cg-m", "0.088", "--x-np-m", "0.095", "--json"]).stdout, "FW7_sm_low")
    assert any("5%" in w for w in sm_low["warnings"]), sm_low["warnings"]
    sm_hi = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--x-cg-m", "0.030", "--x-np-m", "0.095", "--json"]).stdout, "FW7_sm_hi")
    assert any("20%" in w for w in sm_hi["warnings"]), sm_hi["warnings"]
    sm_neg = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--x-cg-m", "0.105", "--x-np-m", "0.095", "--json"]).stdout, "FW7_sm_neg")
    assert sm_neg["verdict"] == "REDESIGN"

    low_twr_cfg = json.loads(qp_ex_raw)
    low_twr_cfg["quadplane"]["max_thrust_per_lift_motor_n"] = 18.0
    assert parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(low_twr_cfg)).stdout, "FW7_twr")["verdict"] == "REDESIGN"

    low_pwr_cfg = json.loads(fw_ex_raw)
    low_pwr_cfg["cruise_propulsion"]["max_elec_power_w"] = 40.0
    assert parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(low_pwr_cfg)).stdout, "FW7_pwr")["verdict"] == "REDESIGN"

    # Battery c_rating_cont: hover fail -> REDESIGN; trans-only exceed -> CAUTION
    c_fail_cfg = json.loads(qp_ex_raw)
    c_fail_cfg["battery"]["c_rating_cont"] = 2.0
    c_fail_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(c_fail_cfg)).stdout, "FW7_cfail")
    assert c_fail_res["verdict"] == "REDESIGN" and c_fail_res["energy_budget"]["c_rates"]["status"] == "FAIL"

    c_warn_cfg = json.loads(qp_ex_raw)
    c_warn_cfg["battery"]["c_rating_cont"] = 3.2
    c_warn_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(c_warn_cfg)).stdout, "FW7_cwarn")
    assert c_warn_res["verdict"] == "CAUTION" and c_warn_res["energy_budget"]["c_rates"]["status"] == "CAUTION"

    # Headwind >= V_cruise edge case (no NaN/Inf, micro-detail cruise_wh=0 & planned_cruise_time_min=0)
    hw_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--headwind-ms", "20", "--json"]).stdout, "FW7_hw")
    assert hw_res["aerodynamics"]["cruise"]["groundspeed_ms"] == 0.0
    assert hw_res["energy_budget"]["max_range_km"] == 0.0
    hw_tgt = parse_strict(
        run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--headwind-ms", "20", "--target-range-km", "10", "--json"]).stdout,
        "FW7_hwtgt",
    )
    assert hw_tgt["verdict"] == "REDESIGN"
    assert hw_tgt["energy_budget"]["phases_wh"]["cruise_wh"] == 0.0
    assert hw_tgt["energy_budget"]["planned_cruise_time_min"] == 0.0
    assert_energy_conserved(hw_tgt, "FW7_hwtgt")

    # Low Reynolds & out-of-range tail volumes
    re_cfg = json.loads(fw_ex_raw)
    re_cfg["airframe"]["wingspan_m"] = 0.80
    re_cfg["airframe"]["wing_area_m2"] = 0.06
    re_cfg["airframe"]["mass_kg"] = 0.50
    re_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(re_cfg)).stdout, "FW7_re")
    assert re_res["aerodynamics"]["cruise"]["low_reynolds_warning"] is True
    assert re_res["stability"]["empennage_status"] == "OUT_OF_RANGE"

    # FW8: speed-sweep, ISA altitude scaling, and headwind invariance of L/D
    sw_proc = run_cmd([*py, fw_script, "speed-sweep", "--preset", "fixed_wing_mapping", "--v-min-ms", "8", "--v-max-ms", "22", "--step-ms", "0.5", "--json"])
    assert sw_proc.returncode == 0, sw_proc.stderr
    sw_res = parse_strict(sw_proc.stdout, "FW8_sw")
    rs = sw_res["reference_speeds_ms"]
    assert abs(sw_res["sweep_extrema"]["min_p_aero_row"]["airspeed_ms"] - rs["v_min_power_ms"]) <= 0.6
    assert abs(sw_res["sweep_extrema"]["max_ld_row"]["airspeed_ms"] - rs["v_ld_max_ms"]) <= 0.6

    alt_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--altitude-m", "2500", "--json"]).stdout, "FW8_alt")
    rho_ratio = alt_res["environment"]["rho_kg_m3"] / fw_res["environment"]["rho_kg_m3"]
    exp_stall_ratio = 1.0 / math.sqrt(rho_ratio)
    act_stall_ratio = alt_res["aerodynamics"]["v_stall_ms"] / fw_res["aerodynamics"]["v_stall_ms"]
    assert abs(act_stall_ratio - exp_stall_ratio) < 1e-4

    hw5 = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--headwind-ms", "5", "--json"]).stdout, "FW8_hw5")
    assert abs(hw5["aerodynamics"]["cruise"]["ld"] - fw_res["aerodynamics"]["cruise"]["ld"]) < 1e-9
    assert hw5["energy_budget"]["max_range_km"] < fw_res["energy_budget"]["max_range_km"]

    # FW9: Pipe example | analyze --config - --json and text formatting sanity
    pipe_proc = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=qp_ex_raw)
    assert pipe_proc.returncode == 0, pipe_proc.stderr
    parse_strict(pipe_proc.stdout, "FW9_pipe")
    for sub_args in (
        ["analyze", "--preset", "quadplane_mapping"],
        ["speed-sweep", "--preset", "fixed_wing_mapping", "--step-ms", "2"],
        ["compare", "--preset", "quadplane_mapping"],
    ):
        tp = run_cmd([*py, fw_script, *sub_args])
        assert tp.returncode == 0, (sub_args, tp.stderr)
        assert "None" not in tp.stdout
        assert not neg_zero_re.search(tp.stdout), f"Negative zero in text output for {sub_args}"
        assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

    # FW10: Clean error rejection (exit 2, Error: in stderr, no Traceback)
    bad_nan_json = qp_ex_raw.replace('"mass_kg": 5.75', '"mass_kg": NaN')
    bad_conflict_json = json.loads(qp_ex_raw)
    bad_conflict_json["mission"]["cruise_time_min"] = 30.0
    bad_conflict_json["mission"]["target_range_km"] = 20.0
    bad_geom_json = json.loads(fw_ex_raw)
    bad_geom_json["airframe"]["aspect_ratio"] = 12.0
    bad_c_json = json.loads(fw_ex_raw)
    bad_c_json["battery"]["c_rating_cont"] = 0.0

    bad_cases: list[tuple[list[str], str | None]] = [
        (["analyze", "--preset", "quadplane_mapping", "--architecture", "tilt_rotor"], None),
        (["analyze", "--preset", "quadplane_mapping", "--architecture", "tailsitter"], None),
        (["analyze", "--preset", "quadplane_mapping", "--architecture", "unknown_arch"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--aspect-ratio", "0"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--oswald-e", "0"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--oswald-e", "1.2"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--cd0-clean", "0"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--cl-max", "-1"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--mass-kg", "0"], None),
        (["analyze", "--preset", "quadplane_mapping", "--delta-cd0-boom", "-0.01"], None),
        (["analyze", "--preset", "quadplane_mapping", "--ld-sensitivity-delta", "-1"], None),
        (["analyze", "--preset", "quadplane_mapping", "--cruise-time-min", "30", "--target-range-km", "20"], None),
        (["analyze", "--preset", "quadplane_mapping", "--mass-kg", "nan"], None),
        (["analyze", "--preset", "quadplane_mapping", "--headwind-ms", "inf"], None),
        (["analyze", "--config", "/nonexistent/fw.json"], None),
        (["analyze", "--config", "-"], bad_nan_json),
        (["analyze", "--config", "-"], "[]"),
        (["analyze", "--config", "-"], json.dumps(bad_conflict_json)),
        (["analyze", "--config", "-"], json.dumps(bad_geom_json)),
        (["analyze", "--config", "-"], json.dumps(bad_c_json)),
        # Wave 1 regressions (P0-10, P1-21: underflow & text-mode non-finite leak)
        (["analyze", "--cruise-speed-ms", "1e-200"], None),
        (["analyze", "--cruise-speed-ms", "1e-160"], None),
        (["speed-sweep", "--v-min-ms", "1e-200", "--v-max-ms", "1e-200"], None),
        (["analyze", "--wingspan-m", "1e200", "--wing-area-m2", "1.0"], None),
    ]
    for bad_args, stdin_data in bad_cases:
        bp = run_cmd([*py, fw_script, *bad_args], stdin_text=stdin_data)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )

    # Wave 2 regression (P1-03): unified ISA density across all 4 engines at (0, 15C), (3000, 15C), (3000, 35C)
    def _load_mod(name: str, path: str) -> Any:
        sp = importlib.util.spec_from_file_location(name, path)
        assert sp is not None and sp.loader is not None
        m = importlib.util.module_from_spec(sp)
        sp.loader.exec_module(m)
        return m

    sim_s = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    bo_s = str(ROOT / "skills/powertrain-budget/scripts/battery_opt.py")
    pt_s = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")
    m_fw = _load_mod("_w2_fw", fw_script)
    m_sim = _load_mod("_w2_sim", sim_s)
    m_bo = _load_mod("_w2_bo", bo_s)
    m_pt = _load_mod("_w2_pt", pt_s)

    for alt_m, temp_c, exp_local_c in (
        (0.0, 15.0, 15.0),
        (3000.0, 15.0, -4.5),
        (3000.0, 35.0, 15.5),
    ):
        fw_isa = m_fw._compute_isa(alt_m, temp_c)
        r_fw = fw_isa["rho_kg_m3"]
        r_sim = m_sim.isa_air_density(alt_m, temp_c)
        r_bo = m_bo.isa_air_density(alt_m, temp_c)
        r_pt, _ = m_pt.isa_atmosphere(alt_m, temp_c)
        for label_r, val_r in (("sim", r_sim), ("bo", r_bo), ("pt", r_pt)):
            assert abs(r_fw - val_r) < 1e-12, (alt_m, temp_c, label_r, r_fw, val_r)
        assert abs(fw_isa["temp_local_c"] - exp_local_c) < 1e-9, (alt_m, temp_c, fw_isa)
        assert fw_isa["temp_c_convention"] == "sea_level_reference_isa_lapse", fw_isa

        # CLI JSON cross-check across all 4 scripts
        fw_cli = parse_strict(
            run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--altitude-m", str(alt_m), "--temp-c", str(temp_c), "--json"]).stdout,
            f"W2_fw_{alt_m}_{temp_c}",
        )["environment"]
        assert abs(fw_cli["temp_local_c"] - exp_local_c) < 1e-9, fw_cli
        assert fw_cli["temp_c_convention"] == "sea_level_reference_isa_lapse", fw_cli

        sim_cfg_isa = m_sim.get_preset("quad")
        sim_cfg_isa["environment"].update({"altitude_m": alt_m, "temp_c": temp_c})
        sim_cli_rho = json.loads(run_cmd([*py, sim_s, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_cfg_isa)).stdout)["environment"]["rho_kg_m3"]

        bo_cfg_isa = json.loads(run_cmd([*py, bo_s, "example"]).stdout)
        bo_cfg_isa["environment"].update({"altitude_m": alt_m, "temp_c": temp_c})
        bo_cli_rho = json.loads(run_cmd([*py, bo_s, "evaluate", "--config", "-", "--json"], stdin_text=json.dumps(bo_cfg_isa)).stdout)["environment"]["rho_kg_m3"]

        pt_cfg_isa = json.loads(run_cmd([*py, pt_s, "--example"]).stdout)
        pt_cfg_isa.setdefault("environment", {}).update({"altitude_m": alt_m, "temp_c": temp_c})
        pt_cli_rho = json.loads(run_cmd([*py, pt_s, "--config", "-", "--json"], stdin_text=json.dumps(pt_cfg_isa)).stdout)["environment"]["rho_kg_m3"]

        for label_c, cli_rho in (("sim", sim_cli_rho), ("bo", bo_cli_rho), ("pt", pt_cli_rho)):
            assert abs(fw_cli["rho_kg_m3"] - cli_rho) < 1e-4, (alt_m, temp_c, label_c, fw_cli["rho_kg_m3"], cli_rho)

    # Wave 2 regression (P1-04): reject hover/transition override < avionics_power_w
    for ov_key in ("hover_power_elec_override_w", "transition_power_elec_override_w"):
        ov_bad = json.loads(qp_ex_raw)
        ov_bad["quadplane"][ov_key] = 5.0
        bp = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(ov_bad))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (ov_key, bp.returncode, bp.stderr)

    for ov_val in (15.0, 600.0):
        ov_ok = json.loads(qp_ex_raw)
        ov_ok["quadplane"]["hover_power_elec_override_w"] = ov_val
        op = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(ov_ok))
        assert op.returncode == 0, (ov_val, op.stderr)
        ores = parse_strict(op.stdout, f"W2_ov_{ov_val}")
        assert ores["quadplane"]["p_elec_transition_w"] >= 0.0, ores["quadplane"]
        assert ores["energy_budget"]["phases_wh"]["transition_wh"] >= 0.0, ores["energy_budget"]
        assert ores["energy_budget"]["currents_a"]["transition_a"] >= 0.0, ores["energy_budget"]


def check_rf_link_budget() -> None:
    py = [sys.executable, "-B"]
    rf_script = str(ROOT / "skills/rf-link-budget/scripts/rf_link_calc.py")
    neg_zero_re = re.compile(r"-0\.0+(?:e[+-]?\d+)?\b", flags=re.IGNORECASE)

    def parse_strict(raw: str, label: str = "json") -> dict[str, Any]:
        return parse_strict_json(raw, label)

    # RF1: Analytical FSPL identities (ITU-R P.525) & +6.0206 dB per doubling
    def run_json(args: list[str], label: str, stdin_text: str | None = None) -> dict[str, Any]:
        proc = run_cmd([*py, rf_script, *args], stdin_text=stdin_text)
        assert proc.returncode == 0, f"{label} failed ({proc.returncode}): {proc.stderr}"
        return parse_strict(proc.stdout, label)

    r915 = run_json(["analyze", "--freq-mhz", "915", "--distance-km", "1", "--json"], "RF1_915")
    r2400 = run_json(["analyze", "--freq-mhz", "2400", "--distance-km", "1", "--json"], "RF1_2400")
    r915_2k = run_json(["analyze", "--freq-mhz", "915", "--distance-km", "2", "--json"], "RF1_915_2k")
    r1830 = run_json(["analyze", "--freq-mhz", "1830", "--distance-km", "1", "--json"], "RF1_1830")
    fr_schema = run_json(["fresnel", "--freq-mhz", "2400", "--distance-km", "2", "--d1-km", "1", "--json"], "W4_P3_02_fresnel")
    assert fr_schema.get("schema_version") == "1.0", fr_schema
    # Wave 4 (P3-01): near-zero negative warning values must not emit "-0.00 dB" / "-0.00 dBm"
    run_json(["analyze", "--preset", "elrs_915_50hz", "--tx-power-dbm", "20", "--tx-gain-dbi", "10.001", "--tx-cable-loss-db", "0", "--tx-conn-loss-db", "0", "--eirp-limit-dbm", "30", "--region", "fcc", "--json"], "W4_P3_01_rf_eirp")
    assert abs(r915["link_budget"]["fspl_db"] - 91.68) <= 0.05, r915["link_budget"]["fspl_db"]
    assert abs(r2400["link_budget"]["fspl_db"] - 100.05) <= 0.05, r2400["link_budget"]["fspl_db"]
    expected_double = 20.0 * math.log10(2.0)
    assert abs((r915_2k["link_budget"]["fspl_db"] - r915["link_budget"]["fspl_db"]) - expected_double) < 1e-6
    assert abs((r1830["link_budget"]["fspl_db"] - r915["link_budget"]["fspl_db"]) - expected_double) < 1e-6

    # RF2: 1st Fresnel zone, 60% clearance, k=4/3 horizon, obstacles & h_tx==0 ground grazing
    fr24 = run_json(
        ["fresnel", "--freq-mhz", "2400", "--distance-km", "2", "--d1-km", "1", "--tx-height-m", "2", "--rx-height-m", "120", "--json"],
        "RF2_fr24",
    )
    assert abs(fr24["f1_eval_m"] - 7.90296) < 0.02, fr24["f1_eval_m"]
    assert abs(fr24["fresnel_req_eval_m"] - 4.74178) < 0.02, fr24["fresnel_req_eval_m"]
    fr96 = run_json(
        ["fresnel", "--freq-mhz", "9600", "--distance-km", "2", "--d1-km", "1", "--tx-height-m", "2", "--rx-height-m", "120", "--json"],
        "RF2_fr96",
    )
    assert abs((fr96["f1_eval_m"] / fr24["f1_eval_m"]) - 0.5) < 1e-9

    r_eff = (4.0 / 3.0) * 6_371_000.0
    exp_bulge = (1000.0 * 1000.0) / (2.0 * r_eff)
    exp_horizon = (math.sqrt(2.0 * r_eff * 2.0) + math.sqrt(2.0 * r_eff * 120.0)) / 1000.0
    assert abs(fr24["earth_bulge_eval_m"] - exp_bulge) < 1e-6
    assert abs(fr24["radio_horizon_km"] - exp_horizon) < 1e-6

    an_marg = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "2", "--tx-height-m", "10", "--rx-height-m", "10", "--obstacle-distance-km", "1", "--obstacle-height-m", "5", "--json"],
        "RF2_marg",
    )
    assert an_marg["fresnel"]["clearance_status"] == "MARGINAL" and an_marg["verdict"] == "CAUTION", an_marg["fresnel"]

    an_blk = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "2", "--tx-height-m", "10", "--rx-height-m", "10", "--obstacle-distance-km", "1", "--obstacle-height-m", "12", "--json"],
        "RF2_blk",
    )
    assert an_blk["fresnel"]["clearance_status"] == "BLOCKED" and an_blk["verdict"] == "REDESIGN" and an_blk["feasible"] is False

    an_hor = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "60", "--tx-height-m", "2", "--rx-height-m", "10", "--json"],
        "RF2_hor",
    )
    assert an_hor["fresnel"]["horizon_status"] == "BEYOND_HORIZON" and an_hor["verdict"] == "REDESIGN"

    # Ground grazing edge case: h_tx == 0.0 -> grazing_warning=True & clearance_fraction=0.0 (no ZeroDivisionError)
    an_g0 = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "2", "--tx-height-m", "0", "--rx-height-m", "120", "--json"],
        "RF2_g0",
    )
    gg = an_g0["fresnel"]["ground_grazing_check"]
    assert gg["grazing_warning"] is True and gg["clearance_fraction"] == 0.0 and gg["f1_m"] == 0.0
    assert an_g0["verdict"] == "CAUTION"

    # RF3: Exact range <-> margin inversion (atm=0, atm>0, and extreme MAPL dynamic bracketing)
    base_inv = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--json"], "RF3_base")
    d_tgt = base_inv["link_budget"]["max_range_target_km"]
    d_zero = base_inv["link_budget"]["max_range_zero_margin_km"]
    re_tgt = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", f"{d_tgt:.12f}", "--json"], "RF3_re_tgt")
    re_zero = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", f"{d_zero:.12f}", "--json"], "RF3_re_zero")
    assert abs(re_tgt["link_budget"]["fade_margin_db"] - 20.0) < 1e-6
    assert abs(re_zero["link_budget"]["fade_margin_db"] - 0.0) < 1e-6

    atm_inv = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--atm-loss-db-per-km", "0.25", "--json"], "RF3_atm")
    d_atm = atm_inv["link_budget"]["max_range_target_km"]
    assert d_atm < d_tgt
    re_atm = run_json(
        ["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--atm-loss-db-per-km", "0.25", "--distance-km", f"{d_atm:.12f}", "--json"],
        "RF3_re_atm",
    )
    assert abs(re_atm["link_budget"]["fade_margin_db"] - 20.0) < 1e-6

    # Extreme MAPL with atmospheric attenuation (exercises dynamic bisection bracketing)
    ext_inv = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--tx-power-dbm", "60", "--rx-sensitivity-dbm", "-180", "--atm-loss-db-per-km", "0.5", "--json"],
        "RF3_ext",
    )
    d_ext = ext_inv["link_budget"]["max_range_target_km"]
    re_ext = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--tx-power-dbm", "60", "--rx-sensitivity-dbm", "-180", "--atm-loss-db-per-km", "0.5", "--distance-km", f"{d_ext:.12f}", "--json"],
        "RF3_re_ext",
    )
    assert abs(re_ext["link_budget"]["fade_margin_db"] - 20.0) < 1e-6

    # RF4: Profiles provenance, regression OK/MARGINAL/FAIL, and thermal noise (with vs without NF)
    profs = run_json(["profiles", "--json"], "RF4_profs")
    pmap = {p["profile_id"]: p for p in profs["profiles"]}
    expected_ids = {
        "elrs_915_50hz",
        "elrs_2400_50hz",
        "pmddl2450_4mhz_bpsk",
        "doodle_rm2450",
        "crossfire_915",
        "rfd900x",
        "dji_o3_5800",
    }
    assert set(pmap.keys()) == expected_ids, pmap.keys()
    for pid in ("elrs_915_50hz", "elrs_2400_50hz", "pmddl2450_4mhz_bpsk"):
        assert pmap[pid]["provenance"]["rx_sensitivity_dbm"]["status"] == "verified_reference"
    for pid in ("doodle_rm2450", "crossfire_915", "rfd900x", "dji_o3_5800"):
        assert pmap[pid]["provenance"]["rx_sensitivity_dbm"]["status"] == "initial_estimate_verify_datasheet"

    elrs_ok = run_json(["analyze", "--preset", "elrs_915_50hz", "--distance-km", "10", "--rx-height-m", "200", "--json"], "RF4_elrs_ok")
    assert elrs_ok["link_budget"]["margin_status"] == "OK" and elrs_ok["verdict"] == "PASS"
    elrs_fail = run_json(["analyze", "--preset", "elrs_915_50hz", "--distance-km", "30", "--tx-power-dbm", "-10", "--rx-height-m", "200", "--json"], "RF4_elrs_fail")
    assert elrs_fail["link_budget"]["margin_status"] == "FAIL" and elrs_fail["link_budget"]["link_closes"] is False and elrs_fail["verdict"] == "REDESIGN"

    pm_ok = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--json"], "RF4_pm_ok")
    assert pm_ok["link_budget"]["margin_status"] == "OK" and pm_ok["verdict"] == "PASS"
    pm_marg = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "8", "--json"], "RF4_pm_marg")
    assert pm_marg["link_budget"]["margin_status"] == "MARGINAL" and pm_marg["verdict"] == "CAUTION"
    pm_fail = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "15", "--json"], "RF4_pm_fail")
    assert pm_fail["link_budget"]["margin_status"] == "FAIL" and pm_fail["verdict"] == "REDESIGN"

    tn_no_nf = pm_ok["thermal_noise"]
    assert abs(tn_no_nf["ktb_noise_floor_dbm"] - (-107.95)) < 0.05, tn_no_nf
    assert tn_no_nf["effective_noise_floor_dbm"] is None and tn_no_nf["snr_effective_db"] is None
    pm_nf = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--rx-noise-figure-db", "4.0", "--json"], "RF4_pm_nf")
    tn_nf = pm_nf["thermal_noise"]
    assert abs(tn_nf["effective_noise_floor_dbm"] - (tn_nf["ktb_noise_floor_dbm"] + 4.0)) < 1e-9
    assert abs(tn_nf["snr_effective_db"] - (tn_nf["snr_vs_ktb_db"] - 4.0)) < 1e-9

    # RF5: Sensitivity to TX power, gain, losses, polarization, and urban multipath margin
    p_base = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--json"], "RF5_base")
    p_tx3 = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--tx-power-dbm", "33", "--json"], "RF5_tx3")
    p_g3 = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--tx-gain-dbi", "5", "--json"], "RF5_g3")
    p_l2 = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--misc-env-loss-db", "2", "--json"], "RF5_l2")
    assert abs((p_tx3["link_budget"]["eirp_dbm"] - p_base["link_budget"]["eirp_dbm"]) - 3.0) < 1e-9
    assert abs((p_g3["link_budget"]["fade_margin_db"] - p_base["link_budget"]["fade_margin_db"]) - 3.0) < 1e-9
    assert abs((p_l2["link_budget"]["fade_margin_db"] - p_base["link_budget"]["fade_margin_db"]) + 2.0) < 1e-9

    p_lc = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--polarization-mode", "linear_circular", "--json"], "RF5_lc")
    assert abs(p_lc["link_budget"]["polarization_loss_db"] - 10.0 * math.log10(2.0)) < 1e-9
    p_ang = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--polarization-mode", "linear_angle", "--polarization-angle-deg", "60", "--json"], "RF5_ang")
    assert abs(p_ang["link_budget"]["polarization_loss_db"] - 20.0 * math.log10(2.0)) < 1e-9

    p_urb = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "4", "--environment", "urban", "--json"], "RF5_urb")
    assert 20.0 <= p_urb["link_budget"]["fade_margin_db"] < 25.0
    assert p_urb["verdict"] == "CAUTION" and any("1707.04621" in w for w in p_urb["warnings"])

    # RF6: Regulatory EIRP advisories & out-of-ISM frequency handling
    reg_ce = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--region", "ce", "--json"], "RF6_ce")
    assert reg_ce["regulatory"]["exceeds_reference_limit"] is True and reg_ce["verdict"] == "CAUTION"
    reg_fcc_hi = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--region", "fcc", "--tx-gain-dbi", "10", "--json"], "RF6_fcc_hi")
    assert reg_fcc_hi["regulatory"]["exceeds_reference_limit"] is True and reg_fcc_hi["verdict"] == "CAUTION"
    reg_cust = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--eirp-limit-dbm", "28", "--json"], "RF6_cust")
    assert reg_cust["regulatory"]["exceeds_reference_limit"] is True and reg_cust["regulatory"]["reference_eirp_limit_dbm"] == 28.0
    reg_non_ism = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--freq-mhz", "1250", "--distance-km", "5", "--region", "fcc", "--json"], "RF6_non_ism")
    assert reg_non_ism["regulatory"]["ism_band_matched"] is None
    assert reg_non_ism["regulatory"]["reference_eirp_limit_dbm"] is None
    assert reg_non_ism["regulatory"]["exceeds_reference_limit"] is False
    assert any("outside the built-in" in w for w in reg_non_ism["warnings"])

    # RF7: range-sweep monotonicity, example | analyze pipe, and clean text output
    sw = run_json(["range-sweep", "--preset", "pmddl2450_4mhz_bpsk", "--d-min-km", "1", "--d-max-km", "20", "--steps", "10", "--json"], "RF7_sw")
    rows = sw["rows"]
    assert len(rows) == 10
    for i in range(1, len(rows)):
        assert rows[i]["fspl_db"] > rows[i - 1]["fspl_db"]
        assert rows[i]["rx_power_dbm"] < rows[i - 1]["rx_power_dbm"]
        assert rows[i]["fade_margin_db"] < rows[i - 1]["fade_margin_db"]
        assert rows[i]["f1_mid_m"] > rows[i - 1]["f1_mid_m"]

    # Wave 2 regression (P1-05): obstacle beyond current sweep distance must not block short links
    sw_obs = run_json(
        [
            "range-sweep", "--preset", "pmddl2450_4mhz_bpsk",
            "--distance-km", "10", "--obstacle-distance-km", "5", "--obstacle-height-m", "150",
            "--d-min-km", "1", "--d-max-km", "10", "--steps", "10", "--json",
        ],
        "W2_RF_obs",
    )
    obs_rows = sw_obs["rows"]
    assert obs_rows[0]["distance_km"] == 1.0 and obs_rows[0]["verdict"] == "PASS", obs_rows[0]
    for row in obs_rows:
        if row["distance_km"] <= 5.0:
            assert row["clearance_eval_fraction"] > 0.6, row
            assert row["clearance_status"] == "OK", row
            assert row["verdict"] != "REDESIGN", row
        else:
            assert row["clearance_status"] == "BLOCKED", row
            assert row["verdict"] == "REDESIGN", row

    ex_proc = run_cmd([*py, rf_script, "example", "--preset", "dji_o3_5800"])
    assert ex_proc.returncode == 0, ex_proc.stderr
    run_json(["analyze", "--config", "-", "--json"], "RF7_pipe", stdin_text=ex_proc.stdout)

    for sub_args in (
        ["profiles"],
        ["analyze", "--preset", "pmddl2450_4mhz_bpsk"],
        ["range-sweep", "--preset", "pmddl2450_4mhz_bpsk", "--steps", "5"],
        ["fresnel", "--freq-mhz", "2400", "--distance-km", "2"],
        ["coexistence", "--tx-freq-mhz", "1250", "--tx2-freq-mhz", "915", "--separation-m", "0.15"],
    ):
        tp = run_cmd([*py, rf_script, *sub_args])
        assert tp.returncode == 0, (sub_args, tp.stderr)
        assert "None" not in tp.stdout
        assert not neg_zero_re.search(tp.stdout), f"Negative zero in text output for {sub_args}"
        assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

    # RF8: Coexistence (2nd harmonic, IMD3, pure IMD2, near-field, thresholds & checklist)
    co_h2 = run_json(["coexistence", "--tx-freq-mhz", "787.7", "--tx-power-dbm", "27", "--separation-m", "0.2", "--json"], "RF8_h2")
    assert co_h2["verdict"] == "REDESIGN"
    assert any(c["kind"] == "harmonic_2" and c["gnss_band"] == "L1" for c in co_h2["spectral_collisions"])

    co_imd3 = run_json(["coexistence", "--tx-freq-mhz", "1250", "--tx2-freq-mhz", "915", "--tx-power-dbm", "27", "--separation-m", "0.2", "--json"], "RF8_imd3")
    assert co_imd3["verdict"] == "REDESIGN"
    assert any(c["kind"] == "imd3" and c["gnss_band"] == "L1" and abs(c["product_freq_mhz"] - 1585.0) < 1e-6 for c in co_imd3["spectral_collisions"])
    assert any(c["kind"] == "fundamental" and c["gnss_band"] == "L2" for c in co_imd3["spectral_collisions"])

    co_imd2 = run_json(["coexistence", "--tx-freq-mhz", "2480", "--tx2-freq-mhz", "915", "--tx-power-dbm", "20", "--separation-m", "0.5", "--json"], "RF8_imd2")
    assert co_imd2["verdict"] == "REDESIGN"
    assert any(c["kind"] == "imd2" and c["gnss_band"] == "L1" and abs(c["product_freq_mhz"] - 1565.0) < 1e-6 for c in co_imd2["spectral_collisions"])
    assert all(c["kind"] == "imd2" for c in co_imd2["spectral_collisions"])

    co_nf = run_json(["coexistence", "--tx-freq-mhz", "915", "--tx-power-dbm", "20", "--separation-m", "0.02", "--json"], "RF8_nf")
    assert co_nf["near_field"]["near_field_warning"] is True
    chk_blob = " ".join(co_nf["checklist"])
    assert "UBX-MON-RF" in chk_blob and "PESD0402-140" in chk_blob

    co_jam = run_json(
        ["coexistence", "--tx-freq-mhz", "2450", "--tx-power-dbm", "30", "--separation-m", "0.2", "--spurious-rejection-db", "30", "--gnss-jam-threshold-dbm", "-130", "--json"],
        "RF8_jam",
    )
    assert co_jam["verdict"] == "REDESIGN" and co_jam["coupling"]["inband_desense_margin_db"] < 0.0

    # RF9: Clean exit-2 rejection for invalid CLI and JSON inputs
    bad_nan_json = ex_proc.stdout.replace("5800.0", "NaN", 1)
    bad_cases: list[tuple[list[str], str | None]] = [
        (["analyze", "--freq-mhz", "0"], None),
        (["analyze", "--distance-km", "-1"], None),
        (["analyze", "--distance-km", "5", "--obstacle-distance-km", "5"], None),
        (["analyze", "--distance-km", "5", "--obstacle-distance-km", "0"], None),
        (["analyze", "--tx-cable-loss-db", "-0.5"], None),
        (["analyze", "--rx-conn-loss-db", "-1"], None),
        (["analyze", "--polarization-mode", "linear_angle", "--polarization-angle-deg", "85"], None),
        (["analyze", "--polarization-mode", "linear_angle", "--polarization-angle-deg", "-5"], None),
        (["analyze", "--polarization-mode", "matched", "--polarization-loss-db", "1.0"], None),
        (["analyze", "--polarization-mode", "custom"], None),
        (["analyze", "--earth-k-factor", "0"], None),
        (["analyze", "--min-fresnel-clearance", "0"], None),
        (["analyze", "--min-fresnel-clearance", "1.2"], None),
        (["analyze", "--min-margin-db", "25", "--target-margin-db", "20"], None),
        (["analyze", "--bandwidth-hz", "0"], None),
        (["analyze", "--tx-height-m", "-1"], None),
        (["analyze", "--freq-mhz", "nan"], None),
        (["analyze", "--distance-km", "inf"], None),
        (["analyze", "--preset", "elrs_915_50hz", "--config", "-"], ex_proc.stdout),
        (["analyze", "--preset", "unknown_radio"], None),
        (["analyze", "--config", "/nonexistent/rf.json"], None),
        (["analyze", "--config", "-"], bad_nan_json),
        (["analyze", "--config", "-"], "[]"),
        (["range-sweep", "--d-min-km", "10", "--d-max-km", "5"], None),
        (["range-sweep", "--d-min-km", "0", "--d-max-km", "5"], None),
        (["range-sweep", "--steps", "1"], None),
        (["range-sweep", "--step-km", "0"], None),
        (["range-sweep", "--steps", "5", "--step-km", "1"], None),
        (["coexistence", "--separation-m", "0"], None),
        (["coexistence", "--tx-freq-mhz", "0"], None),
        (["coexistence", "--tx2-freq-mhz", "-10"], None),
        (["coexistence", "--spurious-rejection-db", "-5"], None),
        (["coexistence", "--filter-rejection-db", "-1"], None),
        (["coexistence", "--harmonic-guard-mhz", "0"], None),
        (["coexistence", "--max-ant-dim-m", "0"], None),
        (["analyze", "--freq-mhz", "1e308", "--distance-km", "5", "--json"], None),
        (["coexistence", "--tx-freq-mhz", "1e308", "--separation-m", "0.05", "--json"], None),
        # Wave 1 regressions (P0-08, P1-21: overflow, log10 underflow, non-UTF8, text-mode nan/inf)
        (["analyze", "--tx-power-dbm", "4000"], None),
        (["analyze", "--bandwidth-hz", "1e-200", "--noise-temp-k", "1e-200"], None),
        (["coexistence", "--separation-m", "1e-323"], None),
        (["fresnel", "--freq-mhz", "2450", "--distance-km", "1e306"], None),
        (["analyze", "--atm-loss-db-per-km", "1e308", "--distance-km", "10"], None),
        (["coexistence", "--max-ant-dim-m", "1e200"], None),
        (["analyze", "--config", "/bin/ls"], None),
    ]
    p_non_utf8 = subprocess.run(
        [*py, rf_script, "analyze", "--config", "-"],
        input=b"\xff\xfe",
        capture_output=True,
        check=False,
    )
    assert p_non_utf8.returncode == 2 and b"Error:" in p_non_utf8.stderr and b"Traceback" not in p_non_utf8.stderr, (
        p_non_utf8.returncode, p_non_utf8.stderr
    )
    for bad_args, stdin_data in bad_cases:
        bp = run_cmd([*py, rf_script, *bad_args], stdin_text=stdin_data)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )


def check_flight_log_analysis() -> None:
    py = [sys.executable, "-B"]
    la_script = str(ROOT / "skills/flight-log-analysis/scripts/log_analyzer.py")
    neg_zero_re = re.compile(r"-0\.0+(?:e[+-]?\d+)?\b", flags=re.IGNORECASE)

    def reject_const(tok: str) -> Any:
        raise AssertionError(f"Non-finite JSON constant in log_analyzer output: {tok}")

    def parse_strict(raw: str, label: str = "json") -> dict[str, Any]:
        assert not neg_zero_re.search(raw), f"{label}: negative zero found in JSON output"
        return json.loads(raw, parse_constant=reject_const)

    def run_json(args: list[str], label: str, stdin_text: str | None = None) -> dict[str, Any]:
        proc = run_cmd([*py, la_script, *args], stdin_text=stdin_text)
        assert proc.returncode == 0, f"{label} failed ({proc.returncode}): {proc.stderr}"
        return parse_strict(proc.stdout, label)

    def write_csv(path: Path, header: str, rows: list[str]) -> Path:
        path.write_text(header + "\n" + "\n".join(rows) + "\n", encoding="utf-8")
        return path

    # Simple deterministic LCG pseudo-noise helper (zero external deps, reproducible)
    def lcg_noise(n: int, amp: float, seed: int = 12345) -> list[float]:
        state = seed
        out: list[float] = []
        for _ in range(n):
            state = (1103515245 * state + 12345) & 0x7FFFFFFF
            out.append(amp * ((state / 0x3FFFFFFF) - 1.0))
        return out

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)

        # FL1: Nominal healthy unified CSV (all 7 subsystems PASS, quiet gyro tone below amp gate)
        hdr_all = (
            "time_s,gyro_x,gyro_y,gyro_z,rpm,vibe_x,vibe_y,vibe_z,clip_0,"
            "volt,curr,XKF4.SV,XKF4.SP,XKF4.SH,XKF4.SM,XKF4.FS,"
            "RCOU.C1,RCOU.C2,RCOU.C3,RCOU.C4,hdop,nsats,fix_type,rc_rssi,rc_failsafe"
        )
        n_fl1 = 1024
        fs_fl1 = 500.0
        noise_fl1 = lcg_noise(n_fl1, 0.004, seed=42)
        rows_fl1: list[str] = []
        for i in range(n_fl1):
            t = i / fs_fl1
            # Weak 0.03 rad/s residual tone: high SNR vs low noise floor, MUST NOT trigger CAUTION
            gx = 0.03 * math.sin(2.0 * math.pi * 80.0 * t) + noise_fl1[i]
            gy = 0.01 * math.cos(2.0 * math.pi * 80.0 * t) + noise_fl1[(i + 17) % n_fl1]
            gz = 0.005 * noise_fl1[(i + 31) % n_fl1]
            curr = 14.0 + 6.0 * (1.0 if ((i // 128) % 2 == 1) else 0.0)
            volt = 24.6 - 0.040 * curr
            rows_fl1.append(
                f"{t:.6f},{gx:.6f},{gy:.6f},{gz:.6f},4800,5.5,5.2,5.8,0,"
                f"{volt:.4f},{curr:.2f},0.18,0.15,0.12,0.10,0,"
                f"1420,1425,1418,1422,0.9,14,3,95,0"
            )
        fl1_csv = write_csv(td / "fl1_nominal.csv", hdr_all, rows_fl1)
        fl1 = run_json(
            ["analyze", "--csv", str(fl1_csv), "--cells-s", "6", "--chemistry", "lipo", "--fft-size", "512", "--json"],
            "FL1_nominal",
        )
        assert fl1["verdict"] == "PASS" and fl1["flight_ready"] is True, fl1["subsystem_summary"]
        for k, st in fl1["subsystem_summary"].items():
            assert st == "PASS", (k, st, fl1["diagnostics"])

        # FL2: Moderate vibe (22), critical vibe (36), and low vibe (8) + reset-proof clipping (0->3->0->2)
        def make_vibe_csv(name: str, v_amp: float, clips: list[int]) -> Path:
            rows = [f"{i * 0.05:.3f},{v_amp:.2f},{v_amp * 0.8:.2f},{v_amp * 0.9:.2f},{clips[i]}" for i in range(len(clips))]
            return write_csv(td / name, "time_s,vibe_x,vibe_y,vibe_z,clip_0", rows)

        v22 = run_json(["analyze", "--csv", str(make_vibe_csv("v22.csv", 22.0, [0] * 20)), "--json"], "FL2_v22")
        assert v22["subsystems"]["vibe"]["status"] == "CAUTION" and v22["verdict"] == "CAUTION"

        v36 = run_json(["analyze", "--csv", str(make_vibe_csv("v36.csv", 36.0, [0] * 20)), "--json"], "FL2_v36")
        assert v36["subsystems"]["vibe"]["status"] == "FAIL" and v36["flight_ready"] is False

        clips_reset = [0, 0, 1, 3, 3, 0, 0, 2, 2, 2]
        vc = run_json(["analyze", "--csv", str(make_vibe_csv("vclip.csv", 8.0, clips_reset)), "--json"], "FL2_clip_reset")
        vb_c = vc["subsystems"]["vibe"]
        assert vb_c["status"] == "FAIL" and vc["flight_ready"] is False
        assert vb_c["clip_reset_detected"] is True
        assert vb_c["clip_delta_total"] == 5, vb_c
        assert any(d["priority"] == "CRITICAL" and d["code"] == "VIBE_CLIP_DETECTED" for d in vc["diagnostics"])

        # FL3: Pure-stdlib FFT verification
        # (a) 120 Hz @ 1000 Hz with deterministic noise
        n_a = 2048
        fs_a = 1000.0
        nz_a = lcg_noise(n_a, 0.03, seed=77)
        rows_a = [
            f"{i / fs_a:.6f},{0.45 * math.sin(2.0 * math.pi * 120.0 * i / fs_a) + nz_a[i]:.6f},0.0,0.0"
            for i in range(n_a)
        ]
        f3a_csv = write_csv(td / "fl3a.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_a)
        f3a = run_json(["fft", "--csv", str(f3a_csv), "--fft-size", "1024", "--json"], "FL3a_120hz")
        top_a = f3a["fft"]["dominant_peaks"][0]
        assert abs(top_a["freq_hz"] - 120.0) < 0.5, top_a
        assert top_a["snr_db"] > 20.0, top_a
        pr_a = f3a["fft"]["axes"]["gyro_x"]["parseval_ratio"]
        assert 0.7 < pr_a < 1.3, pr_a

        # (b) Off-bin 123.4 Hz parabolic interpolation accuracy (< 0.3 Hz)
        rows_b = [
            f"{i / fs_a:.6f},{0.40 * math.sin(2.0 * math.pi * 123.4 * i / fs_a) + nz_a[i] * 0.3:.6f},0.0,0.0"
            for i in range(n_a)
        ]
        f3b_csv = write_csv(td / "fl3b.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_b)
        f3b = run_json(["fft", "--csv", str(f3b_csv), "--fft-size", "1024", "--json"], "FL3b_offbin")
        assert abs(f3b["fft"]["dominant_peaks"][0]["freq_hz"] - 123.4) < 0.3, f3b["fft"]["dominant_peaks"][0]

        # (c) Noiseless pure sinusoid (verifies LOG_FLOOR & |denom|>1e-12 guards)
        rows_c = [
            f"{i / fs_a:.6f},{0.30 * math.sin(2.0 * math.pi * 125.0 * i / fs_a):.6f},0.0,0.0"
            for i in range(1024)
        ]
        f3c_csv = write_csv(td / "fl3c.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_c)
        f3c = run_json(["fft", "--csv", str(f3c_csv), "--fft-size", "1024", "--json"], "FL3c_noiseless")
        assert abs(f3c["fft"]["dominant_peaks"][0]["freq_hz"] - 125.0) < 0.5

        # (d) Harmonics 1x=90 Hz, 2x=180 Hz, 8x=720 Hz @ 2000 Hz + rpm=5400
        n_d = 2048
        fs_d = 2000.0
        nz_d = lcg_noise(n_d, 0.015, seed=99)
        rows_d: list[str] = []
        for i in range(n_d):
            t = i / fs_d
            sig = (
                0.35 * math.sin(2.0 * math.pi * 90.0 * t)
                + 0.22 * math.sin(2.0 * math.pi * 180.0 * t)
                + 0.14 * math.sin(2.0 * math.pi * 720.0 * t)
                + nz_d[i]
            )
            rows_d.append(f"{t:.6f},{sig:.6f},0.0,0.0,5400")
        f3d_csv = write_csv(td / "fl3d.csv", "time_s,gyro_x,gyro_y,gyro_z,rpm", rows_d)
        f3d = run_json(["fft", "--csv", str(f3d_csv), "--fft-size", "1024", "--json"], "FL3d_harmonics")
        labels_d = {p["harmonic_label"] for p in f3d["fft"]["dominant_peaks"]}
        assert {"1x", "2x", "8x"}.issubset(labels_d), labels_d
        assert f3d["fft"]["interactional_harmonics_detected"] == ["2x", "8x"], f3d["fft"]
        assert any("2308.04326" in d["message"] for d in f3d["diagnostics"])
        ap_rec = f3d["fft"]["notch_recommendations"]["ardupilot"]
        px_rec = f3d["fft"]["notch_recommendations"]["px4"]
        assert ap_rec["INS_HNTCH_MODE"] == 3 and "2606.19929" in ap_rec["mode_rationale"]
        assert abs(ap_rec["INS_HNTCH_FREQ"] - 90.0) < 0.2
        assert ap_rec["INS_HNTCH_HMNCS"] == 131, ap_rec
        assert abs(px_rec["IMU_GYRO_NF0_FRQ"] - 90.0) < 0.2

        # FL4: Battery (a) SoC-detrended pack_ir=0.040 Ohm + no silent 6S + non-positive IR guard; (b) 6S deep sag; (c) constant current
        rows_b4a: list[str] = []
        for i in range(40):
            t = i * 0.5  # 19.5 s span >= 5 s
            curr = 5.0 + 40.0 * (1.0 if ((i // 4) % 2 == 1) else 0.25 if (i % 4 == 0) else 0.0)
            volt = 25.0 - 0.040 * curr - 0.005 * t
            rows_b4a.append(f"{t:.2f},{volt:.5f},{curr:.2f}")
        b4a_csv = write_csv(td / "fl4a.csv", "time_s,volt,curr", rows_b4a)
        b4a_no_s = run_json(["battery", "--csv", str(b4a_csv), "--json"], "FL4a_no_cells")
        bt_a = b4a_no_s["battery"]
        assert bt_a["pack_ir_estimable"] is True
        assert bt_a["pack_ir_method"] == "ols_soc_detrended", bt_a
        assert abs(bt_a["pack_ir_ohm"] - 0.040) < 0.002, bt_a
        assert bt_a["r_squared"] > 0.95, bt_a
        assert bt_a["battery_opt_compat"]["cell_dcir_est_mohm"] is None
        b4a_6s = run_json(["battery", "--csv", str(b4a_csv), "--cells-s", "6", "--json"], "FL4a_6s")
        assert abs(b4a_6s["battery"]["battery_opt_compat"]["cell_dcir_est_mohm"] - (0.040 * 1000.0 / 6.0)) < 0.5

        # Negative IR fixture (voltage rising with current) -> CAUTION & withheld from battery_opt_compat
        rows_neg = [f"{i * 0.5:.2f},{22.0 + 0.02 * (10.0 + (i % 2) * 20.0):.4f},{10.0 + (i % 2) * 20.0:.2f}" for i in range(20)]
        b4neg = run_json(["battery", "--csv", str(write_csv(td / "fl4neg.csv", "time_s,volt,curr", rows_neg)), "--cells-s", "6", "--json"], "FL4_neg_ir")
        assert b4neg["battery"]["status"] == "CAUTION"
        assert b4neg["battery"]["battery_opt_compat"]["pack_ir_ohm"] is None
        assert b4neg["battery"]["battery_opt_compat"]["cell_dcir_est_mohm"] is None

        # (b) 6S deep sag (19.2 V -> 3.20 V/cell < 3.30 V/cell)
        rows_b4b = [f"{i * 0.5:.2f},{22.0 if i < 10 else 19.2:.3f},{15.0 + (i % 3) * 5.0:.2f}" for i in range(20)]
        b4b = run_json(["battery", "--csv", str(write_csv(td / "fl4b.csv", "time_s,volt,curr", rows_b4b)), "--cells-s", "6", "--chemistry", "lipo", "--json"], "FL4b_sag")
        assert b4b["battery"]["status"] == "FAIL" and abs(b4b["battery"]["v_per_cell_min_v"] - 3.2) < 1e-4

        # (c) Constant current (std == 0)
        rows_b4c = [f"{i * 0.5:.2f},23.5,18.0" for i in range(20)]
        b4c = run_json(["battery", "--csv", str(write_csv(td / "fl4c.csv", "time_s,volt,curr", rows_b4c)), "--json"], "FL4c_const_i")
        assert b4c["battery"]["pack_ir_estimable"] is False and b4c["battery"]["pack_ir_ohm"] is None

        # FL5: EKF innovation spike & motor saturation/asymmetry
        rows_fl5 = []
        for i in range(20):
            c1 = 1990 if i < 5 else 1720
            sv = 1.35 if i == 10 else 0.2
            rows_fl5.append(f"{i * 0.1:.2f},{sv},0.1,0.1,0.1,0,{c1},1350,1360,1355")
        fl5 = run_json(
            ["analyze", "--csv", str(write_csv(td / "fl5.csv", "time_s,XKF4.SV,XKF4.SP,XKF4.SH,XKF4.SM,XKF4.FS,RCOU.C1,RCOU.C2,RCOU.C3,RCOU.C4", rows_fl5)), "--json"],
            "FL5_ekf_mot",
        )
        assert fl5["subsystems"]["ekf"]["status"] == "FAIL"
        assert fl5["subsystems"]["motors"]["status"] == "FAIL"
        assert any(d["subsystem"] == "ekf" and "vel_ratio" in d["message"] for d in fl5["diagnostics"])
        assert any(d["subsystem"] == "motors" and "mot_1" in d["message"] for d in fl5["diagnostics"])

        # FL6: GNSS degradation & RC failsafe
        rows_fl6 = [f"{i * 0.2:.2f},4.2,5,2,15,1" for i in range(10)]
        fl6 = run_json(
            ["analyze", "--csv", str(write_csv(td / "fl6.csv", "time_s,hdop,nsats,fix_type,rc_rssi,rc_failsafe", rows_fl6)), "--json"],
            "FL6_gnss_rc",
        )
        assert fl6["subsystems"]["gnss"]["status"] == "FAIL"
        assert fl6["subsystems"]["rc"]["status"] == "FAIL"
        assert fl6["flight_ready"] is False

        # FL7: Multi-CSV --csv-dir equivalence, windowing (--t-start/--t-end), and jitter + gap + duplicate dt==0 resampling
        mdir = td / "multi"
        mdir.mkdir()
        write_csv(mdir / "imu.csv", "time_s,gyro_x,gyro_y,gyro_z", [f"{i / 200.0:.6f},{0.02 * math.sin(2.0 * math.pi * 20.0 * i / 200.0):.6f},0,0" for i in range(256)])
        write_csv(mdir / "vibe.csv", "time_s,vibe_x,vibe_y,vibe_z,clip_0", [f"{i * 0.05:.3f},6.0,5.5,5.8,0" for i in range(26)])
        write_csv(mdir / "bat.csv", "time_s,volt,curr", [f"{i * 0.05:.3f},{24.5 - 0.04 * (10 + (i % 2) * 10):.4f},{10 + (i % 2) * 10:.2f}" for i in range(26)])
        fl7_dir = run_json(["analyze", "--csv-dir", str(mdir), "--fft-size", "128", "--json"], "FL7_dir")
        assert fl7_dir["input_summary"]["mode"] == "multi_csv"
        assert fl7_dir["subsystems"]["vibe"]["status"] == "PASS"
        assert abs(fl7_dir["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 0.002

        fl7_win = run_json(["analyze", "--csv-dir", str(mdir), "--t-start", "0.2", "--t-end", "0.8", "--json"], "FL7_win")
        assert fl7_win["input_summary"]["duration_s"] <= 0.61

        # Nonuniform timestamps with jitter > 10%, gap, and duplicate dt == 0 timestamps
        rows_jit: list[str] = []
        t_cur = 0.0
        for i in range(180):
            if i == 10 or i == 50:
                pass  # duplicate timestamp dt == 0
            elif i == 140:
                t_cur += 0.05  # gap
            else:
                t_cur += 0.004 if (i % 2 == 0) else 0.006  # 20% jitter around 0.005 s
            val = 0.30 * math.sin(2.0 * math.pi * 40.0 * t_cur)
            rows_jit.append(f"{t_cur:.6f},{val:.6f},0.0,0.0")
        fl7_jit = run_json(["fft", "--csv", str(write_csv(td / "fl7_jit.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_jit)), "--fft-size", "128", "--json"], "FL7_jitter")
        assert fl7_jit["fft"]["resampled"] is True
        assert fl7_jit["fft"]["duplicate_timestamps"] >= 2
        assert fl7_jit["fft"]["status"] in ("CAUTION", "FAIL")
        assert any(d["code"] == "FFT_TIMING_JITTER" for d in fl7_jit["diagnostics"])

        # FL8: thresholds catalog provenance & CLI / --config overrides
        thr_cat = run_json(["thresholds", "--json"], "FL8_thr")
        for k, meta in thr_cat["thresholds"].items():
            assert meta["provenance"] in ("verified_reference", "initial_estimate"), (k, meta)
            assert meta.get("unit") and meta.get("formula"), (k, meta)
        v35_csv = make_vibe_csv("v35.csv", 35.0, [0] * 10)
        fl8_cli = run_json(["analyze", "--csv", str(v35_csv), "--vibe-fail-ms2", "40", "--json"], "FL8_cli_ovr")
        assert fl8_cli["subsystems"]["vibe"]["status"] == "CAUTION"
        cfg_file = td / "ovr.json"
        cfg_file.write_text(json.dumps({"vibe_fail_ms2": 40.0, "vibe_caution_ms2": 38.0}), encoding="utf-8")
        fl8_cfg = run_json(["analyze", "--csv", str(v35_csv), "--config", str(cfg_file), "--json"], "FL8_cfg_ovr")
        assert fl8_cfg["subsystems"]["vibe"]["status"] == "PASS"

        # FL9: Human-readable text output & example --csv-template pipe (N=16 < 64 -> NOT_PRESENT)
        tpl = run_cmd([*py, la_script, "example", "--csv-template"])
        assert tpl.returncode == 0, tpl.stderr
        fl9_pipe = run_json(["analyze", "--csv", "-", "--json"], "FL9_pipe", stdin_text=tpl.stdout)
        assert fl9_pipe["subsystems"]["fft"]["status"] == "NOT_PRESENT", fl9_pipe["subsystems"]["fft"]

        for sub_args in (
            ["analyze", "--csv", str(fl1_csv), "--cells-s", "6", "--fft-size", "512"],
            ["fft", "--csv", str(f3d_csv), "--fft-size", "1024"],
            ["battery", "--csv", str(b4a_csv), "--cells-s", "6"],
            ["thresholds"],
            ["example"],
        ):
            tp = run_cmd([*py, la_script, *sub_args])
            assert tp.returncode == 0, (sub_args, tp.stderr)
            assert "None" not in tp.stdout
            assert not neg_zero_re.search(tp.stdout), f"Negative zero in text output for {sub_args}"
            assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

        # FL10: Clean exit-2 rejection for binary stubs, corruption, conflicts & invalid CLI
        ulg_stub = td / "flight.ulg"
        ulg_stub.write_bytes(b"ULog\x01\x12\x35\x00\x00\x00\x00\x00\x00\x00\x00\x00")
        bin_stub = td / "flight.bin"
        bin_stub.write_bytes(b"\xa3\x95\x80" + b"\x00" * 16)
        ragged = write_csv(td / "ragged.csv", "time_s,vibe_x", ["0.0,5.0", "0.1"])
        open_q = td / "open_quote.csv"
        open_q.write_text('time_s,vibe_x\n0.0,"5.0\n', encoding="utf-8")
        nan_csv = write_csv(td / "nan.csv", "time_s,vibe_x", ["0.0,5.0", "0.1,NaN"])
        inf_csv = write_csv(td / "inf.csv", "time_s,vibe_x", ["0.0,5.0", "0.1,inf"])
        str_csv = write_csv(td / "str.csv", "time_s,vibe_x", ["0.0,5.0", "0.1,abc"])
        empty_csv = td / "empty.csv"
        empty_csv.write_text("", encoding="utf-8")
        hdr_only = td / "hdr_only.csv"
        hdr_only.write_text("time_s,vibe_x\n", encoding="utf-8")
        no_ts = write_csv(td / "no_ts.csv", "vibe_x,vibe_y", ["5.0,6.0", "5.1,6.1"])
        back_ts = write_csv(td / "back_ts.csv", "time_s,vibe_x", ["0.0,5.0", "0.2,5.1", "0.1,5.2"])
        zero_dur = write_csv(td / "zero_dur.csv", "time_s,vibe_x", ["1.0,5.0", "1.0,5.2"])

        bad_cases: list[tuple[list[str], str]] = [
            (["analyze", "--csv", str(ulg_stub)], "--log"),
            (["analyze", "--csv", str(bin_stub)], "--log"),
            (["analyze", "--csv", str(ragged)], "Truncated"),
            (["analyze", "--csv", str(open_q)], "CSV"),
            (["analyze", "--csv", str(nan_csv)], "Non-finite"),
            (["analyze", "--csv", str(inf_csv)], "Non-finite"),
            (["analyze", "--csv", str(str_csv)], "Invalid numeric"),
            (["analyze", "--csv", str(empty_csv)], "empty"),
            (["analyze", "--csv", str(hdr_only)], "zero data"),
            (["analyze", "--csv", str(no_ts)], "timestamp"),
            (["analyze", "--csv", str(back_ts)], "Regressive"),
            (["analyze", "--csv", str(zero_dur)], "Zero-duration"),
            (["analyze", "--csv", str(fl1_csv), "--csv-dir", str(mdir)], "mutually exclusive"),
            (["analyze", "--csv", str(fl1_csv), "--t-start", "1.0", "--t-end", "1.0"], "t-start"),
            (["analyze", "--csv", str(fl1_csv), "--motor-pwm-min", "2000", "--motor-pwm-max", "1000"], "motor-pwm-min"),
            (["analyze", "--csv", str(fl1_csv), "--fft-size", "300"], "power of 2"),
            (["analyze", "--csv", str(fl1_csv), "--vibe-caution-ms2", "40", "--vibe-fail-ms2", "20"], "Inverted"),
            (["analyze", "--csv", str(td / "missing.csv")], "not found"),
            (["analyze", "--csv", str(fl1_csv), "--max-rows", "5"], "max-rows"),
        ]
        for bad_args, expected_hint in bad_cases:
            bp = run_cmd([*py, la_script, *bad_args])
            assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
                bad_args, bp.returncode, bp.stderr
            )
            assert expected_hint.lower() in bp.stderr.lower(), (bad_args, expected_hint, bp.stderr)

        # ------------------------------------------------------------------
        # Phase 6b: Pure-struct.pack binary fixture builders (zero committed binaries)
        # ------------------------------------------------------------------
        def run_bytes(args: list[str], data: bytes) -> subprocess.CompletedProcess[bytes]:
            return subprocess.run(
                [*py, la_script, *args],
                input=data,
                capture_output=True,
                check=False,
            )

        def ulog_msg(mtype: str, payload: bytes) -> bytes:
            return struct.pack("<HB", len(payload), ord(mtype)) + payload

        def ulog_hdr(version: int = 1, start_ts_us: int = 0) -> bytes:
            return struct.pack("<7sBQ", b"ULog\x01\x12\x35", version, start_ts_us)

        def ulog_b(compat: bytes = b"\x00" * 8, incompat: bytes = b"\x00" * 8, offsets: tuple[int, int, int] = (0, 0, 0)) -> bytes:
            return ulog_msg("B", compat + incompat + struct.pack("<3Q", *offsets))

        def ulog_f(msg_name: str, fields_def: str) -> bytes:
            return ulog_msg("F", f"{msg_name}:{fields_def}".encode("utf-8"))

        def ulog_a(multi_id: int, msg_id: int, msg_name: str) -> bytes:
            return ulog_msg("A", struct.pack("<BH", multi_id, msg_id) + msg_name.encode("utf-8"))

        def ulog_d(msg_id: int, data: bytes) -> bytes:
            return ulog_msg("D", struct.pack("<H", msg_id) + data)

        def df_fmt(type_id: int, length: int, name: str, fmt_str: str, cols: str) -> bytes:
            return b"\xa3\x95\x80" + struct.pack(
                "<BB4s16s64s",
                type_id,
                length,
                name.encode("ascii"),
                fmt_str.encode("ascii"),
                cols.encode("ascii"),
            )

        def df_msg(type_id: int, payload: bytes) -> bytes:
            return bytes((0xA3, 0x95, type_id)) + payload

        def assert_bad_bin(args: list[str], expected_hint: str, stdin_bytes: bytes | None = None) -> None:
            if stdin_bytes is not None:
                bp_b = run_bytes(args, stdin_bytes)
                rc = bp_b.returncode
                err = bp_b.stderr.decode("utf-8", errors="replace")
            else:
                bp_t = run_cmd([*py, la_script, *args])
                rc = bp_t.returncode
                err = bp_t.stderr
            assert rc == 2 and "Error:" in err and "Traceback" not in err, (args, rc, err)
            assert expected_hint.lower() in err.lower(), (args, expected_hint, err)

        # Common ULog format definitions (exercises trailing ';', char[16], nested struct array, trailing _padding0)
        ulg_common_defs = [
            ulog_f("esc_report", "uint64_t timestamp;float esc_rpm;float esc_voltage;"),
            ulog_f("esc_status", "uint64_t timestamp;uint8_t esc_count;char[16] label;esc_report[4] esc;uint8_t[4] _padding0;"),
            ulog_f("sensor_gyro", "uint64_t timestamp;float x;float y;float z;uint8_t[4] _padding0;"),
            ulog_f("vehicle_imu_status", "uint64_t timestamp;uint32_t[3] accel_clipping;float accel_vibration_metric;"),
            ulog_f("battery_status", "uint64_t timestamp;float voltage_filtered_v;float current_filtered_a;"),
            ulog_f("estimator_status", "uint64_t timestamp;float vel_test_ratio;float pos_test_ratio;float hgt_test_ratio;float mag_test_ratio;uint32_t filter_fault_flags;"),
            ulog_f("actuator_outputs", "uint64_t timestamp;uint32_t noutputs;float[16] output;"),
            ulog_f("actuator_motors", "uint64_t timestamp;float[12] control;"),
            ulog_f("vehicle_gps_position", "uint64_t timestamp;float hdop;uint8_t satellites_used;uint8_t fix_type;"),
            ulog_f("input_rc", "uint64_t timestamp;int32_t rssi;bool rc_failsafe;bool rc_lost;"),
        ]

        # FL11: (a) Nominal 7/7 PASS ULog vs equivalent CSV
        nan_f = float("nan")
        n_u11 = 512
        fs_u11 = 500.0
        nz_u11 = lcg_noise(n_u11, 0.004, seed=42)
        u11_chunks = [ulog_hdr(1, 0), ulog_b(), *ulg_common_defs]
        u11_chunks.extend([
            ulog_a(0, 1, "sensor_gyro"),
            ulog_a(0, 2, "esc_status"),
            ulog_a(0, 3, "vehicle_imu_status"),
            ulog_a(0, 4, "battery_status"),
            ulog_a(0, 5, "estimator_status"),
            ulog_a(0, 6, "actuator_outputs"),
            ulog_a(0, 7, "vehicle_gps_position"),
            ulog_a(0, 8, "input_rc"),
        ])
        csv_u11_rows: list[str] = []
        label16 = b"quad_esc_test".ljust(16, b"\x00")
        for i in range(n_u11):
            t = i / fs_u11
            ts_us = int(round(t * 1e6))
            gx = 0.03 * math.sin(2.0 * math.pi * 80.0 * t) + nz_u11[i]
            gy = 0.01 * math.cos(2.0 * math.pi * 80.0 * t) + nz_u11[(i + 17) % n_u11]
            gz = 0.005 * nz_u11[(i + 31) % n_u11]
            # Strip trailing _padding0 (4 bytes) on sensor_gyro to verify stripped_size acceptance
            u11_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, gx, gy, gz)))
            if i % 16 == 0:
                esc_payload = struct.pack("<QB16s", ts_us, 4, label16)
                for _ in range(4):
                    esc_payload += struct.pack("<Qff", ts_us, 4800.0, 24.0)
                esc_payload += b"\x00" * 4  # include trailing _padding0 to verify full_size acceptance
                u11_chunks.append(ulog_d(2, esc_payload))
                u11_chunks.append(ulog_d(3, struct.pack("<QIIIf", ts_us, 0, 0, 0, 5.4)))
                curr = 14.0 + 6.0 * (1.0 if ((i // 64) % 2 == 1) else 0.0)
                volt = 24.6 - 0.040 * curr
                u11_chunks.append(ulog_d(4, struct.pack("<Qff", ts_us, volt, curr)))
                u11_chunks.append(ulog_d(5, struct.pack("<QffffI", ts_us, 0.18, 0.15, 0.12, 0.10, 0)))
                outs = [1420.0, 1425.0, 1418.0, 1422.0] + [nan_f] * 12
                u11_chunks.append(ulog_d(6, struct.pack("<QI16f", ts_us, 4, *outs)))
                u11_chunks.append(ulog_d(7, struct.pack("<QfBB", ts_us, 0.9, 14, 3)))
                u11_chunks.append(ulog_d(8, struct.pack("<QiBB", ts_us, 95, 0, 0)))
            else:
                curr = 14.0 + 6.0 * (1.0 if ((i // 64) % 2 == 1) else 0.0)
                volt = 24.6 - 0.040 * curr
            csv_u11_rows.append(
                f"{t:.6f},{gx:.6f},{gy:.6f},{gz:.6f},4800,5.4,0,{volt:.4f},{curr:.2f},"
                f"0.18,0.15,0.12,0.10,0,1420,1425,1418,1422,0.9,14,3,95,0"
            )
        # Also add one disarmed actuator_outputs row with noutputs=0 (must be skipped safely)
        u11_chunks.append(ulog_d(6, struct.pack("<QI16f", int(round((n_u11 / fs_u11) * 1e6)), 0, *([nan_f] * 16))))

        u11_path = td / "fl11_nominal.ulg"
        u11_path.write_bytes(b"".join(u11_chunks))
        u11_csv_path = write_csv(
            td / "fl11_nominal.csv",
            "time_s,gyro_x,gyro_y,gyro_z,rpm,vibe_x,clip_0,volt,curr,sv,sp,sh,sm,fs,mot_1,mot_2,mot_3,mot_4,hdop,nsats,fix_type,rc_rssi,rc_failsafe",
            csv_u11_rows,
        )
        u11_res = run_json(["analyze", "--log", str(u11_path), "--cells-s", "6", "--chemistry", "lipo", "--fft-size", "256", "--json"], "FL11_ulg_nom")
        u11_csv = run_json(["analyze", "--csv", str(u11_csv_path), "--cells-s", "6", "--chemistry", "lipo", "--fft-size", "256", "--json"], "FL11_csv_nom")
        assert u11_res["input_summary"]["mode"] == "px4_ulog"
        assert u11_res["verdict"] == "PASS" and u11_res["flight_ready"] is True, u11_res
        for k, st in u11_res["subsystem_summary"].items():
            assert st == "PASS", (k, st, u11_res["diagnostics"])
        assert abs(u11_res["subsystems"]["vibe"]["max_axis_p95_ms2"] - 5.4) < 1e-4
        assert abs(u11_res["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 5e-4, u11_res["subsystems"]["battery"]
        assert abs(u11_res["subsystems"]["battery"]["pack_ir_ohm"] - u11_csv["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        assert u11_res["subsystems"]["motors"]["scale_detected"] == "pwm"
        assert len(u11_res["subsystems"]["motors"]["per_motor"]) == 4

        # FL11(b): actuator_motors fallback with persistent NaN in inactive slots 4..11
        u11b_chunks = [ulog_hdr(1, 0), ulog_b(), ulog_f("actuator_motors", "uint64_t timestamp;float[12] control;"), ulog_a(0, 1, "actuator_motors")]
        for i in range(10):
            ts_us = i * 50_000
            ctrls = [0.45, 0.46, 0.44, 0.45] + [nan_f] * 8
            u11b_chunks.append(ulog_d(1, struct.pack("<Q12f", ts_us, *ctrls)))
        u11b_path = td / "fl11_act_motors.ulg"
        u11b_path.write_bytes(b"".join(u11b_chunks))
        u11b_res = run_json(["analyze", "--log", str(u11b_path), "--json"], "FL11b_act_motors")
        assert u11b_res["subsystems"]["motors"]["status"] == "PASS"
        assert len(u11b_res["subsystems"]["motors"]["per_motor"]) == 4

        # FL11(c): ULog FFT 1x=90 Hz, 2x=180 Hz, 8x=720 Hz @ 2000 Hz + esc_status 5400 RPM
        n_uh = 2048
        fs_uh = 2000.0
        nz_uh = lcg_noise(n_uh, 0.015, seed=99)
        uh_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[0], ulg_common_defs[1], ulg_common_defs[2], ulog_a(0, 1, "sensor_gyro"), ulog_a(0, 2, "esc_status")]
        for i in range(n_uh):
            t = i / fs_uh
            ts_us = int(round(t * 1e6))
            sig = (
                0.35 * math.sin(2.0 * math.pi * 90.0 * t)
                + 0.22 * math.sin(2.0 * math.pi * 180.0 * t)
                + 0.14 * math.sin(2.0 * math.pi * 720.0 * t)
                + nz_uh[i]
            )
            uh_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, sig, 0.0, 0.0)))
            if i % 64 == 0:
                ep = struct.pack("<QB16s", ts_us, 4, label16) + b"".join(struct.pack("<Qff", ts_us, 5400.0, 24.0) for _ in range(4)) + b"\x00" * 4
                uh_chunks.append(ulog_d(2, ep))
        uh_path = td / "fl11_harm.ulg"
        uh_path.write_bytes(b"".join(uh_chunks))
        uh_res = run_json(["fft", "--log", str(uh_path), "--fft-size", "1024", "--json"], "FL11c_harm")
        assert abs(uh_res["fft"]["dominant_peaks"][0]["freq_hz"] - 90.0) < 0.5
        assert uh_res["fft"]["interactional_harmonics_detected"] == ["2x", "8x"], uh_res["fft"]
        assert uh_res["fft"]["notch_recommendations"]["ardupilot"]["INS_HNTCH_MODE"] == 3

        # FL12: ArduPilot DataFlash (.bin) full numerical equivalence vs CSV (all 19 format chars + idempotent FMT 0x80)
        df_chunks = [
            # Self-defining FMT 0x80 (idempotent re-registration)
            df_fmt(0x80, 89, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns"),
            # Non-target messages exercising all 19 format chars (split to respect DataFlash 16-byte Format field)
            df_fmt(1, 3 + 126, "TST1", "bBhHiIqQfdnNZ", "a,b,c,d,e,f,g,h,i,j,k,l,m"),
            df_fmt(11, 3 + 17, "TST2", "cCeELM", "n,o,p,q,r,s"),
            df_fmt(2, 3 + 8 + 1 + 24, "IMU", "QBffffff", "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ"),
            df_fmt(3, 3 + 8 + 1 + 12 + 12, "VIBE", "QBfffIII", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip0,Clip1,Clip2"),
            df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR"),
            df_fmt(5, 3 + 8 + 1 + 8 + 2, "XKF4", "QBccccH", "TimeUS,C,SV,SP,SH,SM,FS"),
            df_fmt(6, 3 + 8 + 16, "RCOU", "QHHHHHHHH", "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8"),
            df_fmt(7, 3 + 8 + 1 + 1 + 1 + 2 + 8, "GPS", "QBBBCLL", "TimeUS,I,Status,NSats,HDop,Lat,Lng"),
            df_fmt(8, 3 + 8 + 1, "RCIN", "QB", "TimeUS,RSSI"),
            df_fmt(9, 3 + 8 + 1 + 4, "ESC", "QBi", "TimeUS,Instance,RPM"),
            df_fmt(10, 3 + 8 + 4, "CTUN", "Qf", "TimeUS,ThO"),
        ]
        # Skipped TST1/TST2 records exercising all 19 DataFlash format chars
        df_chunks.append(df_msg(1, struct.pack("<bBhHiIqQfd4s16s64s", -1, 2, -3, 4, -5, 6, -7, 8, 1.5, 2.5, b"TEST", b"HELLO", b"WORLD")))
        df_chunks.append(df_msg(11, struct.pack("<hHiIiB", -123, 456, -789, 1011, -235000000, 5)))
        n_df = 1024
        fs_df = 1000.0
        nz_df = lcg_noise(n_df, 0.03, seed=77)
        csv_df_rows: list[str] = []
        for i in range(n_df):
            t = i / fs_df
            ts_us = int(round(t * 1e6))
            gx = 0.45 * math.sin(2.0 * math.pi * 120.0 * t) + nz_df[i]
            df_chunks.append(df_msg(2, struct.pack("<QBffffff", ts_us, 0, gx, 0.0, 0.0, 0.0, 0.0, -9.80665)))
            if i % 32 == 0:
                df_chunks.append(df_msg(3, struct.pack("<QBfffIII", ts_us, 0, 5.5, 5.1, 5.8, 0, 0, 0)))
                curr = 10.0 + 12.0 * (1.0 if ((i // 128) % 2 == 1) else 0.0)
                volt = 24.5 - 0.040 * curr
                df_chunks.append(df_msg(4, struct.pack("<QBfff", ts_us, 0, volt, curr, volt)))
                df_chunks.append(df_msg(5, struct.pack("<QBhhhhH", ts_us, 0, 15, 12, 10, 8, 0)))
                df_chunks.append(df_msg(6, struct.pack("<QHHHHHHHH", ts_us, 1420, 1425, 1418, 1422, 0, 0, 0, 0)))
                df_chunks.append(df_msg(7, struct.pack("<QBBBHii", ts_us, 0, 3, 14, 95, -235000000, -466000000)))
                df_chunks.append(df_msg(8, struct.pack("<QB", ts_us, 92)))
                # 4 ESC instances at IDENTICAL TimeUS -> average must be (7100+7200+7200+7300)/4 = 7200 RPM (120 Hz)
                for e_inst, e_rpm in ((0, 7100), (1, 7200), (2, 7200), (3, 7300)):
                    df_chunks.append(df_msg(9, struct.pack("<QBi", ts_us, e_inst, e_rpm)))
                df_chunks.append(df_msg(10, struct.pack("<Qf", ts_us, 0.42)))
            else:
                curr = 10.0 + 12.0 * (1.0 if ((i // 128) % 2 == 1) else 0.0)
                volt = 24.5 - 0.040 * curr
            csv_df_rows.append(
                f"{t:.6f},{gx:.6f},0.0,0.0,7200,5.5,5.1,5.8,0,{volt:.4f},{curr:.2f},0.15,0.12,0.10,0.08,0,1420,1425,1418,1422,0.95,14,3,92,0"
            )
        df_path = td / "fl12_flight.bin"
        df_path.write_bytes(b"".join(df_chunks))
        df_csv_path = write_csv(
            td / "fl12_flight.csv",
            "time_s,gyro_x,gyro_y,gyro_z,rpm,vibe_x,vibe_y,vibe_z,clip_0,volt,curr,sv,sp,sh,sm,fs,mot_1,mot_2,mot_3,mot_4,hdop,nsats,fix_type,rc_rssi,rc_failsafe",
            csv_df_rows,
        )
        df_res = run_json(["analyze", "--log", str(df_path), "--cells-s", "6", "--fft-size", "1024", "--json"], "FL12_df")
        df_csv_res = run_json(["analyze", "--csv", str(df_csv_path), "--cells-s", "6", "--fft-size", "1024", "--json"], "FL12_csv")
        assert df_res["input_summary"]["mode"] == "ardupilot_dataflash"
        assert df_res["input_summary"]["binary_meta"]["skipped_messages_count"] == 2
        assert abs(df_res["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 120.0) < 0.5
        assert abs(df_res["subsystems"]["fft"]["fundamental_hz"]["value"] - 120.0) < 1e-3, df_res["subsystems"]["fft"]["fundamental_hz"]
        assert abs(df_res["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 5e-4
        assert abs(df_res["subsystems"]["battery"]["pack_ir_ohm"] - df_csv_res["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        assert abs(df_res["subsystems"]["ekf"]["channels"]["vel_ratio"]["stats"]["max"] - 0.15) < 1e-5
        assert abs(df_res["subsystems"]["gnss"]["hdop_max"] - 0.95) < 1e-5
        assert len(df_res["subsystems"]["motors"]["per_motor"]) == 4  # C5..C8 == 0 filtered out
        assert df_res["subsystems"]["vibe"]["status"] == "PASS"
        assert df_res["subsystems"]["gnss"]["status"] == "PASS"
        assert df_res["subsystems"]["rc"]["status"] == "PASS"
        # Focused subcommands: battery --log (.ulg/.bin) and fft --log (.bin) parity vs CSV
        u11_bat = run_json(["battery", "--log", str(u11_path), "--cells-s", "6", "--json"], "FL11_bat_sub")
        assert abs(u11_bat["battery"]["pack_ir_ohm"] - u11_csv["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        df_bat = run_json(["battery", "--log", str(df_path), "--cells-s", "6", "--json"], "FL12_bat_sub")
        assert abs(df_bat["battery"]["pack_ir_ohm"] - df_csv_res["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        df_fft = run_json(["fft", "--log", str(df_path), "--fft-size", "1024", "--json"], "FL12_fft_sub")
        assert abs(df_fft["fft"]["dominant_peaks"][0]["freq_hz"] - df_csv_res["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"]) < 0.2

        # FL13: Anomalies (ULog reset-proof clipping parity vs CSV + DataFlash anomalies + legacy fallbacks)
        clips_u13 = [0, 0, 2, 2, 0, 1, 1, 1]
        u13_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[3], ulog_a(0, 1, "vehicle_imu_status")]
        u13_csv_rows: list[str] = []
        for i, cval in enumerate(clips_u13):
            t = i * 0.1
            u13_chunks.append(ulog_d(1, struct.pack("<QIIIf", int(round(t * 1e6)), cval, 0, 0, 6.0)))
            u13_csv_rows.append(f"{t:.2f},6.0,{cval}")
        u13_path = td / "fl13_clip.ulg"
        u13_path.write_bytes(b"".join(u13_chunks))
        u13_res = run_json(["analyze", "--log", str(u13_path), "--json"], "FL13_ulg_clip")
        u13_csv = run_json(["analyze", "--csv", str(write_csv(td / "fl13_clip.csv", "time_s,vibe_x,clip_0", u13_csv_rows)), "--json"], "FL13_csv_clip")
        assert u13_res["subsystems"]["vibe"]["status"] == "FAIL" and u13_res["flight_ready"] is False
        assert u13_res["subsystems"]["vibe"]["clip_delta_total"] == 3 == u13_csv["subsystems"]["vibe"]["clip_delta_total"]
        assert any(d["priority"] == "CRITICAL" and d["code"] == "VIBE_CLIP_DETECTED" for d in u13_res["diagnostics"])

        # DataFlash anomalies + legacy fallbacks (GYR, CURR, NKF4, VIBE.Clip, RSSI.RXRSSI, all-zero RCOU)
        d13_chunks = [
            df_fmt(2, 3 + 8 + 1 + 12, "GYR", "QBfff", "TimeUS,I,GyrX,GyrY,GyrZ"),
            df_fmt(3, 3 + 8 + 12 + 4, "VIBE", "QfffI", "TimeUS,VibeX,VibeY,VibeZ,Clip"),
            df_fmt(4, 3 + 8 + 8, "CURR", "Qff", "TimeUS,Volt,Curr"),
            df_fmt(5, 3 + 8 + 1 + 8 + 2, "NKF4", "QBccccH", "TimeUS,C,SV,SP,SH,SM,FS"),
            df_fmt(6, 3 + 8 + 16, "RCOU", "QHHHHHHHH", "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8"),
            df_fmt(7, 3 + 8 + 1 + 1 + 1 + 2, "GPS", "QBBBC", "TimeUS,I,Status,NSats,HDop"),
            df_fmt(8, 3 + 8 + 4, "RSSI", "Qf", "TimeUS,RXRSSI"),
        ]
        for i in range(10):
            ts_us = i * 100_000
            d13_chunks.append(df_msg(2, struct.pack("<QBfff", ts_us, 0, 0.01, 0.0, 0.0)))
            d13_chunks.append(df_msg(3, struct.pack("<QfffI", ts_us, 7.0, 6.0, 7.5, 0 if i < 5 else 2)))
            d13_chunks.append(df_msg(4, struct.pack("<Qff", ts_us, 22.0, 10.0 + (i % 2) * 5.0)))
            d13_chunks.append(df_msg(5, struct.pack("<QBhhhhH", ts_us, 0, 130 if i == 4 else 10, 10, 10, 10, 1 if i == 4 else 0)))
            d13_chunks.append(df_msg(6, struct.pack("<QHHHHHHHH", ts_us, 0, 0, 0, 0, 0, 0, 0, 0)))  # all-zero RCOU -> NOT_PRESENT
            d13_chunks.append(df_msg(7, struct.pack("<QBBBH", ts_us, 0, 2, 5, 420)))
            d13_chunks.append(df_msg(8, struct.pack("<Qf", ts_us, 0.15)))  # 0.15 -> 15% FAIL
        d13_path = td / "fl13_legacy.bin"
        d13_path.write_bytes(b"".join(d13_chunks))
        d13_res = run_json(["analyze", "--log", str(d13_path), "--json"], "FL13_df_legacy")
        assert d13_res["subsystems"]["vibe"]["status"] == "FAIL"
        assert d13_res["subsystems"]["ekf"]["status"] == "FAIL"
        assert d13_res["subsystems"]["motors"]["status"] == "NOT_PRESENT"
        assert d13_res["subsystems"]["gnss"]["status"] == "FAIL"
        assert d13_res["subsystems"]["rc"]["status"] == "FAIL" and abs(d13_res["subsystems"]["rc"]["rssi_min"] - 15.0) < 1e-3

        # FL14: Multi-instance selection (ULog multi_id & DataFlash I/Inst)
        n_m = 512
        fs_m = 500.0
        u14_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[2], ulg_common_defs[4], ulog_a(0, 1, "sensor_gyro"), ulog_a(1, 2, "sensor_gyro"), ulog_a(0, 3, "battery_status"), ulog_a(1, 4, "battery_status")]
        for i in range(n_m):
            t = i / fs_m
            ts_us = int(round(t * 1e6))
            u14_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, 0.4 * math.sin(2.0 * math.pi * 80.0 * t), 0.0, 0.0)))
            u14_chunks.append(ulog_d(2, struct.pack("<Qfff", ts_us, 0.4 * math.sin(2.0 * math.pi * 140.0 * t), 0.0, 0.0)))
            if i % 16 == 0:
                curr = 10.0 + 10.0 * (1.0 if ((i // 32) % 2 == 1) else 0.0)
                u14_chunks.append(ulog_d(3, struct.pack("<Qff", ts_us, 24.5 - 0.030 * curr, curr)))
                u14_chunks.append(ulog_d(4, struct.pack("<Qff", ts_us, 24.5 - 0.080 * curr, curr)))
        u14_path = td / "fl14_multi.ulg"
        u14_path.write_bytes(b"".join(u14_chunks))
        u14_def = run_json(["analyze", "--log", str(u14_path), "--fft-size", "256", "--json"], "FL14_ulg_def")
        assert abs(u14_def["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 80.0) < 0.8
        assert abs(u14_def["subsystems"]["battery"]["pack_ir_ohm"] - 0.030) < 5e-4
        assert u14_def["input_summary"]["instances_available"]["imu"] == [0, 1]
        u14_i1 = run_json(["analyze", "--log", str(u14_path), "--imu-instance", "1", "--bat-instance", "1", "--fft-size", "256", "--json"], "FL14_ulg_i1")
        assert abs(u14_i1["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 140.0) < 0.8
        assert abs(u14_i1["subsystems"]["battery"]["pack_ir_ohm"] - 0.080) < 5e-4
        assert u14_i1["input_summary"]["instances_selected"]["imu"] == 1
        assert u14_i1["input_summary"]["instances_selected"]["battery"] == 1
        assert_bad_bin(["analyze", "--log", str(u14_path), "--imu-instance", "9"], "not found")

        # DataFlash multi-instance (with legacy no-instance VIBE confirming --imu-instance 1 does not fail)
        d14_chunks = [
            df_fmt(2, 3 + 8 + 1 + 12, "IMU", "QBfff", "TimeUS,I,GyrX,GyrY,GyrZ"),
            df_fmt(3, 3 + 8 + 12, "VIBE", "Qfff", "TimeUS,VibeX,VibeY,VibeZ"),
            df_fmt(4, 3 + 8 + 1 + 8, "BAT", "QBff", "TimeUS,Inst,Volt,Curr"),
        ]
        for i in range(n_m):
            t = i / fs_m
            ts_us = int(round(t * 1e6))
            d14_chunks.append(df_msg(2, struct.pack("<QBfff", ts_us, 0, 0.4 * math.sin(2.0 * math.pi * 80.0 * t), 0.0, 0.0)))
            d14_chunks.append(df_msg(2, struct.pack("<QBfff", ts_us, 1, 0.4 * math.sin(2.0 * math.pi * 140.0 * t), 0.0, 0.0)))
            if i % 16 == 0:
                curr = 10.0 + 10.0 * (1.0 if ((i // 32) % 2 == 1) else 0.0)
                d14_chunks.append(df_msg(3, struct.pack("<Qfff", ts_us, 5.0, 5.0, 5.0)))
                d14_chunks.append(df_msg(4, struct.pack("<QBff", ts_us, 0, 24.5 - 0.030 * curr, curr)))
                d14_chunks.append(df_msg(4, struct.pack("<QBff", ts_us, 1, 24.5 - 0.080 * curr, curr)))
        d14_path = td / "fl14_multi.bin"
        d14_path.write_bytes(b"".join(d14_chunks))
        d14_i1 = run_json(["analyze", "--log", str(d14_path), "--imu-instance", "1", "--bat-instance", "1", "--fft-size", "256", "--json"], "FL14_df_i1")
        assert abs(d14_i1["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 140.0) < 0.8
        assert abs(d14_i1["subsystems"]["battery"]["pack_ir_ohm"] - 0.080) < 5e-4

        # FL15: Partial logs, --log auto-detect (CSV + binary stdin '-'), windowing, human text output
        u15_part = td / "fl15_bat.ulg"
        u15_part_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[4], ulog_a(0, 1, "battery_status")]
        for i in range(12):
            curr = 10.0 + (10.0 if i % 2 else 0.0)
            u15_part_chunks.append(ulog_d(1, struct.pack("<Qff", i * 100_000, 24.5 - 0.040 * curr, curr)))
        u15_part.write_bytes(b"".join(u15_part_chunks))
        u15_res = run_json(["analyze", "--log", str(u15_part), "--json"], "FL15_ulg_part")
        assert u15_res["subsystems"]["battery"]["status"] == "PASS"
        assert u15_res["subsystems"]["fft"]["status"] == "NOT_PRESENT"
        assert u15_res["subsystems"]["vibe"]["status"] == "NOT_PRESENT"

        d15_part = td / "fl15_vibe.bin"
        d15_part_bytes = b"".join([df_fmt(3, 3 + 8 + 12, "VIBE", "Qfff", "TimeUS,VibeX,VibeY,VibeZ")] + [df_msg(3, struct.pack("<Qfff", i * 100_000, 6.0, 6.0, 6.0)) for i in range(10)])
        d15_part.write_bytes(d15_part_bytes)
        d15_res = run_json(["analyze", "--log", str(d15_part), "--json"], "FL15_df_part")
        assert d15_res["subsystems"]["vibe"]["status"] == "PASS"
        assert d15_res["subsystems"]["battery"]["status"] == "NOT_PRESENT"

        # --log auto-detect CSV & binary stdin '-'
        csv_via_log = run_json(["analyze", "--log", str(fl1_csv), "--cells-s", "6", "--fft-size", "512", "--json"], "FL15_csv_via_log")
        assert csv_via_log["input_summary"]["mode"] == "single_csv"
        sp_u = run_bytes(["analyze", "--log", "-", "--cells-s", "6", "--fft-size", "256", "--json"], u11_path.read_bytes())
        assert sp_u.returncode == 0, sp_u.stderr
        assert parse_strict(sp_u.stdout.decode("utf-8"), "FL15_stdin_ulg")["verdict"] == "PASS"
        sp_d = run_bytes(["analyze", "--log", "-", "--cells-s", "6", "--fft-size", "1024", "--json"], df_path.read_bytes())
        assert sp_d.returncode == 0, sp_d.stderr
        assert parse_strict(sp_d.stdout.decode("utf-8"), "FL15_stdin_df")["input_summary"]["mode"] == "ardupilot_dataflash"

        # Time windowing on .ulg and .bin (proves len(col) == len(time_s) with interpolated rpm/throttle)
        uw = run_json(["analyze", "--log", str(u11_path), "--t-start", "0.2", "--t-end", "0.8", "--json"], "FL15_ulg_win")
        assert uw["input_summary"]["duration_s"] <= 0.61
        dw = run_json(["analyze", "--log", str(df_path), "--t-start", "0.2", "--t-end", "0.8", "--json"], "FL15_df_win")
        assert dw["input_summary"]["duration_s"] <= 0.61

        for sub_args in (
            ["analyze", "--log", str(u11_path), "--cells-s", "6", "--fft-size", "256"],
            ["fft", "--log", str(uh_path), "--fft-size", "1024"],
            ["battery", "--log", str(df_path), "--cells-s", "6"],
        ):
            tp = run_cmd([*py, la_script, *sub_args])
            assert tp.returncode == 0, (sub_args, tp.stderr)
            assert "None" not in tp.stdout
            assert not neg_zero_re.search(tp.stdout), sub_args
            assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

        # FL16: Binary fail-closed rejection matrix
        def wb(name: str, data: bytes) -> str:
            p = td / name
            p.write_bytes(data)
            return str(p)

        # ULog bad cases
        u_app_bad = ulog_hdr(1, 0) + ulog_b(incompat=bytes([0x01, 0, 0, 0, 0, 0, 0, 0]), offsets=(999999, 0, 0))
        u_mid_nan = b"".join([
            ulog_hdr(1, 0), ulog_b(), ulg_common_defs[7], ulog_a(0, 1, "actuator_motors"),
            ulog_d(1, struct.pack("<Q12f", 0, 0.5, 0.5, 0.5, 0.5, *([nan_f] * 8))),
            ulog_d(1, struct.pack("<Q12f", 100_000, 0.5, nan_f, 0.5, 0.5, *([nan_f] * 8))),
        ])
        u_ao_var_nan = b"".join([
            ulog_hdr(1, 0), ulog_b(), ulg_common_defs[6], ulog_a(0, 1, "actuator_outputs"),
            ulog_d(1, struct.pack("<QI16f", 0, 4, 1400.0, 1400.0, 1400.0, 1400.0, *([nan_f] * 12))),
            ulog_d(1, struct.pack("<QI16f", 100_000, 2, 1400.0, 1400.0, nan_f, 1400.0, *([nan_f] * 12))),
        ])
        bad_bin_cases: list[tuple[list[str], str, bytes | None]] = [
            # ULog header / framing / flag bits
            (["analyze", "--log", wb("b_magic.ulg", b"NOTULOG1234567890")], "magic", None),
            (["analyze", "--log", wb("b_ver0.ulg", ulog_hdr(0, 0))], "version", None),
            (["analyze", "--log", wb("b_ver2.ulg", ulog_hdr(2, 0))], "version", None),
            (["analyze", "--log", wb("b_shorthdr.ulg", b"ULog\x01\x12\x35\x01")], "Truncated", None),
            (["analyze", "--log", wb("b_trunchdr.ulg", ulog_hdr(1, 0) + b"\x04")], "Truncated", None),
            (["analyze", "--log", wb("b_truncpay.ulg", ulog_hdr(1, 0) + struct.pack("<HB", 20, ord("B")) + b"\x00" * 5)], "Truncated", None),
            (["analyze", "--log", wb("b_bsize.ulg", ulog_hdr(1, 0) + ulog_msg("B", b"\x00" * 39))], "40", None),
            (["analyze", "--log", wb("b_inc02.ulg", ulog_hdr(1, 0) + ulog_b(incompat=bytes([0x02, 0, 0, 0, 0, 0, 0, 0])))], "incompat_flags", None),
            (["analyze", "--log", wb("b_incb1.ulg", ulog_hdr(1, 0) + ulog_b(incompat=bytes([0, 0x01, 0, 0, 0, 0, 0, 0])))], "incompat_flags", None),
            (["analyze", "--log", wb("b_appbad.ulg", u_app_bad)], "DATA_APPENDED", None),
            (["analyze", "--log", "-"], "DATA_APPENDED", u_app_bad),
            # ULog format 'F' / subscription 'A' / data 'D'
            (["analyze", "--log", wb("b_cycaa.ulg", ulog_hdr(1, 0) + ulog_f("self_t", "uint64_t timestamp;self_t next;"))], "Cyclic", None),
            (["analyze", "--log", wb("b_cycab.ulg", ulog_hdr(1, 0) + ulog_f("ta", "tb x;") + ulog_f("tb", "ta y;"))], "Cyclic", None),
            (["analyze", "--log", wb("b_emptyf.ulg", ulog_hdr(1, 0) + ulog_f("bad", "uint64_t timestamp;;float x;"))], "Empty field", None),
            (["analyze", "--log", wb("b_bomb.ulg", ulog_hdr(1, 0) + ulog_f("bomb", "uint64_t timestamp;float[99999] data;"))], "array length", None),
            (["analyze", "--log", wb("b_aundef.ulg", ulog_hdr(1, 0) + ulog_a(0, 1, "no_such_msg"))], "undefined format", None),
            (["analyze", "--log", wb("b_dunk.ulg", ulog_hdr(1, 0) + ulog_d(99, b"\x00" * 8))], "unknown", None),
            (["analyze", "--log", wb("b_dsize.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, b"\x00" * 10))], "size mismatch", None),
            # ULog NaN/Inf, mid-stream active NaN, monotonicity, duration, limits
            (["analyze", "--log", wb("b_unan.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 0, nan_f, 1.0)) + ulog_d(1, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_uinf.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 0, float("inf"), 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_midnan.ulg", u_mid_nan)], "Mid-stream NaN", None),
            (["analyze", "--log", wb("b_aonan.ulg", u_ao_var_nan)], "Non-finite", None),
            (["analyze", "--log", wb("b_uregr.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 200_000, 24.0, 1.0)) + ulog_d(1, struct.pack("<Qff", 100_000, 24.0, 1.0)))], "Regressive", None),
            (["analyze", "--log", wb("b_uzero.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 1000, 24.0, 1.0)) + ulog_d(1, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Zero-duration", None),
            (["analyze", "--log", str(u11_path), "--max-file-mb", "0.001"], "max-file-mb", None),
            (["analyze", "--log", str(u11_path), "--max-rows", "5"], "max-rows", None),
            # DataFlash bad cases
            (["analyze", "--log", wb("b_dfmagic.bin", b"\x00\x01\x02\x03")], "magic", None),
            (["analyze", "--log", wb("b_dffmttr.bin", b"\xa3\x95\x80" + b"\x00" * 10)], "Truncated", None),
            (["analyze", "--log", wb("b_dflen0.bin", df_fmt(10, 0, "BAD", "", ""))], "Length", None),
            (["analyze", "--log", wb("b_dflen2.bin", df_fmt(10, 2, "BAD", "", ""))], "Length", None),
            (["analyze", "--log", wb("b_dflenmm.bin", df_fmt(10, 20, "BAD", "Q", "TimeUS"))], "mismatch", None),
            (["analyze", "--log", wb("b_dfchar.bin", df_fmt(1, 15, "IMU", "Q?", "TimeUS,X"))], "Unknown DataFlash format char", None),
            (["analyze", "--log", wb("b_dfcolmm.bin", df_fmt(10, 15, "BAD", "Qf", "TimeUS"))], "column count mismatch", None),
            (["analyze", "--log", wb("b_dffmtconf.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_fmt(4, 15, "BAT", "Qf", "TimeUS,Volt"))], "Conflicting", None),
            (["analyze", "--log", wb("b_dfundef.bin", df_msg(77, b"\x00" * 8))], "Undefined DataFlash", None),
            (["analyze", "--log", wb("b_dfsync.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + b"\xde\xad\xbe")], "sync lost", None),
            (["analyze", "--log", wb("b_dftrunc.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, b"\x00" * 5))], "Truncated", None),
            (["analyze", "--log", wb("b_dfnan.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 0, nan_f, 1.0)) + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_dfinf.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 0, float("inf"), 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_dfregr.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 5000, 24.0, 1.0)) + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Regressive", None),
            (["analyze", "--log", wb("b_dfzero.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)) + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Zero-duration", None),
            (["analyze", "--log", str(df_path), "--max-file-mb", "0.001"], "max-file-mb", None),
            (["analyze", "--log", str(df_path), "--max-rows", "5"], "max-rows", None),
            # CLI conflicts
            (["analyze", "--log", str(u11_path), "--csv", str(fl1_csv)], "mutually exclusive", None),
            (["analyze", "--log", str(u11_path), "--csv-dir", str(mdir)], "mutually exclusive", None),
            (["analyze", "--log", str(u11_path), "--imu-csv", str(fl1_csv)], "mutually exclusive", None),
            (["analyze", "--log", str(u11_path), "--imu-instance", "-1"], ">= 0", None),
        ]
        for bargs, hint, sbytes in bad_bin_cases:
            assert_bad_bin(bargs, hint, stdin_bytes=sbytes)

        # Pre-v2.0.0 hardening regressions (help %, BOM+quoted CSV, DF non-target skip, --allow-truncated-eof, cell_r_ohm)
        for hcmd in ("analyze", "fft", "battery"):
            hp = run_cmd([*py, la_script, hcmd, "--help"])
            assert hp.returncode == 0 and "Traceback" not in hp.stderr, (hcmd, hp.returncode, hp.stderr)

        bom_csv_bytes = (
            b'\xef\xbb\xbf" time_s ";" gyro_x ";" gyro_y ";" gyro_z ";" extra "\r\n'
            + b"".join(f'{i * 0.005:.4f};0.1;-0.1;0.05;"a;b"\r\n'.encode() for i in range(80))
            + b"\r\n\r\n"
        )
        bom_csv_path = td / "bom_quoted.csv"
        bom_csv_path.write_bytes(bom_csv_bytes)
        bom_res = run_cmd([*py, la_script, "analyze", "--log", str(bom_csv_path), "--delimiter", ";", "--json"])
        assert bom_res.returncode == 0, bom_res.stderr
        bom_dir = td / "bom_dir"
        bom_dir.mkdir(exist_ok=True)
        (bom_dir / "imu.csv").write_bytes(bom_csv_bytes)
        bom_dir_res = run_cmd([*py, la_script, "analyze", "--csv-dir", str(bom_dir), "--delimiter", ";", "--json"])
        assert bom_dir_res.returncode == 0, bom_dir_res.stderr

        # Decimal comma hint (no auto-conversion)
        dc_csv = td / "dec_comma.csv"
        dc_csv.write_text("time_s;gyro_x;gyro_y;gyro_z\n0,0;0,1;0,0;0,0\n0,1;0,1;0,0;0,0\n", encoding="utf-8")
        dc_res = run_cmd([*py, la_script, "analyze", "--log", str(dc_csv), "--delimiter", ";", "--json"])
        assert dc_res.returncode == 2 and "decimal comma" in dc_res.stderr.lower(), dc_res.stderr

        # DataFlash non-target FMT with unknown char skipped via Length
        df_skip_bytes = (
            df_fmt(1, 36, "IMU", "QBffffff", "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ")
            + df_fmt(12, 15, "CUST", "Qg", "TimeUS,Val")
            + df_msg(1, struct.pack("<QBffffff", 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.81))
            + df_msg(12, struct.pack("<QI", 1000, 42))
            + df_msg(1, struct.pack("<QBffffff", 10000, 0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.81))
        )
        df_skip_p = wb("df_skip_unk.bin", df_skip_bytes)
        df_skip_res = run_cmd([*py, la_script, "analyze", "--log", df_skip_p, "--json"])
        assert df_skip_res.returncode == 0, df_skip_res.stderr
        assert "CUST" in json.loads(df_skip_res.stdout)["input_summary"]["binary_meta"]["skipped_unknown_fmt_types"]

        # --allow-truncated-eof: default fail-closed vs opt-in CAUTION, and FMT-only still rejected
        ulg_trunc_p = wb("trunc_ok.ulg", u11_path.read_bytes()[:-5])
        assert run_cmd([*py, la_script, "analyze", "--log", ulg_trunc_p, "--json"]).returncode == 2
        ut_res = run_cmd([*py, la_script, "analyze", "--log", ulg_trunc_p, "--allow-truncated-eof", "--json"])
        assert ut_res.returncode == 0, ut_res.stderr
        ut_d = json.loads(ut_res.stdout)
        assert ut_d["verdict"] in ("CAUTION", "FAIL")
        assert ut_d["input_summary"]["binary_meta"]["truncated_eof_salvaged"] is True
        assert any(d["code"] == "BINARY_TRUNCATED_EOF_SALVAGED" for d in ut_d["diagnostics"])

        df_trunc_p = wb("trunc_ok.bin", df_path.read_bytes()[:-5])
        assert run_cmd([*py, la_script, "analyze", "--log", df_trunc_p, "--json"]).returncode == 2
        dt_res = run_cmd([*py, la_script, "analyze", "--log", df_trunc_p, "--allow-truncated-eof", "--json"])
        assert dt_res.returncode == 0, dt_res.stderr
        assert json.loads(dt_res.stdout)["input_summary"]["binary_meta"]["truncated_eof_salvaged"] is True

        df_fmt_only_trunc = wb("fmt_only_trunc.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + b"\xa3\x95\x80\x01")
        assert run_cmd([*py, la_script, "analyze", "--log", df_fmt_only_trunc, "--allow-truncated-eof", "--json"]).returncode == 2

        # battery_opt_compat.cell_r_ohm matches cell_dcir_est_mohm / 1000 (unconditional assertion)
        bat_res_p = run_cmd([*py, la_script, "battery", "--log", str(u11_path), "--cells-s", "6", "--cells-p", "2", "--json"])
        assert bat_res_p.returncode == 0, bat_res_p.stderr
        compat = parse_strict_json(bat_res_p.stdout, "FL_compat")["battery"]["battery_opt_compat"]
        assert compat["cell_dcir_est_mohm"] is not None, compat
        assert compat["cell_r_ohm"] is not None, compat
        assert compat["dcir_mohm_25c"] == compat["cell_dcir_est_mohm"], compat
        assert compat["cells_s"] == 6 and compat["parallel_p"] == 2 and compat["model_mode"] == "dcir_fixed", compat
        assert abs(compat["cell_r_ohm"] - compat["cell_dcir_est_mohm"] / 1000.0) < 1e-6, compat

        # Wave 1 (P0-04): ULog format redefinition DoS must fail fast (< 1.0 s) with rc=2
        def _umsg(t: str, p: bytes) -> bytes:
            return struct.pack("<HB", len(p), ord(t)) + p
        dos_buf = bytearray(b"ULog\x01\x12\x35" + struct.pack("<BQ", 1, 0))
        for i in range(200):
            dos_buf += _umsg("F", f"f{i}:uint8_t[1000] a".encode())
        for _ in range(30):
            dos_buf += _umsg("F", b"f0:uint8_t[1000] a")
            dos_buf += _umsg("R", struct.pack("<H", 0))
        dos_p = wb("dos_redef.ulg", bytes(dos_buf))
        t0 = time.monotonic()
        dos_res = run_cmd([*py, la_script, "analyze", "--log", dos_p, "--json"])
        elapsed = time.monotonic() - t0
        assert dos_res.returncode == 2 and "Error:" in dos_res.stderr and "Traceback" not in dos_res.stderr, (
            dos_res.returncode, dos_res.stderr
        )
        assert elapsed < 1.0, f"ULog DoS test took too long: {elapsed:.2f}s"

        # Wave 1 (P0-10, P1-20): strict --config types & deeply nested JSON
        for bad_cfg_txt in (
            '{"blades": true}',
            '{"has_esc_telemetry": "false"}',
            '{"fft_size": 1024.9}',
            '{"delimiter": 5}',
            '{"a":' * 1500 + '1' + '}' * 1500,
        ):
            bc_p = wb("bad_w1_la.json", bad_cfg_txt.encode("utf-8"))
            bc_res = run_cmd([*py, la_script, "analyze", "--log", str(u11_path), "--config", bc_p, "--json"])
            assert bc_res.returncode == 2 and "Error:" in bc_res.stderr and "Traceback" not in bc_res.stderr, (
                bad_cfg_txt[:40], bc_res.returncode, bc_res.stderr
            )

        # ------------------------------------------------------------------
        # Wave 3a: Real-world log compatibility regressions (CSV, ULog, DataFlash)
        # ------------------------------------------------------------------

        # W3a / P0-02: PX4 ulog2csv multi-alias collision resolution (raw beats filtered, hdop beats eph, rc OR)
        bat_ma_csv = write_csv(
            td / "battery_status_0.csv",
            "timestamp,voltage_v,voltage_filtered_v,current_a,current_filtered_a",
            [
                f"{i * 100_000},{24.6 - 0.04 * (10.0 + (i % 2) * 10.0):.4f},23.0,{10.0 + (i % 2) * 10.0:.2f},5.0"
                for i in range(10)
            ],
        )
        bat_ma = run_json(["analyze", "--csv", str(bat_ma_csv), "--json"], "W3a_P0_02_bat")
        assert abs(bat_ma["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 1e-3, bat_ma["subsystems"]["battery"]
        assert abs(bat_ma["subsystems"]["battery"]["i_mean_a"] - 15.0) < 1e-3, bat_ma["subsystems"]["battery"]

        gps_ma_csv = write_csv(
            td / "vehicle_gps_position_0.csv",
            "timestamp,hdop,eph,satellites_used,fix_type",
            ["0,1.0,4.5,12,3", "100000,1.0,4.5,12,3", "200000,1.0,4.5,12,3"],
        )
        gps_ma = run_json(["analyze", "--csv", str(gps_ma_csv), "--json"], "W3a_P0_02_gps")
        assert gps_ma["subsystems"]["gnss"]["status"] == "PASS", gps_ma["subsystems"]["gnss"]
        assert abs(gps_ma["subsystems"]["gnss"]["hdop_p95"] - 1.0) < 1e-6

        rc_ma_csv = write_csv(
            td / "input_rc_0.csv",
            "timestamp,rssi,rc_failsafe,rc_lost",
            [
                "0,90,0,1",
                "100000,90,1,0",
                "200000,90,0,0",
                "300000,90,0,0",
                "400000,90,0,0",
            ],
        )
        rc_ma = run_json(["analyze", "--csv", str(rc_ma_csv), "--json"], "W3a_P0_02_rc")
        assert rc_ma["subsystems"]["rc"]["status"] == "FAIL"
        assert rc_ma["subsystems"]["rc"]["failsafe_count"] == 2, rc_ma["subsystems"]["rc"]

        # W3a / P0-03: DataFlash duplicate FMT Name with conflicting signatures
        df_dup_name = (
            df_fmt(130, 15, "IMU", "Qf", "TimeUS,GyrX")
            + df_fmt(131, 19, "IMU", "Qff", "TimeUS,GyrX,GyrY")
            + b"".join(df_msg(130, struct.pack("<Qf", i * 2500, 0.01)) for i in range(70))
            + b"".join(df_msg(131, struct.pack("<Qff", i * 2500, 0.01, 0.02)) for i in range(70, 80))
        )
        assert_bad_bin(["analyze", "--log", wb("w3a_df_dupname.bin", df_dup_name)], "Conflicting")

        # W3a / P1-08: Legitimate NaN sentinels in PX4 ULog & ArduPilot DataFlash (fail-closed Inf preserved)
        inf_f = float("inf")
        u_inn_def = ulog_f("estimator_innovation_test_ratios", "uint64_t timestamp;float gps_hvel;float gps_hpos;float baro_vpos;float ev_vpos;float mag_field;")
        u_thr_def = ulog_f("vehicle_thrust_setpoint", "uint64_t timestamp;float[3] xyz;")
        u_nan_ok_chunks = [
            ulog_hdr(1, 0), ulog_b(),
            ulg_common_defs[2], ulg_common_defs[4], ulg_common_defs[7], u_inn_def, u_thr_def,
            ulog_a(0, 1, "sensor_gyro"),
            ulog_a(0, 2, "battery_status"),
            ulog_a(0, 3, "estimator_innovation_test_ratios"),
            ulog_a(0, 4, "vehicle_thrust_setpoint"),
            ulog_a(0, 5, "actuator_motors"),
        ]
        for i in range(20):
            ts_us = i * 50_000
            u_nan_ok_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, 0.01, 0.0, 0.0)))
            u_nan_ok_chunks.append(ulog_d(2, struct.pack("<Qff", ts_us, 24.0, nan_f)))
            hvel = nan_f if i < 2 else 0.12
            u_nan_ok_chunks.append(ulog_d(3, struct.pack("<Qfffff", ts_us, hvel, 0.10, 0.15, nan_f, 0.08)))
            tz = nan_f if i < 2 else -0.45
            u_nan_ok_chunks.append(ulog_d(4, struct.pack("<Qfff", ts_us, 0.0, 0.0, tz)))
            if i < 3:
                u_nan_ok_chunks.append(ulog_d(5, struct.pack("<Q12f", ts_us, *([nan_f] * 12))))
            else:
                u_nan_ok_chunks.append(ulog_d(5, struct.pack("<Q12f", ts_us, 0.45, 0.46, 0.44, 0.45, *([nan_f] * 8))))
        u_nan_ok_p = wb("w3a_nan_ok.ulg", b"".join(u_nan_ok_chunks))
        u_nan_ok = run_json(["analyze", "--log", u_nan_ok_p, "--json"], "W3a_P1_08_ulg_nan")
        assert u_nan_ok["subsystems"]["ekf"]["status"] == "PASS", u_nan_ok["subsystems"]["ekf"]
        assert u_nan_ok["subsystems"]["battery"]["status"] == "PASS"
        assert u_nan_ok["subsystems"]["battery"]["i_mean_a"] is None
        assert u_nan_ok["subsystems"]["motors"]["status"] == "PASS"
        assert len(u_nan_ok["subsystems"]["motors"]["per_motor"]) == 4
        assert u_nan_ok["input_summary"]["binary_meta"]["nan_sentinels_skipped"], u_nan_ok["input_summary"]["binary_meta"]

        # Micro-adjustment #1a: estimator_status row with vel_test_ratio=NaN and filter_fault_flags=1 must NOT be dropped
        u_fault_keep_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[5], ulog_a(0, 1, "estimator_status")]
        for i in range(11):
            ts_us = i * 100_000
            vr = nan_f if i == 0 else 0.10
            ff = 1 if i == 0 else 0
            u_fault_keep_chunks.append(ulog_d(1, struct.pack("<QffffI", ts_us, vr, 0.10, 0.10, 0.10, ff)))
        u_fault_keep = run_json(["analyze", "--log", wb("w3a_fault_keep.ulg", b"".join(u_fault_keep_chunks)), "--json"], "W3a_P1_08_fault_keep")
        assert u_fault_keep["subsystems"]["ekf"]["status"] == "FAIL", u_fault_keep["subsystems"]["ekf"]
        assert u_fault_keep["subsystems"]["ekf"]["fault_flags_nonzero_count"] == 1

        # Micro-adjustment #1b: sparse current_filtered_a (80% NaN) must be dropped, preserving volt series
        u_sparse_curr_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[4], ulog_a(0, 1, "battery_status")]
        for i in range(10):
            curr = 12.0 if i >= 8 else nan_f
            u_sparse_curr_chunks.append(ulog_d(1, struct.pack("<Qff", i * 100_000, 24.0, curr)))
        u_sparse_curr = run_json(["analyze", "--log", wb("w3a_sparse_curr.ulg", b"".join(u_sparse_curr_chunks)), "--json"], "W3a_P1_08_sparse_curr")
        assert u_sparse_curr["subsystems"]["battery"]["status"] == "PASS"
        assert u_sparse_curr["subsystems"]["battery"]["i_mean_a"] is None

        # ArduPilot DataFlash BAT (BATT_MONITOR=3): Curr=NaN, VoltR=NaN allowed
        df_bat_nan = b"".join(
            [df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR")]
            + [df_msg(4, struct.pack("<QBfff", i * 100_000, 0, 24.2, nan_f, nan_f)) for i in range(10)]
        )
        df_bat_nan_res = run_json(["analyze", "--log", wb("w3a_df_bat_nan.bin", df_bat_nan), "--json"], "W3a_P1_08_df_bat_nan")
        assert df_bat_nan_res["subsystems"]["battery"]["status"] == "PASS"
        assert df_bat_nan_res["subsystems"]["battery"]["i_mean_a"] is None
        df_nan_meta = df_bat_nan_res["input_summary"]["binary_meta"]["nan_sentinels_skipped"]
        assert "BAT[0].curr" in df_nan_meta and "BAT[0].volt_r" in df_nan_meta, df_nan_meta

        # Inf / -Inf must still fail closed in all optional fields
        for fname, blob in (
            ("w3a_inf_df_curr.bin", df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR") + df_msg(4, struct.pack("<QBfff", 0, 0, 24.2, inf_f, 24.2)) + df_msg(4, struct.pack("<QBfff", 100_000, 0, 24.2, 1.0, 24.2))),
            ("w3a_inf_df_voltr.bin", df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR") + df_msg(4, struct.pack("<QBfff", 0, 0, 24.2, 1.0, -inf_f)) + df_msg(4, struct.pack("<QBfff", 100_000, 0, 24.2, 1.0, 24.2))),
            ("w3a_inf_u_curr.ulg", ulog_hdr(1, 0) + ulog_b() + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 0, 24.0, inf_f)) + ulog_d(1, struct.pack("<Qff", 100_000, 24.0, 1.0))),
            ("w3a_inf_u_inn.ulg", ulog_hdr(1, 0) + ulog_b() + u_inn_def + ulog_a(0, 1, "estimator_innovation_test_ratios") + ulog_d(1, struct.pack("<Qfffff", 0, 0.1, 0.1, 0.1, -inf_f, 0.1)) + ulog_d(1, struct.pack("<Qfffff", 100_000, 0.1, 0.1, 0.1, 0.1, 0.1))),
            ("w3a_inf_u_mot.ulg", ulog_hdr(1, 0) + ulog_b() + ulg_common_defs[7] + ulog_a(0, 1, "actuator_motors") + ulog_d(1, struct.pack("<Q12f", 0, inf_f, 0.4, 0.4, 0.4, *([nan_f] * 8))) + ulog_d(1, struct.pack("<Q12f", 100_000, 0.4, 0.4, 0.4, 0.4, *([nan_f] * 8)))),
        ):
            assert_bad_bin(["analyze", "--log", wb(fname, blob)], "Non-finite")

        # W3a / P1-09: input_rc.rssi == -1 invalid sentinel handling
        rssi_csv = write_csv(td / "w3a_rssi.csv", "time_s,rc_rssi", ["0.0,80", "0.1,5", "0.2,-1"])
        rssi_res = run_json(["analyze", "--csv", str(rssi_csv), "--json"], "W3a_P1_09_csv")
        assert rssi_res["subsystems"]["rc"]["status"] == "FAIL"
        assert rssi_res["subsystems"]["rc"]["rssi_mode"] == "pct"
        assert abs(rssi_res["subsystems"]["rc"]["rssi_min"] - 5.0) < 1e-6
        assert rssi_res["subsystems"]["rc"]["rssi_invalid_count"] == 1

        u_rssi_bytes = b"".join([
            ulog_hdr(1, 0), ulog_b(), ulg_common_defs[9], ulog_a(0, 1, "input_rc"),
            ulog_d(1, struct.pack("<QiBB", 0, 80, 0, 0)),
            ulog_d(1, struct.pack("<QiBB", 100_000, 5, 0, 0)),
            ulog_d(1, struct.pack("<QiBB", 200_000, -1, 0, 0)),
        ])
        u_rssi_res = run_json(["analyze", "--log", wb("w3a_rssi.ulg", u_rssi_bytes), "--json"], "W3a_P1_09_ulg")
        assert u_rssi_res["subsystems"]["rc"]["status"] == "FAIL"
        assert u_rssi_res["subsystems"]["rc"]["rssi_mode"] == "pct"
        assert abs(u_rssi_res["subsystems"]["rc"]["rssi_min"] - 5.0) < 1e-6
        assert u_rssi_res["subsystems"]["rc"]["rssi_invalid_count"] == 1

        rssi_all_inv = run_json(["analyze", "--csv", str(write_csv(td / "w3a_rssi_inv.csv", "time_s,rc_rssi", ["0.0,-1", "0.1,-1", "0.2,-1"])), "--json"], "W3a_P1_09_all_inv")
        assert rssi_all_inv["subsystems"]["rc"]["status"] == "NOT_PRESENT"
        assert rssi_all_inv["subsystems"]["rc"]["rssi_invalid_count"] == 3

        rssi_dbm = run_json(["analyze", "--csv", str(write_csv(td / "w3a_rssi_dbm.csv", "time_s,rc_rssi", ["0.0,-70", "0.1,-100", "0.2,-1"])), "--json"], "W3a_P1_09_dbm")
        assert rssi_dbm["subsystems"]["rc"]["status"] == "CAUTION"
        assert rssi_dbm["subsystems"]["rc"]["rssi_mode"] == "dbm"
        assert abs(rssi_dbm["subsystems"]["rc"]["rssi_min"] - (-100.0)) < 1e-6
        assert rssi_dbm["subsystems"]["rc"]["rssi_invalid_count"] == 1

        # W3a / P1-10: clip_0..2 without vibe_x/y/z (+ micro-adjustment #3 alert-derived status)
        clip_only_fail = run_json(["analyze", "--csv", str(write_csv(td / "w3a_clip_only.csv", "time_s,clip_0,volt", ["0.0,0,24.0", "1.0,50,23.9"])), "--json"], "W3a_P1_10_fail")
        assert clip_only_fail["subsystems"]["vibe"]["status"] == "FAIL"
        assert clip_only_fail["subsystems"]["vibe"]["source"] == "clip_counters_only"
        assert clip_only_fail["subsystems"]["vibe"]["clip_delta_total"] == 50
        assert clip_only_fail["verdict"] == "FAIL"
        assert any(d["code"] == "VIBE_CLIP_DETECTED" for d in clip_only_fail["diagnostics"])

        clip_only_nz = run_json(["analyze", "--csv", str(write_csv(td / "w3a_clip_nz.csv", "time_s,clip_0", ["0.0,5", "1.0,5"])), "--json"], "W3a_P1_10_nz")
        assert clip_only_nz["subsystems"]["vibe"]["status"] == "CAUTION", clip_only_nz["subsystems"]["vibe"]
        assert clip_only_nz["subsystems"]["vibe"]["source"] == "clip_counters_only"
        assert any(d["code"] == "VIBE_CLIP_INITIAL_NONZERO" for d in clip_only_nz["diagnostics"])

        clip_only_ok = run_json(["analyze", "--csv", str(write_csv(td / "w3a_clip_ok.csv", "time_s,clip_0", ["0.0,0", "1.0,0"])), "--json"], "W3a_P1_10_ok")
        assert clip_only_ok["subsystems"]["vibe"]["status"] == "PASS"
        assert clip_only_ok["subsystems"]["vibe"]["source"] == "clip_counters_only"

        clip_with_acc = run_json(
            ["analyze", "--csv", str(write_csv(td / "w3a_clip_acc.csv", "time_s,clip_0,acc_x,acc_y,acc_z", ["0.0,0,0,0,-9.81", "0.5,2,0,0,-9.81", "1.0,5,0,0,-9.81"])), "--json"],
            "W3a_P1_10_acc",
        )
        assert clip_with_acc["subsystems"]["vibe"]["status"] == "FAIL"
        assert clip_with_acc["subsystems"]["vibe"]["clip_delta_total"] >= 5

        u_clip_def = ulog_f("vehicle_imu_status", "uint64_t timestamp;uint32_t[3] accel_clipping;")
        u_clip_only_bytes = b"".join([
            ulog_hdr(1, 0), ulog_b(), u_clip_def, ulog_a(0, 1, "vehicle_imu_status"),
            ulog_d(1, struct.pack("<QIII", 0, 0, 0, 0)),
            ulog_d(1, struct.pack("<QIII", 500_000, 4, 0, 0)),
        ])
        u_clip_res = run_json(["analyze", "--log", wb("w3a_clip.ulg", u_clip_only_bytes), "--json"], "W3a_P1_10_ulg")
        assert u_clip_res["subsystems"]["vibe"]["status"] == "FAIL"
        assert u_clip_res["subsystems"]["vibe"]["clip_delta_total"] == 4

        # W3a / P1-11: FFT n_uniform < 64 guard & Nyquist bound on notch recommendations
        burst_rows = ["0.0,0.1,0.0,0.0"] + ["1.0,0.2,0.0,0.0" for _ in range(64)] + ["2.0,0.1,0.0,0.0"]
        burst_res = run_json(["fft", "--csv", str(write_csv(td / "w3a_burst.csv", "time_s,gyro_x,gyro_y,gyro_z", burst_rows)), "--json"], "W3a_P1_11_burst")
        assert burst_res["fft"]["status"] == "NOT_PRESENT", burst_res["fft"]
        assert burst_res["fft"]["reason"] == "insufficient_samples"

        low_fs_rows = [f"{i * 0.1:.3f},{0.05 * math.sin(2.0 * math.pi * 2.0 * i * 0.1):.5f},0.0,0.0" for i in range(80)]
        low_fs_res = run_json(["fft", "--csv", str(write_csv(td / "w3a_lowfs.csv", "time_s,gyro_x,gyro_y,gyro_z", low_fs_rows)), "--hover-rpm", "600", "--fft-size", "64", "--json"], "W3a_P1_11_lowfs")
        assert low_fs_res["fft"]["status"] == "FAIL"
        assert low_fs_res["fft"]["notch_recommendations"] is None, low_fs_res["fft"]
        low_fs_codes = {d["code"] for d in low_fs_res["diagnostics"]}
        assert "FFT_NOTCH_OMITTED_LOW_FS" in low_fs_codes and "FFT_ALIASING_RISK" in low_fs_codes, low_fs_codes

        mid_fs_rows = [f"{i * 0.02:.4f},{0.05 * math.sin(2.0 * math.pi * 15.0 * i * 0.02):.5f},0.0,0.0" for i in range(80)]
        mid_fs_res = run_json(["fft", "--csv", str(write_csv(td / "w3a_midfs.csv", "time_s,gyro_x,gyro_y,gyro_z", mid_fs_rows)), "--hover-rpm", "1410", "--fft-size", "64", "--json"], "W3a_P1_11_midfs")
        nr_mid = mid_fs_res["fft"]["notch_recommendations"]
        assert nr_mid is not None
        assert abs(nr_mid["ardupilot"]["INS_HNTCH_FREQ"] - 22.5) < 1e-6 and nr_mid["ardupilot"]["INS_HNTCH_FREQ"] < 25.0
        assert abs(nr_mid["px4"]["IMU_GYRO_NF0_FRQ"] - 22.5) < 1e-6 and nr_mid["px4"]["IMU_GYRO_NF0_FRQ"] < 25.0

        # W3a / P1-12: --csv-dir real PX4 ulog2csv filenames/columns + micro-adjustment #2 motor CSV parity
        u2c_dir = td / "ulog2csv_dir"
        u2c_dir.mkdir()
        write_csv(
            u2c_dir / "flight_sensor_combined_0.csv",
            "timestamp,gyro_rad[0],gyro_rad[1],gyro_rad[2],accelerometer_m_s2[0],accelerometer_m_s2[1],accelerometer_m_s2[2]",
            [f"{i * 5000},{0.02 * math.sin(2.0 * math.pi * 20.0 * i * 0.005):.5f},0,0,0,0,-9.81" for i in range(128)],
        )
        write_csv(
            u2c_dir / "flight_vehicle_imu_status_0.csv",
            "timestamp,accel_vibration_metric,accel_clipping[0],accel_clipping[1],accel_clipping[2]",
            [f"{i * 50_000},5.2,0,0,0" for i in range(13)],
        )
        write_csv(
            u2c_dir / "flight_battery_status_0.csv",
            "timestamp,voltage_v,voltage_filtered_v,current_a,current_filtered_a",
            [f"{i * 50_000},{24.6 - 0.04 * (10.0 + (i % 2) * 10.0):.4f},23.0,{10.0 + (i % 2) * 10.0:.2f},5.0" for i in range(13)],
        )
        write_csv(
            u2c_dir / "flight_estimator_innovations_0.csv",
            "timestamp,gps_hvel[0],gps_hvel[1],gps_hpos[0],gps_hpos[1],baro_vpos,ev_vpos,mag_field[0]",
            [f"{i * 50_000},0.10,0.12,0.08,0.09,0.11,nan,0.07" for i in range(13)],
        )
        mot_u2c_rows = ["0,nan,nan,nan,nan,nan,nan,nan,nan", "50000,nan,nan,nan,nan,nan,nan,nan,nan"] + [
            f"{(i + 2) * 50_000},0.45,0.46,0.44,0.45,nan,nan,nan,nan" for i in range(11)
        ]
        write_csv(
            u2c_dir / "flight_actuator_motors_0.csv",
            "timestamp,control[0],control[1],control[2],control[3],control[4],control[5],control[6],control[7]",
            mot_u2c_rows,
        )
        write_csv(
            u2c_dir / "flight_sensor_gps_0.csv",
            "timestamp,hdop,eph,satellites_used,fix_type",
            [f"{i * 50_000},0.9,4.2,14,3" for i in range(13)],
        )
        write_csv(
            u2c_dir / "flight_input_rc_0.csv",
            "timestamp,rssi,rc_failsafe,rc_lost",
            [f"{i * 50_000},92,0,0" for i in range(13)],
        )
        u2c_res = run_json(["analyze", "--csv-dir", str(u2c_dir), "--fft-size", "128", "--json"], "W3a_P1_12_u2c")
        for sub_k, sub_st in u2c_res["subsystem_summary"].items():
            assert sub_st == "PASS", (sub_k, sub_st, u2c_res["diagnostics"])
        assert len(u2c_res["subsystems"]["motors"]["per_motor"]) == 4

        # Micro-adjustment #2: active mid-stream NaN in CSV actuator_motors must still fail closed
        bad_mot_csv = write_csv(
            td / "w3a_bad_mot.csv",
            "timestamp,control[0],control[1],control[2],control[3],control[4],control[5],control[6],control[7]",
            [
                "0,nan,nan,nan,nan,nan,nan,nan,nan",
                "100000,0.45,0.45,0.45,0.45,nan,nan,nan,nan",
                "200000,0.45,nan,0.45,0.45,nan,nan,nan,nan",
            ],
        )
        assert_bad_bin(["analyze", "--csv", str(bad_mot_csv)], "Mid-stream NaN")

        # Pattern precedence: estimator_status beats estimator_innovations regardless of alphabetical order
        prec_dir = td / "prec_dir"
        prec_dir.mkdir()
        write_csv(prec_dir / "flight_estimator_innovations_0.csv", "timestamp,gps_hvel[0]", ["0,0.1", "100000,0.1"])
        write_csv(prec_dir / "flight_estimator_status_0.csv", "timestamp,vel_test_ratio", ["0,0.8", "100000,0.8"])
        prec_res = run_json(["analyze", "--csv-dir", str(prec_dir), "--json"], "W3a_P1_12_prec")
        assert prec_res["subsystems"]["ekf"]["status"] == "CAUTION", prec_res["subsystems"]["ekf"]

        # W3a / P2-01: DataFlash --max-rows instance bypass closed
        df_500_esc = (
            df_fmt(9, 3 + 8 + 2 + 4, "ESC", "QHi", "TimeUS,Instance,RPM")
            + df_fmt(4, 3 + 8 + 8, "BAT", "Qff", "TimeUS,Volt,Curr")
            + b"".join(df_msg(9, struct.pack("<QHi", i * 1000, i % 500, 5000)) for i in range(500))
            + b"".join(df_msg(4, struct.pack("<Qff", i * 100_000, 24.0, 10.0)) for i in range(5))
        )
        assert_bad_bin(["analyze", "--log", wb("w3a_esc500.bin", df_500_esc), "--max-rows", "10"], "max-rows")
        df_40_inst = (
            df_fmt(9, 3 + 8 + 2 + 4, "ESC", "QHi", "TimeUS,Instance,RPM")
            + b"".join(df_msg(9, struct.pack("<QHi", i * 1000, i, 5000)) for i in range(40))
        )
        assert_bad_bin(["analyze", "--log", wb("w3a_esc40.bin", df_40_inst), "--max-rows", "1000"], "instances")

        # W3a / P2-03: multi-rate unified CSV, ctun.tho 0..1000 normalization & HDOP threshold ordering
        mr_rows: list[str] = []
        for i in range(256):
            t = i * 0.005
            gx = 0.05 * math.sin(2.0 * math.pi * 40.0 * t)
            rpm_s = "5400" if (i % 16 == 0) else ""
            tho_s = "450" if (i % 16 == 0) else ""
            rssi_s = "85" if (i % 8 == 0) else ""
            fs_s = "1" if i == 40 else ("0" if (i % 32 == 0) else "")
            mr_rows.append(f"{t:.6f},{gx:.6f},0.0,0.0,{rpm_s},{tho_s},{rssi_s},{fs_s}")
        mr_csv = write_csv(td / "w3a_multirate.csv", "time_s,gyro_x,gyro_y,gyro_z,rpm,ctun.tho,rc_rssi,rc_failsafe", mr_rows)
        mr_res = run_json(["analyze", "--csv", str(mr_csv), "--fft-size", "128", "--json"], "W3a_P2_03_mr")
        assert mr_res["subsystems"]["fft"]["fundamental_hz"]["source"] == "rpm_channel"
        assert abs(mr_res["subsystems"]["fft"]["notch_recommendations"]["ardupilot"]["INS_HNTCH_REF"] - 0.45) < 1e-6
        assert mr_res["subsystems"]["rc"]["failsafe_count"] == 1
        assert mr_res["subsystems"]["rc"]["status"] == "FAIL"

        assert_bad_bin(["analyze", "--csv", str(gps_ma_csv), "--gnss-hdop-p95-fail", "4.0", "--gnss-hdop-max-fail", "3.0"], "Inverted")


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

        # Value & DNP parser unit checks + 0R pull-up I2C clean handling
        assert ka_mod._is_value_dnp("120 NF") is True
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


def check_cross_skill_bridges() -> None:
    py = [sys.executable, "-B"]
    la_script = str(ROOT / "skills/flight-log-analysis/scripts/log_analyzer.py")
    bo_script = str(ROOT / "skills/powertrain-budget/scripts/battery_opt.py")
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    fw_script = str(ROOT / "skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py")
    pt_script = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")
    arm_script = str(ROOT / "skills/structural-airframe-analysis/scripts/arm_cg_calc.py")

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        # E2E 1: log_analyzer.py -> battery_opt.py (--from-log-json & --cell-dcir-mohm)
        rows = ["time_s,volt,curr"]
        for i in range(60):
            t = i * 0.2
            curr = 10.0 + (15.0 if (i // 10) % 2 == 1 else 0.0)
            volt = 24.6 - 0.060 * curr  # 6S2P pack_ir=0.060 ohm -> cell_dcir=20.0 mOhm
            rows.append(f"{t:.2f},{volt:.4f},{curr:.2f}")
        csv_text = "\n".join(rows) + "\n"

        la_an = run_cmd([*py, la_script, "analyze", "--csv", "-", "--cells-s", "6", "--cells-p", "2", "--json"], stdin_text=csv_text)
        assert la_an.returncode == 0, la_an.stderr
        la_an_data = parse_strict_json(la_an.stdout, "CS_la_an")
        compat = la_an_data["subsystems"]["battery"]["battery_opt_compat"]
        assert compat["dcir_mohm_25c"] == compat["cell_dcir_est_mohm"]
        assert compat["cells_s"] == 6 and compat["parallel_p"] == 2 and compat["model_mode"] == "dcir_fixed"
        assert abs(compat["dcir_mohm_25c"] - 20.0) < 0.5, compat

        la_bat = run_cmd([*py, la_script, "battery", "--csv", "-", "--cells-s", "6", "--cells-p", "2", "--json"], stdin_text=csv_text)
        assert la_bat.returncode == 0, la_bat.stderr
        parse_strict_json(la_bat.stdout, "CS_la_bat")

        log_json_p = td / "la_analyze.json"
        log_json_p.write_text(la_an.stdout, encoding="utf-8")
        bat_json_p = td / "la_battery.json"
        bat_json_p.write_text(la_bat.stdout, encoding="utf-8")

        for label, jp in (("analyze", log_json_p), ("battery", bat_json_p)):
            bo_p = run_cmd([
                *py, bo_script, "evaluate", "--from-log-json", str(jp),
                "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
                "--temp-c", "25", "--interconnect-mohm", "0", "--json",
            ])
            assert bo_p.returncode == 0, (label, bo_p.stderr)
            bo_d = parse_strict_json(bo_p.stdout, f"CS_bo_from_{label}")
            meta = bo_d["imported_flight_log"]
            assert meta["source_cells_s"] == 6 and meta["source_parallel_p"] == 2, meta
            assert abs(meta["dcir_mohm_used"] - 20.0) < 0.5, meta
            assert abs(bo_d["candidate"]["r_cell_hover_25c_ohm"] - compat["cell_r_ohm"]) < 1e-4, bo_d["candidate"]
            assert abs(bo_d["candidate"]["r_pack_hover_ohm"] - compat["pack_ir_ohm"]) < 1e-3, bo_d["candidate"]

        bo_cli = run_cmd([
            *py, bo_script, "evaluate", "--cell-dcir-mohm", str(compat["dcir_mohm_25c"]),
            "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
            "--temp-c", "25", "--interconnect-mohm", "0", "--json",
        ])
        assert bo_cli.returncode == 0, bo_cli.stderr
        bo_cli_d = parse_strict_json(bo_cli.stdout, "CS_bo_cli_dcir")
        assert abs(bo_cli_d["candidate"]["r_cell_hover_25c_ohm"] - compat["cell_r_ohm"]) < 1e-4

        # Fail-closed negative tests for --from-log-json & --cell-dcir-mohm
        la_nocells = run_cmd([*py, la_script, "battery", "--csv", "-", "--json"], stdin_text=csv_text)
        assert la_nocells.returncode == 0, la_nocells.stderr
        nocells_p = td / "la_nocells.json"
        nocells_p.write_text(la_nocells.stdout, encoding="utf-8")
        bad_utf8_p = td / "bad_utf8.json"
        bad_utf8_p.write_bytes(b"\xff\xfe{bad")
        for bargs, bstdin in (
            (["evaluate", "--from-log-json", str(nocells_p), "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2"], None),
            (["evaluate", "--cell-dcir-mohm", "0", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2"], None),
            (["evaluate", "--cell-dcir-mohm", "nan", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2"], None),
            (["evaluate", "--cell-dcir-mohm", "15", "--gb-b0", "0.01", "--gb-b1", "0", "--gb-b2", "0", "--gb-r-min", "0.005"], None),
            (["evaluate", "--config", "-", "--from-log-json", "-", "--cell", "p45b"], "{}"),
            (["evaluate", "--from-log-json", str(bad_utf8_p), "--cell", "p45b"], None),
        ):
            bp = run_cmd([*py, bo_script, *bargs], stdin_text=bstdin)
            assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
                bargs, bp.returncode, bp.stderr
            )

        # E2E 2: battery_opt.py -> uav_physics_sim.py & fixed_wing_vtol.py & powertrain_calc.py
        ev = parse_strict_json(
            run_cmd([*py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"]).stdout,
            "CS_bo_compat",
        )
        cblk = ev["candidate"]["compat_battery_blocks"]
        assert cblk["uav_physics_sim"]["c_rating_burst"] == cblk["powertrain_calc"]["c_rating_burst"], cblk
        assert set(cblk["fixed_wing_vtol"].keys()) == {"cells_s", "v_nom_per_cell_v", "capacity_mah", "dod", "c_rating_cont"}

        qp_cfg = parse_strict_json(run_cmd([*py, fw_script, "example", "--preset", "quadplane_mapping"]).stdout, "CS_fw_ex")
        qp_cfg["battery"] = cblk["fixed_wing_vtol"]
        fw_out = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(qp_cfg))
        assert fw_out.returncode == 0, fw_out.stderr
        parse_strict_json(fw_out.stdout, "CS_fw_injected")

        sim_cfg = parse_strict_json(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout, "CS_sim_ex")
        sim_cfg["battery"] = cblk["uav_physics_sim"]
        sim_out = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_cfg))
        assert sim_out.returncode == 0, sim_out.stderr
        parse_strict_json(sim_out.stdout, "CS_sim_injected")

        pt_cfg = parse_strict_json(run_cmd([*py, pt_script, "--example"]).stdout, "CS_pt_ex")
        pt_cfg["battery"] = cblk["powertrain_calc"]
        pt_cfg["battery_mass_g"] = cblk["battery_mass_g"]
        pt_out = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_cfg))
        assert pt_out.returncode == 0, pt_out.stderr
        parse_strict_json(pt_out.stdout, "CS_pt_injected")

        # E2E 3: arm_cg_calc.py <-> uav_physics_sim.py (mass, 3D CG, MoI parity)
        quad_ex = parse_strict_json(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout, "CS_q_ex")
        quad_ex["payload"] = {"mass_g": 0.0}
        arm_p = run_cmd(
            [*py, arm_script, "cg", "--config", "-", "--wheelbase-mm", "310", "--json"],
            stdin_text=json.dumps(quad_ex["components"]),
        )
        assert arm_p.returncode == 0, arm_p.stderr
        arm_d = parse_strict_json(arm_p.stdout, "CS_arm_cg")
        sim_tr = parse_strict_json(
            run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(quad_ex)).stdout,
            "CS_sim_cg",
        )["mass"]
        assert abs(arm_d["total_mass_g"] - sim_tr["auw_g"]) < 0.1, (arm_d["total_mass_g"], sim_tr["auw_g"])
        for ax in ("x", "y", "z"):
            assert abs(arm_d["cg_mm"][ax] - sim_tr["cg_mm"][ax]) < 0.05, (ax, arm_d["cg_mm"], sim_tr["cg_mm"])
        for ik in ("Ixx", "Iyy", "Izz"):
            assert abs(arm_d["inertia_kg_m2"][ik] - sim_tr["inertia_kg_m2"][ik]) < 1e-4, (ik, arm_d["inertia_kg_m2"], sim_tr["inertia_kg_m2"])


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
        ("UAV exporter (Phase 2)", check_uav_exporter),
        ("Battery pack optimizer (Phase 3)", check_battery_optimizer),
        ("Fixed-wing & QuadPlane calculator (Phase 4)", check_fixed_wing_vtol),
        ("RF link budget, Fresnel & EMI coexistence (Phase 5)", check_rf_link_budget),
        ("Flight log analyzer (Phase 6a + 6b)", check_flight_log_analysis),
        ("KiCad S-expression auditor (Phase 7)", check_kicad_audit),
        ("Cross-skill E2E bridges", check_cross_skill_bridges),
    ])
    for label, fn in checks:
        fn()
        print(f"[PASS] {label}")
    print("\nAll plugin verification checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
