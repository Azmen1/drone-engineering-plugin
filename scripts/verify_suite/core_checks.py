"""Manifest, link, script, CLI validator, and safety-hook checks."""

from __future__ import annotations

import json
import os
import py_compile
import re
import stat
import sys
import tempfile
from pathlib import Path
from typing import Any

from .common import ROOT, parse_frontmatter, run_cmd, _strip_markdown_code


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
    suite_files = sorted((ROOT / "scripts" / "verify_suite").glob("*.py"))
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
        for sidx, sf in enumerate(suite_files):
            py_compile.compile(str(sf), cfile=os.path.join(tmpdir, f"suite_{sidx}.pyc"), doraise=True)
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

