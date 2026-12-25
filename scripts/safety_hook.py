#!/usr/bin/env python3
"""Fail-closed PreToolUse safety gate for UAV flight parameter files."""

from __future__ import annotations

from collections import Counter
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

PARAM_EXTENSIONS = {".parm", ".param", ".params", ".px4params"}
TARGET_TOOLS = {"write_file", "edit_file", "run_command"}

_PROPS_OFF_REASON = r"(?:\s*[:\-]\s*(?:bench(?:\s+(?:test(?:ing)?|only))?|bancada|for\s+props[-\s]+off\s+bench\s+testing\s+only))?"
PROPS_OFF_LINE_RE = re.compile(
    rf"^\s*(?:#|//)\s*PROPS[-\s]+OFF{_PROPS_OFF_REASON}\s*$",
    re.IGNORECASE,
)
PROPS_OFF_SHELL_TRAILING_RE = re.compile(
    rf"(?:^|\s)(?:#|//)\s*PROPS[-\s]+OFF{_PROPS_OFF_REASON}\s*$",
    re.IGNORECASE,
)
CBRK_NAME_RE = re.compile(r"^CBRK_[A-Z0-9_]+$")
INLINE_COMMENT_RE = re.compile(r"(?:#|//).*$")
QGC_5COL_RE = re.compile(r"^\s*\d+\s+\d+\s+([A-Za-z_][A-Za-z0-9_]*)\s+(\S+)\s+\d+\s*$")
KV_SEP_RE = re.compile(r"""^\s*(["']?)([A-Za-z_][A-Za-z0-9_]*)\1\s*(?:=|,|\s)\s*(\S+)\s*$""")
TARGET_PARAM_RE = re.compile(r"""^\s*(?:param\s+set(?:-default)?\s+(?:-\S+\s+)*)?(?:["']?)(ARMING_CHECK|CBRK_[A-Z0-9_]+)(?:["']?)(?:\s*=|\s*,|\s+)""", re.IGNORECASE)
PARAM_EXT_CMD_RE = re.compile(r"\.(?:parm|param|params|px4params)\b", re.IGNORECASE)
WRITE_OR_CHAIN_RE = re.compile(
    r"(?:>>?|<<|\btee\b|;|&&|\|\||\||\bsed\s+[^\n]*(?:--in-place(?:=\S+)?|-[A-Za-z]*i\S*)|\b[gm]?awk\b[^\n]*-i\s+inplace\b|\b(?:perl|python3?|ruby|node)\b|\b(?:cp|mv|dd|install|truncate)\b|`|\$\()",
    re.IGNORECASE,
)
SCRIPT_MUTATE_RE = re.compile(
    r"(?:\bsed\s+[^\n]*(?:--in-place(?:=\S+)?|-[A-Za-z]*i\S*)|\b[gm]?awk\b[^\n]*-i\s+inplace\b|\b(?:perl|python3?|ruby|node)\b)",
    re.IGNORECASE,
)
OPAQUE_COPY_RE = re.compile(r"\b(?:cp|mv|install|dd)\b", re.IGNORECASE)
SHELL_REDIR_RE = re.compile(r"\d*>>?\s*\S+")
SHELL_ECHO_PREFIX_RE = re.compile(r"^\s*echo(?:\s+-[enE]+)*\s+", re.IGNORECASE)
SHELL_PRINTF_PREFIX_RE = re.compile(r"""^\s*printf\s+(?:'[^']*'|"[^"]*"|\S+)\s+""", re.IGNORECASE)
SAFETY_PARAM_NAME_RE = re.compile(r"\b(ARMING_CHECK|CBRK_[A-Z0-9_]+)\b", re.IGNORECASE)
MAX_CONTEXT_READ_BYTES = 512 * 1024


def _has_props_off_waiver(text: str, *, allow_shell_trailing: bool = False) -> bool:
    pat = PROPS_OFF_SHELL_TRAILING_RE if allow_shell_trailing else PROPS_OFF_LINE_RE
    for line in text.splitlines():
        cleaned = line.lstrip("\ufeff")
        if pat.search(cleaned):
            return True
    return False


def _emit(payload: dict[str, Any]) -> int:
    sys.stdout.write(json.dumps(payload, allow_nan=False) + "\n")
    return 0


def _deny(reason: str) -> int:
    return _emit({"decision": "deny", "reason": reason})


def _allow() -> int:
    return _emit({"decision": "allow"})


def _get_arg(args: dict[str, Any], primary: str, fallback: str) -> tuple[bool, Any]:
    if primary in args:
        return True, args[primary]
    if fallback in args:
        return True, args[fallback]
    return False, None


def _parse_numeric(raw_val: str) -> tuple[bool, float]:
    text = raw_val.strip()
    try:
        num = float(int(text, 0))
    except ValueError:
        try:
            num = float(text)
        except ValueError:
            return False, math.nan
    if not math.isfinite(num):
        return False, num
    return True, num


def _parse_param_line(line: str) -> tuple[str, str] | None:
    stripped = line.lstrip("\ufeff").strip()
    if not stripped or stripped.startswith("#") or stripped.startswith("//"):
        return None
    code = INLINE_COMMENT_RE.sub("", stripped).strip()
    if not code:
        return None

    tokens = code.split()
    if len(tokens) >= 4 and tokens[0].lower() == "param" and tokens[1].lower() in ("set", "set-default"):
        idx = 2
        while idx < len(tokens) and tokens[idx].startswith("-"):
            idx += 1
        if idx + 1 < len(tokens):
            name = tokens[idx]
            if len(name) >= 2 and name[0] == name[-1] and name[0] in ('"', "'"):
                name = name[1:-1]
            if re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", name):
                return name.upper(), tokens[idx + 1]
        return None

    qgc_match = QGC_5COL_RE.match(code)
    if qgc_match:
        return qgc_match.group(1).upper(), qgc_match.group(2)

    kv_match = KV_SEP_RE.match(code)
    if kv_match:
        return kv_match.group(2).upper(), kv_match.group(3)

    return None


def _is_param_path(path_str: str) -> tuple[bool, Path]:
    cleaned = path_str.strip()
    raw_p = Path(cleaned)
    try:
        resolved_p = raw_p.resolve(strict=False)
    except OSError:
        resolved_p = raw_p
    is_param = (
        raw_p.suffix.lower() in PARAM_EXTENSIONS
        or resolved_p.suffix.lower() in PARAM_EXTENSIONS
    )
    return is_param, resolved_p


def _extract_edit_pairs(tool_name: str, args: dict[str, Any]) -> tuple[list[tuple[str | None, str]] | None, str | None]:
    if tool_name == "write_file":
        has_content, content = _get_arg(args, "Content", "content")
        if not has_content or not isinstance(content, str):
            return None, "safety_hook invalid write_file payload: 'Content' must be a string (fail-closed)."
        return [(None, content)], None

    has_rep, rep = _get_arg(args, "Replacement", "replacement")
    has_edits, edits = _get_arg(args, "Edits", "edits")
    if not has_rep and not has_edits:
        return None, "safety_hook invalid edit_file payload: missing 'Replacement' and 'Edits' (fail-closed)."

    pairs: list[tuple[str | None, str]] = []
    if has_rep:
        if not isinstance(rep, str):
            return None, "safety_hook invalid edit_file payload: 'Replacement' must be a string (fail-closed)."
        has_tgt, tgt = _get_arg(args, "Target", "target")
        if not has_tgt:
            has_tgt, tgt = _get_arg(args, "TargetContent", "target_content")
        tgt_str = tgt if (has_tgt and isinstance(tgt, str)) else None
        pairs.append((tgt_str, rep))

    if has_edits:
        if not isinstance(edits, list):
            return None, "safety_hook invalid edit_file payload: 'Edits' must be a list (fail-closed)."
        for idx, item in enumerate(edits):
            if not isinstance(item, dict):
                return None, f"safety_hook invalid edit_file payload: 'Edits[{idx}]' must be an object (fail-closed)."
            has_item_rep, item_rep = _get_arg(item, "Replacement", "replacement")
            if not has_item_rep or not isinstance(item_rep, str):
                return (
                    None,
                    f"safety_hook invalid edit_file payload: 'Edits[{idx}].Replacement' must be a string (fail-closed).",
                )
            has_itgt, itgt = _get_arg(item, "Target", "target")
            if not has_itgt:
                has_itgt, itgt = _get_arg(item, "TargetContent", "target_content")
            itgt_str = itgt if (has_itgt and isinstance(itgt, str)) else None
            pairs.append((itgt_str, item_rep))

    return pairs, None


def _read_existing_text(path_obj: Path) -> tuple[str, str | None]:
    try:
        if not path_obj.is_file():
            return "missing", None
        if path_obj.stat().st_size > MAX_CONTEXT_READ_BYTES:
            return "too_large", None
        return "ok", path_obj.read_text(encoding="utf-8")
    except UnicodeDecodeError:
        return "decode_error", None
    except OSError:
        return "os_error", None


def _delta_findings(before_text: str, after_text: str) -> list[str]:
    delta = Counter(_scan_snippet(after_text)) - Counter(_scan_snippet(before_text))
    return list(delta.elements())


def _scan_edit_pair(target: str | None, rep: str, base_text: str | None) -> list[str]:
    findings = _scan_snippet(rep)
    if findings:
        return findings

    # Context-aware delta check when target exists on disk (read-only simulation in memory)
    # Also catches Replacement == "" uncommenting '# ARMING_CHECK 0' or turning '10' into '0'.
    if base_text is not None and target:
        idx = base_text.find(target)
        while idx != -1:
            line_start = base_text.rfind("\n", 0, idx) + 1
            end_pos = idx + len(target)
            line_end = base_text.find("\n", end_pos)
            if line_end == -1:
                line_end = len(base_text)
            orig_slice = base_text[line_start:line_end]
            resulting_slice = base_text[line_start:idx] + rep + base_text[end_pos:line_end]
            findings.extend(_delta_findings(orig_slice, resulting_slice))
            idx = base_text.find(target, end_pos)
        if findings:
            return findings

    # Fallback when file is unavailable: synthesize NAME + Replacement if Target starts with critical param
    if base_text is None and target and rep.strip() and "\n" not in rep:
        m = TARGET_PARAM_RE.match(target)
        if m:
            synth = f"{m.group(1).upper()} {rep.strip()}"
            findings.extend(_scan_snippet(synth))
    return findings


def _evaluate_run_command(args: dict[str, Any]) -> int:
    has_cmd, cmd_val = _get_arg(args, "CommandLine", "command")
    if not has_cmd or not isinstance(cmd_val, str):
        return _deny("safety_hook invalid run_command payload: 'CommandLine' must be a string (fail-closed).")

    if not PARAM_EXT_CMD_RE.search(cmd_val):
        return _allow()

    # Never apply read-only fast-path when write or chaining operators appear.
    if not WRITE_OR_CHAIN_RE.search(cmd_val):
        return _allow()

    if _has_props_off_waiver(cmd_val, allow_shell_trailing=True):
        return _allow()

    findings: list[str] = []
    normalized_text = cmd_val.replace("\\n", "\n").replace("\\r", "\n")
    candidates: list[str] = [normalized_text]
    for seg in re.split(r"[;&|`]+|\$\(", normalized_text):
        candidates.append(seg)
        no_redir = SHELL_REDIR_RE.sub("", seg).strip()
        if no_redir:
            candidates.append(no_redir)
            echo_stripped = SHELL_ECHO_PREFIX_RE.sub("", no_redir).strip()
            if echo_stripped and echo_stripped != no_redir:
                candidates.append(echo_stripped)
            printf_stripped = SHELL_PRINTF_PREFIX_RE.sub("", no_redir).strip()
            if printf_stripped and printf_stripped != no_redir:
                candidates.append(printf_stripped)
    for m in re.finditer(r"""'([^']*)'|"([^"]*)" """, normalized_text, re.VERBOSE):
        inner = m.group(1) if m.group(1) is not None else m.group(2)
        if inner:
            candidates.append(inner)
    for cand in candidates:
        findings.extend(_scan_snippet(cand))

    if not findings and SCRIPT_MUTATE_RE.search(cmd_val):
        sm = SAFETY_PARAM_NAME_RE.search(cmd_val)
        if sm:
            findings.append(f"{sm.group(1).upper()}=<scripted-mutation>")

    if not findings and OPAQUE_COPY_RE.search(cmd_val):
        findings.append("<opaque-file-copy-to-param>")

    if not findings:
        sm = SAFETY_PARAM_NAME_RE.search(cmd_val)
        if sm:
            has_safe_assignment = False
            for cand in candidates:
                for raw_line in cand.splitlines():
                    parsed = _parse_param_line(raw_line)
                    if parsed is None:
                        continue
                    pname, pval = parsed
                    ok_num, num = _parse_numeric(pval)
                    if pname == "ARMING_CHECK" and ok_num and num > 0.0:
                        has_safe_assignment = True
                    elif CBRK_NAME_RE.match(pname) and ok_num and num == 0.0:
                        has_safe_assignment = True
            if not has_safe_assignment:
                findings.append(f"{sm.group(1).upper()}=<shell-write-mutation>")

    if findings:
        unique_findings = ", ".join(dict.fromkeys(findings))
        return _emit(
            {
                "decision": "force_ask",
                "reason": (
                    f"Safety gate (flight-param-safety-gate): shell command may modify flight parameters "
                    f"({unique_findings}) without a dedicated '# PROPS-OFF' comment. "
                    "Confirm explicitly, or add '# PROPS-OFF' for props-off bench testing only."
                ),
            }
        )
    return _allow()


def _scan_snippet(snippet: str) -> list[str]:
    findings: list[str] = []
    for raw_line in snippet.splitlines():
        parsed = _parse_param_line(raw_line)
        if parsed is None:
            continue
        name, raw_val = parsed
        is_finite, num = _parse_numeric(raw_val)

        if name == "ARMING_CHECK":
            if not is_finite or num <= 0.0:
                findings.append(f"{name}={raw_val}")
        elif CBRK_NAME_RE.match(name):
            if not is_finite or num != 0.0:
                findings.append(f"{name}={raw_val}")
    return findings


def _evaluate(raw_stdin: str) -> int:
    if not raw_stdin.strip():
        return _deny("safety_hook received empty stdin payload (fail-closed).")

    def _reject_constant(token: str) -> Any:
        raise ValueError(f"Non-finite JSON constant rejected: {token}")

    payload = json.loads(raw_stdin, parse_constant=_reject_constant)
    if not isinstance(payload, dict):
        return _deny("safety_hook stdin JSON root must be an object (fail-closed).")

    tool_call = payload.get("toolCall")
    if not isinstance(tool_call, dict):
        return _deny("safety_hook missing or invalid 'toolCall' object (fail-closed).")

    tool_name = tool_call.get("name")
    if not isinstance(tool_name, str) or not tool_name:
        return _deny("safety_hook missing or invalid 'toolCall.name' string (fail-closed).")

    if tool_name not in TARGET_TOOLS:
        return _allow()

    args = tool_call.get("args")
    if not isinstance(args, dict):
        return _deny("safety_hook missing or invalid 'toolCall.args' object (fail-closed).")

    if tool_name == "run_command":
        return _evaluate_run_command(args)

    has_path, path_val = _get_arg(args, "Path", "path")
    if not has_path or not isinstance(path_val, str) or not path_val.strip():
        return _deny("safety_hook missing or invalid 'Path' argument (fail-closed).")

    is_param, target_path = _is_param_path(path_val)
    if not is_param:
        return _allow()

    pairs, err = _extract_edit_pairs(tool_name, args)
    if err is not None or pairs is None:
        return _deny(err or "safety_hook failed to extract edit snippets (fail-closed).")

    read_status, base_text = _read_existing_text(target_path)

    if tool_name == "write_file":
        has_append, append_val = _get_arg(args, "Append", "append")
        if has_append and not isinstance(append_val, bool):
            return _deny("safety_hook invalid write_file payload: 'Append' must be a boolean (fail-closed).")
        is_append = bool(has_append and append_val is True)
        snippet = pairs[0][1]
        findings = _scan_snippet(snippet)
        has_waiver = _has_props_off_waiver(snippet)
        if is_append:
            if read_status in ("too_large", "decode_error", "os_error"):
                return _emit(
                    {
                        "decision": "force_ask",
                        "reason": (
                            f"Safety gate (flight-param-safety-gate): cannot verify Append on {target_path.name} "
                            f"({read_status}). Confirm explicitly."
                        ),
                    }
                )
            if not has_waiver:
                label = ", ".join(dict.fromkeys(findings)) if findings else "<append-without-context>"
                return _emit(
                    {
                        "decision": "force_ask",
                        "reason": (
                            f"Safety gate (flight-param-safety-gate): write_file with Append=true on "
                            f"{target_path.name} ({label}) requires explicit confirmation or a dedicated "
                            "'# PROPS-OFF' comment."
                        ),
                    }
                )
        if findings and not has_waiver:
            unique_findings = ", ".join(dict.fromkeys(findings))
            return _emit(
                {
                    "decision": "force_ask",
                    "reason": (
                        f"Safety gate (flight-param-safety-gate): {target_path.name} disables pre-arm/safety checks "
                        f"({unique_findings}) without a dedicated '# PROPS-OFF' comment in the same edit snippet. "
                        "Confirm explicitly, or add a dedicated '# PROPS-OFF' (or '// PROPS-OFF') comment for "
                        "props-off bench testing only."
                    ),
                }
            )
        return _allow()

    # edit_file: fail-safe force_ask when existing file cannot be safely verified as UTF-8 <= 512 KB
    if read_status in ("too_large", "decode_error", "os_error"):
        return _emit(
            {
                "decision": "force_ask",
                "reason": (
                    f"Safety gate (flight-param-safety-gate): cannot read {target_path.name} for context-aware "
                    f"safety check ({read_status}). Confirm explicitly."
                ),
            }
        )

    unwaived: list[str] = []
    for target, snippet in pairs:
        findings = _scan_edit_pair(target, snippet, base_text)
        if findings and not _has_props_off_waiver(snippet):
            unwaived.extend(findings)

    # Composed multi-edit check: catches split edits across Edits[] items.
    if len(pairs) > 1:
        all_waived = all(_has_props_off_waiver(snippet) for _, snippet in pairs)
        if base_text is not None:
            composed = base_text
            for target, snippet in pairs:
                if target:
                    composed = composed.replace(target, snippet)
            comp_delta = _delta_findings(base_text, composed)
            if comp_delta and not all_waived:
                unwaived.extend(comp_delta)
        else:
            for i, (_, rep_i) in enumerate(pairs):
                if _has_props_off_waiver(rep_i):
                    continue
                m = SAFETY_PARAM_NAME_RE.search(rep_i)
                if not m:
                    continue
                param_name = m.group(1).upper()
                for j, (_, rep_j) in enumerate(pairs):
                    if i == j or not rep_j.strip() or "\n" in rep_j:
                        continue
                    synth = f"{param_name} {rep_j.strip()}"
                    synth_findings = _scan_snippet(synth)
                    if synth_findings:
                        unwaived.extend(synth_findings)

    if unwaived:
        unique_findings = ", ".join(dict.fromkeys(unwaived))
        return _emit(
            {
                "decision": "force_ask",
                "reason": (
                    f"Safety gate (flight-param-safety-gate): {target_path.name} disables pre-arm/safety checks "
                    f"({unique_findings}) without a dedicated '# PROPS-OFF' comment in the same edit snippet. "
                    "Confirm explicitly, or add a dedicated '# PROPS-OFF' (or '// PROPS-OFF') comment for "
                    "props-off bench testing only."
                ),
            }
        )

    return _allow()


def main() -> int:
    try:
        raw_stdin = sys.stdin.read()
        return _evaluate(raw_stdin)
    except BaseException as exc:  # fail-closed: Antigravity treats non-zero exits as fail-open
        return _deny(f"safety_hook internal error (fail-closed): {type(exc).__name__}: {exc}")


if __name__ == "__main__":
    raise SystemExit(main())
