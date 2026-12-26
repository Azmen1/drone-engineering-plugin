#!/usr/bin/env python3
"""Fail-closed PreToolUse safety gate for UAV flight parameter files."""

from __future__ import annotations

from collections import Counter
import json
import math
import re
import shlex
import sys
from pathlib import Path
from typing import Any

PARAM_EXTENSIONS = {".parm", ".param", ".params", ".px4params"}
TARGET_TOOLS = {"write_file", "edit_file", "run_command"}

CBRK_NAME_RE = re.compile(r"^CBRK_[A-Z0-9_]+$")
INLINE_COMMENT_RE = re.compile(r"(?:#|//).*$")
QGC_5COL_RE = re.compile(r"^\s*\d+\s+\d+\s+([A-Za-z_][A-Za-z0-9_]*)\s+(\S+)\s+\d+\s*$")
KV_SEP_RE = re.compile(r"""^\s*(["']?)([A-Za-z_][A-Za-z0-9_]*)\1\s*(?:=|,|\s)\s*(\S+)\s*$""")
TARGET_PARAM_RE = re.compile(r"""^\s*(?:param\s+set(?:-default)?\s+(?:-\S+\s+)*)?(?:["']?)(ARMING_CHECK|CBRK_[A-Z0-9_]+)(?:["']?)(?:\s*=|\s*,|\s+)""", re.IGNORECASE)
PARAM_EXT_CMD_RE = re.compile(r"\.(?:parm|param|params|px4params)\b", re.IGNORECASE)
PARAM_WORD_CMD_RE = re.compile(r"\b(?:parm|param|params|px4params)\b", re.IGNORECASE)
DYNAMIC_WRITE_TARGET_RE = re.compile(r"(?:>>?|\b(?:tee|cp|mv|ln|rsync|install|dd)\b)[^\n]*\$", re.IGNORECASE)
SAFE_READONLY_CMDS = frozenset({
    "cat", "head", "tail", "grep", "egrep", "fgrep", "rg", "wc",
    "ls", "stat", "file", "diff", "cmp", "sha256sum", "md5sum",
})
SHELL_META_RE = re.compile(r"[;&|><`$\n\r]")
SAFE_ECHO_REDIR_RE = re.compile(r"^\s*echo\s+'([^']*)'\s*(?:>>?)\s*([A-Za-z0-9_./-]+)\s*$")
SAFETY_PARAM_NAME_RE = re.compile(r"\b(ARMING_CHECK|CBRK_[A-Z0-9_]+)\b", re.IGNORECASE)
MAX_CONTEXT_READ_BYTES = 512 * 1024


def _sanitize_utf8(obj: Any) -> Any:
    if isinstance(obj, str):
        return obj.encode("utf-8", errors="replace").decode("utf-8")
    if isinstance(obj, dict):
        return {_sanitize_utf8(k): _sanitize_utf8(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_sanitize_utf8(v) for v in obj]
    return obj


def _emit(payload: dict[str, Any]) -> int:
    clean = _sanitize_utf8(payload)
    sys.stdout.write(json.dumps(clean, allow_nan=False) + "\n")
    return 0


def _force_ask(reason: str) -> int:
    return _emit({"decision": "force_ask", "reason": reason})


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


def _is_param_path(path_str: str, cwd_val: Any = None) -> tuple[bool, Path, bool, bool]:
    """Return (is_param, target_path, rel_without_cwd, unresolvable_symlink)."""
    cleaned = path_str.strip()
    raw_p = Path(cleaned)
    if raw_p.is_absolute():
        cand_p = raw_p
        rel_without_cwd = False
    elif isinstance(cwd_val, str) and cwd_val.strip():
        cand_p = Path(cwd_val.strip()) / raw_p
        rel_without_cwd = False
    else:
        cand_p = raw_p
        rel_without_cwd = True

    try:
        resolved_p = cand_p.resolve(strict=False)
    except (OSError, RuntimeError):
        return True, cand_p, rel_without_cwd, True

    is_param = (
        raw_p.suffix.lower() in PARAM_EXTENSIONS
        or cand_p.suffix.lower() in PARAM_EXTENSIONS
        or resolved_p.suffix.lower() in PARAM_EXTENSIONS
    )
    return is_param, resolved_p, rel_without_cwd, False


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


def _is_cmd_param_relevant(cmd_val: str, cwd_val: Any) -> tuple[bool, str | None]:
    if PARAM_EXT_CMD_RE.search(cmd_val):
        return True, None
    if PARAM_WORD_CMD_RE.search(cmd_val) and ("$" in cmd_val or "`" in cmd_val):
        return True, "dynamic-param-extension"
    if SAFETY_PARAM_NAME_RE.search(cmd_val) and DYNAMIC_WRITE_TARGET_RE.search(cmd_val):
        return True, "dynamic-safety-param-write"
    try:
        tokens = shlex.split(cmd_val, posix=True)
    except ValueError:
        tokens = cmd_val.split()
    for raw_tok in tokens:
        tok = re.sub(r"^\d*>>?", "", raw_tok.strip())
        if tok.lower().startswith("of="):
            tok = tok[3:]
        tok = tok.strip("'\"")
        if not tok or tok.startswith("-") or len(tok) >= 1024:
            continue
        is_p, _resolved, _rel, unres = _is_param_path(tok, cwd_val)
        if unres:
            return True, f"unresolvable-symlink:{tok}"
        if is_p:
            return True, None
    return False, None


def _is_allowed_readonly_cmd(cmd_val: str) -> bool:
    if SHELL_META_RE.search(cmd_val):
        return False
    try:
        tokens = shlex.split(cmd_val, posix=True)
    except ValueError:
        return False
    if not tokens:
        return False
    return Path(tokens[0]).name in SAFE_READONLY_CMDS


def _is_allowed_safe_echo_redir(cmd_val: str) -> bool:
    if "\\" in cmd_val or "\n" in cmd_val or "\r" in cmd_val or ";" in cmd_val or "&" in cmd_val or "|" in cmd_val or "<" in cmd_val or "`" in cmd_val or "$" in cmd_val:
        return False
    m = SAFE_ECHO_REDIR_RE.match(cmd_val)
    if not m:
        return False
    payload = m.group(1)
    for raw_line in payload.split("\n"):
        stripped = raw_line.lstrip("\ufeff").strip()
        if not stripped or stripped.startswith("#") or stripped.startswith("//"):
            continue
        if _parse_param_line(stripped) is None:
            return False
    return len(_scan_snippet(payload)) == 0


def _evaluate_run_command(args: dict[str, Any], cwd_val: Any) -> int:
    has_cmd, cmd_val = _get_arg(args, "CommandLine", "command")
    if not has_cmd or not isinstance(cmd_val, str):
        return _deny("safety_hook invalid run_command payload: 'CommandLine' must be a string (fail-closed).")

    relevant, rel_reason = _is_cmd_param_relevant(cmd_val, cwd_val)
    if not relevant:
        return _allow()

    if _is_allowed_readonly_cmd(cmd_val):
        return _allow()

    if _is_allowed_safe_echo_redir(cmd_val):
        return _allow()

    findings = _scan_snippet(cmd_val.replace("\\n", "\n").replace("\\r", "\n"))
    if not findings:
        if rel_reason:
            findings.append(f"<{rel_reason}>")
        else:
            sm = SAFETY_PARAM_NAME_RE.search(cmd_val)
            if sm:
                findings.append(f"{sm.group(1).upper()}=<non-allowlisted-shell-command>")
            else:
                findings.append("<non-allowlisted-shell-command-on-param-file>")
    unique_findings = ", ".join(dict.fromkeys(findings))
    return _force_ask(
        f"Safety gate (flight-param-safety-gate): shell command may modify flight parameters "
        f"({unique_findings}). Explicit human confirmation is required "
        "('# PROPS-OFF' is documentary only and does not bypass this gate)."
    )


def _scan_snippet(snippet: str) -> list[str]:
    findings: list[str] = []
    for raw_line in snippet.split("\n"):
        sub_lines = [raw_line] if "\r" not in raw_line else [raw_line.replace("\r", " "), *raw_line.split("\r")]
        for sub in sub_lines:
            parsed = _parse_param_line(sub)
            if parsed is None:
                continue
            name, raw_val = parsed
            is_finite, num = _parse_numeric(raw_val)

            if name == "ARMING_CHECK":
                if not is_finite or num != 1.0:
                    findings.append(f"{name}={raw_val}")
            elif CBRK_NAME_RE.match(name):
                if not is_finite or num != 0.0:
                    findings.append(f"{name}={raw_val}")
    return findings


def _apply_simultaneous_edits(
    base_text: str,
    pairs: list[tuple[str | None, str]],
) -> tuple[str | None, bool]:
    spans: list[tuple[int, int, str]] = []
    for target, rep in pairs:
        if not target:
            continue
        pos = 0
        while True:
            idx = base_text.find(target, pos)
            if idx == -1:
                break
            spans.append((idx, idx + len(target), rep))
            pos = idx + len(target)
    if not spans:
        return base_text, False
    spans.sort(key=lambda s: (s[0], s[1]))
    for i in range(1, len(spans)):
        if spans[i][0] < spans[i - 1][1]:
            return None, True
    parts: list[str] = []
    cursor = 0
    for start, end, rep in spans:
        parts.append(base_text[cursor:start])
        parts.append(rep)
        cursor = end
    parts.append(base_text[cursor:])
    return "".join(parts), False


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

    cwd_val = payload.get("cwd")

    if tool_name == "run_command":
        return _evaluate_run_command(args, cwd_val)

    has_path, path_val = _get_arg(args, "Path", "path")
    if not has_path or not isinstance(path_val, str) or not path_val.strip():
        return _deny("safety_hook missing or invalid 'Path' argument (fail-closed).")

    is_param, target_path, rel_without_cwd, unresolvable_symlink = _is_param_path(path_val, cwd_val)
    if unresolvable_symlink:
        return _force_ask(
            f"Safety gate (flight-param-safety-gate): cannot safely resolve symlink path '{path_val}'. "
            "Explicit human confirmation is required ('# PROPS-OFF' is documentary only and does not bypass this gate)."
        )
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
        if is_append:
            if read_status in ("too_large", "decode_error", "os_error"):
                return _force_ask(
                    f"Safety gate (flight-param-safety-gate): cannot verify Append on {target_path.name} "
                    f"({read_status}). Explicit human confirmation is required "
                    "('# PROPS-OFF' is documentary only and does not bypass this gate)."
                )
            label = ", ".join(dict.fromkeys(findings)) if findings else "<append-without-context>"
            return _force_ask(
                f"Safety gate (flight-param-safety-gate): write_file with Append=true on "
                f"{target_path.name} ({label}). Explicit human confirmation is required "
                "('# PROPS-OFF' is documentary only and does not bypass this gate)."
            )
        if findings:
            unique_findings = ", ".join(dict.fromkeys(findings))
            return _force_ask(
                f"Safety gate (flight-param-safety-gate): {target_path.name} alters or disables pre-arm/safety checks "
                f"({unique_findings}). Explicit human confirmation is required "
                "('# PROPS-OFF' is documentary only and does not bypass this gate)."
            )
        return _allow()

    # edit_file: fail-safe force_ask when existing file cannot be safely verified as UTF-8 <= 512 KB
    if read_status in ("too_large", "decode_error", "os_error"):
        return _force_ask(
            f"Safety gate (flight-param-safety-gate): cannot read {target_path.name} for context-aware "
            f"safety check ({read_status}). Explicit human confirmation is required "
            "('# PROPS-OFF' is documentary only and does not bypass this gate)."
        )
    if rel_without_cwd and read_status == "missing":
        return _force_ask(
            f"Safety gate (flight-param-safety-gate): relative path '{path_val}' cannot be verified on disk "
            "without workspace 'cwd'. Explicit human confirmation is required "
            "('# PROPS-OFF' is documentary only and does not bypass this gate)."
        )

    unwaived: list[str] = []
    for target, snippet in pairs:
        findings = _scan_edit_pair(target, snippet, base_text)
        if findings:
            unwaived.extend(findings)

    # Composed multi-edit check: catches split/overlapping edits against original text offsets.
    if len(pairs) > 1:
        if base_text is not None:
            composed, overlapping = _apply_simultaneous_edits(base_text, pairs)
            if overlapping or composed is None:
                unwaived.append("<overlapping-edits>")
            else:
                comp_delta = _delta_findings(base_text, composed)
                if comp_delta:
                    unwaived.extend(comp_delta)
        else:
            for i, (_, rep_i) in enumerate(pairs):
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
        return _force_ask(
            f"Safety gate (flight-param-safety-gate): {target_path.name} alters or disables pre-arm/safety checks "
            f"({unique_findings}). Explicit human confirmation is required "
            "('# PROPS-OFF' is documentary only and does not bypass this gate)."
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
