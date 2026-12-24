#!/usr/bin/env python3
"""Fail-closed PreToolUse safety gate for UAV flight parameter files."""

from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path
from typing import Any

PARAM_EXTENSIONS = {".parm", ".params", ".px4params"}
TARGET_TOOLS = {"write_file", "edit_file"}

PROPS_OFF_RE = re.compile(r"(?:#|//)\s*PROPS[-\s]+OFF\b", re.IGNORECASE)
CBRK_NAME_RE = re.compile(r"^CBRK_[A-Z0-9_]+$")
INLINE_COMMENT_RE = re.compile(r"(?:#|//).*$")
QGC_5COL_RE = re.compile(r"^\s*\d+\s+\d+\s+([A-Za-z_][A-Za-z0-9_]*)\s+(\S+)\s+\d+\s*$")
KV_SEP_RE = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*(?:=|,|\s)\s*(\S+)\s*$")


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
    stripped = line.strip()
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
            if re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", name):
                return name.upper(), tokens[idx + 1]
        return None

    qgc_match = QGC_5COL_RE.match(code)
    if qgc_match:
        return qgc_match.group(1).upper(), qgc_match.group(2)

    kv_match = KV_SEP_RE.match(code)
    if kv_match:
        return kv_match.group(1).upper(), kv_match.group(2)

    return None


def _scan_snippet(snippet: str) -> list[str]:
    findings: list[str] = []
    for raw_line in snippet.splitlines():
        parsed = _parse_param_line(raw_line)
        if parsed is None:
            continue
        name, raw_val = parsed
        is_finite, num = _parse_numeric(raw_val)

        if name == "ARMING_CHECK":
            if not is_finite or num == 0.0:
                findings.append(f"{name}={raw_val}")
        elif CBRK_NAME_RE.match(name):
            if not is_finite or num != 0.0:
                findings.append(f"{name}={raw_val}")
    return findings


def _extract_snippets(tool_name: str, args: dict[str, Any]) -> tuple[list[str] | None, str | None]:
    if tool_name == "write_file":
        has_content, content = _get_arg(args, "Content", "content")
        if not has_content or not isinstance(content, str):
            return None, "safety_hook invalid write_file payload: 'Content' must be a string (fail-closed)."
        return [content], None

    has_rep, rep = _get_arg(args, "Replacement", "replacement")
    has_edits, edits = _get_arg(args, "Edits", "edits")
    if not has_rep and not has_edits:
        return None, "safety_hook invalid edit_file payload: missing 'Replacement' and 'Edits' (fail-closed)."

    snippets: list[str] = []
    if has_rep:
        if not isinstance(rep, str):
            return None, "safety_hook invalid edit_file payload: 'Replacement' must be a string (fail-closed)."
        snippets.append(rep)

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
            snippets.append(item_rep)

    return snippets, None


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

    has_path, path_val = _get_arg(args, "Path", "path")
    if not has_path or not isinstance(path_val, str) or not path_val.strip():
        return _deny("safety_hook missing or invalid 'Path' argument (fail-closed).")

    target_path = Path(path_val)
    if target_path.suffix.lower() not in PARAM_EXTENSIONS:
        return _allow()

    snippets, err = _extract_snippets(tool_name, args)
    if err is not None or snippets is None:
        return _deny(err or "safety_hook failed to extract edit snippets (fail-closed).")

    unwaived: list[str] = []
    for snippet in snippets:
        findings = _scan_snippet(snippet)
        if findings and not PROPS_OFF_RE.search(snippet):
            unwaived.extend(findings)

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
