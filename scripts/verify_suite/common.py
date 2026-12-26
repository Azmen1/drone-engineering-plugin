"""Shared helpers for the drone-engineering plugin verification suite."""

from __future__ import annotations

import json
import math
import re
import subprocess
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent.parent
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


def run_cmd(
    cmd: list[str],
    stdin_text: str | None = None,
    *,
    timeout: float = 30.0,
    cwd: str | Path | None = None,
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        cmd,
        input=stdin_text,
        text=True,
        capture_output=True,
        check=False,
        timeout=timeout,
        cwd=str(cwd) if cwd is not None else None,
    )

