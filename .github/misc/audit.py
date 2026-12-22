#!/usr/bin/env python3
"""Audit all dependencies declared in pyproject.toml with pip-audit."""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

MISC = Path(__file__).resolve().parent
if str(MISC) not in sys.path:
    sys.path.insert(0, str(MISC))

import meta  # noqa: E402


def dependency_lines(pyproject: dict[str, object]) -> list[str]:
    project = pyproject.get("project") if isinstance(pyproject.get("project"), dict) else {}
    lines: list[str] = []
    deps = project.get("dependencies") if isinstance(project, dict) else []
    if isinstance(deps, list):
        lines.extend(str(item) for item in deps)
    extras = project.get("optional-dependencies") if isinstance(project, dict) else {}
    if isinstance(extras, dict):
        for group in sorted(extras):
            items = extras[group]
            if isinstance(items, list):
                lines.extend(str(item) for item in items)
    # Preserve order, drop duplicates.
    seen: set[str] = set()
    unique: list[str] = []
    for line in lines:
        if line not in seen:
            seen.add(line)
            unique.append(line)
    return unique


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", default=str(meta.ROOT))
    args = parser.parse_args(argv)
    root = Path(args.root)
    try:
        pyproject = meta.load_pyproject(root)
        meta.validate_config(pyproject, root)
    except meta.ConfigError as exc:
        print(f"[audit] error: {exc}", file=sys.stderr)
        return 2
    deps = dependency_lines(pyproject)
    if not deps:
        print("[audit] OK (no dependencies declared)")
        return 0
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False, encoding="utf-8") as handle:
        handle.write("\n".join(deps) + "\n")
        req_path = Path(handle.name)
    try:
        done = subprocess.run(
            [sys.executable, "-m", "pip_audit", "-r", str(req_path), "--strict", "--progress-spinner", "off"],
            capture_output=False,
            text=True,
            check=False,
        )
    finally:
        req_path.unlink(missing_ok=True)
    if done.returncode != 0:
        print(f"[audit] FAIL (pip-audit exit {done.returncode})", file=sys.stderr)
        return 1
    print(f"[audit] OK ({len(deps)} declared requirement(s))")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
