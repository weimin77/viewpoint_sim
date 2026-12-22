"""Tests for the canonical Agent Skills manifest, skillkit validation and view sync."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SKILLKIT = ROOT / ".github/skills/_shared/skillkit/cli.py"


def _run_skillkit(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SKILLKIT), *args],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )


def _skill_temp(tmp_path: Path) -> Path:
    root = tmp_path / "repo"
    shutil.copytree(
        ROOT / ".github/skills",
        root / ".github/skills",
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".skillkit"),
    )
    (root / "pyproject.toml").write_text(
        "# minimal fixture for skillkit\n[tool.pyseed]\nis_template = true\n", encoding="utf-8"
    )
    return root


def test_repository_skills_validate_strict_and_catalog() -> None:
    valid = _run_skillkit("validate", "--strict")
    assert valid.returncode == 0, valid.stdout + valid.stderr
    catalog = _run_skillkit("catalog", "--format", "json")
    assert catalog.returncode == 0
    data = json.loads(catalog.stdout)
    names = {entry["name"] for entry in data["skills"]}
    assert "het-agent" in names
    assert "het-preflight" in names
    assert len(names) == 16


def test_view_sync_copy_check_and_drift(tmp_path: Path) -> None:
    root = _skill_temp(tmp_path)
    check_before = _run_skillkit("--root", str(root), "sync", "--check")
    assert check_before.returncode == 0
    assert "not materialized" in check_before.stdout
    synced = _run_skillkit("--root", str(root), "sync", "--view-mode", "copy")
    assert synced.returncode == 0, synced.stdout + synced.stderr
    view = root / ".agents/skills"
    assert (view / "manifest.json").is_file()
    canonical_files = {
        p.relative_to(root / ".github/skills").as_posix()
        for p in (root / ".github/skills").rglob("*")
        if p.is_file() and "__pycache__" not in p.parts
    }
    view_files = {
        p.relative_to(view).as_posix() for p in view.rglob("*") if p.is_file() and "__pycache__" not in p.parts
    }
    assert canonical_files == view_files
    for rel in canonical_files:
        assert (root / ".github/skills" / rel).read_bytes() == (view / rel).read_bytes()
    checked = _run_skillkit("--root", str(root), "sync", "--check", "--require")
    assert checked.returncode == 0, checked.stdout + checked.stderr
    (view / "README.md").write_text("drifted\n", encoding="utf-8")
    drift = _run_skillkit("--root", str(root), "sync", "--check")
    assert drift.returncode == 1
    assert "view drift" in drift.stderr
    repaired = _run_skillkit("--root", str(root), "sync", "--view-mode", "copy")
    assert repaired.returncode == 0
    assert _run_skillkit("--root", str(root), "sync", "--check").returncode == 0


def test_broken_manifest_rejected(tmp_path: Path) -> None:
    root = _skill_temp(tmp_path)
    manifest = root / ".github/skills/manifest.json"
    data = json.loads(manifest.read_text(encoding="utf-8"))
    data["skills"][0]["dependencies"] = ["does-not-exist"]
    manifest.write_text(json.dumps(data), encoding="utf-8")
    result = _run_skillkit("--root", str(root), "validate", "--strict")
    assert result.returncode == 1
    assert "does-not-exist" in result.stderr
