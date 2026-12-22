"""Tests for emoji trigger decisions, message collection and release version updates."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover - Python 3.10
    import tomli as tomllib  # type: ignore[no-redef]

MISC = Path(__file__).resolve().parents[1]
ROOT = MISC.parents[1]


def _minimal_root(tmp_path: Path, *, triggers: dict[str, bool] | None = None) -> Path:
    (tmp_path / "LICENSE").write_text("license\n", encoding="utf-8")
    (tmp_path / "NOTICE").write_text("notice\n", encoding="utf-8")
    trigger_lines = "\n".join(f"{key} = {'true' if value else 'false'}" for key, value in (triggers or {}).items())
    (tmp_path / "pyproject.toml").write_text(
        '[project]\nname = "demo"\nversion = "1.0.0"\nlicense = "Apache-2.0"\n'
        'license-files = ["LICENSE", "NOTICE"]\n'
        '[tool.pyseed]\nschema = 1\nscaffold = "1.0.0"\n'
        "[tool.pyseed.coverage]\nall = 90\n"
        "[tool.pyseed.gui]\ndesktop = false\nweb = false\n"
        "[tool.pyseed.workflow_triggers]\n" + trigger_lines + "\n",
        encoding="utf-8",
    )
    return tmp_path


def test_pr_shift_left_and_emoji_docs(tmp_path: Path) -> None:
    import triggers

    root = _minimal_root(tmp_path)
    result = triggers.compute_decisions(
        root, messages=["docs(:book:): add guide", "chore(:wrench:): tidy"], event_name="pull_request"
    )
    decisions = result["decisions"]
    assert isinstance(decisions, dict)
    assert decisions == {
        "build": True,
        "tests": True,
        "docs": True,
        "security_scan": True,
        "release": False,
        "gui_package": False,
        "bootstrap": False,
    }
    assert "never on PR" in str(result["reasons"]["release"])


def test_push_single_emoji_and_release_forces_required_lines(tmp_path: Path) -> None:
    import triggers

    root = _minimal_root(tmp_path)
    build_only = triggers.compute_decisions(
        root, messages=["feat(:building_construction:): compile"], event_name="push"
    )
    decisions = build_only["decisions"]
    assert isinstance(decisions, dict)
    assert decisions["build"] is True
    assert decisions["tests"] is False
    assert decisions["docs"] is False
    assert decisions["security_scan"] is False
    assert decisions["release"] is False
    assert decisions["gui_package"] is False
    assert decisions["bootstrap"] is False

    release = triggers.compute_decisions(root, messages=["feat(:package:): ship it"], event_name="push")
    decisions = release["decisions"]
    assert isinstance(decisions, dict)
    assert decisions["release"] is True
    assert decisions["build"] is True
    assert decisions["tests"] is True
    assert decisions["security_scan"] is True
    assert decisions["docs"] is True
    assert decisions["gui_package"] is False
    assert decisions["bootstrap"] is False


def test_disabled_switches_and_dispatch(tmp_path: Path) -> None:
    import triggers

    root_dir = tmp_path / "disabled"
    root_dir.mkdir()
    root = _minimal_root(
        root_dir,
        triggers={"build": True, "tests": False, "docs": False, "security_scan": False, "release": False},
    )

    result = triggers.compute_decisions(
        root,
        messages=["feat(:building_construction:): build only"],
        event_name="workflow_dispatch",
    )
    decisions = result["decisions"]
    assert isinstance(decisions, dict)
    assert decisions["build"] is True
    assert decisions["docs"] is False
    assert decisions["release"] is False
    assert "disabled" in str(result["reasons"]["release"])

    invalid = triggers.compute_decisions(
        root,
        messages=["feat(:building_construction: :book:): multi token is not valid"],
        event_name="push",
    )
    invalid_decisions = invalid["decisions"]
    assert isinstance(invalid_decisions, dict)
    assert invalid_decisions["build"] is False
    assert invalid_decisions["docs"] is False
    assert invalid["invalid_scopes"]

    dispatch = triggers.compute_decisions(
        root, messages=["feat(:building_construction:): build"], event_name="workflow_dispatch"
    )
    dispatch_decisions = dispatch["decisions"]
    assert isinstance(dispatch_decisions, dict)
    assert dispatch_decisions["build"] is True
    assert dispatch_decisions["tests"] is False


def test_outputs_and_messages(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    import ci_messages
    import triggers

    monkeypatch.setenv("GITHUB_EVENT_NAME", "workflow_dispatch")
    monkeypatch.setenv("SIMULATE_MESSAGES", "feat(:beer:): tests\nfix(:shield:): scan")
    messages = ci_messages.collect_messages(ROOT)
    assert messages == ["feat(:beer:): tests", "fix(:shield:): scan"]
    result = triggers.compute_decisions(_minimal_root(tmp_path), messages=messages, event_name="workflow_dispatch")
    output = tmp_path / "gh-output"
    triggers.write_github_outputs(str(output), result)
    text = output.read_text(encoding="utf-8")
    assert "build=false" in text
    assert "tests=true" in text
    assert "security_scan=true" in text
    assert "gui_package=false" in text
    assert "bootstrap=false" in text
    summary = triggers.render_summary(result)
    assert "CI decision board" in summary
    assert "tests" in summary
    assert "bootstrap" in summary


def test_body_emoji_and_gui_token(tmp_path: Path) -> None:
    import triggers

    root = _minimal_root(tmp_path)
    body = triggers.compute_decisions(
        root,
        messages=["fix(:beer:): body mentions :shield: only"],
        event_name="push",
    )
    body_decisions = body["decisions"]
    assert isinstance(body_decisions, dict)
    assert body_decisions["tests"] is True
    assert body_decisions["security_scan"] is False

    gui = triggers.compute_decisions(root, messages=["feat(:art:): GUI shell"], event_name="push")
    gui_decisions = gui["decisions"]
    assert isinstance(gui_decisions, dict)
    assert gui_decisions["gui_package"] is True
    assert gui_decisions["build"] is False
    assert gui_decisions["release"] is False


def test_bootstrap_decision_rules(tmp_path: Path) -> None:
    import triggers

    root = _minimal_root(tmp_path)
    pyproject = root / "pyproject.toml"
    text = pyproject.read_text(encoding="utf-8").replace("schema = 1\n", "schema = 1\nis_template = true\n")
    text = text.replace('scaffold = "1.0.0"', 'scaffold = "1.0.0"\ntemplate_repository = "owner/pyseed"')
    pyproject.write_text(text, encoding="utf-8")

    initial = triggers.compute_decisions(
        root,
        messages=["Initial commit"],
        event_name="push",
        event={"created": True, "before": "0" * 40, "repository": {"full_name": "owner/new-project"}},
    )
    initial_decisions = initial["decisions"]
    assert isinstance(initial_decisions, dict)
    assert initial_decisions["bootstrap"] is True

    ordinary = triggers.compute_decisions(
        root,
        messages=["docs(:book:): change"],
        event_name="push",
        event={"created": False, "before": "a" * 40, "repository": {"full_name": "owner/new-project"}},
    )
    assert isinstance(ordinary["decisions"], dict)
    assert ordinary["decisions"]["bootstrap"] is False

    dispatch = triggers.compute_decisions(
        root,
        messages=[],
        event_name="workflow_dispatch",
        event={"repository": {"full_name": "owner/new-project"}},
        package_name="demo-pkg",
        import_name="demo_pkg",
    )
    assert isinstance(dispatch["decisions"], dict)
    assert dispatch["decisions"]["bootstrap"] is True

    upstream = triggers.compute_decisions(
        root,
        messages=["Initial commit"],
        event_name="push",
        event={"created": True, "before": "0" * 40, "repository": {"full_name": "owner/pyseed"}},
    )
    assert isinstance(upstream["decisions"], dict)
    assert upstream["decisions"]["bootstrap"] is False


def test_release_publishing_legs_default_github_on_pypi_off(tmp_path: Path) -> None:
    import meta

    root = _minimal_root(tmp_path)
    config = meta.load_config(root)
    assert config["release"] == {
        "platforms": ["linux", "windows", "macos"],
        "github": True,
        "pypi": False,
    }
    pyproject = root / "pyproject.toml"
    base = pyproject.read_text(encoding="utf-8")
    pyproject.write_text(base + "\n[tool.pyseed.release]\ngithub = true\npypi = true\n", encoding="utf-8")
    assert meta.load_config(root)["release"]["pypi"] is True
    pyproject.write_text(base + "\n[tool.pyseed.release]\ngithub = false\npypi = true\n", encoding="utf-8")
    with pytest.raises(meta.ConfigError, match=r"release\.github"):
        meta.load_config(root)
    pyproject.write_text(base + '\n[tool.pyseed.release]\ngithub = true\npypi = "yes"\n', encoding="utf-8")
    with pytest.raises(meta.ConfigError, match=r"release\.pypi"):
        meta.load_config(root)


def test_release_version_updates_only_project_version(tmp_path: Path) -> None:
    import release_version

    root = _minimal_root(tmp_path)
    release_version.update_version(root, "2.3.4")
    data = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8"))
    assert data["project"]["version"] == "2.3.4"
    assert data["tool"]["pyseed"]["scaffold"] == "1.0.0"
    with pytest.raises(SystemExit):
        release_version.update_version(root, "not-a-version")


def test_triggers_json_roundtrip(tmp_path: Path) -> None:
    import triggers

    root = _minimal_root(tmp_path)
    result = triggers.compute_decisions(root, messages=["feat(:beer:): x"], event_name="push")
    path = tmp_path / "decisions.json"
    path.write_text(json.dumps(result), encoding="utf-8")
    rendered = triggers.render_summary(json.loads(path.read_text(encoding="utf-8")))
    assert "| tests | RUN |" in rendered
