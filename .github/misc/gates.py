#!/usr/bin/env python3
"""Native quality gates: one implementation behind CI, pre-commit and the editor panel.

Exit codes: 0 clean, 1 gate failed, 2 setup/tool error.
"""

from __future__ import annotations

import argparse
import ast
import html
import importlib
import importlib.metadata
import importlib.util
import inspect
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
import uuid
import zipfile
from collections.abc import Callable
from pathlib import Path
from typing import Any

MISC = Path(__file__).resolve().parent
ROOT = MISC.parents[1]
if str(MISC) not in sys.path:
    sys.path.insert(0, str(MISC))

import meta  # noqa: E402
import scaffold_gate  # noqa: E402

PYTHON_DIRS = ("src", "tests", ".github/misc")
ROOT_ALLOWED_FILES = {
    "pyproject.toml",
    "README.md",
    "LICENSE",
    "NOTICE",
    ".gitignore",
    ".editorconfig",
    "CHANGELOG.md",
}
ROOT_ALLOWED_DIRS = {".github", "src", "tests", "docs", ".vscode", ".devcontainer", ".agents", ".claude", ".codex"}

DESKTOP_LICENSE_DISTRIBUTIONS = ("PySide6-Essentials", "shiboken6", "pyqtgraph", "numpy", "colorama")

NEUTRAL_ALLOWLIST_PREFIXES = (
    "docs/",
    "src/",
    "tests/",
    ".github/project/",
    ".github/misc/contracts/",
    ".github/misc/tests/",
    ".github/skills/",
    ".agents/",
    ".claude/",
    ".codex/",
)
NEUTRAL_ALLOWLIST_FILES = {
    "pyproject.toml",
    "README.md",
    "LICENSE",
    "NOTICE",
    "CHANGELOG.md",
    ".github/CONTRIBUTING.md",
    ".github/misc/CONTRACTS.md",
    ".github/misc/THIRD_PARTY_NOTICES.md",
    ".github/misc/meta.py",
    ".github/misc/gates.py",
    ".github/misc/init.py",
    ".github/misc/pyproject.schema.json",
    ".github/misc/scaffold_gate.py",
    ".github/misc/scaffold-paths.txt",
    ".github/CODEOWNERS",
    ".github/PULL_REQUEST_TEMPLATE.md",
}
NEUTRAL_PATTERNS = (
    re.compile(r"(?<!\.)\bpyseed\b", re.IGNORECASE),
    re.compile(r"\bzc0718\b"),
    re.compile(r"/home/zc(?:\b|/)"),
)
MOVING_REFS = {"main", "master", "head", "latest", "develop", "trunk"}


class SetupError(RuntimeError):
    """Tool/configuration prerequisite missing: exit 2, never a gate verdict."""


def _rel(path: Path, root: Path = ROOT) -> str:
    try:
        return Path(path).resolve().relative_to(Path(root).resolve()).as_posix()
    except ValueError:
        return Path(path).as_posix()


def _repo_files(root: Path = ROOT) -> set[str]:
    return scaffold_gate.repo_files(root)


def _require_module(module: str, hint: str) -> None:
    if importlib.util.find_spec(module) is None:
        raise SetupError(f"Python module '{module}' not found; {hint}")


def _run(
    cmd: list[str],
    *,
    cwd: Path = ROOT,
    capture: bool = False,
) -> subprocess.CompletedProcess[str]:
    if shutil.which(cmd[0]) is None and Path(cmd[0]).name == cmd[0] and cmd[0] != sys.executable:
        raise SetupError(f"executable '{cmd[0]}' not found on PATH")
    try:
        return subprocess.run(
            cmd,
            cwd=str(cwd),
            capture_output=capture,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )
    except FileNotFoundError as exc:
        raise SetupError(f"executable '{cmd[0]}' not found: {exc}") from exc


def _print_result(output: str) -> None:
    if output.strip():
        print(output.rstrip())


def _candidate_python_files(root: Path, explicit: list[str]) -> list[str]:
    if explicit:
        files: list[str] = []
        for item in explicit:
            path = Path(item)
            if not path.is_absolute():
                path = root / path
            if not path.exists():
                continue
            if path.is_dir():
                files.extend(
                    _rel(p, root) for p in path.rglob("*.py") if "__pycache__" not in p.parts and ".venv" not in p.parts
                )
            elif path.suffix == ".py":
                files.append(_rel(path, root))
        return sorted(set(files))
    files = []
    for rel in _repo_files(root):
        if not rel.endswith(".py"):
            continue
        if any(rel.startswith(f"{directory}/") for directory in PYTHON_DIRS):
            files.append(rel)
    return sorted(set(files))


def cmd_lint(args: argparse.Namespace) -> int:
    files = _candidate_python_files(ROOT, list(args.files))
    if not files:
        if args.files:
            print("[gates] lint: nothing to check in the given file list")
            return 0
        print(
            "[gates] lint: FAIL -- no Python file found under src/, tests/, .github/misc/",
            file=sys.stderr,
        )
        return 1
    _require_module("ruff", "install dev dependencies: python -m pip install -e '.[dev]'")
    cmd = [sys.executable, "-m", "ruff", "check", "--output-format=concise"]
    if getattr(args, "fix", False):
        cmd.append("--fix")
    cmd += files
    done = _run(cmd, capture=True)
    _print_result(done.stdout + done.stderr)
    ok = done.returncode == 0
    print(f"[gates] lint: {'OK' if ok else 'FAIL'} ({len(files)} file(s))")
    return 0 if ok else 1


def cmd_format(args: argparse.Namespace) -> int:
    files = _candidate_python_files(ROOT, list(args.files))
    if not files:
        if args.files:
            print("[gates] format: nothing to check in the given file list")
            return 0
        print("[gates] format: FAIL -- no Python file found", file=sys.stderr)
        return 1
    _require_module("ruff", "install dev dependencies: python -m pip install -e '.[dev]'")
    cmd = [sys.executable, "-m", "ruff", "format"]
    if not getattr(args, "fix", False):
        cmd.append("--check")
    cmd += files
    done = _run(cmd, capture=True)
    _print_result(done.stdout + done.stderr)
    ok = done.returncode == 0
    print(f"[gates] format: {'OK' if ok else 'FAIL'} ({len(files)} file(s))")
    return 0 if ok else 1


def cmd_types(args: argparse.Namespace) -> int:
    _require_module("mypy", "install dev dependencies: python -m pip install -e '.[dev]'")
    done = _run([sys.executable, "-m", "mypy", "src"], capture=True)
    _print_result(done.stdout + done.stderr)
    ok = done.returncode == 0
    print(f"[gates] types: {'OK' if ok else 'FAIL'}")
    return 0 if ok else 1


def _coverage_floor(config: dict[str, Any], reports: Path) -> int:
    floor = float(config["coverage"]["all"])
    coverage_json = reports / "coverage.json"
    if not coverage_json.is_file():
        print("[gates] test: FAIL -- coverage report missing", file=sys.stderr)
        return 1
    data = json.loads(coverage_json.read_text(encoding="utf-8"))
    totals = data.get("totals") or {}
    hit = int(totals.get("covered_lines", 0))
    found = int(totals.get("num_statements", 0))
    rate = (100.0 * hit / found) if found else 0.0
    verdict = "ok  " if rate + 1e-9 >= floor and found else "FAIL"
    print(f"[coverage] {verdict} all {rate:6.2f}% ({hit}/{found}) floor {floor:.2f}%")
    if verdict == "FAIL":
        print(f"[gates] test: FAIL -- coverage floor missed (floor {floor:.2f}%)", file=sys.stderr)
        return 1
    return 0


def cmd_test(args: argparse.Namespace) -> int:
    try:
        config = meta.load_config(ROOT)
    except meta.ConfigError as exc:
        print(f"[gates] test: FAIL\n{exc}", file=sys.stderr)
        return 1
    reports = ROOT / "build" / "reports"
    reports.mkdir(parents=True, exist_ok=True)
    if getattr(args, "verify_only", False):
        status = _coverage_floor(config, reports)
        if status == 0:
            print("[gates] test: OK (coverage floor verified from existing report)")
        return status
    _require_module("pytest", "install test dependencies: python -m pip install -e '.[test]'")
    coverage_json = reports / "coverage.json"
    coverage_xml = reports / "coverage.xml"
    cmd = [
        sys.executable,
        "-m",
        "pytest",
        f"--cov={config['import_name']}",
        "--cov-branch",
        "--cov-report=term-missing",
        f"--cov-report=json:{coverage_json}",
        f"--cov-report=xml:{coverage_xml}",
        f"--cov-report=html:{reports / 'htmlcov'}",
        f"--junitxml={reports / 'junit.xml'}",
        "-q",
    ]
    extra = list(getattr(args, "extra", []) or [])
    cmd += extra
    done = _run(cmd, capture=False)
    if done.returncode != 0:
        print(f"[gates] test: FAIL (pytest exit {done.returncode})", file=sys.stderr)
        return 1
    if getattr(args, "prepare", False):
        print("[gates] test: prepare complete (reports written; coverage floor checked separately)")
        return 0
    status = _coverage_floor(config, reports)
    if status == 0:
        print("[gates] test: OK")
    return status


def _wheel_for_root(outdir: Path) -> list[Path]:
    _require_module("build", "install dev dependencies: python -m pip install -e '.[dev]'")
    cmd = [sys.executable, "-m", "build", "--wheel", "--outdir", str(outdir)]
    done = _run(cmd, capture=True)
    _print_result(done.stdout + done.stderr)
    if done.returncode != 0:
        return []
    return sorted(outdir.glob("*.whl"))


def _inspect_wheel(wheel: Path, config: dict[str, Any]) -> list[str]:
    import fnmatch

    problems: list[str] = []
    import_name = config["import_name"]
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        metadata_names = [name for name in names if name.endswith(".dist-info/METADATA")]
        metadata_text = archive.read(metadata_names[0]).decode("utf-8", errors="replace") if metadata_names else ""
    if f"{import_name}/py.typed" not in names:
        problems.append(f"wheel is missing {import_name}/py.typed")
    if f"{import_name}/__init__.py" not in names:
        problems.append(f"wheel is missing {import_name}/__init__.py")
    if any(name.startswith("tests/") for name in names):
        problems.append("wheel contains tests/")
    if any(name.startswith("__pycache__/") or name.endswith(".pyc") for name in names):
        problems.append("wheel contains bytecode caches")
    gui_prefix = f"{import_name}/gui/"
    gui_names = [name for name in names if name.startswith(gui_prefix)]
    desktop_enabled = bool(config["gui"]["desktop"])
    web_enabled = bool(config["gui"]["web"])
    if not desktop_enabled and not web_enabled:
        if gui_names:
            problems.append("wheel contains GUI source under gui/ while both GUI legs are disabled")
    else:
        if desktop_enabled and not any(name.startswith(f"{gui_prefix}desktop/") for name in names):
            problems.append(f"wheel is missing enabled desktop GUI source under {gui_prefix}desktop/")
        if web_enabled and not any(name.startswith(f"{gui_prefix}web/") for name in names):
            problems.append(f"wheel is missing enabled web GUI source under {gui_prefix}web/")
        if not desktop_enabled and any(name.startswith(f"{gui_prefix}desktop/") for name in names):
            problems.append("wheel contains disabled desktop GUI source")
        if not web_enabled and any(name.startswith(f"{gui_prefix}web/") for name in names):
            problems.append("wheel contains disabled web GUI source")
    if not config["gui"]["desktop"] and "requires-dist: pyside6" in metadata_text.lower():
        problems.append("wheel metadata requires PySide6 while gui.desktop is false")
    if not config["gui"]["web"] and "requires-dist: streamlit" in metadata_text.lower():
        problems.append("wheel metadata requires Streamlit while gui.web is false")
    scope = list(config["cython"]["scope"])
    extensions = list(config["foreign"]["extensions"])
    if (scope or extensions) and wheel.name.endswith("-none-any.whl"):
        problems.append("native build produced a pure-Python wheel tag")
    for ext in extensions:
        module_rel = ext["module"].replace(".", "/")
        built = [name for name in names if name.startswith(module_rel) and name.endswith((".so", ".pyd", ".dylib"))]
        if not built:
            problems.append(f"wheel is missing compiled extension for {ext['module']}")
        stub_rel = (
            Path(ext["stub"]).relative_to("src").as_posix() if str(ext["stub"]).startswith("src/") else ext["stub"]
        )
        if stub_rel not in names:
            problems.append(f"wheel is missing stub {stub_rel} for {ext['module']}")
    if scope:
        source_root = ROOT / "src" / import_name
        for path in sorted(source_root.rglob("*.py")):
            if "__pycache__" in path.parts:
                continue
            rel = path.relative_to(ROOT).as_posix()
            if any(fnmatch.fnmatchcase(rel, pattern) for pattern in scope):
                module_rel = path.relative_to(ROOT / "src").with_suffix("").as_posix()
                if f"{module_rel}.py" in names:
                    problems.append(f"Cythonized source leaked into wheel: {module_rel}.py")
                if not any(name.startswith(module_rel) and name.endswith((".so", ".pyd", ".dylib")) for name in names):
                    problems.append(f"wheel is missing Cython extension for {module_rel}")
    return problems


def cmd_build(args: argparse.Namespace) -> int:
    try:
        config = meta.load_config(ROOT)
    except meta.ConfigError as exc:
        print(f"[gates] build: FAIL\n{exc}", file=sys.stderr)
        return 1
    outdir = Path(getattr(args, "outdir", None) or (ROOT / "dist"))
    outdir.mkdir(parents=True, exist_ok=True)
    wheels = _wheel_for_root(outdir)
    if not wheels:
        print("[gates] build: FAIL -- no wheel produced", file=sys.stderr)
        return 1
    problems: list[str] = []
    for wheel in wheels:
        problems += _inspect_wheel(wheel, config)
    _require_module("twine", "install dev dependencies: python -m pip install -e '.[dev]'")
    for wheel in wheels:
        done = _run(
            [sys.executable, "-m", "twine", "check", "--strict", str(wheel)],
            capture=True,
        )
        _print_result(done.stdout + done.stderr)
        if done.returncode != 0:
            problems.append(f"twine check failed for {wheel.name}")
    if problems:
        for problem in problems:
            print(f"[gates] build: {problem}", file=sys.stderr)
        return 1
    print(f"[gates] build: OK ({wheels[0].name})")
    return 0


def _metadata_problems(root: Path, config: dict[str, Any]) -> list[str]:
    problems: list[str] = []
    import_name = config["import_name"]
    package_dir = Path(root) / "src" / import_name
    if not (package_dir / "__init__.py").is_file():
        problems.append(f"src/{import_name}/__init__.py is missing")
    if not (package_dir / "py.typed").is_file():
        problems.append(f"src/{import_name}/py.typed is missing")
    for script, target in config["project"]["scripts"].items():
        if not isinstance(target, str) or ":" not in target:
            problems.append(f"project.scripts.{script}: expected 'module:function'")
            continue
        module_name = target.split(":", 1)[0]
        if module_name != import_name and not module_name.startswith(f"{import_name}."):
            problems.append(f"project.scripts.{script}: target module '{module_name}' must be inside '{import_name}'")
    if not (Path(root) / "README.md").is_file():
        problems.append("README.md is missing")
    classifiers = str(meta.load_pyproject(root).get("project", {}).get("classifiers", []))
    requires_python = str(config["project"].get("requires_python", ""))
    if requires_python and "Programming Language :: Python :: 3." not in classifiers:
        problems.append("project.classifiers: Python version classifiers are missing")
    if not config["is_template"]:
        if config["project"]["normalized_name"] == "pyseed" or import_name == "pyseed":
            problems.append("instance project still uses template identity 'pyseed'")
        if (Path(root) / "src" / "pyseed").exists():
            problems.append("instance project still contains src/pyseed/")
    return problems


def _load_config_for_gate(gate: str) -> dict[str, Any] | None:
    try:
        return meta.load_config(ROOT)
    except meta.ConfigError as exc:
        print(f"[gates] {gate}: FAIL\n{exc}", file=sys.stderr)
        return None


def cmd_metadata(args: argparse.Namespace) -> int:
    config = _load_config_for_gate("metadata")
    if config is None:
        return 1
    problems = _metadata_problems(ROOT, config)
    if problems:
        for problem in problems:
            print(f"[gates] metadata: {problem}", file=sys.stderr)
        print(f"[gates] metadata: FAIL ({len(problems)} problem(s))")
        return 1
    print(
        f"[gates] metadata: OK ({config['project']['name']} {config['project']['version']}, "
        f"import_name={config['import_name']})"
    )
    return 0


def cmd_config(args: argparse.Namespace) -> int:
    config = _load_config_for_gate("config")
    if config is None:
        return 1
    if getattr(args, "print_config", False):
        print(json.dumps(config, ensure_ascii=False, indent=2, sort_keys=True))
    print("[gates] config: OK")
    return 0


def _layout_identity_tokens(root: Path, config: dict[str, Any]) -> set[str]:
    tokens = {
        str(config.get("import_name", "")),
        str(config.get("project", {}).get("name", "")),
    }
    path = Path(root) / "pyproject.toml"
    if not path.is_file():
        return {token for token in tokens if token}
    section = ""
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        header = re.match(r"^\s*\[([^\]]+)\]\s*(?:#.*)?$", line)
        if header:
            section = header.group(1).strip()
            continue
        if section != "project.urls":
            continue
        for url in re.findall(r'"(https?://[^"]+)"', line):
            base = url.rstrip("/")
            tokens.add(base)
            match = re.match(r"https?://github\.com/([^/]+)/([^/?#]+)", base)
            if match:
                tokens.add(match.group(1))
                tokens.add(match.group(2))
    return {token for token in tokens if token}


def _scrub_layout_identity(text: str, tokens: set[str]) -> str:
    for token in sorted(tokens, key=len, reverse=True):
        # A current identity may legitimately prefix derived console-script names
        # (for example <dist>-desktop / <dist>-web); a trailing hyphen is not a
        # boundary that turns the current identity into a template leak.
        text = re.sub(
            rf"(?<![A-Za-z0-9_-]){re.escape(token)}(?![A-Za-z0-9_])",
            "",
            text,
            flags=re.IGNORECASE,
        )
    return text


def _layout_problems(root: Path, config: dict[str, Any], files: set[str] | None = None) -> list[str]:
    problems: list[str] = []
    files = _repo_files(root) if files is None else files
    for rel in sorted(files):
        parts = rel.split("/")
        if len(parts) == 1:
            if rel not in ROOT_ALLOWED_FILES:
                problems.append(f"rootlayout: unregistered root file '{rel}'")
            continue
        top = parts[0]
        if top not in ROOT_ALLOWED_DIRS:
            problems.append(f"rootlayout: unregistered top-level directory '{top}/' (use .github/misc/)")

    import_name = config["import_name"]
    src_dir = Path(root) / "src"
    if not src_dir.is_dir():
        problems.append("layout: src/ directory is missing")
        return problems
    top_dirs = sorted(p.name for p in src_dir.iterdir() if p.is_dir() and p.name != "__pycache__")
    if top_dirs != [import_name]:
        problems.append(f"layout: src/ must contain exactly one package '{import_name}', found {top_dirs}")
    stray = sorted(p.name for p in src_dir.iterdir() if p.is_file())
    if stray:
        problems.append(f"layout: stray files directly under src/: {stray}")
    package_dir = src_dir / import_name
    if not (package_dir / "__init__.py").is_file():
        problems.append(f"layout: src/{import_name}/__init__.py is missing")
    if not (package_dir / "py.typed").is_file():
        problems.append(f"layout: src/{import_name}/py.typed is missing")

    # Every Python package directory below src/<pkg>/ needs __init__.py.  Build-source-only
    # buckets under _native/ (c/cython/swig) contain no .py/.pyi files and are exempt.
    pkg_prefix = f"src/{import_name}"
    py_parent_dirs: set[str] = set()
    for rel in files:
        if not rel.startswith(f"{pkg_prefix}/") or not rel.endswith((".py", ".pyi")):
            continue
        parts = rel[len(pkg_prefix) + 1 :].split("/")
        for index in range(1, len(parts)):
            py_parent_dirs.add("/".join(parts[:index]))
    ext_parent_dirs: set[str] = set()
    foreign_tbl = config.get("foreign") if isinstance(config.get("foreign"), dict) else {}
    for extension in foreign_tbl.get("extensions") or []:
        module = str(extension.get("module", "")) if isinstance(extension, dict) else ""
        if module.startswith(f"{import_name}."):
            module_parts = module[len(import_name) + 1 :].split(".")
            for index in range(1, len(module_parts)):
                ext_parent_dirs.add("/".join(module_parts[:index]))
    for rel_dir in sorted(py_parent_dirs | ext_parent_dirs):
        init_rel = f"{pkg_prefix}/{rel_dir}/__init__.py"
        if init_rel not in files:
            problems.append(f"layout: Python package directory src/{import_name}/{rel_dir}/ is missing __init__.py")

    def _type_checking_nodes(tree: ast.AST) -> set[int]:
        guarded: set[int] = set()
        for statement in getattr(tree, "body", []):
            if isinstance(statement, ast.If):
                test = statement.test
                is_type_checking = (isinstance(test, ast.Name) and test.id == "TYPE_CHECKING") or (
                    isinstance(test, ast.Attribute)
                    and test.attr == "TYPE_CHECKING"
                    and isinstance(test.value, ast.Name)
                    and test.value.id == "typing"
                )
                if is_type_checking:
                    guarded.update(id(child) for child in ast.walk(statement))
        return guarded

    # Public modules may not import the private implementation at runtime.  The package
    # umbrella (__init__.py) may name providers lazily and use TYPE_CHECKING imports.
    import_private_patterns = (f"{import_name}._private", "._private")
    for path in sorted(package_dir.rglob("*.py")):
        if "__pycache__" in path.parts:
            continue
        rel_in_pkg = path.relative_to(package_dir)
        if "_private" in rel_in_pkg.parts:
            continue
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"))
        except SyntaxError as exc:
            problems.append(f"layout: cannot parse {_rel(path, root)}: {exc}")
            continue
        guarded = _type_checking_nodes(tree) if path.name == "__init__.py" else set()
        for node in ast.walk(tree):
            if id(node) in guarded:
                continue
            modules: list[str] = []
            if isinstance(node, ast.Import):
                modules = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                if node.level and node.module:
                    modules = [f".{node.module}"]
                elif node.level and not node.module:
                    modules = [f".{alias.name}" for alias in node.names]
                elif node.module:
                    modules = [node.module]
            for module in modules:
                if module.startswith(import_private_patterns):
                    problems.append(
                        f"layout: {_rel(path, root)} imports private module '{module}' from a public module"
                    )

    if not config.get("is_template", False):
        identity_tokens = _layout_identity_tokens(root, config)
        for rel in sorted(files):
            if not (rel == "pyproject.toml" or rel == "README.md" or rel.startswith(("src/", "tests/", "docs/"))):
                continue
            path = Path(root) / rel
            if path.suffix in {".png", ".jpg", ".jpeg", ".gif", ".webp", ".whl"}:
                continue
            try:
                text = path.read_text(encoding="utf-8", errors="replace")
            except OSError:
                continue
            if rel == "pyproject.toml":
                # [tool.pyseed] is the schema namespace and template_repository names the upstream
                # template used by scaffold_gate; neither is a project identity leak.
                text = "\n".join(
                    line for line in text.splitlines() if not re.match(r"^\s*template_repository\s*=", line)
                )
            # The downstream project name or repository slug may share the template
            # prefix (for example pyseed-demo); remove current identity tokens before
            # looking for leaks.
            text = _scrub_layout_identity(text, identity_tokens)
            if (
                re.search(r"(?<!\.)\bpyseed\b", text, re.IGNORECASE)
                or rel.startswith("src/pyseed/")
                or rel == "src/pyseed"
            ):
                problems.append(f"layout: instance project still references template identity 'pyseed' in {rel}")
    return problems


def cmd_layout(args: argparse.Namespace) -> int:
    config = _load_config_for_gate("layout")
    if config is None:
        return 1
    problems = _layout_problems(ROOT, config)
    if problems:
        for problem in problems:
            print(f"[gates] {problem}", file=sys.stderr)
        print(f"[gates] layout: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] layout: OK")
    return 0


def _load_neutral_exceptions(root: Path) -> list[dict[str, str]]:
    path = Path(root) / ".github/misc/neutral-exceptions.json"
    if not path.is_file():
        return []
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, list):
        raise meta.ConfigError("neutral-exceptions.json: expected a list")
    entries: list[dict[str, str]] = []
    for index, entry in enumerate(raw):
        if not isinstance(entry, dict):
            raise meta.ConfigError(f"neutral-exceptions.json[{index}]: expected an object")
        for key in ("path", "pattern", "why"):
            if not isinstance(entry.get(key), str) or not entry[key].strip():
                raise meta.ConfigError(f"neutral-exceptions.json[{index}]: '{key}' must be a non-empty string")
        entries.append({"path": entry["path"], "pattern": entry["pattern"], "why": entry["why"]})
    return entries


def _neutral_problems(
    root: Path,
    files: set[str] | None = None,
    exceptions: list[dict[str, str]] | None = None,
) -> list[str]:
    files = _repo_files(root) if files is None else files
    exceptions = _load_neutral_exceptions(root) if exceptions is None else exceptions
    problems: list[str] = []
    for rel in sorted(files):
        if rel in NEUTRAL_ALLOWLIST_FILES or any(rel.startswith(prefix) for prefix in NEUTRAL_ALLOWLIST_PREFIXES):
            continue
        if rel == "workspace" or rel.startswith("workspace/"):
            continue
        path = Path(root) / rel
        if path.suffix in {".png", ".jpg", ".jpeg", ".gif", ".webp", ".whl", ".pyc"} or not path.is_file():
            continue
        try:
            lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
        except OSError:
            continue
        for lineno, line in enumerate(lines, start=1):
            for pattern in NEUTRAL_PATTERNS:
                if not pattern.search(line):
                    continue
                allowed = any(entry["path"] == rel and re.search(entry["pattern"], line) for entry in exceptions)
                if not allowed:
                    problems.append(f"{rel}:{lineno}: template identity leak ({pattern.pattern})")
    return problems


def cmd_neutral(args: argparse.Namespace) -> int:
    try:
        problems = _neutral_problems(ROOT)
    except meta.ConfigError as exc:
        print(f"[gates] neutral: FAIL\n{exc}", file=sys.stderr)
        return 1
    if problems:
        for problem in problems:
            print(f"[gates] neutral: {problem}", file=sys.stderr)
        print(f"[gates] neutral: FAIL ({len(problems)} hit(s))")
        return 1
    print("[gates] neutral: OK")
    return 0


def _workflow_on_values(doc: dict[str, Any]) -> set[str]:
    section = doc.get("on", doc.get(True))  # PyYAML treats unquoted `on` as boolean True
    if isinstance(section, dict):
        return {str(key) for key in section}
    if isinstance(section, str):
        return {section}
    if isinstance(section, list):
        return {str(item) for item in section}
    return set()


def _ci_wiring_problems(root: Path) -> list[str]:
    _require_module("yaml", "install dev dependencies: python -m pip install -e '.[dev]'")
    import yaml

    problems: list[str] = []
    workflows_dir = Path(root) / ".github/workflows"
    files = sorted(workflows_dir.glob("*.y*ml")) if workflows_dir.is_dir() else []
    if not files:
        return problems
    orchestrator = workflows_dir / "ci-orchestrator.yml"
    if not orchestrator.is_file():
        return ["ci-policy: ci-orchestrator.yml is required as the single event-entry workflow"]
    loaded: dict[str, dict[str, Any]] = {}
    on_values: dict[str, set[str]] = {}
    for path in files:
        rel = path.relative_to(root).as_posix()
        try:
            parsed = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            problems.append(f"ci-policy: cannot parse workflow {rel}: {exc}")
            continue
        if not isinstance(parsed, dict):
            problems.append(f"ci-policy: workflow {rel} must be a YAML mapping")
            continue
        loaded[rel] = parsed
        events = _workflow_on_values(parsed)
        on_values[rel] = events
        if path != orchestrator and events != {"workflow_call"}:
            problems.append(
                f"ci-policy: {rel} must declare only workflow_call (ci-orchestrator.yml is the sole event entry)"
            )
    orchestrator_rel = orchestrator.relative_to(root).as_posix()
    if orchestrator_rel in on_values:
        if not on_values[orchestrator_rel]:
            problems.append("ci-policy: ci-orchestrator.yml has no event trigger")
        if "workflow_call" in on_values[orchestrator_rel]:
            problems.append("ci-policy: ci-orchestrator.yml must not be a reusable workflow_call entry")

    reusable = {
        path.relative_to(root).as_posix()
        for path in files
        if path != orchestrator and "workflow_call" in on_values.get(path.relative_to(root).as_posix(), set())
    }
    called_by_orchestrator: set[str] = set()
    orchestrator_doc = loaded.get(orchestrator_rel, {})
    orchestrator_jobs = orchestrator_doc.get("jobs") if isinstance(orchestrator_doc, dict) else None
    if not isinstance(orchestrator_jobs, dict) or not orchestrator_jobs:
        problems.append("ci-policy: ci-orchestrator.yml must define jobs")
        orchestrator_jobs = {}
    local_uses_re = re.compile(r"^\./\.github/workflows/([A-Za-z0-9_.-]+\.ya?ml)$")
    for path in files:
        rel = path.relative_to(root).as_posix()
        doc = loaded.get(rel, {})
        jobs = doc.get("jobs") if isinstance(doc, dict) else None
        for job_name, job in (jobs or {}).items() if isinstance(jobs, dict) else []:
            if not isinstance(job, dict):
                continue
            uses = str(job.get("uses", "") or "")
            if not uses.startswith("./"):
                continue
            match = local_uses_re.match(uses)
            if not match:
                problems.append(f"ci-policy: {rel} job '{job_name}' has invalid local uses '{uses}'")
                continue
            target_rel = f".github/workflows/{match.group(1)}"
            if not (Path(root) / target_rel).is_file():
                problems.append(f"ci-policy: {rel} job '{job_name}' references missing local workflow '{target_rel}'")
                continue
            if rel == orchestrator_rel:
                called_by_orchestrator.add(target_rel)
    for orphan in sorted(reusable - called_by_orchestrator):
        problems.append(f"ci-policy: reusable workflow {orphan} is not called by ci-orchestrator.yml")
    for target in sorted(called_by_orchestrator):
        if target not in reusable:
            problems.append(f"ci-policy: local workflow {target} is called but does not declare workflow_call")

    job_names = set(orchestrator_jobs) if isinstance(orchestrator_jobs, dict) else set()
    dashboard_job = orchestrator_jobs.get("dashboard") if isinstance(orchestrator_jobs, dict) else None
    if not isinstance(dashboard_job, dict):
        problems.append("ci-policy: ci-orchestrator.yml must define a dashboard job")
    else:
        raw_needs = dashboard_job.get("needs", [])
        if isinstance(raw_needs, list):
            dashboard_needs = {str(item) for item in raw_needs}
        else:
            dashboard_needs = {str(raw_needs)} if raw_needs else set()
        expected_reported = job_names - {"dashboard"}
        missing_needs = sorted(expected_reported - dashboard_needs)
        if missing_needs:
            problems.append(f"ci-policy: dashboard.needs is missing orchestrator jobs: {', '.join(missing_needs)}")
        results_names: set[str] = set()
        for step in dashboard_job.get("steps") or []:
            if isinstance(step, dict):
                env = step.get("env")
                if isinstance(env, dict) and isinstance(env.get("RESULTS"), str):
                    results_names.update(re.findall(r"(?:^|,)\s*([A-Za-z0-9_-]+)\s*=", env["RESULTS"]))
        missing_results = sorted(expected_reported - results_names)
        if missing_results:
            problems.append(f"ci-policy: dashboard RESULTS is missing orchestrator jobs: {', '.join(missing_results)}")

    gitmoji_path = Path(root) / ".github/misc/gitmoji.json"
    if not gitmoji_path.is_file():
        problems.append("ci-policy: .github/misc/gitmoji.json is missing")
    else:
        try:
            mapping = json.loads(gitmoji_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            problems.append(f"ci-policy: cannot read gitmoji.json: {exc}")
            mapping = {}
        tokens = mapping.get("tokens") if isinstance(mapping, dict) else None
        if not isinstance(tokens, dict) or not tokens:
            problems.append("ci-policy: gitmoji.json must define a non-empty tokens mapping")
        else:
            mapped_lines = {str(value) for value in tokens.values()}
            unknown = sorted(mapped_lines - set(meta.WORKFLOW_TRIGGERS))
            if unknown:
                problems.append(f"ci-policy: gitmoji.json maps unknown workflow triggers: {', '.join(unknown)}")
            missing_lines = sorted(set(meta.WORKFLOW_TRIGGERS) - mapped_lines)
            if missing_lines:
                problems.append(f"ci-policy: gitmoji.json is missing trigger mappings: {', '.join(missing_lines)}")

    metadata_path = workflows_dir / "metadata-controller.yml"
    metadata_doc = loaded.get(metadata_path.relative_to(root).as_posix(), {})
    expected_outputs = set(meta.WORKFLOW_TRIGGERS) | {"bootstrap"}
    if not metadata_doc:
        problems.append("ci-policy: metadata-controller.yml is missing or unreadable")
    else:
        on_section = metadata_doc.get("on", metadata_doc.get(True))
        outputs = (
            on_section.get("workflow_call", {}).get("outputs", {})
            if isinstance(on_section, dict) and isinstance(on_section.get("workflow_call"), dict)
            else {}
        )
        if not isinstance(outputs, dict):
            outputs = {}
        missing_outputs = sorted(expected_outputs - set(outputs))
        if missing_outputs:
            problems.append(
                f"ci-policy: metadata-controller workflow_call outputs missing: {', '.join(missing_outputs)}"
            )
        decide_jobs = metadata_doc.get("jobs") if isinstance(metadata_doc.get("jobs"), dict) else {}
        decide_job = decide_jobs.get("decide") if isinstance(decide_jobs, dict) else None
        job_outputs = decide_job.get("outputs", {}) if isinstance(decide_job, dict) else {}
        if not isinstance(job_outputs, dict):
            job_outputs = {}
        missing_job_outputs = sorted(expected_outputs - set(job_outputs))
        if missing_job_outputs:
            problems.append(f"ci-policy: metadata-controller decide.outputs missing: {', '.join(missing_job_outputs)}")
        orchestrator_text = orchestrator.read_text(encoding="utf-8", errors="replace")
        for key in sorted(expected_outputs):
            if f"needs.decisions.outputs.{key}" not in orchestrator_text:
                problems.append(f"ci-policy: ci-orchestrator.yml does not consume decisions output '{key}'")
    return problems


def _ci_policy_problems(root: Path) -> list[str]:
    problems: list[str] = []
    workflows_dir = Path(root) / ".github/workflows"
    files = sorted(workflows_dir.glob("*.y*ml")) if workflows_dir.is_dir() else []
    if not files:
        return ["ci-policy: no workflow found under .github/workflows, so Y1-Y3 pass vacuously"]
    uses_re = re.compile(r"^\s*(?:-\s*)?uses:\s*([^\s#]+)", re.M)
    secret_dump = re.compile(r"toJSON\s*\(\s*secrets\s*\)", re.I)
    total_refs = 0
    for path in files:
        rel = path.relative_to(root).as_posix()
        text = path.read_text(encoding="utf-8", errors="replace")
        if secret_dump.search(text):
            problems.append(
                f"ci-policy: {rel} dumps the whole secret context (toJSON(secrets)); pass keys individually"
            )
        refs = uses_re.findall(text)
        total_refs += len(refs)
        for ref in refs:
            if not (ref.startswith("./") or "@" in ref):
                problems.append(f"ci-policy: {rel} uses '{ref}' without a ref")
                continue
            if ref.startswith("./"):
                continue
            tag = ref.rsplit("@", 1)[1]
            if tag.lower() in MOVING_REFS:
                problems.append(f"ci-policy: {rel} pins '{ref}' to moving branch '{tag}'")

    heavy_manifest = Path(root) / ".github/project/checks.json"
    if heavy_manifest.is_file():
        try:
            data = json.loads(heavy_manifest.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            problems.append(f"ci-policy: cannot read .github/project/checks.json: {exc}")
            return problems
        scripts: list[tuple[str, str]] = []
        for entry in data.get("heavy_checks") or []:
            for token in re.findall(r"[\w./-]+\.(?:py|sh|rb|pl)", str(entry.get("command", ""))):
                scripts.append((str(entry.get("id", "?")), token))
        runners: list[tuple[str, str]] = []
        ci_sh = Path(root) / ".github/project/ci.sh"
        if ci_sh.is_file():
            runners.append((".github/project/ci.sh", ci_sh.read_text(encoding="utf-8", errors="replace")))
        for path in files:
            runners.append(
                (
                    path.relative_to(root).as_posix(),
                    path.read_text(encoding="utf-8", errors="replace"),
                )
            )
        for check_id, script in scripts:
            for where, text in runners:
                if script in text:
                    problems.append(
                        f"ci-policy: {where} runs '{script}', declared heavy check '{check_id}'; keep it out of CI"
                    )
    problems.extend(_ci_wiring_problems(root))
    return problems


def cmd_ci_policy(args: argparse.Namespace) -> int:
    problems = _ci_policy_problems(ROOT)
    if problems:
        for problem in problems:
            print(f"[gates] {problem}", file=sys.stderr)
        print(f"[gates] ci-policy: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] ci-policy: OK")
    return 0


def _docs_contract_problems(root: Path) -> list[str]:
    problems: list[str] = []
    build_py = Path(root) / "docs/build.py"
    if not build_py.is_file():
        problems.append("docs/build.py is missing")
    else:
        text = build_py.read_text(encoding="utf-8")
        if "_validate_doc_sources" not in text:
            problems.append("docs/build.py must define _validate_doc_sources (Gallery tree-sync contract)")
        if "docs/sphinx/build/html" not in text and "build/html" not in text:
            problems.append("docs/build.py must target docs/sphinx/build/html")
        for forbidden in ("sphinx.ext.autodoc", "sphinx.ext.viewcode", "sphinx.ext.linkcode"):
            if forbidden in text:
                problems.append(f"docs/build.py references forbidden extension {forbidden}")
        if "_copy_images" not in text:
            problems.append("docs/build.py must stage docs/images into docs/sphinx/images via _copy_images")
        for asset_name in ("logo.svg", "favicon.jpg"):
            if not re.search(rf"IMAGES_SOURCE\s*/\s*['\"]{re.escape(asset_name)}['\"]", text):
                problems.append(f"docs/build.py must reference required docs source asset {asset_name}")
        for output_name in ("OUT_logo.svg", "ALL_logo.jpg"):
            if output_name not in text:
                problems.append(f"docs/build.py must map docs assets to Gallery output name {output_name}")
    for asset_rel in ("docs/images/ALL_title_card.png", "docs/images/logo.svg", "docs/images/favicon.jpg"):
        asset = Path(root) / asset_rel
        if not asset.is_file():
            problems.append(f"{asset_rel} is missing")
    conf = Path(root) / "docs/sphinx/source/conf.py"
    index = Path(root) / "docs/sphinx/source/index.rst"
    if not conf.is_file():
        problems.append("docs/sphinx/source/conf.py is missing")
    else:
        conf_text = conf.read_text(encoding="utf-8")
        for forbidden in ("sphinx.ext.autodoc", "sphinx.ext.viewcode", "sphinx.ext.linkcode"):
            if forbidden in conf_text:
                problems.append(f"conf.py enables forbidden extension {forbidden}")
        for setting in ("html_show_sourcelink", "html_copy_source"):
            if not re.search(rf"^{setting}\s*=\s*False\s*$", conf_text, re.M):
                problems.append(f"conf.py must set {setting} = False")
        for setting, expected in (
            ("html_logo", "../images/OUT_logo.svg"),
            ("html_favicon", "../images/ALL_logo.jpg"),
        ):
            if not re.search(rf"^{setting}\s*=\s*['\"]{re.escape(expected)}['\"]\s*$", conf_text, re.M):
                problems.append(f"conf.py must set {setting} = '{expected}'")
        if not re.search(r"^html_static_path\s*=\s*\[[^\]]*['\"]_static['\"]", conf_text, re.M):
            problems.append("conf.py must include '_static' in html_static_path")
        if "custom.css" not in conf_text:
            problems.append("conf.py must load custom.css from _static")
    if not (Path(root) / "docs/sphinx/source/_static/custom.css").is_file():
        problems.append("docs/sphinx/source/_static/custom.css is missing")
    if not index.is_file():
        problems.append("docs/sphinx/source/index.rst is missing")
    contract_path = Path(root) / ".github/misc/contracts/public_api.json"
    docs_dir = Path(root) / "docs/sphinx/source"
    if contract_path.is_file() and docs_dir.is_dir():
        try:
            contract = json.loads(contract_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            contract = {}
        symbols = contract.get("symbols") if isinstance(contract, dict) else None
        docs_text = "\n".join(page.read_text(encoding="utf-8", errors="replace") for page in docs_dir.rglob("*.rst"))
        if isinstance(symbols, dict):
            for symbol in symbols:
                if symbol not in docs_text:
                    problems.append(f"public symbol '{symbol}' is not documented in docs/sphinx/source")
    return problems


def cmd_docs_contract(args: argparse.Namespace) -> int:
    problems = _docs_contract_problems(ROOT)
    if problems:
        for problem in problems:
            print(f"[gates] docs-contract: {problem}", file=sys.stderr)
        print(f"[gates] docs-contract: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] docs-contract: OK")
    return 0


def _contract_path(root: Path) -> Path:
    return Path(root) / ".github/misc/contracts/public_api.json"


def _describe_symbol(obj: Any) -> tuple[str, str | None]:
    if inspect.isclass(obj):
        return "class", str(inspect.signature(obj))
    if callable(obj):
        try:
            return "function", str(inspect.signature(obj))
        except (TypeError, ValueError):
            return "callable", None
    return "attribute", None


def _inspect_public_api(root: Path, import_name: str) -> dict[str, Any]:
    src = str(Path(root) / "src")
    if src not in sys.path:
        sys.path.insert(0, src)
    importlib.invalidate_caches()
    module = importlib.import_module(import_name)
    public = list(getattr(module, "__all__", []))
    symbols: dict[str, Any] = {}
    for name in public:
        if not hasattr(module, name):
            symbols[name] = {"kind": "missing", "signature": None}
            continue
        value = getattr(module, name)
        kind, signature = _describe_symbol(value)
        symbols[name] = {"kind": kind, "signature": signature}
    lazy = getattr(module, "_LAZY", {})
    return {
        "module": import_name,
        "symbols": symbols,
        "all": public,
        "lazy": dict(lazy) if isinstance(lazy, dict) else {},
    }


def _render_checklist(contract: dict[str, Any]) -> str:
    lines = [
        "# Public API checklist",
        "",
        "Generated by `.github/misc/gates.py api --emit-checklist`; do not edit by hand.",
        "",
    ]
    lines += [
        "## Symbols",
        "",
        "| symbol | kind | signature | provider | lazy | why |",
        "|---|---|---|---|---|---|",
    ]
    for name, entry in sorted(contract.get("symbols", {}).items()):
        lines.append(
            f"| `{name}` | {entry.get('kind', '')} | `{entry.get('signature') or ''}` | "
            f"`{entry.get('provider', '')}` | `{entry.get('lazy', '')}` | {entry.get('why', '')} |"
        )
    lines.append("")
    return "\n".join(lines)


def _api_problems(root: Path, emit: bool = False) -> list[str]:
    try:
        config = meta.load_config(root)
    except meta.ConfigError as exc:
        return [str(exc)]
    path = _contract_path(root)
    if not path.is_file():
        return [f"missing contract: {_rel(path, root)}"]
    try:
        contract = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        return [f"cannot read {_rel(path, root)}: {exc}"]
    problems: list[str] = []
    recorded = contract.get("symbols") or {}
    if not isinstance(recorded, dict):
        return ["contract must contain a 'symbols' mapping"]
    import_name = config["import_name"]
    actual = _inspect_public_api(root, import_name)
    actual_symbols = actual["symbols"]
    actual_lazy = actual["lazy"]
    for name, entry in recorded.items():
        if not isinstance(entry, dict):
            problems.append(f"contract symbol '{name}' must be an object")
            continue
        if not str(entry.get("why", "")).strip():
            problems.append(f"contract symbol '{name}' needs a non-empty why")
        provider = entry.get("provider")
        if not isinstance(provider, str) or ":" not in provider:
            problems.append(f"contract symbol '{name}' needs provider 'module:attr'")
        else:
            provider_module, provider_attr = provider.split(":", 1)
            if not provider_module or not provider_attr:
                problems.append(f"contract symbol '{name}' has invalid provider '{provider}'")
            else:
                try:
                    module_obj = importlib.import_module(provider_module)
                    provider_value = getattr(module_obj, provider_attr)
                except Exception as exc:
                    problems.append(f"contract symbol '{name}' provider '{provider}' cannot be resolved: {exc}")
                else:
                    if name in actual_symbols and actual_symbols[name]["kind"] != "missing":
                        public_value = getattr(importlib.import_module(import_name), name)
                        same = public_value is provider_value or (
                            not callable(public_value) and public_value == provider_value
                        )
                        if not same:
                            problems.append(
                                f"contract symbol '{name}' provider '{provider}' does not match exported object"
                            )
        lazy = entry.get("lazy")
        if not isinstance(lazy, bool):
            problems.append(f"contract symbol '{name}' needs boolean lazy flag")
    for name in sorted(set(recorded) - set(actual_symbols)):
        problems.append(f"public symbol '{name}' is registered but no longer exported")
    for name in sorted(set(actual_symbols) - set(recorded)):
        problems.append(f"public symbol '{name}' is exported but not registered in public_api.json")
    for name in sorted(set(recorded) & set(actual_symbols)):
        expected = recorded[name]
        if not isinstance(expected, dict):
            continue
        got = actual_symbols[name]
        if expected.get("kind") != got["kind"]:
            problems.append(f"symbol '{name}' kind changed: {expected.get('kind')} -> {got['kind']}")
        if expected.get("signature") != got["signature"]:
            problems.append(f"symbol '{name}' signature changed: {expected.get('signature')!r} -> {got['signature']!r}")
    lazy_symbols = {name for name, entry in recorded.items() if isinstance(entry, dict) and entry.get("lazy") is True}
    for name in sorted(lazy_symbols):
        relative = actual_lazy.get(name)
        expected = recorded[name]
        provider = str(expected.get("provider", ""))
        if not isinstance(relative, (tuple, list)) or len(relative) != 2:
            problems.append(f"lazy public symbol '{name}' is missing from __init__._LAZY")
            continue
        rel_module, attr = str(relative[0]), str(relative[1])
        try:
            resolved = importlib.util.resolve_name(rel_module, import_name)
        except (ImportError, ValueError) as exc:
            problems.append(f"lazy public symbol '{name}' has bad module reference '{rel_module}': {exc}")
            continue
        if f"{resolved}:{attr}" != provider:
            problems.append(
                f"lazy public symbol '{name}' provider mismatch: __init__._LAZY resolves to "
                f"'{resolved}:{attr}', contract says '{provider}'"
            )
    extra_lazy = sorted(set(actual_lazy) - lazy_symbols)
    for name in extra_lazy:
        problems.append(f"__init__._LAZY contains '{name}' which is not a lazy contract symbol")

    checklist = path.parent / "CHECKLIST.md"
    rendered = _render_checklist(contract)
    if emit:
        checklist.write_text(rendered, encoding="utf-8")
    else:
        if not checklist.is_file():
            problems.append(f"missing generated checklist: {_rel(checklist, root)} (run --emit-checklist)")
        elif checklist.read_text(encoding="utf-8") != rendered:
            problems.append("public API checklist drifted (run gates.py api --emit-checklist)")
    return problems


def cmd_api(args: argparse.Namespace) -> int:
    problems = _api_problems(ROOT, emit=bool(args.emit_checklist))
    if problems:
        for problem in problems:
            print(f"[gates] api: {problem}", file=sys.stderr)
        print(f"[gates] api: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] api: OK")
    return 0


def cmd_stubs(args: argparse.Namespace) -> int:
    config = _load_config_for_gate("stubs")
    if config is None:
        return 1
    extensions = config["foreign"]["extensions"]
    if not extensions:
        print("[gates] stubs: OK (no native extensions configured)")
        return 0
    _require_module("mypy", "install dev dependencies: python -m pip install -e '.[dev]'")
    for extension in extensions:
        done = _run([sys.executable, "-m", "mypy.stubtest", extension["module"]], capture=True)
        _print_result(done.stdout + done.stderr)
        if done.returncode != 0:
            print(f"[gates] stubs: FAIL ({extension['module']})", file=sys.stderr)
            return 1
    print(f"[gates] stubs: OK ({len(extensions)} extension module(s))")
    return 0


def cmd_scaffold(args: argparse.Namespace) -> int:
    if getattr(args, "selftest", False):
        return scaffold_gate.selftest()
    return scaffold_gate.main([])


def _skills_contract_problems(root: Path = ROOT) -> list[str]:
    skillkit = Path(root) / ".github/skills/_shared/skillkit/cli.py"
    if not skillkit.is_file():
        return ["skillkit CLI is missing: .github/skills/_shared/skillkit/cli.py"]
    problems: list[str] = []
    validate = _run([sys.executable, str(skillkit), "validate", "--strict"], cwd=Path(root), capture=True)
    if validate.returncode != 0:
        problems.append("skillkit validate --strict failed: " + (validate.stdout + validate.stderr).strip())
    try:
        instance = not bool(meta.load_config(root)["is_template"])
    except meta.ConfigError as exc:
        return [*problems, str(exc)]
    sync_cmd = [sys.executable, str(skillkit), "sync", "--check"]
    if instance:
        sync_cmd.append("--require")
    sync = _run(sync_cmd, cwd=Path(root), capture=True)
    if sync.returncode != 0:
        problems.append("skillkit sync --check failed: " + (sync.stdout + sync.stderr).strip())
    return problems


def cmd_skills_contract(args: argparse.Namespace) -> int:
    problems = _skills_contract_problems(ROOT)
    if problems:
        for problem in problems:
            print(f"[gates] skills-contract: {problem}", file=sys.stderr)
        print(f"[gates] skills-contract: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] skills-contract: OK")
    return 0


def _release_policy_problems(root: Path) -> list[str]:
    problems: list[str] = []
    try:
        config = meta.load_config(root)
    except meta.ConfigError as exc:
        return [str(exc)]
    releaserc_path = Path(root) / ".github/misc/.releaserc.json"
    commitlint_path = Path(root) / ".github/misc/commitlint.config.js"
    release_wf = Path(root) / ".github/workflows/semver-release.yml"
    if not releaserc_path.is_file():
        problems.append("semantic-release config missing: .github/misc/.releaserc.json")
    if not commitlint_path.is_file():
        problems.append("commitlint config missing: .github/misc/commitlint.config.js")
    if not release_wf.is_file():
        problems.append("release workflow missing: .github/workflows/semver-release.yml")
    if releaserc_path.is_file():
        try:
            releaserc = json.loads(releaserc_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            problems.append(f"cannot parse .releaserc.json: {exc}")
            releaserc = {}
        if isinstance(releaserc, dict):
            plugins = releaserc.get("plugins") or []
            names = [p[0] if isinstance(p, list) and p else p for p in plugins]
            for required in (
                "@semantic-release/commit-analyzer",
                "@semantic-release/changelog",
                "@semantic-release/exec",
                "@semantic-release/git",
                "@semantic-release/github",
            ):
                if required not in names:
                    problems.append(f".releaserc.json: missing plugin {required}")
            pattern = None
            for plugin in plugins:
                if isinstance(plugin, list) and plugin and plugin[0] == "@semantic-release/commit-analyzer":
                    opts = plugin[1] if len(plugin) > 1 and isinstance(plugin[1], dict) else {}
                    parser_opts = opts.get("parserOpts") if isinstance(opts, dict) else None
                    if isinstance(parser_opts, dict):
                        pattern = parser_opts.get("headerPattern")
            if commitlint_path.is_file():
                js = commitlint_path.read_text(encoding="utf-8")
                match = re.search(r"headerPattern:\s*/(.+?)/,", js, re.S)
                if not match:
                    problems.append("commitlint.config.js: headerPattern regex not found")
                elif pattern is not None and match.group(1).strip() != str(pattern).strip():
                    problems.append(
                        "headerPattern mismatch between .releaserc.json and commitlint.config.js: "
                        f"{pattern!r} vs {match.group(1).strip()!r}"
                    )
            elif pattern is None:
                problems.append(".releaserc.json commit-analyzer is missing parserOpts.headerPattern")
    package_root = Path(root) / "src" / config["import_name"]
    version_sources: list[tuple[Path, str]] = []
    if package_root.is_dir():
        for path in sorted(package_root.rglob("*.py")):
            if "__pycache__" in path.parts:
                continue
            version_sources.append((path, path.read_text(encoding="utf-8", errors="replace")))
    if not any("importlib.metadata" in text or "version(" in text for _, text in version_sources):
        problems.append("__version__ must be derived from installed package metadata, not hand-written")
    project_version = str(config["project"]["version"])
    for path, text in version_sources:
        if re.search(rf"""__version__\s*=\s*["']{re.escape(project_version)}["']""", text):
            problems.append(f"package __version__ in {_rel(path, root)} duplicates the literal [project].version")
    if release_wf.is_file():
        text = release_wf.read_text(encoding="utf-8")
        for needle in (
            "semantic-release",
            "release_check.py",
            "pypi-publish",
            "release.github",
            "release.pypi",
        ):
            if needle not in text:
                problems.append(f"semver-release.yml: missing required release step fragment {needle!r}")
        if "needs.release.outputs.pypi == 'true'" not in text:
            problems.append("semver-release.yml: publish-pypi must be gated by needs.release.outputs.pypi == 'true'")
    return problems


def cmd_release_policy(args: argparse.Namespace) -> int:
    problems = _release_policy_problems(ROOT)
    if problems:
        for problem in problems:
            print(f"[gates] release-policy: {problem}", file=sys.stderr)
        print(f"[gates] release-policy: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] release-policy: OK")
    return 0


def _is_type_checking_test(node: ast.AST) -> bool:
    return (isinstance(node, ast.Name) and node.id == "TYPE_CHECKING") or (
        isinstance(node, ast.Attribute)
        and node.attr == "TYPE_CHECKING"
        and isinstance(node.value, ast.Name)
        and node.value.id == "typing"
    )


def _eager_import_problems(init_py: Path, import_name: str) -> list[str]:
    try:
        tree = ast.parse(init_py.read_text(encoding="utf-8"))
    except (OSError, SyntaxError) as exc:
        return [f"imports: cannot parse {init_py.name}: {exc}"]
    stdlib = set(getattr(sys, "stdlib_module_names", set())) | {"__future__"}
    problems: list[str] = []

    class Visitor(ast.NodeVisitor):
        def __init__(self) -> None:
            self.guard = 0

        def _check(self, module: str, lineno: int) -> None:
            if module == import_name or module.startswith(f"{import_name}."):
                problems.append(f"imports: __init__.py:{lineno} eagerly imports project module '{module}'")
                return
            root = module.split(".", 1)[0]
            if root not in stdlib:
                problems.append(f"imports: __init__.py:{lineno} eagerly imports non-stdlib module '{module}'")

        def visit_Import(self, node: ast.Import) -> None:
            for alias in node.names:
                self._check(alias.name, node.lineno)

        def visit_ImportFrom(self, node: ast.ImportFrom) -> None:
            if node.level:
                target = f".{node.module or ''}"
                problems.append(f"imports: __init__.py:{node.lineno} eagerly uses relative import '{target}'")
            elif node.module:
                self._check(node.module, node.lineno)

        def visit_If(self, node: ast.If) -> None:
            if _is_type_checking_test(node.test):
                return
            for child in [*node.body, *node.orelse]:
                self.visit(child)

        def visit_FunctionDef(self, node: ast.FunctionDef) -> None:
            return

        def visit_AsyncFunctionDef(self, node: ast.AsyncFunctionDef) -> None:
            return

        def visit_Lambda(self, node: ast.Lambda) -> None:
            return

        def visit_ClassDef(self, node: ast.ClassDef) -> None:
            return

    Visitor().visit(tree)

    assigned: set[str] = set()
    functions: set[str] = set()
    lazy_assignment: ast.AST | None = None
    for statement in tree.body:
        if isinstance(statement, ast.Assign):
            for target in statement.targets:
                if isinstance(target, ast.Name):
                    assigned.add(target.id)
                    if target.id == "_LAZY":
                        lazy_assignment = statement.value
        elif isinstance(statement, ast.AnnAssign) and isinstance(statement.target, ast.Name):
            assigned.add(statement.target.id)
            if statement.target.id == "_LAZY":
                lazy_assignment = statement.value
        elif isinstance(statement, (ast.FunctionDef, ast.AsyncFunctionDef)):
            functions.add(statement.name)
    if "__all__" not in assigned:
        problems.append("imports: __init__.py must define __all__")
    if "_LAZY" not in assigned:
        problems.append("imports: __init__.py must define _LAZY")
    for required_function in ("__getattr__", "__dir__"):
        if required_function not in functions:
            problems.append(f"imports: __init__.py must define {required_function}")
    if lazy_assignment is not None:
        try:
            lazy_value = ast.literal_eval(lazy_assignment)
        except (ValueError, SyntaxError):
            problems.append("imports: __init__.py _LAZY must be a literal mapping")
        else:
            if not isinstance(lazy_value, dict) or not all(
                isinstance(key, str)
                and isinstance(value, (tuple, list))
                and len(value) == 2
                and all(isinstance(part, str) and part for part in value)
                for key, value in lazy_value.items()
            ):
                problems.append("imports: __init__.py _LAZY must map names to (module, attr) string pairs")
    return problems


def _imports_problems(root: Path) -> list[str]:
    try:
        config = meta.load_config(root)
    except meta.ConfigError as exc:
        return [str(exc)]
    import_name = str(config["import_name"])
    src = Path(root) / "src"
    package_dir = src / import_name
    init_py = package_dir / "__init__.py"
    if not init_py.is_file():
        return [f"imports: src/{import_name}/__init__.py is missing"]
    problems = _eager_import_problems(init_py, import_name)
    forbidden = list(config["imports"]["forbidden"])
    contract_path = Path(root) / ".github/misc/contracts/public_api.json"
    contract_symbols: dict[str, Any] = {}
    if contract_path.is_file():
        try:
            contract = json.loads(contract_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            problems.append(f"imports: cannot read contract: {exc}")
        else:
            raw_symbols = contract.get("symbols") if isinstance(contract, dict) else None
            if isinstance(raw_symbols, dict):
                contract_symbols = raw_symbols

    script = (
        "import importlib, json, sys\n"
        f"sys.path.insert(0, {str(src)!r})\n"
        f"pkg = importlib.import_module({import_name!r})\n"
        f"loaded = sorted(n for n in sys.modules if n == {import_name!r} or n.startswith({import_name + '.'!r}))\n"
        f"forbidden = {forbidden!r}\n"
        "bad_forbidden = sorted(n for n in sys.modules if any(n == f or n.startswith(f + '.') for f in forbidden))\n"
        "all_names = list(getattr(pkg, '__all__', []))\n"
        "lazy = getattr(pkg, '_LAZY', {})\n"
        "access_errors = []\n"
        "for name in all_names:\n"
        "    try:\n"
        "        getattr(pkg, name)\n"
        "    except Exception as exc:\n"
        "        access_errors.append(f'{name}: {exc!r}')\n"
        "try:\n"
        "    getattr(pkg, '__definitely_missing_symbol__')\n"
        "except AttributeError:\n"
        "    unknown_raises = True\n"
        "else:\n"
        "    unknown_raises = False\n"
        "print(json.dumps({\n"
        "    'all': all_names,\n"
        "    'lazy': {key: list(value) if isinstance(value, (list, tuple)) else value for key, value in lazy.items()}\n"
        "        if isinstance(lazy, dict) else lazy,\n"
        "    'dir': dir(pkg),\n"
        "    'loaded': loaded,\n"
        "    'bad_forbidden': bad_forbidden,\n"
        "    'access_errors': access_errors,\n"
        "    'unknown_raises': unknown_raises,\n"
        "}))\n"
    )
    done = _run([sys.executable, "-c", script], capture=True)
    if done.returncode != 0:
        problems.append("imports: package import failed: " + (done.stdout + done.stderr).strip())
        return problems
    lines = [line for line in done.stdout.splitlines() if line.strip()]
    try:
        payload = json.loads(lines[-1]) if lines else {}
    except ValueError as exc:
        problems.append(f"imports: cannot parse import probe output: {exc}")
        return problems
    all_names = list(payload.get("all", []))
    lazy_value = payload.get("lazy")
    if not isinstance(lazy_value, dict):
        problems.append("imports: __init__._LAZY is not a mapping")
        lazy_value = {}
    if set(lazy_value) != set(all_names):
        problems.append(
            "imports: __all__ and _LAZY must expose the same names "
            f"(all={sorted(all_names)}, lazy={sorted(lazy_value)})"
        )
    submodules = [name for name in payload.get("loaded", []) if name != import_name]
    if submodules:
        problems.append(f"imports: importing {import_name} eagerly loaded submodules: {submodules}")
    if payload.get("bad_forbidden"):
        problems.append(f"imports: importing {import_name} loaded forbidden modules: {payload['bad_forbidden']}")
    if payload.get("access_errors"):
        problems.append(f"imports: lazy public symbol access failed: {payload['access_errors']}")
    if payload.get("unknown_raises") is not True:
        problems.append("imports: unknown attribute access must raise AttributeError")
    if not set(all_names) <= set(payload.get("dir", [])):
        problems.append("imports: __dir__ must include every __all__ symbol")
    if contract_symbols:
        expected_names = set(contract_symbols)
        if set(all_names) != expected_names:
            problems.append(
                f"imports: __all__ does not match contract symbols (all={sorted(all_names)}, "
                f"contract={sorted(expected_names)})"
            )
        for name, entry in contract_symbols.items():
            if not isinstance(entry, dict) or entry.get("lazy") is not True:
                continue
            relative = lazy_value.get(name)
            if not isinstance(relative, (list, tuple)) or len(relative) != 2:
                problems.append(f"imports: contract lazy symbol '{name}' is missing from _LAZY")
                continue
            try:
                resolved = importlib.util.resolve_name(str(relative[0]), import_name)
            except (ImportError, ValueError) as exc:
                problems.append(f"imports: _LAZY entry '{name}' has invalid module reference: {exc}")
                continue
            expected_provider = f"{resolved}:{relative[1]}"
            if expected_provider != str(entry.get("provider", "")):
                problems.append(
                    f"imports: _LAZY entry '{name}' resolves to '{expected_provider}', "
                    f"contract says '{entry.get('provider', '')}'"
                )

    budget_ms = float(config["imports"]["budget_ms"])
    samples: list[float] = []
    timing_code = (
        f"import sys, time; sys.path.insert(0, {str(src)!r}); "
        f"t = time.perf_counter(); import {import_name}; print((time.perf_counter() - t) * 1000.0)"
    )
    for _ in range(3):
        timed = _run([sys.executable, "-c", timing_code], capture=True)
        if timed.returncode != 0:
            problems.append("imports: timing probe failed: " + (timed.stdout + timed.stderr).strip())
            break
        try:
            samples.append(float(timed.stdout.strip().splitlines()[-1]))
        except (ValueError, IndexError):
            problems.append("imports: cannot parse timing probe output")
            break
    if len(samples) == 3:
        median_ms = sorted(samples)[1]
        if median_ms > budget_ms:
            problems.append(
                f"imports: import {import_name} median {median_ms:.2f} ms exceeds budget {budget_ms:.2f} ms"
            )
    return problems


def cmd_imports(args: argparse.Namespace) -> int:
    problems = _imports_problems(ROOT)
    if problems:
        for problem in problems:
            print(f"[gates] {problem}", file=sys.stderr)
        print(f"[gates] imports: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] imports: OK")
    return 0


def _gui_contract_problems(root: Path, config: dict[str, Any] | None = None) -> list[str]:
    if config is None:
        try:
            config = meta.load_config(root)
        except meta.ConfigError as exc:
            return [str(exc)]
    import_name = str(config["import_name"])
    package_dir = Path(root) / "src" / import_name
    gui_dir = package_dir / "gui"
    if not gui_dir.is_dir():
        return []
    problems: list[str] = []
    if not (gui_dir / "__init__.py").is_file():
        problems.append(f"gui-contract: src/{import_name}/gui/__init__.py is missing")
    for sub in sorted(gui_dir.rglob("*")):
        if sub.is_dir() and sub != gui_dir and any(sub.glob("*.py")) and not (sub / "__init__.py").is_file():
            rel = sub.relative_to(package_dir).as_posix()
            problems.append(f"gui-contract: src/{import_name}/{rel}/__init__.py is missing")
    for name in ("desktop", "web"):
        sub = gui_dir / name
        if sub.is_dir():
            if not (sub / "__init__.py").is_file():
                problems.append(f"gui-contract: src/{import_name}/gui/{name}/__init__.py is missing")
            if not (sub / "app.py").is_file():
                problems.append(f"gui-contract: src/{import_name}/gui/{name}/app.py is missing")

    def _package_parts(path: Path) -> list[str]:
        rel = path.relative_to(package_dir)
        parts = list(rel.with_suffix("").parts)
        return [import_name, *parts[:-1]]

    def _relative_target(node: ast.ImportFrom, package_parts: list[str]) -> str:
        if node.level > len(package_parts):
            return ""
        base = package_parts[: len(package_parts) - (node.level - 1)]
        target_parts = [*base, *(node.module.split(".") if node.module else [])]
        return ".".join(target_parts)

    for path in sorted(gui_dir.rglob("*.py")):
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"))
        except (OSError, SyntaxError) as exc:
            problems.append(f"gui-contract: cannot parse {_rel(path, root)}: {exc}")
            continue
        package_parts = _package_parts(path)
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    module = alias.name
                    if module == import_name or module.startswith(f"{import_name}."):
                        problems.append(
                            f"gui-contract: {_rel(path, root)} must not import project package module '{module}'"
                        )
            elif isinstance(node, ast.ImportFrom):
                if node.level:
                    target = _relative_target(node, package_parts)
                    allowed = target == f"{import_name}.gui" or target.startswith(f"{import_name}.gui.")
                    if not target or not allowed:
                        problems.append(
                            f"gui-contract: {_rel(path, root)} relative import escapes GUI package ('{target}')"
                        )
                elif node.module and (node.module == import_name or node.module.startswith(f"{import_name}.")):
                    problems.append(
                        f"gui-contract: {_rel(path, root)} must not import project package module '{node.module}'"
                    )
    for path in sorted(package_dir.rglob("*.py")):
        if "__pycache__" in path.parts or "gui" in path.relative_to(package_dir).parts[:1]:
            continue
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"))
        except (OSError, SyntaxError):
            continue
        package_parts = _package_parts(path)
        for node in ast.walk(tree):
            modules: list[str] = []
            if isinstance(node, ast.Import):
                modules = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                if node.level:
                    target = _relative_target(node, package_parts)
                    if target == import_name and any(alias.name == "gui" for alias in node.names):
                        modules = [f"{import_name}.gui"]
                    else:
                        modules = [target]
                elif node.module:
                    modules = [node.module]
            for module in modules:
                if module == f"{import_name}.gui" or module.startswith(f"{import_name}.gui."):
                    problems.append(f"gui-contract: {_rel(path, root)} (core) must not import GUI module '{module}'")
    return problems


def cmd_gui_contract(args: argparse.Namespace) -> int:
    problems = _gui_contract_problems(ROOT)
    if problems:
        for problem in problems:
            print(f"[gates] {problem}", file=sys.stderr)
        print(f"[gates] gui-contract: FAIL ({len(problems)} problem(s))")
        return 1
    print("[gates] gui-contract: OK")
    return 0


def _entry_for(config: dict[str, Any], keyword: str) -> tuple[str, str] | None:
    for name, target in config["project"]["scripts"].items():
        if keyword in str(name).lower() or keyword in str(target).lower():
            return str(name), str(target)
    return None


def _entry_source(target: str) -> Path:
    module = target.split(":", 1)[0]
    source = ROOT / "src" / Path(*module.split(".")).with_suffix(".py")
    if not source.is_file():
        raise SetupError(f"entry point source not found: {source.relative_to(ROOT).as_posix()}")
    return source


def _min_python_version(requires_python: str) -> str:
    match = re.search(r"(\d+\.\d+)", requires_python or "")
    if match:
        return match.group(1)
    return f"{sys.version_info.major}.{sys.version_info.minor}"


def _package_web(config: dict[str, Any], engine: str) -> int:
    if shutil.which(engine) is None:
        raise SetupError(f"{engine} is required for the web packaging leg")
    entry = _entry_for(config, "web")
    if entry is None:
        raise SetupError("tool.pyseed.gui.web=true requires a web entry point in project.scripts")
    _, target = entry
    source = _entry_source(target)
    template = ROOT / ".github/misc/templates/Dockerfile"
    if not template.is_file():
        raise SetupError("web container template is missing: .github/misc/templates/Dockerfile")
    port = 8501
    source_rel = source.relative_to(ROOT).as_posix()
    command = [
        "streamlit",
        "run",
        source_rel,
        f"--server.port={port}",
        "--server.address=0.0.0.0",
    ]
    rendered = (
        template.read_text(encoding="utf-8")
        .replace("{{python_version}}", _min_python_version(config["project"]["requires_python"]))
        .replace("{{web_extra}}", "web")
        .replace("{{port}}", str(port))
        .replace("{{web_command}}", json.dumps(command))
    )
    context = ROOT / "build" / "web" / "context"
    shutil.rmtree(context.parent, ignore_errors=True)
    context.mkdir(parents=True)
    for name in ("pyproject.toml", "README.md", "LICENSE", "NOTICE"):
        if (ROOT / name).is_file():
            shutil.copy2(ROOT / name, context / name)
    shutil.copytree(
        ROOT / "src",
        context / "src",
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".pytest_cache"),
    )
    shutil.copytree(
        ROOT / ".github" / "misc",
        context / ".github" / "misc",
        ignore=shutil.ignore_patterns("node_modules", "__pycache__", "*.pyc", "tests"),
    )
    dockerfile = context / "Dockerfile"
    dockerfile.write_text(rendered, encoding="utf-8")
    image_tag = re.sub(r"[^a-z0-9._-]+", "-", config["project"]["normalized_name"].lower())
    image_ref = f"{image_tag}:web-{config['project']['version']}"
    build_cmd = [engine, "build"]
    if engine == "podman":
        build_cmd += ["--format", "docker"]
    build_cmd += ["--tag", image_ref, "--file", str(dockerfile), str(context)]
    done = _run(build_cmd, capture=True)
    _print_result(done.stdout + done.stderr)
    if done.returncode != 0:
        print(f"[gates] package web: FAIL -- {engine} build failed", file=sys.stderr)
        return 1
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        host_port = int(sock.getsockname()[1])
    container = f"{image_tag}-web-smoke"
    _run([engine, "rm", "-f", container], capture=True)
    started = _run(
        [
            engine,
            "run",
            "--detach",
            "--name",
            container,
            "--publish",
            f"127.0.0.1:{host_port}:{port}",
            image_ref,
        ],
        capture=True,
    )
    _print_result(started.stdout + started.stderr)
    if started.returncode != 0:
        print(f"[gates] package web: FAIL -- {engine} run failed", file=sys.stderr)
        return 1
    healthy = False
    health_url = f"http://127.0.0.1:{host_port}/_stcore/health"
    try:
        for _ in range(60):
            try:
                with urllib.request.urlopen(health_url, timeout=2) as response:
                    if response.status == 200:
                        healthy = True
                        break
            except OSError:
                time.sleep(1)
        if not healthy:
            logs = _run([engine, "logs", container], capture=True)
            _print_result(logs.stdout + logs.stderr)
            print(f"[gates] package web: FAIL -- health check did not become ready ({health_url})", file=sys.stderr)
            return 1
        dist_dir = ROOT / "dist"
        dist_dir.mkdir(exist_ok=True)
        archive = dist_dir / f"{image_tag}-{config['project']['version']}-web.tar"
        saved = _run([engine, "save", "--output", str(archive), image_ref], capture=True)
        if saved.returncode != 0:
            print(f"[gates] package web: warning: {engine} save failed; image remains local", file=sys.stderr)
        print(f"[gates] package web: OK ({engine}, {image_ref}, health 200, non-root container)")
        return 0
    finally:
        _run([engine, "stop", "-t", "5", container], capture=True)
        _run([engine, "rm", "-f", container], capture=True)


def _desktop_license_text() -> str:
    """Return project license and third-party notices shown during desktop install."""
    parts: list[str] = []
    for rel in ("LICENSE", "NOTICE", ".github/misc/THIRD_PARTY_NOTICES.md"):
        path = ROOT / rel
        if path.is_file():
            parts.append(path.read_text(encoding="utf-8", errors="replace").strip())
    return "\n\n".join(part for part in parts if part) + "\n"


def _plain_text_to_rtf(text: str) -> str:
    """Render escaped plain text for WiX's license agreement dialog."""
    header = "{\\rtf1\\ansi\\deff0{\\fonttbl{\\f0\\fnil\\fcharset0 Segoe UI;}}\\f0\\fs18\\sl240\\slmult1 "
    lines: list[str] = []
    for line in text.replace("\r\n", "\n").replace("\r", "\n").split("\n"):
        escaped: list[str] = []
        for character in line:
            code = ord(character)
            if character == "\\":
                escaped.append("\\\\")
            elif character == "{":
                escaped.append("\\{")
            elif character == "}":
                escaped.append("\\}")
            elif character == "\t":
                escaped.append("\\tab ")
            elif code < 32:
                continue
            elif code < 127:
                escaped.append(character)
            elif code <= 0xFFFF:
                signed = code if code < 0x8000 else code - 0x10000
                escaped.append(f"\\u{signed}?")
            else:
                escaped.append("?")
        lines.append("".join(escaped))
    return header + "\\par\n".join(lines) + "\\par\n}"


def _materialize_desktop_licenses(
    dest: Path,
    distributions: tuple[str, ...] = DESKTOP_LICENSE_DISTRIBUTIONS,
) -> list[Path]:
    """Copy project, LGPL/GPL and installed dependency notices into a desktop bundle."""
    dest.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    for rel, target_name in (
        ("LICENSE", "LICENSE"),
        ("NOTICE", "NOTICE"),
        (".github/misc/THIRD_PARTY_NOTICES.md", "THIRD_PARTY_NOTICES.md"),
    ):
        source = ROOT / rel
        if source.is_file():
            target = dest / target_name
            shutil.copy2(source, target)
            written.append(target)
    license_templates = ROOT / ".github/misc/templates/licenses"
    for template_name in ("LGPL-3.0-only.txt", "GPL-3.0-only.txt"):
        source = license_templates / template_name
        if source.is_file():
            target = dest / template_name
            shutil.copy2(source, target)
            written.append(target)

    version_lines: list[str] = []
    seen: set[str] = set()
    for dist_name in distributions:
        normalized = meta.normalize_dist_name(dist_name)
        if normalized in seen:
            continue
        seen.add(normalized)
        try:
            distribution = importlib.metadata.distribution(dist_name)
        except importlib.metadata.PackageNotFoundError:
            continue
        dist_dir = dest / "distributions" / normalized
        dist_dir.mkdir(parents=True, exist_ok=True)
        for item in distribution.files or ():
            rel = Path(str(item))
            if ".." in rel.parts:
                continue
            name_lower = rel.name.lower()
            in_license_dir = any(part.lower() in {"licenses", "license"} for part in rel.parts[:-1])
            is_license_file = bool(re.search(r"(licen[cs]e|copying|notice|authors?)", name_lower))
            is_spdx = rel.suffix.lower() == ".spdx"
            if not (in_license_dir or is_license_file or is_spdx):
                continue
            source = Path(distribution.locate_file(item))
            if not source.is_file():
                continue
            target = dist_dir / rel
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
            written.append(target)
        license_value = (
            distribution.metadata.get("License-Expression")
            or distribution.metadata.get("License")
            or "see package metadata/license files"
        )
        notice_text = (
            f"{distribution.metadata.get('Name') or dist_name} {distribution.version}\nLicense: {license_value}\n"
        )
        home_page = distribution.metadata.get("Home-page")
        if home_page:
            notice_text += f"Home-page: {home_page}\n"
        notice_path = dist_dir / "NOTICE.txt"
        notice_path.write_text(notice_text, encoding="utf-8")
        written.append(notice_path)
        version_lines.append(f"- {dist_name} {distribution.version} ({license_value})")

    source_offer = (
        "Desktop LGPL-3.0 source offer\n"
        "==============================\n\n"
        "This desktop package bundles PySide6/Shiboken6/Qt as separately replaceable\n"
        "shared libraries in a PyInstaller onedir layout. They are distributed under\n"
        "LGPL-3.0-only (see LGPL-3.0-only.txt and GPL-3.0-only.txt in this folder).\n\n"
        "Installed desktop dependency versions:\n"
        + ("\n".join(version_lines) if version_lines else "- (no Qt distribution metadata found at build time)")
        + "\n\n"
        "Corresponding source for the exact PySide6/Shiboken6 release is available at\n"
        "https://code.qt.io/cgit/pyside/pyside-setup.git and the matching Qt sources at\n"
        "https://download.qt.io/official_releases/qt/.\n\n"
        "If you redistribute this package, keep this notice with LICENSE, NOTICE,\n"
        "THIRD_PARTY_NOTICES.md and the LGPL/GPL texts; keep the shared libraries\n"
        "replaceable (do not statically link them); and make corresponding source or a\n"
        "written source offer available for at least three years as required by LGPL-3.0.\n"
    )
    offer_path = dest / "DESKTOP_SOURCE_OFFER.md"
    offer_path.write_text(source_offer, encoding="utf-8")
    written.append(offer_path)
    return written


def _pyinstaller_bundle(config: dict[str, Any], source: Path, app_name: str) -> tuple[Path, Path]:
    if importlib.util.find_spec("PyInstaller") is None:
        raise SetupError(
            "desktop packaging requires PyInstaller; install the optional packaging toolchain "
            "(python -m pip install pyinstaller)"
        )
    build_dir = ROOT / "build" / "desktop"
    shutil.rmtree(build_dir, ignore_errors=True)
    dist_dir = build_dir / "dist"
    work_dir = build_dir / "work"
    # Let PyInstaller's PySide6 hooks analyze only imported Qt modules/plugins.
    # ``--collect-all PySide6`` pulls every Qt library, plugin, QML tool and
    # translation from the package and roughly doubles the onedir bundle.
    cmd = [
        sys.executable,
        "-m",
        "PyInstaller",
        "--noconfirm",
        "--clean",
        "--windowed",
        "--name",
        app_name,
        "--paths",
        str(ROOT / "src"),
        "--distpath",
        str(dist_dir),
        "--workpath",
        str(work_dir),
        "--specpath",
        str(build_dir),
        str(source),
    ]
    done = _run(cmd, capture=True)
    _print_result(done.stdout + done.stderr)
    if done.returncode != 0:
        raise SetupError("PyInstaller failed to build the desktop bundle")
    return dist_dir / app_name, build_dir


def _windows_wxs_document(
    bundle: Path,
    app_name: str,
    version: str,
    *,
    license_rtf: Path,
) -> str:
    """Render a WiX v3 source tree installing every bundled file under Program Files."""
    main_exe = bundle / f"{app_name}.exe"
    if not main_exe.is_file():
        raise SetupError(f"PyInstaller bundle is missing {main_exe.name}")
    if not license_rtf.is_file():
        raise SetupError(f"WiX license RTF is missing: {license_rtf}")
    component_refs = ['      <ComponentRef Id="MainExecutable" />']
    directory_ids: dict[Path, str] = {}
    directories = sorted(path for path in bundle.rglob("*") if path.is_dir())
    for index, directory in enumerate(directories, start=1):
        directory_ids[directory] = f"Dir{index}"
    file_index = 0

    def component(path: Path, indent: str) -> str:
        nonlocal file_index
        file_index += 1
        component_id = f"Comp{file_index}"
        file_id = f"File{file_index}"
        component_refs.append(f'      <ComponentRef Id="{component_id}" />')
        source = html.escape(str(path), quote=True)
        return (
            f'{indent}<Component Id="{component_id}" Guid="*" DiskId="1">\n'
            f'{indent}  <File Id="{file_id}" Source="{source}" KeyPath="yes" />\n'
            f"{indent}</Component>"
        )

    def render(directory: Path, indent: str) -> list[str]:
        lines: list[str] = []
        for entry in sorted(directory.iterdir(), key=lambda item: item.name):
            if entry.is_file():
                if entry == main_exe:
                    continue
                lines.append(component(entry, indent))
            elif entry.is_dir():
                name = html.escape(entry.name, quote=True)
                lines.append(f'{indent}<Directory Id="{directory_ids[entry]}" Name="{name}">')
                lines.extend(render(entry, indent + "  "))
                lines.append(f"{indent}</Directory>")
        return lines

    upgrade_code = str(uuid.uuid5(uuid.NAMESPACE_URL, f"pyseed-gui:{app_name}")).upper()
    license_rtf_value = html.escape(str(license_rtf), quote=True)
    install_lines = [
        f'        <Directory Id="INSTALLDIR" Name="{html.escape(app_name, quote=True)}">',
        '          <Component Id="MainExecutable" Guid="*" DiskId="1">',
        f'            <File Id="MainExe" Source="{html.escape(str(main_exe), quote=True)}" KeyPath="yes" />',
        "          </Component>",
    ]
    install_lines.extend(render(bundle, "          "))
    install_lines.append("        </Directory>")
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Wix xmlns="http://schemas.microsoft.com/wix/2006/wi">\n'
        f'  <Product Id="*" Name="{html.escape(app_name, quote=True)}" Language="1033" '
        f'Version="{html.escape(version, quote=True)}" Manufacturer="Project maintainers" '
        f'UpgradeCode="{upgrade_code}">\n'
        '    <Package InstallerVersion="500" Compressed="yes" InstallScope="perMachine" />\n'
        '    <MediaTemplate EmbedCab="yes" />\n'
        '    <Property Id="WIXUI_INSTALLDIR" Value="INSTALLDIR" />\n'
        f'    <Property Id="WixUILicenseRtf" Value="{license_rtf_value}" />\n'
        '    <Directory Id="TARGETDIR" Name="SourceDir">\n'
        '      <Directory Id="ProgramFiles64Folder">\n' + "\n".join(install_lines) + "\n      </Directory>\n"
        "    </Directory>\n"
        '    <Feature Id="MainFeature" Title="Main" Level="1">\n' + "\n".join(component_refs) + "\n    </Feature>\n"
        '    <UIRef Id="WixUI_InstallDir" />\n'
        "  </Product>\n"
        "</Wix>\n"
    )


def _package_desktop(config: dict[str, Any], platform: str) -> int:
    entry = _entry_for(config, "desktop")
    if entry is None:
        raise SetupError("tool.pyseed.gui.desktop=true requires a desktop entry point in project.scripts")
    script_name, target = entry
    source = _entry_source(target)
    app_name = re.sub(r"[^A-Za-z0-9._-]+", "-", config["project"]["name"])
    bundle, build_dir = _pyinstaller_bundle(config, source, app_name)
    if platform == "linux":
        if shutil.which("dpkg-deb") is None:
            raise SetupError("dpkg-deb is required to build the Linux desktop package")
        arch_run = _run(["dpkg", "--print-architecture"], capture=True)
        arch = arch_run.stdout.strip() or "amd64"
        stage = build_dir / "deb"
        shutil.rmtree(stage, ignore_errors=True)
        opt_dir = stage / "opt" / app_name
        opt_dir.parent.mkdir(parents=True)
        shutil.copytree(bundle, opt_dir)
        _materialize_desktop_licenses(opt_dir / "licenses")
        notice = ROOT / ".github/misc/THIRD_PARTY_NOTICES.md"
        if notice.is_file():
            shutil.copy2(notice, opt_dir / "THIRD_PARTY_NOTICES.md")
        doc_dir = stage / "usr" / "share" / "doc" / config["project"]["normalized_name"]
        _materialize_desktop_licenses(doc_dir)
        (doc_dir / "copyright").write_text(_desktop_license_text(), encoding="utf-8")
        bin_dir = stage / "usr" / "bin"
        bin_dir.mkdir(parents=True)
        launcher = bin_dir / script_name
        launcher.write_text(
            f'#!/bin/sh\nexec /opt/{app_name}/{app_name} "$@"\n',
            encoding="utf-8",
        )
        launcher.chmod(0o755)
        control_dir = stage / "DEBIAN"
        control_dir.mkdir(parents=True)
        (control_dir / "control").write_text(
            f"Package: {config['project']['normalized_name']}\n"
            f"Version: {config['project']['version']}\n"
            f"Architecture: {arch}\n"
            "Maintainer: project maintainers <maintainers@example.invalid>\n"
            f"Description: {config['project']['name']} desktop application\n"
            "Depends: libc6, libdbus-1-3, libegl1, libfontconfig1, libfreetype6, libgl1, "
            "libx11-6, libxcb-cursor0, libxcb1, libxext6, libxkbcommon0, libxrender1\n",
            encoding="utf-8",
        )
        dist_dir = ROOT / "dist"
        dist_dir.mkdir(exist_ok=True)
        deb = dist_dir / f"{config['project']['normalized_name']}_{config['project']['version']}_{arch}.deb"
        built = _run(["dpkg-deb", "--build", str(stage), str(deb)], capture=True)
        _print_result(built.stdout + built.stderr)
        if built.returncode != 0:
            print("[gates] package desktop: FAIL -- dpkg-deb build failed", file=sys.stderr)
            return 1
        extracted = build_dir / "deb-smoke"
        shutil.rmtree(extracted, ignore_errors=True)
        extract = _run(["dpkg-deb", "-x", str(deb), str(extracted)], capture=True)
        _print_result(extract.stdout + extract.stderr)
        if extract.returncode != 0:
            print("[gates] package desktop: FAIL -- could not extract deb for smoke test", file=sys.stderr)
            return 1
        contents = _run(["dpkg-deb", "--contents", str(deb)], capture=True)
        doc_name = config["project"]["normalized_name"]
        required_deb_paths = (
            "THIRD_PARTY_NOTICES.md",
            "licenses/LGPL-3.0-only.txt",
            "licenses/DESKTOP_SOURCE_OFFER.md",
            f"usr/share/doc/{doc_name}/copyright",
        )
        for required_path in required_deb_paths:
            if required_path not in contents.stdout:
                print(f"[gates] package desktop: FAIL -- {required_path} missing from deb", file=sys.stderr)
                return 1
        env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
        smoke = subprocess.run(
            [str(opt_dir / app_name), "--smoke"],
            env=env,
            capture_output=True,
            text=True,
            check=False,
            timeout=60,
        )
        if smoke.returncode != 0:
            print("[gates] package desktop: FAIL -- bundled app smoke failed", file=sys.stderr)
            print(smoke.stdout + smoke.stderr, file=sys.stderr)
            return 1
        deb_smoke = subprocess.run(
            [str(extracted / "opt" / app_name / app_name), "--smoke"],
            env=env,
            capture_output=True,
            text=True,
            check=False,
            timeout=60,
        )
        if deb_smoke.returncode != 0:
            print("[gates] package desktop: FAIL -- extracted deb smoke failed", file=sys.stderr)
            print(deb_smoke.stdout + deb_smoke.stderr, file=sys.stderr)
            return 1
        print(f"[gates] package desktop: OK ({deb.name})")
        return 0
    if platform == "macos":
        if shutil.which("hdiutil") is None:
            raise SetupError("hdiutil is required to build the macOS desktop package")
        if shutil.which("pkgbuild") is None or shutil.which("productbuild") is None:
            raise SetupError("pkgbuild and productbuild are required to build the macOS desktop installer")
        app_bundle = bundle if bundle.suffix == ".app" else bundle / f"{app_name}.app"
        if not app_bundle.exists():
            candidates = sorted(build_dir.rglob("*.app"))
            if not candidates:
                raise SetupError("PyInstaller did not produce a .app bundle")
            app_bundle = candidates[0]
        _materialize_desktop_licenses(app_bundle / "Contents" / "Resources" / "licenses")
        identifier = f"org.{config['project']['normalized_name']}.desktop"
        component_pkg = build_dir / f"{app_name}-component.pkg"
        built = _run(
            [
                "pkgbuild",
                "--component",
                str(app_bundle),
                "--install-location",
                "/Applications",
                "--identifier",
                identifier,
                "--version",
                str(config["project"]["version"]),
                str(component_pkg),
            ],
            capture=True,
        )
        _print_result(built.stdout + built.stderr)
        if built.returncode != 0:
            print("[gates] package desktop: FAIL -- pkgbuild failed", file=sys.stderr)
            return 1
        resources = build_dir / "pkg-resources"
        shutil.rmtree(resources, ignore_errors=True)
        resources.mkdir(parents=True)
        (resources / "LICENSE.txt").write_text(_desktop_license_text(), encoding="utf-8")
        version_value = html.escape(str(config["project"]["version"]), quote=True)
        identifier_value = html.escape(identifier, quote=True)
        distribution_xml = build_dir / "distribution.xml"
        distribution_xml.write_text(
            '<?xml version="1.0" encoding="utf-8"?>\n'
            '<installer-gui-script minSpecVersion="1">\n'
            f"  <title>{html.escape(app_name)}</title>\n"
            f"  <organization>{identifier_value}</organization>\n"
            '  <license file="LICENSE.txt" mime-type="text/plain" />\n'
            '  <options customize="never" require-scripts="false" />\n'
            '  <domains enable_anywhere="true" enable_currentUserHome="true" enable_localSystem="true" />\n'
            "  <choices-outline>\n"
            '    <line choice="default"><line choice="app" /></line>\n'
            "  </choices-outline>\n"
            '  <choice id="default" />\n'
            '  <choice id="app" visible="false">\n'
            f'    <pkg-ref id="{identifier_value}" />\n'
            "  </choice>\n"
            f'  <pkg-ref id="{identifier_value}" version="{version_value}">'
            f"{html.escape(component_pkg.name)}</pkg-ref>\n"
            "</installer-gui-script>\n",
            encoding="utf-8",
        )
        product_pkg = build_dir / f"{app_name}-{config['project']['version']}.pkg"
        built = _run(
            [
                "productbuild",
                "--distribution",
                str(distribution_xml),
                "--resources",
                str(resources),
                "--package-path",
                str(build_dir),
                str(product_pkg),
            ],
            capture=True,
        )
        _print_result(built.stdout + built.stderr)
        if built.returncode != 0:
            print("[gates] package desktop: FAIL -- productbuild failed", file=sys.stderr)
            return 1
        stage = build_dir / "dmg"
        shutil.rmtree(stage, ignore_errors=True)
        stage.mkdir(parents=True)
        shutil.copy2(product_pkg, stage / product_pkg.name)
        for name in ("LICENSE", "NOTICE"):
            source_doc = ROOT / name
            if source_doc.is_file():
                shutil.copy2(source_doc, stage / name)
        notice = ROOT / ".github/misc/THIRD_PARTY_NOTICES.md"
        if notice.is_file():
            shutil.copy2(notice, stage / "THIRD_PARTY_NOTICES.md")
        (stage / "README.txt").write_text(
            f"Double-click {product_pkg.name} to open the macOS Installer wizard.\n"
            "The wizard shows the license and destination selection before installing.\n",
            encoding="utf-8",
        )
        dist_dir = ROOT / "dist"
        dist_dir.mkdir(exist_ok=True)
        dmg = dist_dir / f"{app_name}-{config['project']['version']}.dmg"
        built = _run(
            [
                "hdiutil",
                "create",
                "-volname",
                app_name,
                "-srcfolder",
                str(stage),
                "-ov",
                "-format",
                "UDZO",
                str(dmg),
            ],
            capture=True,
        )
        _print_result(built.stdout + built.stderr)
        if built.returncode != 0:
            print("[gates] package desktop: FAIL -- hdiutil failed", file=sys.stderr)
            return 1
        print(f"[gates] package desktop: OK ({dmg.name}, embedded {product_pkg.name})")
        return 0
    if platform == "windows":
        candle = shutil.which("candle")
        light = shutil.which("light")
        if candle is None or light is None:
            raise SetupError("WiX toolset (candle/light) is required to build the Windows MSI package")
        env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
        smoke = subprocess.run(
            [str(bundle / f"{app_name}.exe"), "--smoke"],
            env=env,
            capture_output=True,
            text=True,
            check=False,
            timeout=60,
        )
        if smoke.returncode != 0:
            print("[gates] package desktop: FAIL -- bundled app smoke failed", file=sys.stderr)
            print(smoke.stdout + smoke.stderr, file=sys.stderr)
            return 1
        _materialize_desktop_licenses(bundle / "licenses")
        license_rtf = build_dir / "license.rtf"
        license_rtf.write_text(_plain_text_to_rtf(_desktop_license_text()), encoding="utf-8")
        wxs = build_dir / "installer.wxs"
        wxs.write_text(
            _windows_wxs_document(
                bundle,
                app_name,
                str(config["project"]["version"]),
                license_rtf=license_rtf,
            ),
            encoding="utf-8",
        )
        wixobj = build_dir / "installer.wixobj"
        msi = ROOT / "dist" / f"{app_name}-{config['project']['version']}.msi"
        msi.parent.mkdir(exist_ok=True)
        compiled = _run(
            [
                candle,
                "-ext",
                "WixUIExtension",
                "-arch",
                "x64",
                "-out",
                str(wixobj),
                str(wxs),
            ],
            capture=True,
        )
        if compiled.returncode != 0:
            _print_result(compiled.stdout + compiled.stderr)
            print("[gates] package desktop: FAIL -- candle failed", file=sys.stderr)
            return 1
        linked = _run(
            [
                light,
                "-ext",
                "WixUIExtension",
                "-cultures:en-us",
                "-out",
                str(msi),
                str(wixobj),
            ],
            capture=True,
        )
        if linked.returncode != 0:
            _print_result(linked.stdout + linked.stderr)
            print("[gates] package desktop: FAIL -- light failed", file=sys.stderr)
            return 1
        print(f"[gates] package desktop: OK ({msi.name})")
        return 0
    raise SetupError(f"unsupported desktop platform: {platform}")


def cmd_package(args: argparse.Namespace) -> int:
    config = _load_config_for_gate("package")
    if config is None:
        return 1
    component = args.component
    if component == "cli":
        print("[gates] package: 'cli' is deprecated; use 'headless'", file=sys.stderr)
        component = "headless"
    if component == "headless":
        existing_wheel = getattr(args, "wheel", None)
        if existing_wheel:
            wheel = Path(existing_wheel)
            if not wheel.is_file():
                print(f"[gates] package: FAIL -- wheel not found: {wheel}", file=sys.stderr)
                return 1
        else:
            outdir = Path(tempfile.mkdtemp(prefix="pyseed-dist-"))
            wheels = _wheel_for_root(outdir)
            if not wheels:
                print("[gates] package: FAIL -- no wheel produced", file=sys.stderr)
                return 1
            wheel = wheels[0]
        problems = _inspect_wheel(wheel, config)
        if problems:
            for problem in problems:
                print(f"[gates] package: {problem}", file=sys.stderr)
            return 1
        # Clean venv smoke: install with --no-deps and verify package import, lazy API,
        # metadata-derived version and the PEP 561 marker.
        venv_dir = Path(tempfile.mkdtemp(prefix="pyseed-smoke-"))
        run = _run([sys.executable, "-m", "venv", str(venv_dir)], capture=True)
        if run.returncode != 0:
            _print_result(run.stdout + run.stderr)
            raise SetupError("could not create a smoke-test virtual environment")
        python = venv_dir / "bin" / "python"
        if not python.is_file():
            python = venv_dir / "Scripts" / "python.exe"
        install = _run(
            [str(python), "-m", "pip", "install", "--quiet", "--no-deps", "--no-index", str(wheel)],
            capture=True,
        )
        if install.returncode != 0:
            _print_result(install.stdout + install.stderr)
            print("[gates] package: FAIL -- clean venv install failed", file=sys.stderr)
            return 1
        import_name = config["import_name"]
        expected_version = config["project"]["version"]
        smoke_code = (
            "import importlib, pathlib\n"
            f"module = importlib.import_module({import_name!r})\n"
            f"assert module.__version__ == {expected_version!r}, module.__version__\n"
            "assert pathlib.Path(module.__file__).with_name('py.typed').is_file()\n"
            "for name in getattr(module, '__all__', []):\n"
            "    getattr(module, name)\n"
            "try:\n"
            "    getattr(module, '__definitely_missing__')\n"
            "except AttributeError:\n"
            "    pass\n"
            "else:\n"
            "    raise AssertionError('unknown public attribute must raise AttributeError')\n"
        )
        smoke = _run([str(python), "-c", smoke_code], capture=True)
        _print_result(smoke.stdout + smoke.stderr)
        if smoke.returncode != 0:
            print("[gates] package: FAIL -- headless import smoke failed in clean venv", file=sys.stderr)
            return 1
        terminal_main = ROOT / "src" / import_name / "__main__.py"
        if terminal_main.is_file():
            terminal = _run([str(python), "-m", import_name, "--version"], capture=True)
            _print_result(terminal.stdout + terminal.stderr)
            if terminal.returncode != 0 or expected_version not in terminal.stdout:
                print("[gates] package: FAIL -- terminal smoke failed in clean venv", file=sys.stderr)
                return 1
        print(f"[gates] package headless: OK ({wheel.name})")
        return 0
    if component == "desktop":
        if not config["gui"]["desktop"]:
            print(
                "[gates] package: FAIL -- tool.pyseed.gui.desktop is false; desktop leg is disabled",
                file=sys.stderr,
            )
            return 1
        return _package_desktop(config, str(args.platform))
    if component == "web":
        if not config["gui"]["web"]:
            print(
                "[gates] package: FAIL -- tool.pyseed.gui.web is false; web leg is disabled",
                file=sys.stderr,
            )
            return 1
        return _package_web(config, str(args.engine))
    return 2


def _gate_summary(results: list[tuple[str, int]]) -> int:
    failed = [name for name, status in results if status != 0]
    if failed:
        print(f"[gates] FAILED gates: {', '.join(failed)}", file=sys.stderr)
        return 1
    print(f"[gates] OK: {', '.join(name for name, _ in results)}")
    return 0


def _run_selftests() -> int:
    cases: list[tuple[str, Callable[[], int]]] = [
        ("metadata", _selftest_metadata),
        ("config", _selftest_config),
        ("layout", _selftest_layout),
        ("neutral", _selftest_neutral),
        ("ci-policy", _selftest_ci_policy),
        ("imports", _selftest_imports),
        ("gui-contract", _selftest_gui_contract),
        ("docs-contract", _selftest_docs_contract),
        ("skills-contract", _selftest_skills_contract),
        ("release-policy", _selftest_release_policy),
        ("scaffold", scaffold_gate.selftest),
    ]
    failures = 0
    for name, fn in cases:
        print(f"--- selftest {name}")
        try:
            status = fn()
        except Exception as exc:
            print(f"[selftest:{name}] FAIL: {exc!r}", file=sys.stderr)
            status = 1
        if status != 0:
            failures += 1
    print(f"[gates] selftest: {'OK' if failures == 0 else 'FAIL'} ({len(cases) - failures}/{len(cases)} gate suites)")
    return 1 if failures else 0


def _selftest_metadata() -> int:
    bad = {
        "project": {
            "name": "demo",
            "version": "1.0.0",
            "dynamic": ["version"],
            "license": "Apache-2.0",
            "license-files": ["LICENSE", "NOTICE"],
        },
        "tool": {"pyseed": {"schema": 1, "scaffold": "1.0.0", "coverage": {"all": 90}}},
    }
    try:
        meta.validate_config(bad, ROOT)
        return 1
    except meta.ConfigError:
        pass
    good_pyproject = meta.load_pyproject(ROOT)
    meta.validate_config(good_pyproject, ROOT)
    print("[selftest:metadata] OK (invalid config fails, repository config passes)")
    return 0


def _selftest_config() -> int:
    bad = {
        "project": {
            "name": "demo",
            "version": "1.0.0",
            "license": "Apache-2.0",
            "license-files": ["LICENSE", "NOTICE"],
        },
        "tool": {"pyseed": {"schema": 2, "scaffold": "1.0.0", "coverage": {"all": 90}}},
    }
    try:
        meta.validate_config(bad, ROOT)
        print("[selftest:config] FAIL invalid schema was accepted", file=sys.stderr)
        return 1
    except meta.ConfigError:
        pass
    print("[selftest:config] OK (schema mismatch and missing fields fail loudly)")
    return 0


def _selftest_skills_contract() -> int:
    root = Path(tempfile.mkdtemp(prefix="skills-selftest-"))
    try:
        (root / ".github/skills").mkdir(parents=True)
        (root / "pyproject.toml").write_text(
            '[project]\nname = "demo"\nversion = "1.0.0"\nlicense = "Apache-2.0"\n'
            'license-files = ["LICENSE", "NOTICE"]\n[tool.pyseed]\nschema = 1\n',
            encoding="utf-8",
        )
        (root / "LICENSE").write_text("x", encoding="utf-8")
        (root / "NOTICE").write_text("x", encoding="utf-8")
        (root / ".github/skills/manifest.json").write_text("{}\n", encoding="utf-8")
        problems = _skills_contract_problems(root)
        if not problems:
            print("[selftest:skills-contract] FAIL broken manifest was accepted", file=sys.stderr)
            return 1
        print("[selftest:skills-contract] OK (broken skill manifest fails loudly)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def _selftest_release_policy() -> int:
    root = Path(tempfile.mkdtemp(prefix="release-policy-selftest-"))
    try:
        (root / ".github/misc").mkdir(parents=True)
        (root / ".github/workflows").mkdir(parents=True)
        (root / "src/demo").mkdir(parents=True)
        (root / "pyproject.toml").write_text(
            '[project]\nname = "demo"\nversion = "1.2.3"\nlicense = "Apache-2.0"\n'
            'license-files = ["LICENSE", "NOTICE"]\n[tool.pyseed]\nschema = 1\n'
            'scaffold = "1.0.0"\n[tool.pyseed.coverage]\nall = 90\n',
            encoding="utf-8",
        )
        (root / "LICENSE").write_text("x", encoding="utf-8")
        (root / "NOTICE").write_text("x", encoding="utf-8")
        (root / "src/demo/__init__.py").write_text(
            'from importlib.metadata import version\n__version__ = version("demo")\n', encoding="utf-8"
        )
        (root / ".github/misc/.releaserc.json").write_text(
            json.dumps(
                {
                    "plugins": [
                        ["@semantic-release/commit-analyzer", {"parserOpts": {"headerPattern": "^a$"}}],
                        "@semantic-release/changelog",
                        "@semantic-release/exec",
                        "@semantic-release/git",
                        "@semantic-release/github",
                    ]
                }
            ),
            encoding="utf-8",
        )
        (root / ".github/misc/commitlint.config.js").write_text(
            "module.exports = { parserPreset: { parserOpts: { headerPattern: /^b$/, } } };\n",
            encoding="utf-8",
        )
        (root / ".github/workflows/semver-release.yml").write_text(
            "semantic-release release_check.py pypi-publish release.github release.pypi "
            "needs.release.outputs.pypi == 'true'\n",
            encoding="utf-8",
        )
        problems = _release_policy_problems(root)
        if not any("headerPattern mismatch" in item for item in problems):
            print(f"[selftest:release-policy] FAIL mismatch not caught: {problems}", file=sys.stderr)
            return 1
        (root / ".github/workflows/semver-release.yml").write_text(
            "semantic-release release_check.py pypi-publish release.github release.pypi\n", encoding="utf-8"
        )
        unguarded = _release_policy_problems(root)
        if not any("publish-pypi must be gated" in item for item in unguarded):
            print(f"[selftest:release-policy] FAIL unguarded publish was accepted: {unguarded}", file=sys.stderr)
            return 1
        print("[selftest:release-policy] OK (headerPattern mismatch and unguarded publish fail loudly)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def _selftest_layout() -> int:
    root = Path(tempfile.mkdtemp(prefix="layout-selftest-"))
    try:
        (root / "src/demo_pkg").mkdir(parents=True)
        (root / "src/demo_pkg/__init__.py").write_text("", encoding="utf-8")
        (root / "src/demo_pkg/py.typed").write_text("", encoding="utf-8")
        config = {"import_name": "demo_pkg", "is_template": True}
        base = {
            "pyproject.toml",
            "README.md",
            "LICENSE",
            "NOTICE",
            "src/demo_pkg/__init__.py",
            "src/demo_pkg/py.typed",
        }
        problems = _layout_problems(root, config, files=base)
        if problems:
            print(f"[selftest:layout] FAIL clean fixture: {problems}", file=sys.stderr)
            return 1
        problems = _layout_problems(root, config, files=base | {"stray.txt"})
        if not any("unregistered root file 'stray.txt'" in item for item in problems):
            print(f"[selftest:layout] FAIL root file not detected: {problems}", file=sys.stderr)
            return 1
        (root / "src/demo_pkg/public.py").write_text("from ._private import x\n", encoding="utf-8")
        (root / "src/demo_pkg/_private").mkdir()
        (root / "src/demo_pkg/_private/__init__.py").write_text("x = 1\n", encoding="utf-8")
        problems = _layout_problems(
            root,
            config,
            files=base | {"src/demo_pkg/public.py", "src/demo_pkg/_private/__init__.py"},
        )
        if not any("imports private module" in item for item in problems):
            print(f"[selftest:layout] FAIL private import not detected: {problems}", file=sys.stderr)
            return 1
        prefix_root = root / "prefix"
        (prefix_root / "src/pyseed_demo").mkdir(parents=True)
        (prefix_root / "src/pyseed_demo/__init__.py").write_text("# pyseed_demo\n", encoding="utf-8")
        (prefix_root / "src/pyseed_demo/py.typed").write_text("", encoding="utf-8")
        (prefix_root / "pyproject.toml").write_text(
            'name = "pyseed-demo"\ntemplate_repository = "owner/pyseed"\n'
            "[project.scripts]\n"
            'pyseed-demo-desktop = "pyseed_demo.gui.desktop:main"\n'
            'pyseed-demo-web = "pyseed_demo.gui.web:main"\n',
            encoding="utf-8",
        )
        (prefix_root / "README.md").write_text("# pyseed-demo\n\npip install pyseed-demo\n", encoding="utf-8")
        prefix_files = {
            "pyproject.toml",
            "README.md",
            "src/pyseed_demo/__init__.py",
            "src/pyseed_demo/py.typed",
        }
        prefix_config = {
            "import_name": "pyseed_demo",
            "is_template": False,
            "project": {"name": "pyseed-demo"},
        }
        problems = _layout_problems(prefix_root, prefix_config, files=prefix_files)
        if problems:
            print(f"[selftest:layout] FAIL prefix-sharing identity: {problems}", file=sys.stderr)
            return 1
        (prefix_root / "README.md").write_text("# pyseed-demo\n\nlegacy pyseed note\n", encoding="utf-8")
        problems = _layout_problems(prefix_root, prefix_config, files=prefix_files)
        if not any("still references template identity" in item for item in problems):
            print(f"[selftest:layout] FAIL prefix-sharing leak not detected: {problems}", file=sys.stderr)
            return 1

        nested_root = root / "nested"
        (nested_root / "src/demo_pkg/sub").mkdir(parents=True)
        (nested_root / "src/demo_pkg/__init__.py").write_text("", encoding="utf-8")
        (nested_root / "src/demo_pkg/py.typed").write_text("", encoding="utf-8")
        (nested_root / "src/demo_pkg/sub/mod.py").write_text("", encoding="utf-8")
        nested_files = {
            "pyproject.toml",
            "README.md",
            "LICENSE",
            "NOTICE",
            "src/demo_pkg/__init__.py",
            "src/demo_pkg/py.typed",
            "src/demo_pkg/sub/mod.py",
        }
        nested_config = {
            "import_name": "demo_pkg",
            "is_template": True,
            "foreign": {
                "extensions": [
                    {
                        "module": "demo_pkg._native._native_c",
                        "language": "c",
                        "sources": ["src/demo_pkg/_native/c/api.c"],
                        "headers": [],
                        "stub": "src/demo_pkg/_native/_native_c.pyi",
                    }
                ]
            },
        }
        problems = _layout_problems(nested_root, nested_config, files=nested_files)
        if not any("src/demo_pkg/sub/ is missing __init__.py" in item for item in problems):
            print(f"[selftest:layout] FAIL nested package missing __init__.py not caught: {problems}", file=sys.stderr)
            return 1
        (nested_root / "src/demo_pkg/sub/__init__.py").write_text("", encoding="utf-8")
        (nested_root / "src/demo_pkg/_native/c").mkdir(parents=True)
        (nested_root / "src/demo_pkg/_native/__init__.py").write_text("", encoding="utf-8")
        (nested_root / "src/demo_pkg/_native/c/api.c").write_text("int x;\n", encoding="utf-8")
        (nested_root / "src/demo_pkg/_native/_native_c.pyi").write_text("def add() -> int: ...\n", encoding="utf-8")
        nested_files |= {
            "src/demo_pkg/sub/__init__.py",
            "src/demo_pkg/_native/__init__.py",
            "src/demo_pkg/_native/c/api.c",
            "src/demo_pkg/_native/_native_c.pyi",
        }
        problems = _layout_problems(nested_root, nested_config, files=nested_files)
        if problems:
            print(f"[selftest:layout] FAIL nested/native clean fixture: {problems}", file=sys.stderr)
            return 1
        (nested_root / "src/demo_pkg/_native/c/extra.py").write_text("", encoding="utf-8")
        problems = _layout_problems(
            nested_root,
            nested_config,
            files=nested_files | {"src/demo_pkg/_native/c/extra.py"},
        )
        if not any("src/demo_pkg/_native/c/ is missing __init__.py" in item for item in problems):
            print(f"[selftest:layout] FAIL native Python file bypassed __init__ gate: {problems}", file=sys.stderr)
            return 1
        print("[selftest:layout] OK (root/deviation/private-import/prefix-sharing/nested/native fixtures behave)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def _selftest_neutral() -> int:
    root = Path(tempfile.mkdtemp(prefix="neutral-selftest-"))
    try:
        (root / "tool.py").write_text("name = 'pyseed'\n", encoding="utf-8")
        problems = _neutral_problems(root, files={"tool.py"}, exceptions=[])
        if not problems:
            print("[selftest:neutral] FAIL identity leak not detected", file=sys.stderr)
            return 1
        (root / "ok.txt").write_text("token = 'tool.pyseed'\n", encoding="utf-8")
        problems = _neutral_problems(root, files={"ok.txt"}, exceptions=[])
        if problems:
            print(f"[selftest:neutral] FAIL tool.pyseed false positive: {problems}", file=sys.stderr)
            return 1
        (root / "tool.py").write_text("name = 'pyseed'\n", encoding="utf-8")
        exceptions = [{"path": "tool.py", "pattern": "name = 'pyseed'", "why": "fixture"}]
        if _neutral_problems(root, files={"tool.py"}, exceptions=exceptions):
            print("[selftest:neutral] FAIL reasoned exception did not apply", file=sys.stderr)
            return 1
        print("[selftest:neutral] OK (leak, namespace, reasoned exception fixtures behave)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def _selftest_ci_policy() -> int:
    root = Path(tempfile.mkdtemp(prefix="ci-policy-selftest-"))
    try:
        wf = root / ".github/workflows"
        wf.mkdir(parents=True)
        misc = root / ".github/misc"
        misc.mkdir(parents=True)
        expected_outputs = set(meta.WORKFLOW_TRIGGERS) | {"bootstrap"}
        mapping = {
            "tokens": {f":{line}:": line for line in meta.WORKFLOW_TRIGGERS},
            "tooling_tokens": [":wrench:"],
            "automation_scopes": {"chore": ["release"]},
        }
        (misc / "gitmoji.json").write_text(json.dumps(mapping), encoding="utf-8")
        workflow_call_outputs = "\n".join(f"      {key}:\n        value: x" for key in sorted(expected_outputs))
        job_outputs = "\n".join(f"      {key}: x" for key in sorted(expected_outputs))
        condition = " &&\n".join(
            [f"      needs.decisions.outputs.{line} == 'true'" for line in sorted(expected_outputs)]
        )
        (wf / "metadata-controller.yml").write_text(
            "on:\n  workflow_call:\n    outputs:\n"
            + workflow_call_outputs
            + "\njobs:\n  decide:\n    runs-on: ubuntu-latest\n    outputs:\n"
            + job_outputs
            + "\n    steps:\n      - run: echo decide\n",
            encoding="utf-8",
        )
        (wf / "template-bootstrap.yml").write_text(
            "on:\n  workflow_call:\njobs:\n  bootstrap:\n    runs-on: ubuntu-latest\n"
            "    steps:\n      - run: echo bootstrap\n",
            encoding="utf-8",
        )
        (wf / "worker.yml").write_text(
            "on:\n  workflow_call:\njobs:\n  worker:\n    runs-on: ubuntu-latest\n"
            "    steps:\n      - run: echo worker\n",
            encoding="utf-8",
        )
        (wf / "ci-orchestrator.yml").write_text(
            "on:\n  push:\n  pull_request:\n  workflow_dispatch:\n"
            "jobs:\n  decisions:\n    uses: ./.github/workflows/metadata-controller.yml\n"
            "  bootstrap:\n    needs: decisions\n"
            "    if: needs.decisions.outputs.bootstrap == 'true'\n"
            "    uses: ./.github/workflows/template-bootstrap.yml\n"
            "  worker:\n    needs: decisions\n    if: >-\n" + condition + "\n"
            "    uses: ./.github/workflows/worker.yml\n"
            "  dashboard:\n    needs: [decisions, bootstrap, worker]\n    runs-on: ubuntu-latest\n"
            "    steps:\n      - env:\n"
            "          RESULTS: decisions=${{ needs.decisions.result }}, "
            "bootstrap=${{ needs.bootstrap.result }}, worker=${{ needs.worker.result }}\n"
            "        run: echo dashboard\n",
            encoding="utf-8",
        )
        clean_problems = _ci_policy_problems(root)
        if clean_problems:
            print(f"[selftest:ci-policy] FAIL clean wiring fixture flagged: {clean_problems}", file=sys.stderr)
            return 1
        (wf / "orphan.yml").write_text(
            "on:\n  workflow_call:\njobs:\n  orphan:\n    runs-on: ubuntu-latest\n"
            "    steps:\n      - run: echo orphan\n",
            encoding="utf-8",
        )
        orphan_problems = "\n".join(_ci_policy_problems(root))
        if "not called by ci-orchestrator.yml" not in orphan_problems:
            print(f"[selftest:ci-policy] FAIL orphan workflow not caught: {orphan_problems}", file=sys.stderr)
            return 1
        (wf / "orphan.yml").unlink()
        (wf / "unsafe.yml").write_text(
            "on:\n  workflow_call:\nenv:\n  ALL: ${{ toJSON(secrets) }}\njobs:\n  a:\n"
            "    steps:\n      - uses: actions/checkout@main\n",
            encoding="utf-8",
        )
        unsafe_problems = "\n".join(_ci_policy_problems(root))
        if "toJSON(secrets)" not in unsafe_problems or "moving branch" not in unsafe_problems:
            print(f"[selftest:ci-policy] FAIL unsafe workflow not caught: {unsafe_problems}", file=sys.stderr)
            return 1
        (wf / "unsafe.yml").unlink()
        empty = Path(tempfile.mkdtemp(prefix="ci-policy-empty-"))
        try:
            if _ci_policy_problems(empty) == []:
                print(
                    "[selftest:ci-policy] FAIL empty workflow tree passed vacuously",
                    file=sys.stderr,
                )
                return 1
        finally:
            shutil.rmtree(empty, ignore_errors=True)
        print("[selftest:ci-policy] OK (clean/unsafe/orphan/empty fixtures behave)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def _selftest_imports() -> int:
    root = Path(tempfile.mkdtemp(prefix="imports-selftest-"))
    try:
        (root / "src/demo/_private").mkdir(parents=True)
        (root / ".github/misc/contracts").mkdir(parents=True)
        (root / "LICENSE").write_text("x", encoding="utf-8")
        (root / "NOTICE").write_text("x", encoding="utf-8")
        (root / "pyproject.toml").write_text(
            '[project]\nname = "demo"\nversion = "1.0.0"\nlicense = "Apache-2.0"\n'
            'license-files = ["LICENSE", "NOTICE"]\n'
            '[tool.pyseed]\nschema = 1\nscaffold = "1.0.0"\n'
            "[tool.pyseed.coverage]\nall = 90\n"
            "[tool.pyseed.gui]\ndesktop = false\nweb = false\n"
            '[tool.pyseed.imports]\nbudget_ms = 100.0\nforbidden = ["PySide6"]\n',
            encoding="utf-8",
        )
        umbrella = (
            '"""Demo."""\n\nfrom __future__ import annotations\n\n'
            "from importlib import import_module\nfrom typing import TYPE_CHECKING, Any\n\n"
            "if TYPE_CHECKING:\n    from ._private.core import greet as greet\n\n"
            '__all__ = ["greet"]\n\n'
            '_LAZY: dict[str, tuple[str, str]] = {"greet": ("._private.core", "greet")}\n\n'
            "def __getattr__(name: str) -> Any:\n"
            "    try:\n"
            "        module_name, attr = _LAZY[name]\n"
            "    except KeyError:\n"
            "        raise AttributeError(name) from None\n"
            "    value = getattr(import_module(module_name, __name__), attr)\n"
            "    globals()[name] = value\n"
            "    return value\n\n"
            "def __dir__() -> list[str]:\n"
            "    return sorted({*globals(), *__all__})\n"
        )
        init = root / "src/demo/__init__.py"
        init.write_text(umbrella, encoding="utf-8")
        (root / "src/demo/_private/__init__.py").write_text("", encoding="utf-8")
        (root / "src/demo/_private/core.py").write_text(
            'def greet(name: str = "world") -> str:\n    return f"Hello, {name}!"\n',
            encoding="utf-8",
        )
        (root / ".github/misc/contracts/public_api.json").write_text(
            json.dumps(
                {
                    "module": "demo",
                    "symbols": {
                        "greet": {
                            "kind": "function",
                            "signature": "(name: str = 'world') -> str",
                            "provider": "demo._private.core:greet",
                            "lazy": True,
                            "why": "fixture",
                        }
                    },
                }
            ),
            encoding="utf-8",
        )
        problems = _imports_problems(root)
        if problems:
            print(f"[selftest:imports] FAIL clean fixture: {problems}", file=sys.stderr)
            return 1
        init.write_text('"""Demo."""\nfrom ._private.core import greet\n', encoding="utf-8")
        problems = _imports_problems(root)
        if not any("eagerly" in item for item in problems):
            print(f"[selftest:imports] FAIL eager import not detected: {problems}", file=sys.stderr)
            return 1
        init.write_text(umbrella, encoding="utf-8")
        pyproject = root / "pyproject.toml"
        pyproject.write_text(
            pyproject.read_text(encoding="utf-8").replace("budget_ms = 100.0", "budget_ms = 0.0"),
            encoding="utf-8",
        )
        problems = _imports_problems(root)
        if not any("budget" in item for item in problems):
            print(f"[selftest:imports] FAIL budget violation not detected: {problems}", file=sys.stderr)
            return 1
        print("[selftest:imports] OK (clean/eager/budget fixtures behave)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def _selftest_gui_contract() -> int:
    root = Path(tempfile.mkdtemp(prefix="gui-contract-selftest-"))
    try:
        (root / "src/demo/gui/desktop").mkdir(parents=True)
        (root / "src/demo/gui/__init__.py").write_text("", encoding="utf-8")
        (root / "src/demo/gui/desktop/__init__.py").write_text("", encoding="utf-8")
        app = root / "src/demo/gui/desktop/app.py"
        app.write_text("from demo._private import core\n", encoding="utf-8")
        config = {"import_name": "demo", "gui": {"desktop": True, "web": False}}
        problems = _gui_contract_problems(root, config)
        if not any("must not import project package" in item for item in problems):
            print(f"[selftest:gui-contract] FAIL GUI coupling not detected: {problems}", file=sys.stderr)
            return 1
        app.write_text("from PySide6 import QtWidgets\n", encoding="utf-8")
        if _gui_contract_problems(root, config):
            print("[selftest:gui-contract] FAIL standalone GUI flagged", file=sys.stderr)
            return 1
        (root / "src/demo/core.py").write_text("from demo.gui.desktop import app\n", encoding="utf-8")
        problems = _gui_contract_problems(root, config)
        if not any("must not import GUI module" in item for item in problems):
            print(f"[selftest:gui-contract] FAIL core->GUI coupling not detected: {problems}", file=sys.stderr)
            return 1
        (root / "src/demo/core.py").unlink()
        (root / "src/demo/gui/desktop/__init__.py").unlink()
        problems = _gui_contract_problems(root, config)
        if not any("__init__.py is missing" in item for item in problems):
            print(f"[selftest:gui-contract] FAIL missing GUI init not detected: {problems}", file=sys.stderr)
            return 1
        print("[selftest:gui-contract] OK (GUI coupling/core coupling/missing init fixtures behave)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def _selftest_docs_contract() -> int:
    root = Path(tempfile.mkdtemp(prefix="docs-contract-selftest-"))
    try:
        if not any("docs/build.py" in p for p in _docs_contract_problems(root)):
            print("[selftest:docs-contract] FAIL missing docs/build.py not detected", file=sys.stderr)
            return 1
        (root / "docs/sphinx/source/_static").mkdir(parents=True)
        (root / "docs/images").mkdir(parents=True)
        (root / "docs/images/ALL_title_card.png").write_bytes(b"png")
        (root / "docs/images/favicon.jpg").write_bytes(b"jpg")
        (root / "docs/build.py").write_text(
            "_validate_doc_sources = True\n"
            "_copy_images = True\n"
            "docs/sphinx/build/html\n"
            'IMAGES_SOURCE / "logo.svg"\n'
            'IMAGES_SOURCE / "favicon.jpg"\n'
            "OUT_logo.svg ALL_logo.jpg\n",
            encoding="utf-8",
        )
        (root / "docs/sphinx/source/conf.py").write_text(
            "html_show_sourcelink = False\n"
            "html_copy_source = False\n"
            "html_logo = '../images/OUT_logo.svg'\n"
            "html_favicon = '../images/ALL_logo.jpg'\n"
            "html_static_path = ['_static']\n"
            "html_css_files = ['custom.css']\n",
            encoding="utf-8",
        )
        (root / "docs/sphinx/source/index.rst").write_text("Index\n=====\n", encoding="utf-8")
        (root / "docs/sphinx/source/_static/custom.css").write_text("body {}\n", encoding="utf-8")
        problems = _docs_contract_problems(root)
        if not any("docs/images/logo.svg is missing" in p for p in problems):
            print(f"[selftest:docs-contract] FAIL missing logo not detected: {problems}", file=sys.stderr)
            return 1
        print("[selftest:docs-contract] OK (missing build and missing logo fixtures fail)")
        return 0
    finally:
        shutil.rmtree(root, ignore_errors=True)


def cmd_all(args: argparse.Namespace) -> int:
    results: list[tuple[str, int]] = []
    names = [
        ("metadata", cmd_metadata),
        ("config", cmd_config),
        ("layout", cmd_layout),
        ("neutral", cmd_neutral),
        ("ci-policy", cmd_ci_policy),
        ("imports", cmd_imports),
        ("gui-contract", cmd_gui_contract),
        ("docs-contract", cmd_docs_contract),
        ("skills-contract", cmd_skills_contract),
        ("release-policy", cmd_release_policy),
        ("api", cmd_api),
        ("stubs", cmd_stubs),
        ("lint", cmd_lint),
        ("format", cmd_format),
        ("types", cmd_types),
        ("test", cmd_test),
        ("scaffold", cmd_scaffold),
    ]
    for name, fn in names:
        print(f"--- {name}")
        results.append(
            (
                name,
                fn(argparse.Namespace(files=[], fix=False, emit_checklist=False, extra=[], selftest=False)),
            )
        )
    return _gate_summary(results)


def cmd_selfcheck(args: argparse.Namespace) -> int:
    if getattr(args, "selftest", False):
        return _run_selftests()
    results: list[tuple[str, int]] = []
    names = [
        ("metadata", cmd_metadata),
        ("config", cmd_config),
        ("layout", cmd_layout),
        ("neutral", cmd_neutral),
        ("ci-policy", cmd_ci_policy),
        ("imports", cmd_imports),
        ("gui-contract", cmd_gui_contract),
        ("docs-contract", cmd_docs_contract),
        ("skills-contract", cmd_skills_contract),
        ("release-policy", cmd_release_policy),
        ("api", cmd_api),
        ("scaffold", cmd_scaffold),
    ]
    for name, fn in names:
        print(f"--- {name}")
        results.append((name, fn(argparse.Namespace(emit_checklist=False, selftest=False))))
    return _gate_summary(results)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Native pyseed quality gates (one implementation, many callers).")
    sub = parser.add_subparsers(dest="gate", required=True)

    def add(name: str, fn: Callable[[argparse.Namespace], int], help_text: str):
        leaf = sub.add_parser(name, help=help_text)
        leaf.set_defaults(func=fn)
        return leaf

    p = add("lint", cmd_lint, "ruff check over src/, tests/, .github/misc/")
    p.add_argument("files", nargs="*")
    p.add_argument("--fix", action="store_true")
    p.add_argument("--selftest", action="store_true")

    p = add("format", cmd_format, "ruff format --check (or --fix)")
    p.add_argument("files", nargs="*")
    p.add_argument("--fix", action="store_true")
    p.add_argument("--selftest", action="store_true")

    p = add("types", cmd_types, "mypy --strict over src/")
    p.add_argument("--selftest", action="store_true")

    p = add("test", cmd_test, "pytest + branch coverage floor")
    p.add_argument("extra", nargs="*")
    p.add_argument("--prepare", action="store_true", help="run pytest and write reports without checking the floor")
    p.add_argument("--verify-only", action="store_true", help="only check the floor from existing reports")
    p.add_argument("--selftest", action="store_true")

    p = add("build", cmd_build, "build wheel and validate metadata/contents")
    p.add_argument("--outdir")
    p.add_argument("--selftest", action="store_true")

    add("metadata", cmd_metadata, "validate project metadata and identity consistency").add_argument(
        "--selftest", action="store_true"
    )
    p = add("config", cmd_config, "validate [tool.pyseed] schema")
    p.add_argument("--print", dest="print_config", action="store_true")
    p.add_argument("--selftest", action="store_true")
    add("layout", cmd_layout, "root layout + src template constraints").add_argument("--selftest", action="store_true")
    add("neutral", cmd_neutral, "template identity leak check").add_argument("--selftest", action="store_true")
    add("ci-policy", cmd_ci_policy, "workflow policy gate (Y1-Y5)").add_argument("--selftest", action="store_true")
    add("imports", cmd_imports, "lazy umbrella import contract + budget gate").add_argument(
        "--selftest", action="store_true"
    )
    add("gui-contract", cmd_gui_contract, "GUI/core independence gate").add_argument("--selftest", action="store_true")
    add("docs-contract", cmd_docs_contract, "docs/Gallery contract gate").add_argument(
        "--selftest", action="store_true"
    )
    add("skills-contract", cmd_skills_contract, "canonical skills + view drift gate").add_argument(
        "--selftest", action="store_true"
    )
    add("release-policy", cmd_release_policy, "semantic-release/commitlint/version policy gate").add_argument(
        "--selftest", action="store_true"
    )
    p = add("api", cmd_api, "public API contract gate")
    p.add_argument("--emit-checklist", action="store_true")
    p.add_argument("--selftest", action="store_true")
    add("stubs", cmd_stubs, "mypy.stubtest over configured native extensions").add_argument(
        "--selftest", action="store_true"
    )
    p = add("scaffold", cmd_scaffold, "scaffold pin/fork/patch gate")
    p.add_argument("--selftest", action="store_true")
    p = add("package", cmd_package, "package headless/desktop/web legs (cli is a deprecated alias)")
    p.add_argument("component", choices=("headless", "cli", "desktop", "web"))
    p.add_argument("--platform", default="linux", choices=("linux", "windows", "macos"))
    p.add_argument("--engine", default="docker", choices=("docker", "podman"))
    p.add_argument("--wheel", help="validate an existing wheel instead of building one")
    p.add_argument("--selftest", action="store_true")
    add("all", cmd_all, "run every non-mutating gate").add_argument("--selftest", action="store_true")
    add("selfcheck", cmd_selfcheck, "aggregate template self-consistency invariants").add_argument(
        "--selftest", action="store_true"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if getattr(args, "selftest", False) and args.gate not in {"selfcheck", "scaffold"}:
            return _run_selftests()
        return args.func(args)
    except SetupError as exc:
        print(f"[gates] error: {exc}", file=sys.stderr)
        return 2
    except meta.ConfigError as exc:
        print(f"[gates] error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
