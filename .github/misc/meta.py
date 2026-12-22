#!/usr/bin/env python3
"""Read and validate pyproject.toml, the single source of configuration for pyseed.

This module is the sole reader of ``[tool.pyseed]`` and ``[project]`` for build
tooling, gates and CI scripts.  All errors are fail-loud: an invalid or missing
field raises :class:`ConfigError` and the command exits with status 2.
"""

from __future__ import annotations

import argparse
import json
import keyword
import re
import sys
from pathlib import Path
from typing import Any

try:  # Python 3.11+
    import tomllib
except ModuleNotFoundError:  # pragma: no cover - exercised on Python 3.10
    import tomli as tomllib  # type: ignore[no-redef]

ROOT = Path(__file__).resolve().parents[2]

LANGUAGES = ("c", "cpp", "cython", "fortran")
INTEROP_LANGUAGES = ("csharp", "java", "lua", "ruby", "go")
PLATFORMS = ("linux", "windows", "macos")
WORKFLOW_TRIGGERS = ("build", "tests", "docs", "security_scan", "release", "gui_package")
IMPORTS_DEFAULT_BUDGET_MS = 100.0
IMPORTS_DEFAULT_FORBIDDEN = ("PySide6", "pyqtgraph", "streamlit")
FORBIDDEN_GUI_PACKAGES = ("PyQt5", "PyQt6", "wxPython", "Kivy")


class ConfigError(ValueError):
    """One or more configuration invariants failed."""


def _err(messages: list[str], message: str) -> None:
    messages.append(message)


def normalize_dist_name(name: str) -> str:
    """PEP 503 normalisation for distribution names."""
    return re.sub(r"[-_. ]+", "-", name.strip().lower())


def normalize_import_name(name: str) -> str:
    """Derive a valid lowercase Python package identifier from a distribution name."""
    candidate = re.sub(r"[^0-9A-Za-z_]+", "_", name.strip()).lower()
    candidate = re.sub(r"_+", "_", candidate).strip("_")
    if not candidate:
        candidate = "pkg"
    if candidate[0].isdigit() or keyword.iskeyword(candidate):
        candidate = f"pkg_{candidate}"
    if not candidate.isidentifier():
        raise ConfigError(f"cannot derive a valid Python import name from {name!r}")
    return candidate


def load_pyproject(root: Path = ROOT) -> dict[str, Any]:
    path = Path(root) / "pyproject.toml"
    try:
        with path.open("rb") as handle:
            data = tomllib.load(handle)
    except FileNotFoundError as exc:
        raise ConfigError(f"{path}: file not found") from exc
    except (OSError, tomllib.TOMLDecodeError) as exc:
        raise ConfigError(f"{path}: cannot parse TOML: {exc}") from exc
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: top-level document must be a table")
    return data


def _require_table(data: dict[str, Any], key: str, messages: list[str]) -> dict[str, Any]:
    value = data.get(key)
    if value is None:
        return {}
    if not isinstance(value, dict):
        _err(messages, f"tool.pyseed.{key}: expected a table")
        return {}
    return value


def _string_list(value: Any, label: str, messages: list[str], *, allow_empty: bool = True) -> list[str]:
    if value is None:
        return []
    if not isinstance(value, list) or any(not isinstance(item, str) or not item.strip() for item in value):
        _err(messages, f"{label}: expected a list of non-empty strings")
        return []
    if not value and not allow_empty:
        _err(messages, f"{label}: must not be empty")
    return [item.strip() for item in value]


def _validate_src_path(
    raw: str,
    label: str,
    root: Path,
    messages: list[str],
    *,
    suffixes: tuple[str, ...] | None = None,
    must_exist: bool = True,
    allow_glob: bool = False,
) -> str:
    if not raw or raw.startswith(("/", "\\")) or Path(raw).is_absolute():
        _err(messages, f"{label}: '{raw}' must be a relative path under src/")
        return raw
    parts = Path(raw).parts
    if any(part in ("..", "") for part in parts):
        _err(messages, f"{label}: '{raw}' must not escape src/ via '..'")
        return raw
    if len(parts) < 2 or parts[0] != "src":
        _err(messages, f"{label}: '{raw}' must live under src/")
        return raw
    if any(part == "__pycache__" for part in parts):
        _err(messages, f"{label}: '{raw}' must not reference __pycache__")
        return raw
    has_glob = any(ch in raw for ch in "*?[")
    if has_glob and not allow_glob:
        _err(messages, f"{label}: '{raw}' may not contain wildcards here")
        return raw
    if suffixes and not has_glob and not raw.endswith(suffixes):
        _err(messages, f"{label}: '{raw}' must end with one of {', '.join(suffixes)}")
    if must_exist and not has_glob:
        path = root / raw
        if not path.is_file():
            _err(messages, f"{label}: '{raw}' does not exist")
    return raw


def _dep_names(pyproject: dict[str, Any], group: str) -> list[str]:
    project = pyproject.get("project") or {}
    if group == "dependencies":
        raw = project.get("dependencies") or []
    else:
        extras = project.get("optional-dependencies") or {}
        raw = extras.get(group) or []
    names: list[str] = []
    for item in raw if isinstance(raw, list) else []:
        match = re.match(r"\s*([A-Za-z0-9_.-]+)", str(item))
        if match:
            names.append(match.group(1).lower().replace("_", "-"))
    return names


def validate_config(pyproject: dict[str, Any], root: Path = ROOT) -> dict[str, Any]:
    """Validate pyproject.toml + [tool.pyseed] and return a normalised config."""
    messages: list[str] = []
    project = pyproject.get("project")
    if not isinstance(project, dict):
        raise ConfigError("pyproject.toml: [project] table is missing")

    name = project.get("name")
    if not isinstance(name, str) or not name.strip():
        _err(messages, "project.name: required non-empty string")
        name = ""
    version = project.get("version")
    if not isinstance(version, str) or not version.strip():
        _err(messages, "project.version: required static version string (semantic-release owns it)")
        version = ""
    dynamic = project.get("dynamic") or []
    if isinstance(dynamic, list) and "version" in dynamic:
        _err(
            messages,
            "project.dynamic: version must not be dynamic; semantic-release updates project.version",
        )

    tool = pyproject.get("tool") if isinstance(pyproject.get("tool"), dict) else {}
    seed = tool.get("pyseed") if isinstance(tool, dict) else None
    if not isinstance(seed, dict):
        raise ConfigError("pyproject.toml: [tool.pyseed] table is missing")

    schema = seed.get("schema")
    if schema != 1:
        _err(messages, f"tool.pyseed.schema: expected 1, got {schema!r}")

    is_template = seed.get("is_template", False)
    if not isinstance(is_template, bool):
        _err(messages, "tool.pyseed.is_template: expected boolean")
        is_template = False

    import_name_raw = seed.get("import_name")
    if import_name_raw is None or import_name_raw == "":
        try:
            import_name = normalize_import_name(name)
        except ConfigError as exc:
            _err(messages, str(exc))
            import_name = "pkg"
    elif (
        not isinstance(import_name_raw, str) or not import_name_raw.isidentifier() or keyword.iskeyword(import_name_raw)
    ):
        _err(
            messages,
            f"tool.pyseed.import_name: {import_name_raw!r} is not a valid Python identifier",
        )
        import_name = "pkg"
    else:
        import_name = import_name_raw

    scaffold = seed.get("scaffold")
    if not isinstance(scaffold, str) or not scaffold.strip():
        _err(messages, "tool.pyseed.scaffold: required template version pin (e.g. '0.1.0')")
        scaffold = ""

    template_repository = seed.get("template_repository", "")
    if template_repository is not None and not isinstance(template_repository, str):
        _err(messages, "tool.pyseed.template_repository: expected string")
        template_repository = ""

    # coverage
    coverage_tbl = _require_table(seed, "coverage", messages)
    floor = coverage_tbl.get("all")
    if floor is None:
        _err(messages, "tool.pyseed.coverage.all: coverage floor is required")
        floor = None
    elif not isinstance(floor, (int, float)) or isinstance(floor, bool) or not (0 <= float(floor) <= 100):
        _err(messages, "tool.pyseed.coverage.all: expected number in [0, 100]")
    core_scopes = _string_list(coverage_tbl.get("core_scopes"), "tool.pyseed.coverage.core_scopes", messages)
    if core_scopes:
        for scope in core_scopes:
            _validate_src_path(scope, "tool.pyseed.coverage.core_scopes", root, messages, must_exist=False)

    # cython scope
    cython_tbl = _require_table(seed, "cython", messages)
    cython_scope = _string_list(cython_tbl.get("scope"), "tool.pyseed.cython.scope", messages)
    cython_allow_sdist = cython_tbl.get("allow_sdist", False)
    if not isinstance(cython_allow_sdist, bool):
        _err(messages, "tool.pyseed.cython.allow_sdist: expected boolean")
        cython_allow_sdist = False
    for item in cython_scope:
        _validate_src_path(
            item,
            "tool.pyseed.cython.scope",
            root,
            messages,
            suffixes=(".py",),
            allow_glob=True,
            must_exist=True,
        )
        if any(ch in item for ch in "*?["):
            matched = sorted(root.glob(item))
            if not matched:
                _err(messages, f"tool.pyseed.cython.scope: pattern '{item}' matches no files")
            for candidate in matched:
                if candidate.suffix != ".py":
                    _err(messages, f"tool.pyseed.cython.scope: pattern '{item}' matches non-.py file {candidate.name}")
        elif item.endswith("__init__.py"):
            _err(messages, f"tool.pyseed.cython.scope: '{item}' may not be a package __init__.py")
    if len(set(cython_scope)) != len(cython_scope):
        _err(messages, "tool.pyseed.cython.scope: duplicate entries are not allowed")
    if cython_scope:
        build_requires = (pyproject.get("build-system") or {}).get("requires") or []
        if not any(str(req).lower().startswith("cython") for req in build_requires):
            _err(
                messages,
                "tool.pyseed.cython.scope is non-empty but build-system.requires lacks cython",
            )

    # foreign extensions
    foreign_tbl = _require_table(seed, "foreign", messages)
    raw_exts = foreign_tbl.get("extensions", [])
    if raw_exts is None:
        raw_exts = []
    extensions: list[dict[str, Any]] = []
    if not isinstance(raw_exts, list):
        _err(messages, "tool.pyseed.foreign.extensions: expected a list")
        raw_exts = []
    seen_modules: set[str] = set()
    for index, entry in enumerate(raw_exts):
        label = f"tool.pyseed.foreign.extensions[{index}]"
        if not isinstance(entry, dict):
            _err(messages, f"{label}: expected a table")
            continue
        module = entry.get("module")
        language = entry.get("language")
        if not isinstance(module, str) or not module.strip():
            _err(messages, f"{label}.module: required dotted module name")
            module = ""
        elif (
            f".{import_name}." not in f".{module}."
            and module != import_name
            and not module.startswith(f"{import_name}.")
        ):
            _err(messages, f"{label}.module: '{module}' must be inside package '{import_name}'")
        if module in seen_modules:
            _err(messages, f"{label}.module: duplicate module '{module}'")
        seen_modules.add(module)
        if language not in LANGUAGES:
            _err(
                messages,
                f"{label}.language: expected one of {', '.join(LANGUAGES)}, got {language!r}",
            )
        sources_raw = entry.get("sources")
        if not isinstance(sources_raw, list) or not sources_raw:
            _err(messages, f"{label}.sources: required non-empty list")
            sources_raw = []
        sources = []
        for src in sources_raw:
            if not isinstance(src, str):
                _err(messages, f"{label}.sources: entries must be strings")
                continue
            _validate_src_path(src, f"{label}.sources", root, messages)
            sources.append(src)
        headers_raw = entry.get("headers", [])
        headers = []
        if not isinstance(headers_raw, list):
            _err(messages, f"{label}.headers: expected a list")
            headers_raw = []
        for header in headers_raw:
            if not isinstance(header, str):
                _err(messages, f"{label}.headers: entries must be strings")
                continue
            _validate_src_path(header, f"{label}.headers", root, messages)
            headers.append(header)
        stub = entry.get("stub")
        if not isinstance(stub, str) or not stub.strip():
            _err(messages, f"{label}.stub: required .pyi stub path for the extension module")
            stub = ""
        else:
            _validate_src_path(stub, f"{label}.stub", root, messages, suffixes=(".pyi",))
            if module.startswith(f"{import_name}."):
                expected_stub = f"src/{module.replace('.', '/')}.pyi"
                if stub and stub != expected_stub:
                    _err(
                        messages,
                        f"{label}.stub: must be '{expected_stub}' to match module '{module}'",
                    )
        extensions.append(
            {
                "module": module,
                "language": language,
                "sources": sources,
                "headers": headers,
                "stub": stub,
            }
        )

    # interop
    interop_tbl = _require_table(seed, "interop", messages)
    raw_targets = interop_tbl.get("targets", [])
    if raw_targets is None:
        raw_targets = []
    targets: list[dict[str, Any]] = []
    if not isinstance(raw_targets, list):
        _err(messages, "tool.pyseed.interop.targets: expected a list")
        raw_targets = []
    if raw_targets:
        backend = interop_tbl.get("backend", "swig")
        if backend != "swig":
            _err(messages, f"tool.pyseed.interop.backend: expected 'swig', got {backend!r}")
        if not any(ext["language"] in ("c", "cpp", "fortran") for ext in extensions):
            _err(
                messages,
                "tool.pyseed.interop: enabled targets require a native C ABI source in tool.pyseed.foreign.extensions",
            )
    for index, entry in enumerate(raw_targets):
        label = f"tool.pyseed.interop.targets[{index}]"
        if not isinstance(entry, dict):
            _err(messages, f"{label}: expected a table")
            continue
        language = entry.get("language")
        if language not in INTEROP_LANGUAGES:
            allowed = ", ".join(INTEROP_LANGUAGES)
            _err(
                messages,
                f"{label}.language: expected one of {allowed} "
                f"(assembly/unlisted targets are rejected), got {language!r}",
            )
        interface = entry.get("interface")
        if not isinstance(interface, str) or not interface.strip():
            _err(messages, f"{label}.interface: required .i interface path")
            interface = ""
        else:
            _validate_src_path(interface, f"{label}.interface", root, messages, suffixes=(".i",))
        if not isinstance(entry.get("module"), str) or not entry["module"].strip():
            _err(messages, f"{label}.module: required")
        targets.append(dict(entry))

    # gui
    gui_tbl = _require_table(seed, "gui", messages)
    desktop = gui_tbl.get("desktop", False)
    web = gui_tbl.get("web", False)
    if not isinstance(desktop, bool):
        _err(messages, "tool.pyseed.gui.desktop: expected boolean")
        desktop = False
    if not isinstance(web, bool):
        _err(messages, "tool.pyseed.gui.web: expected boolean")
        web = False
    extras = project.get("optional-dependencies") or {}
    if not isinstance(extras, dict):
        extras = {}
    desktop_deps = _dep_names(pyproject, "desktop")
    web_deps = _dep_names(pyproject, "web")
    all_deps = _dep_names(pyproject, "dependencies")
    for group in extras.values():
        if isinstance(group, list):
            for dependency in group:
                match = re.match(r"\s*([A-Za-z0-9_.-]+)", str(dependency))
                if match:
                    all_deps.append(match.group(1).lower().replace("_", "-"))
    forbidden = {pkg.lower().replace("_", "-") for pkg in FORBIDDEN_GUI_PACKAGES}
    for dependency in all_deps:
        if dependency in forbidden:
            _err(
                messages,
                f"project dependencies: forbidden GUI framework '{dependency}' "
                "(only PySide6+pyqtgraph or Streamlit are allowed)",
            )
    if not desktop and desktop_deps:
        _err(messages, "project.optional-dependencies.desktop: declared while tool.pyseed.gui.desktop=false")
    if not web and web_deps:
        _err(messages, "project.optional-dependencies.web: declared while tool.pyseed.gui.web=false")
    scripts_early = project.get("scripts") or {}
    for script_name, target in scripts_early.items() if isinstance(scripts_early, dict) else []:
        target_text = str(target)
        if not desktop and ".gui.desktop" in target_text:
            _err(messages, f"project.scripts.{script_name}: desktop entry point declared while gui.desktop=false")
        if not web and ".gui.web" in target_text:
            _err(messages, f"project.scripts.{script_name}: web entry point declared while gui.web=false")
    if desktop:
        # The standard-library interface needs only the renderer and image codec.
        stdlib_ui = (project.get("scripts") or {}).get("viewpoint-desktop") == (
            "viewpoint.gui.desktop.app:launch"
        ) and {"mujoco", "pillow"} <= set(desktop_deps)
        if not stdlib_ui and ("pyside6-essentials" not in desktop_deps or "pyqtgraph" not in desktop_deps):
            _err(
                messages,
                "tool.pyseed.gui.desktop=true requires optional-dependencies.desktop with "
                "PySide6-Essentials and pyqtgraph (the full PySide6 meta-package adds heavyweight Addons)",
            )
        scripts = project.get("scripts") or {}
        if not (isinstance(scripts, dict) and any("desktop" in str(key) or "gui" in str(key) for key in scripts)):
            _err(
                messages,
                "tool.pyseed.gui.desktop=true requires a desktop entry point in project.scripts",
            )
        if not (root / f"src/{import_name}/gui/desktop").is_dir():
            _err(messages, f"tool.pyseed.gui.desktop=true requires src/{import_name}/gui/desktop/")
    if web:
        # The standard-library interface needs only the renderer and image codec.
        stdlib_ui = (project.get("scripts") or {}).get("viewpoint-web") == ("viewpoint.gui.web.app:serve") and {
            "mujoco",
            "pillow",
        } <= set(web_deps)
        if not stdlib_ui and ("streamlit" not in web_deps):
            _err(
                messages,
                "tool.pyseed.gui.web=true requires optional-dependencies.web with streamlit",
            )
        scripts = project.get("scripts") or {}
        if not (isinstance(scripts, dict) and any("web" in str(key) or "gui" in str(key) for key in scripts)):
            _err(messages, "tool.pyseed.gui.web=true requires a web entry point in project.scripts")
        if not (root / f"src/{import_name}/gui/web").is_dir():
            _err(messages, f"tool.pyseed.gui.web=true requires src/{import_name}/gui/web/")

    # release
    release_tbl = _require_table(seed, "release", messages)
    platforms = release_tbl.get("platforms", list(PLATFORMS))
    if not isinstance(platforms, list) or not platforms or any(p not in PLATFORMS for p in platforms):
        _err(
            messages,
            f"tool.pyseed.release.platforms: expected non-empty subset of {', '.join(PLATFORMS)}",
        )
        platforms = list(PLATFORMS)
    github_release = release_tbl.get("github", True)
    if not isinstance(github_release, bool):
        _err(messages, "tool.pyseed.release.github: expected boolean")
        github_release = True
    elif not github_release:
        _err(
            messages,
            "tool.pyseed.release.github: GitHub Release is the mandatory publishing leg and cannot be disabled",
        )
    pypi_release = release_tbl.get("pypi", False)
    if not isinstance(pypi_release, bool):
        _err(messages, "tool.pyseed.release.pypi: expected boolean")
        pypi_release = False
    for key in release_tbl:
        if key not in {"platforms", "github", "pypi"}:
            _err(messages, f"tool.pyseed.release.{key}: unknown key")

    # import/umbrella budget
    imports_tbl = seed.get("imports", {})
    if not isinstance(imports_tbl, dict):
        _err(messages, "tool.pyseed.imports: expected a table")
        imports_tbl = {}
    budget_raw = imports_tbl.get("budget_ms", IMPORTS_DEFAULT_BUDGET_MS)
    if not isinstance(budget_raw, (int, float)) or isinstance(budget_raw, bool) or float(budget_raw) < 0:
        _err(messages, "tool.pyseed.imports.budget_ms: expected a non-negative number")
        budget_ms = IMPORTS_DEFAULT_BUDGET_MS
    else:
        budget_ms = float(budget_raw)
    forbidden_raw = imports_tbl.get("forbidden", list(IMPORTS_DEFAULT_FORBIDDEN))
    forbidden: list[str] = []
    if not isinstance(forbidden_raw, list):
        _err(messages, "tool.pyseed.imports.forbidden: expected a list of module names")
    else:
        for item in forbidden_raw:
            if not isinstance(item, str) or not item.strip():
                _err(messages, "tool.pyseed.imports.forbidden: entries must be non-empty strings")
                continue
            forbidden.append(item.strip())
    for key in imports_tbl:
        if key not in {"budget_ms", "forbidden"}:
            _err(messages, f"tool.pyseed.imports.{key}: unknown key")

    # workflow triggers
    triggers_tbl = _require_table(seed, "workflow_triggers", messages)
    triggers: dict[str, bool] = {}
    for key in WORKFLOW_TRIGGERS:
        value = triggers_tbl.get(key, True)
        if not isinstance(value, bool):
            _err(messages, f"tool.pyseed.workflow_triggers.{key}: expected boolean")
            value = False
        triggers[key] = value
    for key in triggers_tbl:
        if key not in WORKFLOW_TRIGGERS:
            _err(messages, f"tool.pyseed.workflow_triggers.{key}: unknown trigger switch")

    # project license/files
    license_value = project.get("license")
    if not isinstance(license_value, str) or not license_value.strip():
        _err(messages, "project.license: expected an SPDX license expression")
    license_files = project.get("license-files") or []
    if not isinstance(license_files, list):
        _err(messages, "project.license-files: expected a list")
        license_files = []
    for required in ("LICENSE", "NOTICE"):
        if required not in license_files:
            _err(messages, f"project.license-files: must include '{required}'")
        if not (root / required).is_file():
            _err(messages, f"{required}: file is missing")

    if messages:
        raise ConfigError("\n".join(f"- {msg}" for msg in messages))

    return {
        "root": str(root),
        "project": {
            "name": name,
            "normalized_name": normalize_dist_name(name),
            "version": version,
            "license": license_value,
            "requires_python": project.get("requires-python", ""),
            "scripts": dict(project.get("scripts") or {}),
            "entry_points": dict(project.get("entry-points") or {}),
        },
        "schema": schema,
        "is_template": is_template,
        "import_name": import_name,
        "scaffold": scaffold,
        "template_repository": template_repository,
        "coverage": {"all": float(floor), "core_scopes": core_scopes},
        "imports": {"budget_ms": budget_ms, "forbidden": forbidden},
        "cython": {"scope": cython_scope, "allow_sdist": cython_allow_sdist},
        "foreign": {"extensions": extensions},
        "interop": {
            "backend": interop_tbl.get("backend", "swig") if targets else "swig",
            "targets": targets,
        },
        "gui": {"desktop": desktop, "web": web},
        "release": {"platforms": platforms, "github": github_release, "pypi": pypi_release},
        "workflow_triggers": triggers,
    }


def load_config(root: Path = ROOT) -> dict[str, Any]:
    return validate_config(load_pyproject(root), root)


def get_dotted(config: dict[str, Any], dotted: str) -> Any:
    node: Any = config
    for part in dotted.split("."):
        if not isinstance(node, dict) or part not in node:
            raise KeyError(dotted)
        node = node[part]
    return node


def _print_value(value: Any) -> None:
    if isinstance(value, (dict, list)):
        print(json.dumps(value, ensure_ascii=False, sort_keys=True))
    elif isinstance(value, bool):
        print("true" if value else "false")
    elif value is None:
        print("null")
    else:
        print(value)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Read a single value from pyproject.toml/[tool.pyseed].")
    parser.add_argument(
        "field",
        help="version | name | import-name | scaffold | is-template | template-repository | dump | <dotted.path>",
    )
    args = parser.parse_args(argv)
    try:
        pyproject = load_pyproject(ROOT)
        config = validate_config(pyproject, ROOT)
    except ConfigError as exc:
        print(f"meta.py: {exc}", file=sys.stderr)
        return 2

    project = pyproject.get("project") or {}
    aliases = {
        "version": project.get("version"),
        "name": project.get("name"),
        "normalized-name": config["project"]["normalized_name"],
        "import-name": config["import_name"],
        "import_name": config["import_name"],
        "scaffold": config["scaffold"],
        "is-template": config["is_template"],
        "is_template": config["is_template"],
        "template-repository": config["template_repository"],
        "template_repository": config["template_repository"],
        "dump": config,
    }
    field = args.field
    if field in aliases:
        _print_value(aliases[field])
        return 0
    try:
        value = get_dotted(config, field)
    except KeyError:
        print(f"meta.py: no field {field!r}", file=sys.stderr)
        return 2
    _print_value(value)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
