# Code conventions

- `src/` is the only source root and contains exactly one top-level package
  `src/<import_name>/` with `__init__.py` and `py.typed`. All Python, C/C++/Fortran,
  Cython and SWIG sources live inside that package tree.
- `__init__.py` is a thin lazy umbrella: `__all__` + `_LAZY` mapping +
  `__getattr__` + `__dir__`; providers live in `_private/`, example subpackages and
  single modules. `gates.py imports` checks eager imports, provider consistency,
  forbidden modules and the `import <pkg>` median budget.
- The package root may contain public examples: `hello/` (subpackage with
  `__init__.py` + `greeting.py`) and `hello_module.py` (single module). Every directory
  containing `.py`/`.pyi` needs `__init__.py`; `_native/{c,cython,swig}` build-source
  buckets are exempt. Never create a same-named `hello.py` beside `hello/`.
- Non-public implementation belongs in `src/<import_name>/_private/` or `_`-prefixed
  modules. Public modules may not import `_private` at runtime (the umbrella may use
  `TYPE_CHECKING` + `_LAZY`); no module may import `gui` from core and GUI code may not
  import the project package or core. Tests/dev dependencies never enter runtime imports.
- Public API is exported from `src/<import_name>/__init__.py` and registered in
  `.github/misc/contracts/public_api.json` with `provider`, `lazy` and `why`. Regenerate
  `.github/misc/contracts/CHECKLIST.md` with `python .github/misc/gates.py api --emit-checklist`.
- Native/Cython modules ship a matching `.pyi` stub at `src/<module path>.pyi` and
  `gates.py stubs` runs `mypy.stubtest` when extensions are configured. Pure `.py` + `.pyx`
  uses `foreign.extensions[].language = "cython"`, not `cython.scope`.
- Formatting: ruff format with double quotes and line length from `pyproject.toml`;
  static typing: mypy strict over `src/`. Run `.github/misc/gates.py lint|format|types`.
- Never hardcode project identity in template-surface files; read values via
  `.github/misc/meta.py`. Keep generated artifacts (`build/`, `dist/`, caches, docs HTML,
  `docs/sphinx/images/`) out of version control.
