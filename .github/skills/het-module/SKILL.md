---
name: het-module
description: "Add or change Python modules and the public API under template-level src constraints. Use for package layout, _private boundaries, __init__ exports and contract checklists. 模块与公开 API：遵循 src 单包约束、_private 私有边界、__init__ 导出和公开契约清单。"
argument-hint: "What module or API should be added or changed? / 要新增或修改什么模块/API？"
user-invocable: true
license: Apache-2.0
---

# N2 · het-module — Modules（模块）

1. `src/` has exactly one package `src/<import_name>/` (from pyproject via `meta.py`).
   Put new internal code in `src/<import_name>/_private/` or a `_`-prefixed module; never
   import `_private` from public modules at runtime. Every directory below the package
   containing `.py`/`.pyi` needs `__init__.py`; `_native/{c,cython,swig}` build-source
   buckets are exempt.
2. The template demonstrates both supported layouts: a **subpackage**
   `src/<import_name>/hello/` (`__init__.py` + `greeting.py`) and a **single module**
   `src/<import_name>/hello_module.py`. Never add a same-named `hello.py` beside `hello/`
   (the package would shadow the module).
3. `__init__.py` is a thin lazy umbrella (`__all__` + `_LAZY` + `__getattr__` + `__dir__`);
   add the provider as `module:attr` with `lazy: true` and a concrete `why` in
   `.github/misc/contracts/public_api.json`, then run
   `python .github/misc/gates.py api --emit-checklist`. Verify with `gates.py imports`.
4. Update `tests/unit` or `tests/contracts`; test dependencies never enter runtime
   imports. GUI code stays independent of core (`gates.py gui-contract`).
5. Native/Cython additions live under `_native/`, need a `.pyi` stub at
   `src/<module path>.pyi`; pure `.py` + `.pyx` uses `foreign.extensions[].language="cython"`.
   Run `gates.py config`/`stubs` coverage.
6. Run `layout`, `metadata`, `api`, `imports`, `gui-contract`, `types`, `lint`, `test` and
   `selfcheck` before finishing.
