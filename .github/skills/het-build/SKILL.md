---
name: het-build
description: "Build configuration and wheel validation. Use for python -m build, Cython source scope, foreign C/C++/Cython/Fortran extensions, stubs and platform wheel tags. 构建配置与轮子验证：纯 Python 轮子、Cython 范围编译、外来语扩展与 stub、平台标签。"
argument-hint: "What should be built or validated? / 要构建或验证什么？"
user-invocable: true
license: Apache-2.0
---

# S1 · het-build — Build（构建）

- Read capability switches with `python .github/misc/meta.py dump`; all settings come from
  `[tool.pyseed]` in `pyproject.toml`.
- Default pure-Python config: `python -m build --wheel` must produce a `py3-none-any` wheel
  containing `py.typed`, lazy `__init__.py` and the `hello/` + `hello_module.py` examples,
  without tests, GUI source or bytecode.
- Run `python .github/misc/gates.py build` for wheel inspection, `twine check --strict`
  and metadata validation; use `gates.py package headless` for clean-venv install and
  smoke (`package cli` is a deprecated alias). Check `gates.py imports` after public API
  changes; the headless wheel matrix is derived from `release.platforms`.
- Cython scope: matched `.py` files under `src/` are compiled and removed from the wheel;
  the wheel becomes platform-specific and sdist publication is disabled by default.
  Pure `.py` + `.pyx` (including nested `.pyx` modules) uses
  `foreign.extensions[].language = "cython"`, not `cython.scope`.
- Foreign extensions require declared sources and a stub at
  `src/<module path>.pyi`; template examples live in `src/<pkg>/_native/` and use modules
  `<pkg>._native._native_c` and `<pkg>._native._fast`. Validate with `gates.py config`,
  `gates.py stubs` and the capability matrix.
- Never hardcode package names; use `.github/misc/meta.py` outputs in scripts.
