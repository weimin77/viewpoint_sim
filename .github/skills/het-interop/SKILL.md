---
name: het-interop
description: "External-language interoperability through SWIG and a C ABI facade. Use for csharp, java, lua, ruby or go targets, interface files and reject lists. 外部语言互操作：通过 SWIG 与 C ABI 门面绑定 csharp、java、lua、ruby、go，并拒绝汇编及未登记目标。"
argument-hint: "Which interop target or interface issue is involved? / 涉及哪个互操作目标或接口？"
user-invocable: true
license: Apache-2.0
---

# N4 · het-interop — Interop（互操作）

- Configure `[tool.pyseed.interop]` with `backend = "swig"` and `targets`; allowed target
  languages are `csharp`, `java`, `lua`, `ruby` and `go`. Assembly/unlisted targets are
  rejected by config validation.
- Interop binds a language-neutral C ABI facade, not CPython objects: enabling targets
  requires native C/C++ (or C ABI via Fortran shim) sources declared in
  `[tool.pyseed.foreign].extensions`, plus an existing `.i` interface under `src/`.
- Template native examples live under `src/<import_name>/_native/{c,cython,swig}/`;
  `_api.i` includes `<import_name>/_native/c/api.h`, and extension modules are
  `<import_name>._native._native_c` / `<import_name>._native._fast`.
- Generated wrappers, shared libraries and language bindings are release artifacts and
  never enter the headless wheel. Document consumers in `docs/` with a minimal smoke
  example (for example a C# console consumer).
- Validate with `python .github/misc/gates.py config` and `metadata`; unknown language,
  missing interface or pure-Python project with interop enabled must fail loudly.
