---
name: het-test
description: "Testing and coverage workflow. Use for pytest layers, branch coverage floors, JUnit and coverage artifacts, stubtest and clean package tests. 测试与覆盖率：pytest 分层、分支覆盖率地板、报告工件、stubtest 与干净环境包测试。"
argument-hint: "Which tests or coverage issue should be handled? / 要处理哪类测试或覆盖率问题？"
user-invocable: true
license: Apache-2.0
---

# S2 · het-test — Tests（测试）

1. Place tests in the right layer: `tests/unit` (API, lazy umbrella, layout examples),
   optional `tests/integration` and `tests/contracts`; GUI tests live in `tests/gui`,
   load app files directly, and skip when optional GUI dependencies are absent.
2. Run `python .github/misc/gates.py test`. It invokes pytest with branch coverage,
   writes `build/reports/coverage.json` and `coverage.xml`, and checks the raw hit/found
   floor from `[tool.pyseed.coverage].all`.
3. Read failures rather than retrying: no retry plugin is installed and flaky tests are
   treated as defects.
4. For native extensions, configure `.pyi` stubs at `src/<module path>.pyi` and run
   `gates.py stubs` (mypy stubtest); capability fixtures cover pure, cython-scope,
   foreign and nested pure-`.pyx` builds.
5. Verify lazy import behavior with a clean subprocess (`gates.py imports`) and the
   clean-venv wheel smoke (`gates.py package headless`); no terminal demo is required.
6. When adding tests for gates or scripts, add fixtures under `.github/misc/tests` and
   keep `--selftest` capabilities green. Never lower the coverage floor without a
   recorded reason.
