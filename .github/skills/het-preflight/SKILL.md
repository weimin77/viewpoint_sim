---
name: het-preflight
description: "Pre-release and preflight checklist across all gates and packaging legs. Use before opening a release PR or pushing a package intent commit. 发版前检查清单：聚合全部门禁、打包烟测、文档、技能视图和发布策略确认。"
argument-hint: "What are we preparing to release? / 这次准备发布什么？"
user-invocable: true
license: Apache-2.0
---

# N8 · het-preflight — Preflight（预检）

Run and report in this order; stop at the first red item:

1. `python .github/misc/gates.py metadata config layout neutral imports gui-contract ci-policy docs-contract api`
2. `python .github/misc/gates.py lint format types stubs`
3. `python .github/misc/gates.py test` (coverage floor from `[tool.pyseed.coverage].all`)
4. `python .github/misc/gates.py build` and `gates.py package headless` (clean-venv smoke;
   `package cli` is only a deprecated alias)
5. `python .github/misc/gates.py scaffold` and `selfcheck`
6. `python .github/skills/_shared/skillkit/cli.py validate --strict` and
   `sync --check` (use `--require` when the view is committed)
7. `python docs/build.py` (Ubuntu docs contract with copied logo/favicon assets) and confirm
   release intent: `workflow_triggers.release = true`, `release.github = true` (mandatory),
   required checks green, commit carries `(:package:):`; `:art:` GUI packaging is additive
   and never required for release. `release.pypi` defaults to `false`; enable it only on an
   explicit user decision after configuring a PyPI Trusted Publisher.

Never hand-edit `CHANGELOG.md` or `[project].version` for a release; semantic-release
does both.
