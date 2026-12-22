---
name: het-init
description: "Template initialization and structured rename. Use for GitHub template bootstrap, local init.py runs, invalid repo names and workflow_dispatch overrides. 模板初始化与结构化改名：处理模板首次推送、本地 init.py、非法仓库名和工作流手动覆盖。"
argument-hint: "What initialization or rename scenario should be handled? / 要处理哪种初始化或改名场景？"
user-invocable: true
license: Apache-2.0
---

# N6 · het-init — Template init（模板初始化）

- `ci-orchestrator.yml` is the only event entry. Its `decisions` job (`triggers.py`)
  computes the `bootstrap` decision (template initial push or explicit dispatch
  override), and the reusable `template-bootstrap.yml` is called as a job of the same
  orchestrator run. Normal jobs skip while bootstrap runs; bootstrap reads
  `repository.name` from `$GITHUB_EVENT_PATH`, invokes `.github/misc/init.py`, materialises
  `.agents/skills` with `skillkit sync --view-mode copy` and commits
  `chore(:wrench:): initialize project identity`. No standalone push/dispatch workflow
  exists for bootstrap.
- `.github/misc/init.py` renames `src/<pkg>`, rewrites `pyproject.toml` (name, URLs,
  capability paths, `is_template=false`), README, docs, tests and public API contract
  providers, but never edits template-surface files or `LICENSE`/`NOTICE`. It is
  idempotent and no-ops on the upstream template repository.
- Invalid names (numeric start, keyword, reserved template identity) are never silently
  mangled: the script prints a notice and the exact manual command. Use the orchestrator
  `workflow_dispatch` inputs `package_name`/`import_name` or locally:
  `python .github/misc/init.py --name demo-pkg --import-name demo_pkg`.
- After initialisation validate with `gates.py metadata`, `layout`, `neutral`, `imports`,
  `gui-contract`, `scaffold`, `selfcheck`, then build/test the renamed wheel.
