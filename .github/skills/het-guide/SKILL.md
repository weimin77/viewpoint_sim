---
name: het-guide
description: "Onboarding and navigation guide for the template. Use when someone asks where to start, what the project can do, how emoji CI works or which skill to use. 新手导航与入口：项目能做什么、从哪开始、CI 如何触发、目录约定和该用哪个技能。"
argument-hint: "Tell me what you want to learn / 告诉我你想了解什么"
user-invocable: true
license: Apache-2.0
---

# S0 · het-guide — Onboarding（入门导航）

Start with the three anchors:

1. **Single config entry** — `pyproject.toml` (`[project]` + `[tool.pyseed]`), read only by
   `.github/misc/meta.py`; inspect it with `python .github/misc/meta.py dump`.
2. **One gate entry** — `.github/misc/gates.py`; run `metadata`, `config`, `layout`,
   `neutral`, `imports`, `gui-contract`, `ci-policy`, `docs-contract`, `api`, `lint`,
   `format`, `types`, `test`, `all` or `selfcheck`.
3. **Emoji intent** — `:building_construction:` build, `:beer:` tests, `:book:` docs,
   `:shield:` security, `:package:` release, `:art:` GUI packaging (`:wrench:` tooling
   bootstrap). Exactly one canonical emoji token belongs in the header scope; mappings live
   in `.github/misc/gitmoji.json` and standing permissions in
   `[tool.pyseed.workflow_triggers]`.

Layout examples: `src/<pkg>/hello/` (`__init__.py` + `greeting.py`) demonstrates a
subpackage, `src/<pkg>/hello_module.py` demonstrates a single module, and both are exposed
lazily through the package umbrella. `_private/`, `_native/{c,cython,swig}/` and
independent `gui/{desktop,web}/` buckets are documented in `.github/misc/CONTRACTS.md`.

For routing, read `.github/skills/_shared/routing.md` or invoke `het-agent`. Project layout
and ownership zones are documented in `.github/misc/CONTRACTS.md` and
`.github/CONTRIBUTING.md`.
