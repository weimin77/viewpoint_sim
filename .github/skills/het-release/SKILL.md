---
name: het-release
description: "Release and versioning workflow with semantic-release. Use for canonical commits, CHANGELOG generation, version tags, mandatory GitHub Releases and optional PyPI trusted publishing. 发布与版本工作流：规范提交、自动生成 CHANGELOG、版本标签、必选 GitHub Release 与可选 PyPI 可信发布。"
argument-hint: "What release step should be prepared or checked? / 要准备或检查哪个发布步骤？"
user-invocable: true
license: Apache-2.0
---

# S5 · het-release — Release（发布）

1. Version truth is static `[project].version` in `pyproject.toml`; `__version__` comes
   from installed metadata. Never edit `CHANGELOG.md` by hand; semantic-release owns it.
2. Release gate requires `[tool.pyseed].workflow_triggers.release = true`, a commit
   carrying `(:package:):`, and all required checks green (build, tests, security,
   project-gates). The semantic-release config lives under `.github/misc/`.
3. Bump rules: `feat` minor, `fix`/`perf` patch, breaking `!` major. Release commits use
   `chore(release): X.Y.Z [skip ci]`.
4. Release publishing has two legs under `[tool.pyseed.release]`: `github = true` is
   mandatory (default on) and lets semantic-release create the tag and GitHub Release;
   `pypi = false` is optional (default off). Only when `pypi = true` is explicitly set
   does the publish job upload the headless wheel (and an sdist only when Cython source
   protection is disabled or explicitly permitted with a warning) via Trusted Publishing
   (OIDC). Desktop and web artifacts are separate `:art:` GUI packaging outputs, not
   release blockers.
5. Validate release metadata with `.github/misc/gates.py release-policy` and
   `gates.py selfcheck`; never push tags manually to bypass semantic-release. The
   version is read lazily from `_private/version.py` via installed metadata and must not
   duplicate `[project].version` in a literal.
