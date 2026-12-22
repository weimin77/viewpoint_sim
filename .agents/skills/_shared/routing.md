# Routing Table（唯一路由表）

> **Single routing authority.** This file is the only complete routing table in the
> repository. `het-agent` is the only router; `het-guide` provides onboarding and
> points here. Do not duplicate this table in another skill or entry file.
> 本文件是唯一路由表；`het-agent` 是唯一路由 Agent，`het-guide` 只做导航并指向本表。
> Machine-readable registry: `.github/skills/manifest.json`.

## Intent → Skill（意图 → 技能）

| User intent（用户意图） | Skill | What it does（作用） |
|---|---|---|
| Unclear, cross-cutting or multi-step request（不明确/跨领域/多步骤） | `het-agent` (A1) | Read routing, pick the minimal skill chain and state a plan |
| Start here, overview, "what can this do"（入门/总览/从哪开始） | `het-guide` (S0) | Explain single config entry, emoji CI and layout |
| Build, wheel, Cython scope, foreign extensions（构建/轮子/编译） | `het-build` (S1) | Configure and validate build outputs |
| Tests, pytest, coverage floor, stubtest（测试/覆盖率） | `het-test` (S2) | Run layered tests and close coverage gaps |
| Docs, Sphinx, Gallery contract（文档/文档构建） | `het-docs` (S3) | Edit static docs, logo/favicon assets and validate the Gallery build |
| Quality gates, ruff, security scans（质量/安全/lint） | `het-quality` (S4) | Select and run the right gate/security line |
| Release, version, changelog, PyPI（发布/版本/变更日志） | `het-release` (S5) | Prepare semantic-release and verify release policy |
| CI red, workflow failure, orchestrator dashboard（CI 红了/流水线报错） | `het-fix-ci` (S6) | Read trigger decisions, bootstrap/gui rows and diagnose a failed line |
| Dependencies, extras, environment managers（依赖/可选依赖/环境） | `het-deps` (N1) | Govern `pyproject.toml` dependencies, tool-neutral setup |
| New module/API, public contract, `_private` layout（模块/公开 API） | `het-module` (N2) | Add code under `src/`, lazy umbrella, contract/checklist, layout examples |
| Headless/desktop/web packaging, docker/podman（打包/容器） | `het-package` (N3) | Validate headless wheel, local desktop/web legs and `:art:` online GUI packaging |
| SWIG interop, C ABI, external languages（互操作/外部语言） | `het-interop` (N4) | Configure and validate interop targets |
| Commit message, gitmoji, commitlint（提交规范/提交信息） | `het-commit` (N5) | Craft canonical commits and check messages |
| Template init, rename, bootstrap（模板/初始化改名） | `het-init` (N6) | Run/verify structured template initialization |
| Scaffold audit, tolerated forks, patches（审计/分叉台账） | `het-audit` (N7) | Maintain scaffold pin, tolerated entries and patches |
| Pre-release/preflight checklist（发版前检查/预检） | `het-preflight` (N8) | Aggregate gates and release readiness checks |

## Rules

1. Route only to skills listed above; never invent a new `het-*` skill without updating
   `manifest.json`, this table and the skill directory together.
2. Every command is invoked through `.github/misc/gates.py` or a documented tool entry;
   values come from `pyproject.toml` via `.github/misc/meta.py`.
3. Write operations require a short plan before confirmation unless the user explicitly
   asked to execute.
