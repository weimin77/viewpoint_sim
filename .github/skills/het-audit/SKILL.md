---
name: het-audit
description: "Scaffold audit, tolerated fork ledger and patch reporting. Use when template-surface files need a justified fork, patch regeneration or budget review. 分叉台账与仓库审计：模板面文件的受控分叉、补丁上报、预算与退出条件审查。"
argument-hint: "What scaffold drift or fork needs review? / 要审查哪项脚手架漂移或分叉？"
user-invocable: true
license: Apache-2.0
---

# N7 · het-audit — Audit（审计）

- `.github/misc/scaffold_gate.py` enforces G1–G7 against `.github/project/scaffold.json`:
  checked hashes, tolerated entries (`path`/`why`/`exit`/`patch`), tolerance budget,
  `template_text` pins and reverse-patch completeness plus README revision md5.
- Prefer changing project-owned files (`pyproject.toml`, `src/`, `tests/`, `README.md`,
  `docs/`, `.github/project/`) over forking template surface. A justified fork needs a
  generic patch in `.github/project/patches/scaffold-forks.patch`, an entry in
  `patches/README.md` and a stale-tolerance exit condition.
- Run `python .github/misc/gates.py scaffold` and `gates.py scaffold --selftest`;
  maintainers regenerate checked hashes with `scaffold_gate.py --pin` after an upstream
  release. `.github/misc/gitmoji.json` and `.github/workflows/gui-package.yml` are part of
  the template-owned surface; never hand-compute hashes.
- Run `python .github/misc/gates.py selfcheck` for the aggregate self-consistency view
  across metadata, layout, imports, gui-contract, ci wiring, docs, skills, release and
  directory invariants.
