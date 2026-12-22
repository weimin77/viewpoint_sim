---
name: het-commit
description: "Canonical commit authoring and commitlint checks. Use for choosing type, emoji scope, breaking markers and drafting commit messages or PR titles. 规范提交与校验：选择 type、emoji scope、破坏性标记，编写提交信息和 PR 标题。"
argument-hint: "Describe the change to turn into a commit message / 描述改动以生成提交信息"
user-invocable: true
license: Apache-2.0
---

# N5 · het-commit — Commits（提交规范）

Format: `<type>(:emoji:): <description>`.

- Types: `feat`, `fix`, `perf`, `docs`, `test`, `build`, `ci`, `refactor`, `style`,
  `chore`; breaking changes use `!` before `(` or a `BREAKING CHANGE:` footer.
- Emoji scope accepts **exactly one** allowlisted canonical token: `:building_construction:`
  build, `:beer:` tests, `:book:` docs, `:shield:` security, `:package:` release, `:art:`
  gui_package. `:wrench:` is the single-token tooling token for bootstrap automation.
  Multiple tokens, unknown tokens and missing scopes are rejected. Automation scopes
  `chore(release|deps|deps-dev)` and `build(deps|deps-dev)` remain allowed.
- The canonical mapping lives in `.github/misc/gitmoji.json`; see
  `.github/skills/_shared/gitmoji.md` for examples. Commitlint runs on PR titles and every
  PR commit; bot release commits `chore(release): ... [skip ci]` and merge commits are
  ignored by rule. Triggers parse only the header scope; body emojis never trigger lines.
- A release intent must include `(:package:):` and requires
  `workflow_triggers.release = true`; the semantic bump itself still follows the
  conventional type of commits since the last tag.
