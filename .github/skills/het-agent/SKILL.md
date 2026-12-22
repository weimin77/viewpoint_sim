---
name: het-agent
description: "Unique router and entry point for this project. Use when the request is unclear, cross-cutting or spans several tasks; select the minimal skill chain from routing.md. 唯一路由器与入口：任务不明确、跨领域或包含多步骤时先读路由表，选择最少的技能链并给出计划。"
argument-hint: "Describe your goal / 描述你的目标"
user-invocable: true
license: Apache-2.0
---

# A1 · het-agent — Router（唯一路由）

1. Read `.github/skills/_shared/routing.md`; it is the only complete routing table.
2. Match the user's intent to the smallest set of `het-*` skills. Do not copy the table
   into this file or another document.
3. State a short plan (goal, files, gates) before any write operation unless the user
   explicitly asked to execute immediately.
4. Read all project values through `.github/misc/meta.py` and run commands through
   `.github/misc/gates.py`; never hardcode versions, paths or package names.
5. For overlapping work (for example adding a module and updating docs), route first to
   `het-module`, then `het-test`, `het-docs` and `het-preflight` as needed.
