# Harness adapters

Canonical Agent Skills live at `.github/skills/` (manifest + `_shared/` facts + one
`SKILL.md` per skill). Harnesses never edit copies; `skillkit` materialises views:

```bash
python .github/skills/_shared/skillkit/cli.py validate --strict
python .github/skills/_shared/skillkit/cli.py sync --view-mode copy    # default .agents/skills
python .github/skills/_shared/skillkit/cli.py sync --check             # detect drift
python .github/skills/_shared/skillkit/cli.py catalog --format markdown
```

Views:

| Harness | View | Notes |
|---|---|---|
| DSH, Cursor, Gemini CLI, Copilot VS | `.agents/skills` | Default generated copy; committed in template instances by bootstrap |
| Claude Code | `.claude/skills` | Optional; create with `sync --harness claude` |
| Codex | `.codex/skills` | Optional; create with `sync --harness codex` |

Copy views are byte-identical mirrors excluding caches (`.skillkit`, `__pycache__`,
`.pyc`). Link mode creates a symlink to the canonical root and is only for local use;
committed views use copy mode so fresh clones work on Windows without symlink support.
No root `AGENTS.md` or `CLAUDE.md` is generated.
