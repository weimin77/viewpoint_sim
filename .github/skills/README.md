# Canonical Agent Skills

This directory is the sole canonical source for project Agent Skills:

- `manifest.json`: machine-readable registry (`id`, `name`, `family`, `path`, `intents`,
  `read_only`, `dependencies`) and generated view mapping.
- `_shared/routing.md`: unique routing table consumed by `het-agent`.
- `_shared/` facts: `gitmoji.md`, `metadata-contract.md`, `code-conventions.md`,
  `test-conventions.md`, `harness-adapters.md`.
- `het-agent/SKILL.md`: the single router; all other `het-*` directories implement tasks.

Validate and materialise harness views with the bundled skillkit:

```bash
python .github/skills/_shared/skillkit/cli.py validate --strict
python .github/skills/_shared/skillkit/cli.py sync --view-mode copy
python .github/skills/_shared/skillkit/cli.py sync --check
python .github/skills/_shared/skillkit/cli.py catalog --format markdown
```

Views (`.agents/skills`, optional `.claude/skills`, `.codex/skills`) are generated and
never edited by hand. Template instances commit the `.agents/skills` copy during
bootstrap so fresh clones are immediately usable across harnesses.
