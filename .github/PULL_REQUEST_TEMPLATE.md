## Summary

Describe the change and the user-visible effect.

## Checklist

- [ ] `python .github/misc/gates.py lint` and `format` pass
- [ ] `python .github/misc/gates.py types` passes
- [ ] `python .github/misc/gates.py test` passes at or above the coverage floor
- [ ] Public API changes update `.github/misc/contracts/public_api.json` and `CHECKLIST.md`
- [ ] Documentation changes pass `python .github/misc/gates.py docs-contract`
- [ ] PR title and commits follow `<type>(:emoji:): <description>` (see `.github/skills/_shared/gitmoji.md`)
- [ ] No hand edits to `CHANGELOG.md` or `[project].version`
- [ ] For template-surface edits: declared in `.github/project/scaffold.json` with a complete patch
