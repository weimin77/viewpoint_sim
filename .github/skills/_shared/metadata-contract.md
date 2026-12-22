# Metadata and configuration contract

`pyproject.toml` is the single source of truth and the only consumer-facing configuration
entry. PEP 621 tables (`[project]`, `[build-system]`, tool sections) plus `[tool.pyseed]`
(`schema = 1`) hold every switch. `.github/misc/meta.py` is the sole reader/validator;
build tooling, gates, CI and skills read values through it instead of duplicating them.
`python .github/misc/meta.py dump` prints normalized JSON; individual positional
fields such as `version`, `name`, `import-name`, `scaffold` and `is-template`
return single values. Invalid or missing values exit 2.

Important invariants:

- `[project].version` is static and updated only by semantic-release. `__version__` is
  derived with `importlib.metadata`; there is no second version literal.
- `[tool.pyseed].is_template` is `true` only in the upstream template repository.
- `[tool.pyseed].import_name` (or normalized `[project].name`) determines `src/<pkg>/`.
- Capability switches: `coverage.all`, `imports.budget_ms`/`forbidden`, `cython.scope`,
  `foreign.extensions`, `interop.backend`/`targets`, `gui.desktop`/`web`,
  `release.platforms`, `release.github`/`release.pypi` (GitHub Release mandatory/default;
  PyPI opt-in/default off), and `workflow_triggers.*` (including `gui_package`). Full
  field semantics and dependency rules live in `.github/misc/CONTRACTS.md`; the editor
  schema is `.github/misc/pyproject.schema.json`.
- `imports` is the lazy umbrella guard: `budget_ms` bounds the median `import <package>`
  time and `forbidden` lists third-party modules that must not load eagerly.
- `release.platforms` drives both the headless wheel matrix and the `:art:` desktop
  matrix; the web GUI container is always Linux. Template GUI skeletons are independent
  of core and checked by `gates.py gui-contract`.
- `tool.pyseed.coverage.all` is judged from raw hit/found counts and is a ratchet: raise
  it with tests, lower it only with a recorded reason.
- Do not add a second configuration file (no `metadata.json`, no extra YAML switches).
  Internal maintenance data under `.github/project/` is not consumer configuration.

When adding or changing a switch: update `meta.py` validation, `CONTRACTS.md`,
`pyproject.schema.json`, tests in `.github/misc/tests/`, and the relevant skill facts.
