# Test conventions

pytest + pytest-cov is the only primary test framework, configured under
`[tool.pytest.ini_options]` with `--strict-config` and `--strict-markers`.

Layers under `tests/`:

- `tests/unit/`: fast API, lazy-umbrella and pure logic tests (including
  `test_umbrella.py` subprocess checks).
- `tests/integration/`: optional packaging/config/template-init behaviour; the default
  template has no terminal demo to test.
- `tests/contracts/`: public surface, stubs and interop contracts.
- `tests/gui/`: local headless tests loaded directly from GUI files (never via package
  import); GUI legs are optional and skip when PySide6/pyqtgraph/Streamlit are absent.

Coverage is measured with branches and a raw hit/found floor from
`[tool.pyseed.coverage].all`; `.github/misc/gates.py test` prints
`[coverage] ok/FAIL ... floor ...` and writes JSON/XML reports under `build/reports/`.
Never lower the floor without a recorded reason; add tests to raise it. Upload test and
coverage artifacts before asserting the floor in CI. Do not hide flaky tests with retries.

Gate self-tests use `--selftest` or fixtures under `.github/misc/tests/`; every gate
needs a fixture that can turn red for the rule it claims to enforce. Headless package
tests install the built wheel in a clean temporary venv and smoke-test package import,
lazy `__all__`, metadata-derived `__version__` and `py.typed` without dev dependencies
(`gates.py package headless`; `package cli` is a deprecated alias). If a project adds
its own `__main__.py`, the optional terminal smoke runs `python -m <pkg> --version`.
