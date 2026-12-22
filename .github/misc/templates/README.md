# Packaging templates

This directory holds templates consumed by `.github/misc/gates.py package`:

- `Dockerfile` — generated Streamlit web-GUI container (non-root, health check,
  values derived from `pyproject.toml`). Local verification covers both `docker` and
  `podman`; the additive `:art:` orchestrator job runs `gui-package.yml`, which builds
  the Docker web container on Linux and an optional Podman fifth leg when
  `PYSEED_GUI_PODMAN=true`.
- Desktop installers (DEB/DMG/MSI) are produced from
  `[tool.pyseed.gui].desktop` + `[tool.pyseed.release].platforms`; the same matrix is
  used by `gui-package.yml` on the `:art:` intent. No installer descriptor is duplicated
  in the repository outside this template/pyproject-driven generator.
