---
name: het-package
description: "Headless/desktop/web packaging. Use for clean wheel smoke tests, desktop deb/msi/dmg bundles, docker/podman Streamlit containers and :art: GUI packaging. 打包交付：无 GUI 轮子烟测、桌面离线安装包、docker 与 podman 容器及 :art: GUI 打包。"
argument-hint: "Which packaging leg should be built or verified? / 要构建或验证哪条打包腿？"
user-invocable: true
license: Apache-2.0
---

# N3 · het-package — Packaging（打包）

- Headless leg is always present: `python .github/misc/gates.py package headless` builds
  the wheel, inspects contents and runs a clean temporary-venv import/lazy-API/version/
  `py.typed` smoke. `package cli` is a deprecated alias. Online CI builds the headless
  wheel on the platforms listed in `[tool.pyseed.release].platforms` (default Ubuntu,
  Windows, macOS, Python 3.10/3.13).
- Desktop leg exists only when `[tool.pyseed.gui].desktop = true`: independent source under
  `src/<import_name>/gui/desktop/`, PySide6-Essentials + pyqtgraph only, optional extras and
  entry point declared in `pyproject.toml`. `gates.py package desktop --platform
  linux|macos|windows` uses PyInstaller dependency analysis (no `--collect-all PySide6`;
  onedir shared Qt libraries), `dpkg-deb`/productbuild+`hdiutil`/WiX. It copies project and
  LGPL/GPL notices into every bundle. Windows MSI uses `WixUI_InstallDir` (license +
  install path); macOS DMG embeds a productbuild PKG wizard (license + destination); Linux
  DEB is non-interactive with fixed `/opt/<app>` and `/usr/share/doc/<pkg>/copyright`.
  The reusable `gui-package.yml` builds each platform from `release.platforms` on the
  additive `:art:` intent; it never runs on PR and never blocks release.
- Web leg exists only when `[tool.pyseed.gui].web = true`: independent Streamlit source
  under `src/<import_name>/gui/web/`, executed as a non-root container with health check.
  Build/smoke locally with `package web --engine docker|podman`; CI runs Docker by default
  and an optional Podman fifth leg when repository variable `PYSEED_GUI_PODMAN=true`.
- GUI code must not import the project package/core and core must not import `gui`;
  `gates.py gui-contract` enforces this. Never duplicate the release matrix in workflow
  files: `gui-package.yml` and `ci-build-test.yml` read `release.platforms` through
  `.github/misc/meta.py`.
