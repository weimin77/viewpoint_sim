# Third-party notices

The template `NOTICE` file is owned by the upstream scaffold and is never edited by
downstream projects (it is pinned by `template_text` in `.github/project/scaffold.json`).
Third-party attributions for optional capabilities and development tooling are collected
here instead.

| Component | Used when | License / attribution |
|---|---|---|
| setuptools, wheel | PEP 517 backend support | MIT / BSD-3-Clause |
| pytest, pytest-cov | tests | MIT / Apache-2.0 |
| ruff | lint and format | MIT |
| mypy | type checking and stubtest | MIT |
| Sphinx, sphinx-rtd-theme | documentation | BSD-2-Clause / BSD-3-Clause |
| sphinx-intl | optional localisation | BSD-2-Clause |
| semantic-release and its official plugins | release automation (Node tooling under `.github/misc/`) | MIT |
| commitlint and conventional-changelog packages | commit linting (Node tooling under `.github/misc/`) | MIT / ISC |
| Cython | optional Cython scope/extension builds | Apache-2.0 |
| SWIG | optional external-language interop | GPL-3.0-or-later with BSD-style output exception (generated bindings keep their own license) |
| PySide6-Essentials, Shiboken6 and Qt libraries | optional desktop GUI only; bundled as dynamically loaded, replaceable shared libraries in the PyInstaller onedir desktop package | LGPL-3.0-only (also offered by upstream under GPL-2.0-only/GPL-3.0-only or commercial terms); see `licenses/LGPL-3.0-only.txt`, `licenses/GPL-3.0-only.txt` and `licenses/DESKTOP_SOURCE_OFFER.md` in the installed desktop bundle |
| pyqtgraph | optional desktop GUI only (requires a Qt binding; the template uses PySide6-Essentials) | MIT |
| NumPy, colorama | transitive dependencies when pyqtgraph is imported by the desktop app | BSD-3-Clause |
| Streamlit | optional web GUI only | Apache-2.0 |
| gitleaks, actionlint, zizmor, pip-audit, clang-tidy, cppcheck | security/quality scanning | MIT / BSD / GPL-3.0 (cppcheck) |

The source project's `LICENSE` (Apache-2.0) and `NOTICE` (including the documentation
CC BY-NC 4.0 clause) govern the template itself. Optional dependencies are not bundled in
the headless wheel unless explicitly enabled through `pyproject.toml`; desktop/web extras
are installed only by GUI packaging jobs.

## Desktop packaging and LGPL-3.0 compliance

Desktop packages freeze `PySide6-Essentials` (which installs the `PySide6` Python
namespace) plus `pyqtgraph`. `pyqtgraph` is only a plotting layer and still needs a Qt
binding; do not confuse it with a replacement for Qt. `PySide6-Essentials` contains the
essential Qt modules without the heavyweight `PySide6-Addons` (WebEngine, Qt3D, Charts,
Multimedia, QML tooling, etc.) and the build uses PyInstaller's dependency analysis rather
than `--collect-all PySide6`. On Linux, the measured onedir tree dropped from about 317 MB
with `--collect-all` to about 152 MB with default hooks in the same environment.

Desktop packagers copy `LICENSE`, `NOTICE`, this notice, the GNU `LGPL-3.0-only.txt` and
`GPL-3.0-only.txt` texts, installed dependency license/SPDX metadata and a
`DESKTOP_SOURCE_OFFER.md` notice into a `licenses/` folder inside the installed app (and
into `/usr/share/doc/<package>/copyright` for the Debian package). Keep those files in
any redistribution. LGPL-3.0 allows dynamic linking/redistribution of unmodified shared
libraries when the license text and notices are supplied, the libraries remain
user-replaceable, and corresponding source or a valid written source offer is available;
do not switch desktop packaging to static linking or a one-file-only bundle without
reviewing those obligations. This operational note is not legal advice; confirm your
specific distribution with counsel.
