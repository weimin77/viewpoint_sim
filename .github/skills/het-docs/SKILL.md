---
name: het-docs
description: "Documentation workflow with Sphinx and the HeT-AI-Gallery contract. Use for docs sources, strict builds, API pages and source-leak separation. 文档工作流：Sphinx 源码、严格构建、API 页面与 Gallery 契约，并保持文档与实现分离。"
argument-hint: "What documentation should be added or fixed? / 要新增或修复什么文档？"
user-invocable: true
license: Apache-2.0
---

# S3 · het-docs — Docs（文档）

- Write documentation under `docs/sphinx/source/` as `.rst`; never rely on importing the
  implementation package or on runtime docstrings.
- Install the docs extra (`python -m pip install -e ".[docs]"`) and build with
  `python docs/build.py` (Sphinx `-W --keep-going`, output `docs/sphinx/build/html`).
  It stages `docs/images/` into `docs/sphinx/images/`, mapping
  neutral source names `logo.svg`/`favicon.jpg` to Gallery-compatible
  `OUT_logo.svg`/`ALL_logo.jpg` for `html_logo = '../images/OUT_logo.svg'` and
  `html_favicon = '../images/ALL_logo.jpg'`, copies `docs/images/ALL_title_card.png` to
  `_images/ALL_title_card.png`, and validates that the output references/contains the logo
  and favicon. Keep `_validate_doc_sources` in `docs/build.py` for the HeT-AI-Gallery
  tree-sync marker.
- Keep `conf.py` free of autodoc, viewcode and linkcode; `html_show_sourcelink = False`
  and `html_copy_source = False` prevent source pages and `_sources` leakage.
  `html_static_path = ['_static']` loads the copied `custom.css`.
- Required source assets are `docs/images/logo.svg`, `docs/images/favicon.jpg` and
  `docs/images/ALL_title_card.png`; only `ALL_title_card.png` keeps the Gallery-contract
  name, while `OUT_logo.*`/`ALL_logo.*` are generated output names. `docs/sphinx/images/` is
  generated and gitignored.
- Render the public API from `.github/misc/contracts/public_api.json` (provider + lazy
  entries) and `.pyi` stubs; update the checklist with `gates.py api --emit-checklist`.
- Validate locally with `python .github/misc/gates.py docs-contract` and
  `python .github/misc/gates.py api`.
