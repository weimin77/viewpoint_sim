"""Build without the simulator and hardware drivers."""

import tomllib
from pathlib import Path

root = Path(__file__).resolve().parents[3]
project = "Viewpoint"
author = "Viewpoint contributors"
copyright = f"2026, {author}"
release = version = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8"))["project"]["version"]
language = "zh_CN"
numfig = True
numfig_format = {"figure": "图 %s", "table": "表 %s", "code-block": "示例 %s"}
html_theme = "sphinx_rtd_theme"
html_title = f"{project} {release} · 仿真与采集手册"
html_static_path = ["_static"]
html_css_files = ["custom.css"]
html_logo = "../images/OUT_logo.svg"
html_favicon = "../images/ALL_logo.jpg"
html_theme_options = {"navigation_depth": 3, "collapse_navigation": False, "style_nav_header_background": "#17384b"}
html_show_sourcelink = False
html_copy_source = False
html_use_index = False
