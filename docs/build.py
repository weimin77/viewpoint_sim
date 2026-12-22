#!/usr/bin/env python3
"""Single documentation build entry point (stdlib + Sphinx only).

HeT-AI-Gallery detects the tree-sync path with a literal grep for the symbol
``_validate_doc_sources`` in this file, then runs ``python docs/build.py``.
The build is strict by default and never imports the project package.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE_DIR = ROOT / "docs/sphinx/source"
OUTPUT_DIR = ROOT / "docs/sphinx/build/html"
DOCTREES_DIR = ROOT / "docs/sphinx/build/doctrees"
IMAGES_SOURCE = ROOT / "docs/images"
SPHINX_IMAGES_DIR = ROOT / "docs/sphinx/images"
LOGO = IMAGES_SOURCE / "logo.svg"
FAVICON = IMAGES_SOURCE / "favicon.jpg"
TITLE_CARD = IMAGES_SOURCE / "ALL_title_card.png"
# HeT-AI-Gallery recognizes project logo/favicon by these output basenames.
GALLERY_LOGO_OUTPUT = "OUT_logo.svg"
GALLERY_FAVICON_OUTPUT = "ALL_logo.jpg"
GALLERY_OUTPUT_NAMES = {
    LOGO.name: GALLERY_LOGO_OUTPUT,
    FAVICON.name: GALLERY_FAVICON_OUTPUT,
}
OUTPUT_PATH = "docs/sphinx/build/html"


def _validate_doc_sources(source_dir: Path = SOURCE_DIR) -> list[str]:
    """Reject empty or structurally incomplete documentation trees."""
    problems: list[str] = []
    index = source_dir / "index.rst"
    if not index.is_file():
        problems.append(f"missing main page: {index}")
    elif len(index.read_text(encoding="utf-8").strip()) < 40:
        problems.append(f"main page is empty or too short: {index}")
    pages = sorted(p for p in source_dir.rglob("*.rst") if p != index)
    if len(pages) < 2:
        problems.append(f"expected at least two guide/tutorial/reference pages under {source_dir}")
    guide_pages = [p for p in pages if p.parent.name in {"guides", "reference", "tutorials"}]
    if len(guide_pages) < 2:
        problems.append("expected at least two pages under guides/, reference/ or tutorials/")
    for page in pages:
        text = page.read_text(encoding="utf-8").strip()
        if len(text) < 40:
            problems.append(f"page is empty or too short: {page.relative_to(source_dir).as_posix()}")
    return problems


def _copy_images() -> None:
    """Stage docs/images for Sphinx, mapping neutral names to Gallery output names."""
    for asset in (LOGO, FAVICON, TITLE_CARD):
        if not asset.is_file():
            raise SystemExit(f"[docs] required image asset missing: {asset}")
    if SPHINX_IMAGES_DIR.exists():
        shutil.rmtree(SPHINX_IMAGES_DIR)
    SPHINX_IMAGES_DIR.mkdir(parents=True, exist_ok=True)
    for source in sorted(IMAGES_SOURCE.iterdir()):
        if source.is_file():
            target_name = GALLERY_OUTPUT_NAMES.get(source.name, source.name)
            shutil.copy2(source, SPHINX_IMAGES_DIR / target_name)


def _copy_title_card(output_dir: Path) -> None:
    if not TITLE_CARD.is_file():
        raise SystemExit(f"[docs] title card missing: {TITLE_CARD}")
    images = output_dir / "_images"
    images.mkdir(parents=True, exist_ok=True)
    shutil.copy2(TITLE_CARD, images / "ALL_title_card.png")


def _validate_output_assets(output_dir: Path) -> list[str]:
    problems: list[str] = []
    index_html = output_dir / "index.html"
    if not index_html.is_file():
        problems.append(f"expected output missing: {index_html}")
    else:
        html_text = index_html.read_text(encoding="utf-8", errors="replace")
        if "logo" not in html_text.lower():
            problems.append("index.html does not reference the documentation logo")
        lower = html_text.lower()
        if "shortcut icon" not in lower and 'rel="icon"' not in lower and "favicon" not in lower:
            problems.append("index.html does not reference the favicon")
    static = output_dir / "_static"
    if not static.is_dir():
        problems.append("docs output is missing _static/")
    else:
        names = {path.name for path in static.rglob("*") if path.is_file()}
        if GALLERY_LOGO_OUTPUT not in names:
            problems.append("docs output is missing the copied logo asset")
        if GALLERY_FAVICON_OUTPUT not in names:
            problems.append("docs output is missing the copied favicon asset")
    return problems


def build(*, strict: bool = True, clean: bool = False) -> int:
    problems = _validate_doc_sources(SOURCE_DIR)
    if problems:
        for problem in problems:
            print(f"[docs] {problem}", file=sys.stderr)
        return 1
    if clean:
        shutil.rmtree(OUTPUT_DIR, ignore_errors=True)
        shutil.rmtree(DOCTREES_DIR, ignore_errors=True)
    _copy_images()
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    cmd = [
        sys.executable,
        "-m",
        "sphinx",
        "-b",
        "html",
        "-d",
        str(DOCTREES_DIR),
    ]
    if strict:
        cmd += ["-W", "--keep-going"]
    cmd += [str(SOURCE_DIR), str(OUTPUT_DIR)]
    done = subprocess.run(cmd, cwd=str(ROOT), check=False)
    if done.returncode != 0:
        print(f"[docs] sphinx failed with exit {done.returncode}", file=sys.stderr)
        return done.returncode
    _copy_title_card(OUTPUT_DIR)
    index_html = OUTPUT_DIR / "index.html"
    if not index_html.is_file():
        print(f"[docs] expected output missing: {index_html}", file=sys.stderr)
        return 1
    asset_problems = _validate_output_assets(OUTPUT_DIR)
    if asset_problems:
        for problem in asset_problems:
            print(f"[docs] {problem}", file=sys.stderr)
        return 1
    print(f"[docs] OK: {OUTPUT_PATH} ({index_html.stat().st_size} bytes index.html)")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-strict", action="store_true", help="disable -W --keep-going (local draft only)")
    parser.add_argument("--clean", action="store_true", help="remove generated HTML and doctrees before building")
    parser.add_argument("--validate-only", action="store_true", help="run source validation without Sphinx")
    args = parser.parse_args(argv)
    if args.validate_only:
        problems = _validate_doc_sources(SOURCE_DIR)
        for problem in problems:
            print(f"[docs] {problem}", file=sys.stderr)
        if problems:
            return 1
        print(f"[docs] source validation OK: {OUTPUT_PATH}")
        return 0
    return build(strict=not args.no_strict, clean=args.clean)


if __name__ == "__main__":
    raise SystemExit(main())
