#!/usr/bin/env python3
"""Build release distributions honouring the Cython sdist policy."""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

MISC = Path(__file__).resolve().parent
if str(MISC) not in sys.path:
    sys.path.insert(0, str(MISC))

import meta  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", default=str(meta.ROOT))
    parser.add_argument("--outdir", default="dist")
    args = parser.parse_args(argv)
    root = Path(args.root)
    outdir = (root / args.outdir).resolve()
    if outdir.exists():
        shutil.rmtree(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    try:
        config = meta.load_config(root)
    except meta.ConfigError as exc:
        print(f"[build_dist] error: {exc}", file=sys.stderr)
        return 2
    cython_scope = config["cython"]["scope"]
    allow_sdist = bool(config["cython"].get("allow_sdist", False))
    target = "wheel" if cython_scope and not allow_sdist else None
    if cython_scope and not allow_sdist:
        print(
            "[build_dist] WARNING: cython.scope is non-empty; sdist publication is disabled by default "
            "(source protection). Building wheel only.",
            file=sys.stderr,
        )
    cmd = [sys.executable, "-m", "build", "--outdir", str(outdir)]
    if target:
        cmd.append(f"--{target}")
    done = subprocess.run(cmd, cwd=str(root), check=False)
    if done.returncode != 0:
        print(f"[build_dist] FAIL (build exit {done.returncode})", file=sys.stderr)
        return done.returncode
    for item in sorted(outdir.iterdir()):
        print(f"[build_dist] {item.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
