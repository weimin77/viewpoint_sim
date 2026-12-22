#!/usr/bin/env python3
"""Write semantic-release step outputs for GitHub Actions (exec successCmd)."""

from __future__ import annotations

import argparse
import os
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--published", action="store_true", required=True)
    args = parser.parse_args()
    output = os.environ.get("GITHUB_OUTPUT", "")
    if output and args.published:
        with Path(output).open("a", encoding="utf-8") as handle:
            handle.write("published=true\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
