"""Shared pytest configuration for gate/tooling unit tests."""

from __future__ import annotations

import sys
from pathlib import Path

MISC = Path(__file__).resolve().parents[1]
ROOT = MISC.parents[1]
for entry in (str(MISC), str(ROOT / "src")):
    if entry not in sys.path:
        sys.path.insert(0, entry)
