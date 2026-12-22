"""Regression tests for capability-matrix pyproject mutations."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

MISC = Path(__file__).resolve().parents[1]
if str(MISC) not in sys.path:
    sys.path.insert(0, str(MISC))


def test_with_cython_requirement_ignores_setuptools_version() -> None:
    import capability_matrix

    text = (
        "[build-system]\n"
        "requires = [\n"
        '  "setuptools>=84.2.1",\n'
        '  "wheel",\n'
        "]\n"
        'build-backend = "build_backend"\n'
        "\n"
        "[tool.pyseed.cython]\n"
        "scope = []\n"
    )
    updated = capability_matrix._with_cython_requirement(text)
    assert '  "Cython>=3",\n  "setuptools>=84.2.1",' in updated
    assert updated.count('"Cython>=3"') == 1
    assert capability_matrix._with_cython_requirement(updated) == updated


def test_with_cython_requirement_fails_when_requires_missing() -> None:
    import capability_matrix

    text = '[build-system]\nbuild-backend = "build_backend"\n'
    with pytest.raises(RuntimeError, match="requires"):
        capability_matrix._with_cython_requirement(text)
