"""Tests for the unified CI dashboard renderer."""

from __future__ import annotations

import sys
from pathlib import Path

MISC = Path(__file__).resolve().parents[1]
if str(MISC) not in sys.path:
    sys.path.insert(0, str(MISC))

import dashboard  # noqa: E402


def test_dashboard_distinguishes_cancelled_from_failed() -> None:
    decisions = {
        "package": "demo",
        "version": "1.0.0",
        "event": "push",
        "messages": ["feat(:beer:): tests"],
        "decisions": {"tests": True, "gui_package": False},
        "reasons": {"tests": "emoji :beer: in: feat(:beer:): tests", "gui_package": "skipped: no :art:"},
    }
    cancelled = dashboard.render(decisions, {"tests": "cancelled", "gui_package": "skipped"})
    assert "CANCELLED (cancelled)" in cancelled
    assert "**Cancelled jobs (not failures):** tests." in cancelled
    assert "**Failed jobs:**" not in cancelled
    failed = dashboard.render(decisions, {"tests": "failure", "gui_package": "skipped"})
    assert "RED (failure)" in failed
    assert "**Failed jobs:** tests." in failed
