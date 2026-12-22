"""Offline inspection report using only saved simulation results; no CDN required."""

from __future__ import annotations

import base64
import json
from pathlib import Path
from typing import TYPE_CHECKING

from viewpoint import __version__
from viewpoint.simulation.config import ROOT

if TYPE_CHECKING:
    from viewpoint.core.types import Record


def make_report(output: str | Path, cfg: Record, views: list[Record], summary: Record) -> None:
    output = Path(output)
    data = json.dumps(dict(config=cfg, views=views, summary=summary), ensure_ascii=False).replace("</", "<\\/")
    template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
    font = ROOT / "assets/fonts/viewpoint-ui.woff"
    if font.is_file():
        uri = base64.b64encode(font.read_bytes()).decode("ascii")
        css = (
            "@font-face{font-family:ViewpointUI;src:url(data:font/woff;base64,"
            + uri
            + ") format('woff');font-weight:100 900}"
        )
        template = template.replace("<style>", "<style>" + css, 1).replace(
            "font-family:Inter,", "font-family:ViewpointUI,Inter,", 1
        )
    (output / "report.html").write_text(
        template.replace("__VERSION__", __version__).replace("__DATA__", data), encoding="utf-8"
    )
