"""Shared browser image encoding."""

from __future__ import annotations

from io import BytesIO
from typing import TYPE_CHECKING

from PIL import Image

if TYPE_CHECKING:
    from viewpoint.core.types import ImageArray


def jpeg(image: ImageArray) -> bytes:
    output = BytesIO()
    Image.fromarray(image).save(output, format="JPEG", quality=85)
    return output.getvalue()
