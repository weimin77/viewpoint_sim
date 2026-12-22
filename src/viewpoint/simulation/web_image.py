"""Shared browser image encoding."""

from io import BytesIO

from PIL import Image


def jpeg(image):
    output = BytesIO()
    Image.fromarray(image).save(output, format="JPEG", quality=85)
    return output.getvalue()
