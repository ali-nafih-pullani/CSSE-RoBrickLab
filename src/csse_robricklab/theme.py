"""Monochrome palette and type shared by the inspection tools."""

from functools import lru_cache

from PIL import ImageFont

BLACK = "#000000"
WHITE = "#ffffff"
PANEL = "#101010"
BUTTON = "#1c1c1c"
BORDER = "#414141"
MUTED = "#b5b5b5"


@lru_cache
def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    try:
        return ImageFont.truetype(name, size)
    except OSError:
        return ImageFont.load_default(size=size)
