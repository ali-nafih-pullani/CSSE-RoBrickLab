"""Common stock layout and grid recipes for the two bridge lessons."""

from .bricks import Brick, HEIGHT, PITCH
from .scene import PICK
from .structure import Placement


def plan(ties=(1, 5, 9)):
    """Notebook 05, steps 1–6, in placement order."""
    base = Brick(12, 6, ".08 .36 .8 1")
    pier = Brick(2, 4, ".9 .16 .08 1")
    beam = Brick(10, 2, "1 .66 .05 1")
    tie = Brick(2, 4, ".03 .64 .38 1")
    return [
        Placement(base, 0, 0, 0),
        *[Placement(pier, x, 1, level) for level in (1, 2) for x in (1, 9)],
        *[Placement(beam, 1, y, 3) for y in (1, 3)],
        *[Placement(tie, x, 1, 4) for x in ties],
    ]


def span():
    """A centred beam on a single level of two piers."""
    beam = Brick(10, 2, "1 .66 .05 1")
    return plan()[:3] + [Placement(beam, 1, 2, 2)]


def pickup_layout(parts):
    """Centre four rows of stock on the pickup side, in assembly order."""
    stock = parts[1:]
    rows = [r for r in (stock[:4], stock[4:5], stock[5:6], stock[6:]) if r]
    gap = .012
    depths = [max(p.brick.rows for p in row) * PITCH for row in rows]
    y = PICK[1] + (sum(depths) + gap * (len(rows) - 1)) / 2
    pickups = []
    for row, depth in zip(rows, depths):
        widths = [p.brick.columns * PITCH for p in row]
        x = PICK[0] - (sum(widths) + gap * (len(row) - 1)) / 2
        for part, width in zip(row, widths):
            center = (x + width / 2, y - depth / 2, HEIGHT / 2)
            pickups.append((part.brick, center))
            x += width + gap
        y -= depth + gap
    return pickups
