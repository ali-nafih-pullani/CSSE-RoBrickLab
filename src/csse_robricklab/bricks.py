"""Brick dimensions in metres. Columns run along world X, rows along Y."""

from dataclasses import dataclass

import numpy as np

PITCH = 0.008
HEIGHT = 0.0096
STUD = 0.0018


@dataclass(frozen=True)
class Brick:
    columns: int
    rows: int
    color: str  # MuJoCo RGBA, each channel between zero and one

    def __post_init__(self):
        if any(type(n) is not int or n < 1 for n in (self.columns, self.rows)):
            raise ValueError("Brick dimensions must be positive integers")

    @property
    def half_size(self):
        return ((self.columns * PITCH - .0002) / 2,
                (self.rows * PITCH - .0002) / 2, HEIGHT / 2)

    def studs(self):
        for i in range(self.columns):
            for j in range(self.rows):
                yield ((i - (self.columns - 1) / 2) * PITCH,
                       (j - (self.rows - 1) / 2) * PITCH, (HEIGHT + STUD) / 2)


BLUE = Brick(4, 2, "0.035 0.34 0.85 1")
RED = Brick(4, 2, "0.93 0.08 0.05 1")


@dataclass(frozen=True)
class Stack:
    """Offset of the moving brick's first stud from the base's first stud."""
    base: Brick = BLUE
    piece: Brick = RED
    column: int = 0
    row: int = 0

    def __post_init__(self):
        if type(self.column) is not int or type(self.row) is not int:
            raise ValueError("Grid offsets must be whole studs")

    @property
    def offset(self):
        return PITCH * np.array([
            self.column + (self.piece.columns - self.base.columns) / 2,
            self.row + (self.piece.rows - self.base.rows) / 2, 0,
        ])

    @property
    def overlap(self):
        def count(n, m, start):
            return max(0, min(n, start + m) - max(0, start))
        return (count(self.base.columns, self.piece.columns, self.column)
                * count(self.base.rows, self.piece.rows, self.row))
