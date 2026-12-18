"""Plan successive suction placements on a rectangular stud grid."""

from dataclasses import dataclass

import numpy as np

from .assembly import Experiment, Strategy
from .bricks import Brick, HEIGHT, PITCH, Stack
from .scene import BASE, PICK


@dataclass(frozen=True)
class Placement:
    brick: Brick
    column: int
    row: int
    level: int

    def __post_init__(self):
        if any(type(n) is not int or n < 0 for n in (self.column, self.row, self.level)):
            raise ValueError("Grid positions must be non-negative integers")

    def relative_to(self, other):
        return Stack(other.brick, self.brick, self.column - other.column, self.row - other.row)


def supports(build, part):
    """Return each supporting brick and the number of shared studs."""
    if not build or build[0].level != 0:
        raise ValueError("Start with a base at level 0")
    base = build[0]
    if part.relative_to(base).overlap != part.brick.columns * part.brick.rows:
        raise ValueError("Placement extends beyond the base")
    below = []
    for other in build:
        pairs = part.relative_to(other).overlap
        if pairs and other.level >= part.level:
            raise ValueError("Placement or approach is blocked")
        if pairs and other.level == part.level - 1:
            below.append((other, pairs))
    if not below:
        raise ValueError("No supporting studs on the level below")
    return below


def placement_trial(build, part, *, pickup_center=PICK, waiting=()):
    """Prepare the same validated scene for direct simulation and replay."""
    below = supports(build, part)
    anchor = below[0][0]

    def center(item):
        return BASE + item.relative_to(build[0]).offset + [0, 0, item.level * HEIGHT]

    fixed = [(item.brick, center(item)) for item in build if item != anchor]
    fixed.extend(waiting)
    return Experiment(part.relative_to(anchor), pickup_center=pickup_center,
                      support_center=center(anchor), fixed=fixed)


def place(build, part, strategy=Strategy()):
    """Simulate one move. Return a new build only after a successful snap."""
    trial = placement_trial(build, part)
    result = trial.run(strategy)
    if result.outcome != "assembled":
        raise RuntimeError(f"Placement failed at {part}: {result.outcome}")
    return [*build, part], trial


def overview(trial, base):
    """Frame the whole footprint from the low-row side of the base."""
    import mujoco as mj
    from .views import snapshot

    camera = mj.MjvCamera()
    camera.lookat[:] = BASE + np.array([0, 0, 2 * HEIGHT])
    camera.distance = max(base.columns, base.rows) * PITCH * 1.65
    camera.azimuth = 68
    camera.elevation = -24
    return snapshot(trial, camera)
