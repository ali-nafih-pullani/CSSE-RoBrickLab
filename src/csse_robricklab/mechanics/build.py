"""Placement into one persistent world, with the original suction lesson as default."""

import mujoco as mj
import numpy as np

from ..assembly import measure
from ..bricks import HEIGHT, STUD
from ..robot import targets


def place(world, index, *, observe=None, strategy=None, sensor=None, record=None, limits=None):
    """Pick a loose brick and seat it on every planned support already in place.

    An observer may record checkpoints. Returning an overload stops the entire
    motion at the first event, including while approaching the next brick.
    """
    if not world.robot or not 0 < index < len(world.parts):
        raise ValueError("Choose movable stock in a robot assembly")
    if world.contact:
        from .manipulation import place_by_contact
        return place_by_contact(world, index, strategy, sensor, observe, record, limits)
    if any(v is not None for v in (strategy, sensor, record, limits)):
        raise ValueError("Use contact=True or tool='jaws' for measured placement")
    if world.halted or world.progressive:
        raise RuntimeError("Restore a pre-overload checkpoint first")
    m, d = world.model, world.data
    attached = next(group for group in world.groups if 0 in group)
    if any(index in edge for edge in world.engaged):
        raise ValueError("Brick is already connected")
    below = tuple(e for e in world.possible if e[1] == index and e[0] in attached)
    if not below:
        raise ValueError("No seated support below the requested brick")
    if any(world.parts[i].level >= world.parts[index].level and
           world.parts[i].relative_to(world.parts[index]).overlap for i in attached):
        raise ValueError("Placement path is blocked")
    grip = m.equality(f"grip{index}").id
    top = f"top{index}"

    def go(xyz, duration):
        for k, command in enumerate(targets(m, d, xyz, duration), 1):
            d.ctrl[:6] = command
            world.step()
            if observe and (k % 40 == 0 or world.first):
                observe(world)
            if world.first:
                return False
        mj.mj_forward(m, d)
        return True

    mj.mj_forward(m, d)
    pick = d.site(top).xpos.copy()
    up = np.array([0., 0., .08])
    if not go(pick + up, 1.2) or not go(pick, .7):
        return world.first
    if not measure(d, "tool", top).fits():
        raise RuntimeError(f"Missed pickup of brick {index}")
    d.eq_active[grip] = True
    target = world.design[index] + [0, 0, HEIGHT / 2 + STUD]
    if not go(pick + up, .7) or not go(target + up, 1.) or not go(target, .8):
        return world.first
    if not measure(d, "tool", top).fits():
        raise RuntimeError(f"Lost grip on brick {index}")
    # All support tests see the same pose. No integration during handoff.
    world.connect(*below)
    d.eq_active[grip] = False
    if observe:
        observe(world)
    go(target + up, .7)
    return world.last
