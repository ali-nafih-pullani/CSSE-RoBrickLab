"""An integer grid for each connected group, independent of the requested build."""

from dataclasses import dataclass
from itertools import product
from math import cos, sin, pi

import numpy as np

from ..bricks import Brick, HEIGHT, PITCH
from ..joining import CAP, Joint, Press, joint_at, rotate, rotation
from ..structure import Placement


@dataclass(frozen=True)
class Grid:
    """Position of the first corner, measured in studs and layers."""
    x: int
    y: int
    z: int
    turn: int = 0

    def apply(self, other):
        x, y = rotate(other.x, other.y, self.turn)
        return Grid(self.x+x, self.y+y, self.z+other.z, (self.turn+other.turn) % 4)

    def inverse(self):
        return Grid(*rotate(-self.x, -self.y, -self.turn), -self.z, -self.turn % 4)

    def bounds(self, brick):
        x, y = rotate(brick.columns, brick.rows, self.turn)
        return self.x+min(0,x), self.y+min(0,y), abs(x), abs(y)

    def center(self, brick):
        x, y, w, h = self.bounds(brick)
        return np.array([(x+w/2)*PITCH, (y+h/2)*PITCH, (self.z+.5)*HEIGHT])


@dataclass(frozen=True)
class JoinEvent:
    time: float
    press: Press
    joints: tuple[Joint, ...]


def design(parts):
    return tuple(Grid(p.column, p.row, p.level) for p in parts)


def initial_clearance(count, groups, faces, fixed):
    """Leave a cap height at each loose interface, none inside a built group."""
    group = {i: ids for ids in groups for i in ids}
    heights = np.zeros(count, dtype=int)
    for _ in range(count):
        changed = False
        for i, j in faces:
            if group[i] == group[j] or heights[j] > heights[i]:
                continue
            if fixed.intersection(group[j]):
                raise ValueError("A loose group would overlap a fixed upper support")
            heights[list(group[j])] = heights[i] + 1
            changed = True
        if not changed:
            return CAP * heights
    raise ValueError("No vertical clearance between the requested loose groups")


def joint(parts, layout, i, j):
    delta = layout[i].inverse().apply(layout[j])
    return joint_at(i, j, parts[i].brick, parts[j].brick, delta.x, delta.y, delta.turn)


def link_pose(parts, layout, i, j):
    a, b = layout[i], layout[j]
    delta = b.center(parts[j].brick) - a.center(parts[i].brick)
    xyz = rotation(-a.turn) @ delta
    half = ((b.turn - a.turn + 2) % 4 - 2) * pi/4
    return (*xyz, cos(half), 0., 0., sin(half))


def component_parts(parts, layout, ids):
    """Express a rotated rectangle in common axes for the existing strength solver."""
    out = list(parts)
    bounds = {i: layout[i].bounds(parts[i].brick) for i in ids}
    x0 = min(p[0] for p in bounds.values())
    y0 = min(p[1] for p in bounds.values())
    z0 = min(layout[i].z for i in ids)
    for i, (x, y, w, h) in bounds.items():
        out[i] = Placement(Brick(w, h, parts[i].brick.color), x-x0, y-y0, layout[i].z-z0)
    return tuple(out)


def overlap(parts, layout, i, j):
    x, y, w, h = layout[i].bounds(parts[i].brick)
    a, b, u, v = layout[j].bounds(parts[j].brick)
    return x < a+u and a < x+w and y < b+v and b < y+h


def merge(parts, layout, groups, fixed, seed):
    """Propose all induced joints at once. No part moves until the edit is valid."""
    i, j = seed.edge
    low = next(g for g in groups if i in g)
    high = next(g for g in groups if j in g)
    if low == high or (fixed.intersection(low) and fixed.intersection(high)):
        return None
    relative = Grid(seed.column, seed.row, 1, seed.turn)
    shift = layout[i].apply(relative).apply(layout[j].inverse())
    moving = high
    if fixed.intersection(high):
        shift, moving = shift.inverse(), low
    proposed = tuple(shift.apply(p) if k in moving else p for k,p in enumerate(layout))
    added = []
    for a, b in product(low, high):
        if proposed[a].z > proposed[b].z:
            a,b = b,a
        dz = proposed[b].z - proposed[a].z
        if dz > 1 or not overlap(parts, proposed, a, b):
            continue
        if dz == 0:
            return None  # The proposed turn or offset would put two solids in the same cell.
        added.append(joint(parts, proposed, a, b))
    if seed not in added:
        return None
    return proposed, tuple(sorted(added, key=lambda e: e.edge))


def separated(model, data, bodies, boxes, i, j):
    """After a break, re-enable the old top only once the upper body has cleared it."""
    a, b = bodies[i], bodies[j]
    frame = data.xmat[a].reshape(3, 3).T
    center = frame @ (data.xpos[b]-data.xpos[a])
    box = np.abs(frame @ data.xmat[b].reshape(3, 3)) @ model.geom_size[boxes[j]]
    surface = model.geom_size[boxes[i]]
    return (center[2] - box[2] > HEIGHT/2 + CAP or
            center[2] + box[2] < HEIGHT/2 or
            np.any(abs(center[:2]) > surface[:2]+box[:2]))
