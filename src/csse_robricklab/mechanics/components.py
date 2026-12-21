"""One cold BrickSim solve per connected group of seated, parallel bricks."""

from dataclasses import dataclass
from itertools import combinations

import numpy as np

from ..bricks import HEIGHT, PITCH
from . import _bricksim

Edge = tuple[int, int]
OVERLOAD_TOLERANCE = .001


def centers(parts):
    """Design centres, in metres. A part's index is its permanent ID."""
    return np.array([[(p.column + p.brick.columns / 2) * PITCH,
                      (p.row + p.brick.rows / 2) * PITCH,
                      (p.level + .5) * HEIGHT] for p in parts])


def interfaces(parts):
    """All possible shared faces, including overhangs. Lower ID comes first in height."""
    pairs = {}
    for i, j in combinations(range(len(parts)), 2):
        if parts[i].level > parts[j].level:
            i, j = j, i
        overlap = parts[j].relative_to(parts[i]).overlap
        if not overlap:
            continue
        if parts[j].level == parts[i].level:
            raise ValueError(f"Bricks {i} and {j} occupy the same space")
        if parts[j].level == parts[i].level + 1:
            pairs[i, j] = overlap
    return pairs


def groups(count, edges):
    """Include isolated bricks, which do not need a strength check."""
    neighbors = [set() for _ in range(count)]
    for i, j in edges:
        neighbors[i].add(j)
        neighbors[j].add(i)
    unseen = set(range(count))
    while unseen:
        stack = [min(unseen)]
        found = set()
        while stack:
            i = stack.pop()
            if i not in found:
                found.add(i)
                stack.extend(neighbors[i] - found)
        unseen -= found
        yield tuple(sorted(found))


@dataclass(frozen=True)
class Reaction:
    """Load on the upper brick at the patch centre, in assembly axes."""
    force_n: tuple
    torque_nm: tuple
    relaxation: float | None
    utilization: float | None

    @property
    def vertical_n(self):
        return self.force_n[2]


@dataclass(frozen=True)
class Balance:
    members: tuple
    demand: np.ndarray
    net_force_n: float
    net_torque_nm: float
    projection: float
    residual: float
    force_error_n: float
    torque_error_nm: float


@dataclass(frozen=True)
class Sample:
    time: float
    reactions: dict[Edge, Reaction]
    balances: tuple[Balance, ...]
    overloaded: tuple[Edge, ...]
    errors: tuple[str, ...]

    @property
    def status(self):
        if self.overloaded:
            return "overload"
        if self.errors:
            return "unknown"
        return "holding" if self.reactions else "separate"


class Component:
    """Cache only geometry. Free components must balance without an invented clamp."""

    def __init__(self, parts, mass, ids, grips, faces, fixed, friction, preload_n, inset):
        if not hasattr(_bricksim, "ComponentSolver"):
            raise RuntimeError("Rebuild with ./lab solver and restart the kernel for Phase 6.")
        self.ids, self.grips, self.faces = ids, grips, faces
        self.fixed = fixed
        self.indices = np.array(ids)
        self.centers = centers([parts[i] for i in ids])
        local = {i: k for k, i in enumerate(ids)}
        self.clamp = local.get(fixed)
        if fixed is None:
            center = np.average(self.centers, axis=0, weights=mass[self.indices])
            self.root = ids[np.argmin(np.linalg.norm(self.centers - center, axis=1))]
        else:
            self.root = fixed
        self.arms = self.centers - self.centers[local[self.root]]

        def remap(edges):
            return [(local[i], local[j]) for i, j in edges]

        cells = [(p.column, p.row, p.level, p.brick.columns, p.brick.rows)
                 for p in (parts[i] for i in ids)]
        self.solver = _bricksim.ComponentSolver(
            cells, mass[self.indices].tolist(), remap(grips), remap(faces),
            inset=inset, friction=friction, preload_n=preload_n)

    def evaluate(self, internal, rotation):
        # Rows are required INTERNAL forces and moments about the member COMs.
        # Rotate both into the same local frame, once. Native code scales torques.
        b = internal[self.indices].reshape(-1, 3) @ rotation
        b = b.reshape(-1, 6)
        if self.clamp is not None:
            b[self.clamp] = 0.
            b[self.clamp, :3] = -b[:, :3].sum(axis=0)
            b[self.clamp, 3:] = -(b[:, 3:] + np.cross(self.arms, b[:, :3])).sum(axis=0)
        f = np.linalg.norm(b[:, :3].sum(axis=0))
        t = np.linalg.norm((b[:, 3:] + np.cross(self.arms, b[:, :3])).sum(axis=0))
        r = self.solver.solve(b.tolist())
        balance = Balance(self.ids, b, f, t, r.projection, r.residual, r.force_error, r.torque_error)
        # Compare *before* and after rigid-mode projection. A drifting free group
        # can otherwise get an excellent residual for the wrong input.
        error = None
        scale = max(1., np.linalg.norm(b[:, :3]))
        length = max(.01, np.max(np.linalg.norm(self.arms, axis=1)))
        tol = 1e-4 * scale
        if not (r.converged and r.normal_converged and r.certified):
            error = "uncertified solve"
        elif not np.isfinite([f, t, r.projection, r.residual, r.force_error, r.torque_error]).all():
            error = "nonfinite balance"
        elif (max(f, r.projection, r.force_error) > tol or max(t, r.torque_error) > tol * length
              or r.residual > 1e-6 * scale):
            error = "unbalanced load"
        if error:
            return balance, {}, error
        reactions = {}
        relaxation, utilization = r.relaxation, r.utilization
        for k, (edge, wrench) in enumerate(zip(self.grips + self.faces, r.reactions, strict=True)):
            grip = k < len(self.grips)
            reactions[edge] = Reaction(tuple(wrench[:3]), tuple(wrench[3:]),
                                       relaxation[k] if grip else None,
                                       utilization[k] if grip else None)
        return balance, reactions, None


def evaluate(components, internal, rotations, time):
    reactions, balances, errors = {}, [], []
    for group in components:
        try:
            balance, loads, error = group.evaluate(internal, rotations[group.root])
            balances.append(balance)
            reactions.update(loads)
        except (RuntimeError, ValueError) as exc:
            error = str(exc)
        if error:
            errors.append(f"{group.ids} {error}")
    overloaded = tuple(sorted(edge for edge, r in reactions.items()
                              if r.relaxation is not None and r.relaxation > OVERLOAD_TOLERANCE))
    return Sample(time, reactions, tuple(balances), overloaded, tuple(errors))
