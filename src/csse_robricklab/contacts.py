"""Read the current MuJoCo contact manifold without stepping the simulation."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np


@dataclass(frozen=True)
class Contact:
    index: int
    bodies: tuple[str, str]
    geoms: tuple[str, str]
    point: np.ndarray
    distance_mm: float
    normal_n: float
    tangent_n: float
    force_xyz: np.ndarray  # world force on the second body
    face: str              # local face of the moving brick, if involved
    active: bool

    @property
    def magnitude_n(self):
        """Resultant force at this point, including normal and shear components."""
        return float(np.linalg.norm(self.force_xyz))


def contacts(model, data):
    """Orient piece contacts consistently, with the moving brick second."""
    rows = []
    for i, contact in enumerate(data.contact):
        first, second = contact.geom
        sign = 1
        if model.body(model.geom_bodyid[first]).name == "piece":
            first, second = second, first
            sign = -1
        bodies = tuple(model.body(model.geom_bodyid[g]).name for g in (first, second))
        geoms = tuple(model.geom(g).name or f"geom {g}" for g in (first, second))
        wrench = np.zeros(6)
        active = contact.efc_address >= 0
        if active:
            mj.mj_contactForce(model, data, i, wrench)
        # Contact coordinates are stored as rows: normal, tangent 1, tangent 2.
        axes = contact.frame.reshape(3, 3)
        force = sign * (axes.T @ wrench[:3])
        face = "-"
        if bodies[1] == "piece":
            rotation = data.body("piece").xmat.reshape(3, 3)
            outward = rotation.T @ (-sign * axes[0])
            axis = np.argmax(abs(outward))
            face = ("+" if outward[axis] > 0 else "-") + "XYZ"[axis]
        rows.append(Contact(i, bodies, geoms, contact.pos.copy(), contact.dist * 1000,
                            wrench[0], np.linalg.norm(wrench[1:3]), force, face, active))
    return rows


def summary(rows):
    """Group points by colliding shapes, keeping separate faces distinct."""
    pairs = {}
    for c in rows:
        key = (*c.geoms, c.face)
        count, load = pairs.get(key, (0, 0.))
        pairs[key] = count + 1, load + c.normal_n
    return pairs
