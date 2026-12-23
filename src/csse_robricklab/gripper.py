"""Educational parallel jaws for the UR5e wrist. All lengths in metres."""

from dataclasses import dataclass
from math import atan2, cos, degrees, radians, sin
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .bricks import HEIGHT, STUD

OPEN = .036
MIN_GAP = .002
SIDES = ("left", "right")


def add_jaws(wrist, actuators, length):
    """Align the TCP with the top of the studs, as for the pickup pad."""
    frame = ET.SubElement(wrist, "body", name="gripper", pos="0 .1 0",
                          quat="1 1 0 0", gravcomp="1", childclass="main")
    ET.SubElement(frame, "site", name="tool", pos=f"0 0 {-length}", rgba="0 0 0 0")
    ET.SubElement(frame, "geom", type="cylinder", size=".031 .009", pos="0 0 -.009",
                  mass=".09", rgba=".16 .21 .25 1")
    ET.SubElement(frame, "geom", type="box", size=".019 .034 .026", pos="0 0 -.044",
                  mass=".26", rgba=".09 .44 .59 1")
    ET.SubElement(frame, "geom", type="box", size=".015 .032 .004", pos="0 0 -.074",
                  mass=".03", rgba=".18 .22 .25 1")
    z = -length - HEIGHT / 2 - STUD
    for side, sign in zip(SIDES, (-1, 1)):
        jaw = ET.SubElement(frame, "body", name=side, pos=f"0 {sign * OPEN / 2} {z}",
                            gravcomp="1")
        travel = f"0 {(OPEN - MIN_GAP) / 2}"
        ET.SubElement(jaw, "joint", name=side, type="slide", axis=f"0 {-sign} 0",
                      range=travel, damping="6")
        ET.SubElement(jaw, "geom", type="box", size=".006 .002 .0215",
                      pos=f"0 {sign * .004} .0195", mass=".013", rgba=".68 .75 .8 1")
        ET.SubElement(jaw, "geom", name=side + "_pad", type="box", size=".006 .001 .003",
                      pos=f"0 {sign * .001} 0", mass=".002", rgba=".08 .09 .11 1",
                      friction="1.2 .001 .0001", condim="4", priority="1", solref=".002 1", solimp=".99 .999 .0001")
        ET.SubElement(actuators, "position", name=side, joint=side, kp="800",
                      ctrlrange=travel, forcerange="-2 2")


def command(model, data, gap_mm, limit_n=1.0):
    """Request a symmetric opening with an independent force cap per jaw."""
    if not MIN_GAP * 1000 <= gap_mm <= OPEN * 1000:
        raise ValueError("Gap must be 2–36 mm")
    if not 0 < limit_n <= 2:
        raise ValueError("Force limit must be positive and at most 2 N per jaw")
    for side in SIDES:
        model.actuator(side).forcerange[:] = [-limit_n, limit_n]
        data.actuator(side).ctrl[0] = (OPEN - gap_mm / 1000) / 2


def opening(data):
    """Measured inner pad separation in millimetres."""
    return float((OPEN - sum(data.joint(s).qpos[0] for s in SIDES)) * 1000)


def normal_force(model, data, first, second):
    """Sum normal forces across the contact points of two named geoms."""
    pair = {model.geom(first).id, model.geom(second).id}
    wrench = np.empty(6)
    total = 0.
    for index, contact in enumerate(data.contact):
        if set(contact.geom) == pair:
            mj.mj_contactForce(model, data, index, wrench)
            total += wrench[0]
    return float(total)


def pad_forces(model, data, piece="piece"):
    return tuple(normal_force(model, data, s + "_pad", piece) for s in SIDES)


@dataclass(frozen=True)
class Grasp:
    """Measured position of the brick's pickup site in the finger frame."""
    x_mm: float
    y_mm: float
    z_mm: float
    yaw_deg: float

    def __post_init__(self):
        if not np.isfinite((self.x_mm, self.y_mm, self.z_mm, self.yaw_deg)).all():
            raise ValueError("Grasp measurements must be finite")

    def aim(self, point, yaw):
        """Return the wrist target for the desired brick point and yaw in radians."""
        angle = yaw - radians(self.yaw_deg)
        c, s = cos(angle), sin(angle)
        offset = np.array([c*self.x_mm - s*self.y_mm, s*self.x_mm + c*self.y_mm, 0.])
        # Height is controlled independently by the contact stop.
        return np.asarray(point) - .001*offset, angle


def measure_grasp(data, site="pickup"):
    tool, brick = data.site("tool"), data.site(site)
    inverse = tool.xmat.reshape(3, 3).T
    xyz = inverse @ (brick.xpos-tool.xpos)
    x_axis = inverse @ brick.xmat.reshape(3, 3)[:, 0]
    return Grasp(*(1000*xyz), degrees(atan2(x_axis[1], x_axis[0])))
