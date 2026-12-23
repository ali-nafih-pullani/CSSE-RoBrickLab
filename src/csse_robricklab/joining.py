"""Recognize stud connections from the forces and poses of the same MuJoCo step."""

from dataclasses import dataclass
from math import atan2, cos, degrees, floor, hypot, isfinite, pi, sin

import mujoco as mj
import numpy as np

from .bricks import HEIGHT, PITCH

# The collision surface is distinct from the 1.8 mm graphics in the original lessons.
CAP = .0017


def rotate(x, y, turns):
    """Integer grid rotation around the origin."""
    return ((x, y), (-y, x), (-x, -y), (y, -x))[turns % 4]


def rotation(turns):
    x, y = rotate(1, 0, turns)
    return np.array([[x, -y, 0], [y, x, 0], [0, 0, 1]])


@dataclass(frozen=True)
class Joint:
    """Upper corner in the lower brick's stud grid. Turn counts quarter turns."""
    lower: int
    upper: int
    column: int
    row: int
    turn: int
    studs: tuple[tuple[int, int, int, int], ...]  # lower x,y then upper x,y

    @property
    def edge(self):
        return self.lower, self.upper

    def offset(self, base, piece):
        """Seated centre of the upper brick in the lower brick's body frame."""
        dx, dy = rotate(piece.columns/2, piece.rows/2, self.turn)
        return np.array([(self.column + dx - base.columns/2)*PITCH,
                         (self.row + dy - base.rows/2)*PITCH, HEIGHT])


def joint_at(lower, upper, base, piece, column, row, turn=0):
    """Rotate cell centres, not just the rectangle's width and depth."""
    studs = []
    for u in range(piece.columns):
        for v in range(piece.rows):
            x, y = rotate(2*u+1, 2*v+1, turn)
            i, j = column + x//2, row + y//2
            if 0 <= i < base.columns and 0 <= j < base.rows:
                studs.append((i, j, u, v))
    return Joint(lower, upper, column, row, turn % 4, tuple(studs))


@dataclass(frozen=True)
class JoinRule:
    """Defaults from BrickSim f852149, physx/assembly.cppm. Distances in mm."""
    force_n: float = 1.
    lateral_mm: float = 2.
    tilt_deg: float = 5.
    yaw_deg: float = 5.
    distance_mm: float = 1.
    penetration_mm: float = 5.  # use 1 for the paper's symmetric height check

    def __post_init__(self):
        if self.force_n <= 0 or any(not isfinite(x) or x < 0 for x in vars(self).values()):
            raise ValueError("Use finite nonnegative tolerances and a positive press force")


@dataclass(frozen=True)
class ContactPoint:
    xyz_m: tuple
    direction: tuple
    normal_n: float
    along_studs_n: float


@dataclass(frozen=True)
class Press:
    """Evidence from one top-to-body contact pair before a possible snap."""
    time: float
    joint: Joint
    force_n: float
    gap_mm: float
    lateral_mm: float
    tilt_deg: float
    yaw_deg: float
    reason: str
    points: tuple[ContactPoint, ...] = ()
    lower_quat: tuple = ()
    upper_quat: tuple = ()
    delta_m: tuple = ()

    @property
    def accepted(self):
        return self.reason == "accepted"


def _nearest(value):
    # BrickSim uses llround, including at a negative half-stud.
    return floor(value + .5) if value >= 0 else -floor(-value + .5)


def check_press(lower, upper, base, piece, delta, relative, force_n, *,
                time=0., rule=JoinRule(), points=(), lower_quat=(), upper_quat=()):
    """Centres and rotations are relative to the lower brick. Positive force presses down."""
    # The checker uses interface corners, including the tilt of the upper face.
    t = np.asarray(delta) + relative @ [-piece.columns*PITCH/2, -piece.rows*PITCH/2, -HEIGHT/2]
    t += [base.columns*PITCH/2, base.rows*PITCH/2, -HEIGHT/2]
    x, y = _nearest(t[0]/PITCH), _nearest(t[1]/PITCH)
    yaw = atan2(relative[1, 0], relative[0, 0])
    turns = _nearest(yaw/(pi/2))
    yaw_error = degrees(yaw - turns*pi/2)
    tilt = degrees(atan2(hypot(relative[0, 2], relative[1, 2]), relative[2, 2]))
    error = 1000*hypot(t[0]-x*PITCH, t[1]-y*PITCH)
    gap = 1000*t[2]
    joint = joint_at(lower, upper, base, piece, x, y, turns)
    # Allow for rounding when subtracting two large world coordinates at the boundary.
    eps = 1e-10
    if not isfinite(force_n):
        reason = "invalid force"
    elif not joint.studs:
        reason = "no overlap"
    elif not -rule.penetration_mm-eps <= gap-1000*CAP <= rule.distance_mm+eps:
        reason = "height"
    elif tilt > rule.tilt_deg+eps:
        reason = "tilt"
    elif abs(yaw_error) > rule.yaw_deg+eps:
        reason = "turn"
    elif error > rule.lateral_mm+eps:
        reason = "between studs"
    elif force_n < rule.force_n:
        reason = "light touch"
    else:
        reason = "accepted"
    return Press(time, joint, float(force_n), float(gap), error, tilt, yaw_error, reason,
                 points, lower_quat, upper_quat, tuple(delta))


class ContactMonitor:
    """One named top shape and one body box per eligible brick."""

    def __init__(self, model, bricks, names, rule=JoinRule()):
        self.bricks = bricks
        self.rule = rule
        self.bodies = [model.body(name).id for name in names]
        self.boxes = {model.geom(name).id: i for i, name in enumerate(names)}
        self.caps = {}
        for i, name in enumerate(names):
            cap = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, name + "_cap")
            if cap >= 0:
                self.caps[cap] = i

    def read(self, model, data, time):
        """Call immediately after mj_step. Normal forces are already in newtons."""
        points = {}
        wrench = np.empty(6)
        for k, contact in enumerate(data.contact):
            a, b = contact.geom
            if contact.efc_address < 0:
                continue
            if a in self.caps and b in self.boxes:
                i, j, sign = self.caps[a], self.boxes[b], 1
            elif b in self.caps and a in self.boxes:
                i, j, sign = self.caps[b], self.boxes[a], -1
            else:
                continue
            mj.mj_contactForce(model, data, k, wrench)
            axis = data.xmat[self.bodies[i], 2::3]
            direction = sign * contact.frame[:3]
            along = wrench[0] * (direction @ axis)
            point = ContactPoint(tuple(contact.pos), tuple(direction), wrench[0], along)
            points.setdefault((i, j), []).append(point)

        for (i, j), patch in sorted(points.items()):
            force = sum(p.along_studs_n for p in patch)
            if force <= 0:
                continue
            a, b = self.bodies[i], self.bodies[j]
            lower = data.xmat[a].reshape(3, 3)
            yield check_press(i, j, self.bricks[i], self.bricks[j],
                              lower.T @ (data.xpos[b]-data.xpos[a]),
                              lower.T @ data.xmat[b].reshape(3, 3), force,
                              time=time, rule=self.rule, points=tuple(patch),
                              lower_quat=tuple(data.xquat[a]), upper_quat=tuple(data.xquat[b]))


class PairPress:
    """A two-brick press. Keep the requested target separate from the observed seat."""

    def __init__(self, model, stack, rule):
        self.monitor = ContactMonitor(model, (stack.base, stack.piece), ("support", "piece"), rule)
        self.stack = stack
        self.expected = joint_at(0, 1, stack.base, stack.piece, stack.column, stack.row)
        self.geoms = [model.geom(name).id for name in ("support", "support_cap", "piece")]
        # The XML starts with parallel sites. The measured seat can turn later.
        # Disable the compiler shortcut that would leave the displayed axes unchanged.
        model.site_sameframe[model.site("seat").id] = mj.mjtSameFrame.mjSAMEFRAME_NONE
        self.reset(model)

    def reset(self, model):
        self.sample = self.first_touch = None
        self.stopped = False
        model.geom_conaffinity[self.geoms] = 7
        model.body_conaffinity[self.monitor.bodies] = 7
        model.site("seat").pos[:] = model.site("target").pos
        model.site("seat").quat[:] = (1, 0, 0, 0)

    def step(self, model, data, time):
        for press in self.monitor.read(model, data, time):
            if self.first_touch is None:
                self.first_touch = time
            if self.sample is None or press.force_n > self.sample.force_n or press.accepted:
                self.sample = press
            # Stop the approach at the first qualifying sample or an obstructed press.
            self.stopped = press.accepted or press.force_n >= 2*self.monitor.rule.force_n
            return self.stopped
        return False

    def commit(self, model, data):
        if self.sample is None:
            return "no contact"
        if not self.sample.accepted:
            return self.sample.reason
        joint = self.sample.joint
        site = model.site("seat")
        site.pos[:] = joint.offset(self.stack.base, self.stack.piece) - [0, 0, HEIGHT/2]
        site.quat[:] = (cos(joint.turn*pi/4), 0, 0, sin(joint.turn*pi/4))
        # The weld draws the two faces together. Never press against the cap internally.
        model.geom_conaffinity[self.geoms] = 1
        model.body_conaffinity[self.monitor.bodies] = 1
        data.eq_active[model.equality("snap").id] = True
        mj.mj_forward(model, data)
        return "assembled" if joint == self.expected else "wrong joint"
