"""Move a real simulated gripper. The shared world owns every decision to join or split."""

from dataclasses import dataclass
from math import hypot

import mujoco as mj
import numpy as np

from ..assembly import measure
from ..bricks import HEIGHT, STUD
from ..gripper import OPEN, Grasp, command, measure_grasp, opening, pad_forces
from ..jaw_assembly import JawStrategy
from ..joining import Press
from ..robot import Unreachable, motion_steps, targets
from .verification import Verification


@dataclass(frozen=True)
class Limits:
    """Simulation stops. These are experimental settings, not robot safety limits."""
    press_n: float = 2.
    slide_mm: float = 2.
    press_s: float = .4
    observe_s: float = .1
    travel_mm: float = 1.

    def __post_init__(self):
        if not np.isfinite(tuple(vars(self).values())).all() or min(vars(self).values()) <= 0:
            raise ValueError("Use finite positive limits")


@dataclass(frozen=True)
class PlacementResult:
    index: int
    outcome: str
    pad_n: tuple
    lift_mm: float
    grasp: Grasp | None
    carried: bool
    slip_mm: float
    peak_n: float
    press: Press | None
    touch_s: float
    duration_s: float
    joins: tuple
    failures: tuple
    verification: Verification


class _Stop(Exception):
    """Stop sending motion commands on a guard or a change to the structure."""


class _Move:
    def __init__(self, world, index, observe, record, limits):
        self.w, self.i, self.m, self.d = world, index, world.model, world.data
        self.observe, self.record, self.limits = observe, record, limits
        self.start, self.tick = self.d.time, 0
        self.join0, self.failure0 = len(world.joins), len(world.failures)
        self.top, self.name = f"top{index}", f"brick{index}"
        self.jaws = world.tool == "jaws"
        self.grip = None if self.jaws else self.m.equality(f"grip{index}").id
        self.pads, self.lift, self.carried = (), 0., False
        self.raw = self.grasp = self.touch = self.press = None
        self.peak = self.slip = 0.
        self.stopped = False
        self.fingers = {self.m.body(s).id for s in ("left", "right")} if self.jaws else set()

    def obstruction(self):
        force = np.empty(6)
        total = 0.
        for k, c in enumerate(self.d.contact):
            a, b = self.m.geom_bodyid[c.geom]
            if ((a in self.fingers or b in self.fingers)
                    and self.w._body[self.i] not in (a, b) and c.efc_address >= 0):
                mj.mj_contactForce(self.m, self.d, k, force)
                total += force[0]
        return total

    def advance(self, stage):
        w, m, d = self.w, self.m, self.d
        self.tick += 1
        joins = len(w.joins)
        w.step()
        changed = len(w.joins) != joins
        approach = stage in ("lower", "press")
        if approach:
            for p in w.presses:
                if p.joint.upper != self.i:
                    continue
                if self.touch is None:
                    self.touch = p.time
                if self.press is None or p.force_n > self.peak:
                    self.press = p
                self.peak = max(self.peak, p.force_n)
            self.stopped = self.peak >= self.limits.press_n or changed
            for event in w.joins[joins:]:
                if any(self.i in j.edge for j in event.joints):
                    self.press = event.press
        slip = 0.
        if self.raw and stage in ("transfer", "lower", "press"):
            g = measure_grasp(d, self.top)
            slip = hypot(g.x_mm-self.raw.x_mm, g.y_mm-self.raw.y_mm, g.z_mm-self.raw.z_mm)
            self.slip = max(self.slip, slip)
        pads = ()
        if self.jaws and (self.record or stage in ("transfer", "lower", "press")):
            pads = pad_forces(m, d, self.name)
        block = self.obstruction() if self.jaws and stage in ("pick", "lower", "press") else 0.
        if self.record:
            self.record(w, stage, pads, opening(d) if self.jaws else None, slip, block)
        if self.observe and (self.tick % 40 == 0 or changed or w.halted or self.stopped):
            self.observe(w)
        if w.halted:
            raise _Stop("unresolved" if w.unresolved else "overload")
        if len(w.failures) > self.failure0:
            raise _Stop("joint broke")
        if changed and (not approach or not any(self.i in edge for edge in w.engaged)):
            raise _Stop("unexpected connection")
        if block >= self.limits.press_n:
            raise _Stop("obstruction")
        if not self.stopped and (slip > self.limits.slide_mm or
                                 (stage in ("transfer", "lower") and pads and min(pads) <= 0)):
            raise _Stop("lost grip")

    def move(self, stage, point, seconds, yaw=0.):
        for target in targets(self.m, self.d, point, seconds, yaw):
            self.d.ctrl[:6] = target
            self.advance(stage)
            if self.stopped:
                break
        mj.mj_forward(self.m, self.d)

    def hold(self, stage, seconds):
        for _ in range(motion_steps(self.m, seconds)):
            self.advance(stage)
        mj.mj_forward(self.m, self.d)

    def release(self):
        if self.jaws:
            command(self.m, self.d, OPEN*1000)
        else:
            self.d.eq_active[self.grip] = False

    def execute(self, s, sensor):
        m, d, w = self.m, self.d, self.w
        width = m.geom(self.name).size[1]*2000
        if self.jaws and width + .2 > OPEN*1000:
            raise ValueError("Brick is too wide for the open jaws")
        mj.mj_forward(m, d)
        up = np.array([0., 0., .08])
        center = d.body(self.name).xpos
        if not np.isfinite(center).all() or center[2] < 0:
            raise _Stop("missing brick")
        # This approach can only grasp an upright part from above.
        if d.site(self.top).xmat[8] < np.cos(np.deg2rad(w.monitor.rule.tilt_deg)):
            raise _Stop("tilted pickup")
        pickup = d.site(self.top).xpos + s.pickup_bias
        self.move("approach", pickup + up, 1.2)
        self.move("pick", pickup, .7)
        if self.jaws:
            command(m, d, width+.2, .8)
            self.hold("close", .3)
            command(m, d, max(2, width-6), s.grip_n)
            self.hold("squeeze", .5)
            self.pads = pad_forces(m, d, self.name)
        else:
            if not measure(d, "tool", self.top).fits():
                raise _Stop("missed pickup")
            d.eq_active[self.grip] = True
        z = d.body(self.name).xpos[2]
        self.move("lift", pickup+up, .7)
        self.lift = 1000*(d.body(self.name).xpos[2]-z)
        if self.lift < 75 or (self.jaws and min(pad_forces(m, d, self.name)) <= 0):
            raise _Stop("lost grip")
        self.raw = measure_grasp(d, self.top)
        self.grasp = sensor(self.raw) if sensor else self.raw
        point = w.design[self.i] + [s.place_mm*.001, 0., HEIGHT/2 + STUD]
        yaw = np.deg2rad(s.yaw_deg)
        if s.correct:
            point, yaw = self.grasp.aim(point, yaw)
        self.move("transfer", point + up, 1., yaw)
        self.carried = True
        self.move("lower", point + [0, 0, .002], .8, yaw)
        if not self.stopped:
            self.move("press", point - [0, 0, s.press_mm*.001], self.limits.press_s, yaw)
        self.stopped = False
        self.release()
        self.hold("open", .3)
        self.move("withdraw", point + up, .7, yaw)
        self.hold("observe", self.limits.observe_s)
        if not any(self.i in edge for edge in w.engaged):
            if self.press is None:
                return "no contact"
            return "blocked" if self.press.accepted else self.press.reason
        return None  # The independent check after withdrawal decides success.

    def run(self, strategy, sensor):
        w = self.w
        try:
            outcome = self.execute(strategy, sensor)
        except (_Stop, Unreachable) as exc:
            outcome = "unreachable" if isinstance(exc, Unreachable) else str(exc)
            # Pause in place. A caller can inspect the complete state before recovery.
            w.paused = True
        check = w.verify(w.attempted)
        if self.observe:
            self.observe(w)
        duration = self.press.time-self.touch if self.press else 0.
        return PlacementResult(self.i, outcome or check.status, self.pads, self.lift, self.grasp, self.carried,
                               self.slip, self.peak, self.press, duration, self.d.time-self.start,
                               w.joins[self.join0:], w.failures[self.failure0:], check)


def place_by_contact(world, index, strategy, sensor, observe, record, limits):
    if world.halted or world.unresolved or world.paused:
        raise RuntimeError("Inspect the stopped build or restore a clean checkpoint")
    if any(index in edge for edge in world.engaged):
        raise ValueError("Brick is already connected")
    if not world.verify(world.attempted - {index}).ok:
        raise RuntimeError("Repair or restore the earlier placement before continuing")
    rooted = next(group for group in world.groups if 0 in group)
    if not any(j == index and i in rooted for i, j in world.planned):
        raise ValueError("No seated support below the requested brick")
    strategy = strategy or JawStrategy(correct=True)
    limits = limits or Limits()
    if not 0 <= strategy.press_mm <= limits.travel_mm:
        raise ValueError("Requested press exceeds the travel limit")
    if limits.press_n < world.monitor.rule.force_n:
        raise ValueError("The controller must allow the required joining force")
    run = _Move(world, index, observe, record, limits)
    world.attempted = world.attempted.union({index})
    return run.run(strategy, sensor)
