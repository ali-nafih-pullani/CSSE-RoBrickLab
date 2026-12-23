"""Frictional pickup followed by a pose- and load-gated snap."""

from dataclasses import dataclass
from typing import TYPE_CHECKING

import mujoco as mj
import numpy as np

from .assembly import Error, dynamic_weld, finish_placement, measure
from .bricks import HEIGHT, STUD, Stack
from .gripper import Grasp, OPEN, command, measure_grasp, pad_forces, normal_force
from .joining import JoinRule, PairPress, Press
from .robot import hold, motion_steps, move
from .scene import build_model, reset

if TYPE_CHECKING:
    from .mechanics import Stability


@dataclass(frozen=True)
class JawStrategy:
    grip_n: float = 1.0       # inward actuator force limit per finger
    press_mm: float = .2      # commanded travel below the nominal seating plane
    place_mm: float = 0.0     # world X bias
    yaw_deg: float = 0.0
    pick_mm: float = 0.0      # horizontal pickup errors along world X and Y
    pick_y_mm: float = 0.0
    correct: bool = False     # compensate one measured in-hand offset after lift

    def __post_init__(self):
        numbers = (self.grip_n, self.press_mm, self.place_mm, self.yaw_deg, self.pick_mm, self.pick_y_mm)
        if not np.isfinite(numbers).all() or not 0 < self.grip_n <= 2:
            raise ValueError("Use finite targets and a grip in (0, 2] N per finger")

    @property
    def pickup_bias(self):
        return np.array([self.pick_mm, self.pick_y_mm, 0.]) * .001


@dataclass(frozen=True)
class JawResult:
    outcome: str
    pad_n: tuple[float, float]
    lift_mm: float
    placement: Error | None
    load_n: float | None
    final: Error
    stability: "Stability | None" = None
    press: Press | None = None
    grasp: Grasp | None = None


def seating_check(overlap, error, load_n):
    """Illustrative acceptance window for the settled support reaction."""
    if overlap == 0:
        return "no overlap"
    if not error.fits():
        return "pose error"
    if not np.isfinite(load_n):
        return "invalid load"
    if load_n < .2:
        return "underload"
    if load_n > .7:
        return "overload"
    return "assembled"


class JawExperiment:
    def __init__(self, stack=Stack(), *, overhang=None, dynamic=False, contact=False, rule=JoinRule()):
        self.stack = stack
        self.overhang = overhang
        self.width_mm = 2000 * stack.piece.half_size[1]
        if self.width_mm + .2 > OPEN * 1000:
            raise ValueError("Brick is too wide for the open jaws")
        payload_x = overhang.payload_x(stack) if overhang else None
        self.model = build_model(stack, tool="jaws", payload_x=payload_x, dynamic=dynamic,
                                 contact=contact)
        self.press = PairPress(self.model, stack, rule) if contact else None
        self.weld = dynamic_weld(self.model, overhang) if dynamic else None
        self.data = reset(self.model, mj.MjData(self.model))

    def set_gap(self, gap_mm, limit_n=1., seconds=.3, observe=None):
        """Apply a jaw command while holding the current arm targets."""
        steps = motion_steps(self.model, seconds)
        command(self.model, self.data, gap_mm, limit_n)
        hold(self.model, self.data, steps, observe, weld=self.weld)

    def grasp(self, grip_n, observe=None):
        # Approach the sidewalls with clearance before applying the grip limit.
        self.set_gap(self.width_mm + .2, .8, observe=observe)
        self.set_gap(max(2, self.width_mm - 6), grip_n, seconds=.5, observe=observe)
        return pad_forces(self.model, self.data)

    def run(self, strategy=JawStrategy(), checkpoint=None, observe=None, *, sensor=None):
        """Reset and perform a single trial. Checkpoints expose the live state."""
        m, d = self.model, self.data
        if self.press:
            self.press.reset(m)
        reset(m, d)
        if self.weld is not None:
            self.weld.reset()
        snap = m.equality("snap").id

        def mark(stage):
            if checkpoint:
                checkpoint(stage, m, d)

        def go(pos, seconds, yaw=0.):
            move(m, d, pos, seconds, yaw, observe, weld=self.weld)

        up = np.array([0, 0, .08])
        pick = d.site("pickup").xpos + strategy.pickup_bias
        go(pick + up, 1.2)
        go(pick, .7)
        pads = self.grasp(strategy.grip_n, observe)
        mark("grasp")
        z = d.body("piece").xpos[2]
        go(pick + up, .7)
        lift = float(1000 * (d.body("piece").xpos[2] - z))
        mark("lift")

        def failed_pick(outcome):
            self.set_gap(OPEN * 1000, observe=observe)
            return JawResult(outcome, pads, lift, None, None, measure(d, "bottom", "target"))

        if lift < 75 or min(pad_forces(m, d)) <= 0:
            return failed_pick("lost grip")
        grasp = measure_grasp(d)
        if sensor is not None:
            grasp = sensor(grasp)
        yaw = np.deg2rad(strategy.yaw_deg)
        place = d.site("target").xpos + [strategy.place_mm / 1000, 0, HEIGHT + STUD]
        if strategy.correct:
            place, yaw = grasp.aim(place, yaw)
        go(place + up, 1., yaw)
        mark("transfer")
        if min(pad_forces(m, d)) <= 0:
            return failed_pick("dropped in transfer")
        move(m, d, place + [0, 0, .002], .8, yaw, observe, weld=self.weld, press=self.press)
        if not self.press or not self.press.stopped:
            move(m, d, place - [0, 0, strategy.press_mm / 1000], .4, yaw, observe,
                 weld=self.weld, press=self.press)
        error = measure(d, "bottom", "target")
        sample = self.press.sample if self.press else None
        if self.press:
            load = sample.force_n if sample else 0.
        else:
            load = normal_force(m, d, "piece", "support")
        mark("press")
        if self.press:
            outcome = self.press.commit(m, d)
        else:
            outcome = seating_check(self.stack.overlap, error, load)
            d.eq_active[snap] = outcome == "assembled"
        self.set_gap(OPEN * 1000, observe=observe)
        mark("release")
        go(place + up, .7, yaw)
        outcome, final, stability = finish_placement(self, outcome, mark, observe)
        return JawResult(outcome, pads, lift, error, load, final, stability, sample, grasp)
