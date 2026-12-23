"""One pick, transfer and release. Snap requires planned overlap and measured alignment."""

from dataclasses import dataclass
from typing import TYPE_CHECKING

import mujoco as mj
import numpy as np

from .bricks import HEIGHT, STUD, Stack
from .joining import JoinRule, PairPress, Press
from .robot import move
from .scene import BASE, PICK, build_model, reset

if TYPE_CHECKING:
    from .mechanics import Stability


@dataclass(frozen=True)
class Strategy:
    pick_mm: float = 0.0    # world X error at pickup
    place_mm: float = 0.0   # world X error at release
    yaw_deg: float = 0.0
    gap_mm: float = 0.0     # early release above the intended surface


@dataclass(frozen=True)
class Error:
    lateral_mm: float
    height_mm: float
    angle_deg: float

    def fits(self, lateral=.5, height=.35, angle=2.0):
        return (self.lateral_mm <= lateral and abs(self.height_mm) <= height
                and self.angle_deg <= angle)


def measure(data, moving, fixed):
    a, b = data.site(moving), data.site(fixed)
    delta = (a.xpos - b.xpos) * 1000
    cosine = (a.xmat @ b.xmat - 1) / 2  # trace of relative rotation
    return Error(float(np.linalg.norm(delta[:2])), float(delta[2]),
                 float(np.degrees(np.arccos(np.clip(cosine, -1, 1)))))


@dataclass(frozen=True)
class Result:
    outcome: str
    pickup: Error
    placement: Error | None
    final: Error
    stability: "Stability | None" = None
    press: Press | None = None


def finish_placement(trial, outcome, mark, observe):
    """Only test a successful snap, once the tool has cleared the piece."""
    m, d = trial.model, trial.data
    final = measure(d, "bottom", "target")
    stability = None
    if trial.weld is not None and trial.weld.failure is not None:
        outcome = "broken snap"
    if outcome == "assembled" and not final.fits():
        outcome = "unstable"
    if outcome == "assembled" and trial.overhang is not None:
        stability = trial.overhang.evaluate(m, d, mark, observe)
        if trial.overhang.breakable and stability.solution is None:
            outcome = "unresolved load"
        elif stability.applied:
            final = measure(d, "bottom", "target")
            if not d.eq_active[m.equality("snap").id]:
                outcome = "broken snap"
            elif not final.fits():
                outcome = "unstable"
    mark("finish")
    return outcome, final, stability


def dynamic_weld(model, overhang):
    if overhang is not None:
        raise ValueError("Choose either a prescribed static overhang or dynamic loading")
    from .mechanics.dynamics import DynamicWeld
    return DynamicWeld(model)


class Experiment:
    def __init__(self, stack=Stack(), *, pickup_center=PICK, support_center=BASE, fixed=(),
                 overhang=None, dynamic=False, contact=False, rule=JoinRule()):
        self.stack = stack
        self.overhang = overhang
        payload_x = overhang.payload_x(stack, fixed) if overhang else None
        self.model = build_model(stack, pickup_center=pickup_center,
                                 support_center=support_center, fixed=fixed, payload_x=payload_x,
                                 dynamic=dynamic, contact=contact)
        self.press = PairPress(self.model, stack, rule) if contact else None
        self.weld = dynamic_weld(self.model, overhang) if dynamic else None
        self.data = mj.MjData(self.model)
        reset(self.model, self.data)

    def run(self, strategy=Strategy(), observe=None, checkpoint=None):
        """Start fresh. observe samples motion, checkpoint captures named stages."""
        model = self.model
        d = self.data
        if self.press:
            self.press.reset(model)
        reset(model, d)
        if self.weld is not None:
            self.weld.reset()
        grip = model.equality("grip").id
        snap = model.equality("snap").id

        def mark(stage):
            if checkpoint:
                checkpoint(stage, model, d)

        def go(pos, seconds, yaw=0.0):
            move(model, d, pos, seconds, yaw, observe, weld=self.weld)

        mark("start")
        pick = d.site("pickup").xpos + [strategy.pick_mm / 1000, 0, 0]
        lift = np.array([0, 0, .08])
        go(pick + lift, 1.2)
        go(pick, .7)
        pickup = measure(d, "tool", "pickup")
        d.eq_active[grip] = pickup.fits()
        mark("pickup")
        go(pick + lift, .7)
        mark("lift")
        if not d.eq_active[grip]:
            return Result("missed grip", pickup, None, measure(d, "bottom", "target"))

        yaw = np.radians(strategy.yaw_deg)
        place = d.site("target").xpos + [
            strategy.place_mm / 1000, 0, HEIGHT + STUD + strategy.gap_mm / 1000,
        ]
        go(place + lift, 1., yaw)
        mark("transfer")
        move(model, d, place, .8, yaw, observe, weld=self.weld, press=self.press)
        error = measure(d, "bottom", "target")
        d.eq_active[grip] = False
        if self.press:
            outcome = self.press.commit(model, d)
        else:
            d.eq_active[snap] = self.stack.overlap > 0 and error.fits()
            outcome = "assembled" if d.eq_active[snap] else (
                "missed snap" if self.stack.overlap else "no overlap")
        mark("release")
        go(place + lift, .7, yaw)
        outcome, final, stability = finish_placement(self, outcome, mark, observe)
        return Result(outcome, pickup, error, final, stability, self.press.sample if self.press else None)
