"""Ramp a vertical load with fixed physical timing. Preserve first-event brackets."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from .failure import PHASE7, CollapseConfig

if TYPE_CHECKING:
    from .components import Sample
    from .failure import Failure

REPLAY_STEP = .000125  # 0.25 ms still merges the two ends of the span at 32 mm.


@dataclass(frozen=True)
class Trace:
    baseline: Sample
    samples: tuple[Sample, ...]
    forces_n: tuple[float, ...]
    timestep: float
    offset_mm: float
    unresolved: int
    coarse_edges: tuple | None = None

    @property
    def last(self):
        return self.samples[-1]

    @property
    def status(self):
        if self.last.overloaded:
            return "overload"
        if self.unresolved or self.coarse_edges:
            return "unknown"
        return self.last.status

    @property
    def bracket_ms(self):
        """Last clear and first overloaded samples. Never bridge missing evidence."""
        if self.unresolved or not self.last.overloaded or len(self.samples) < 2:
            return None
        return tuple(round((s.time-self.samples[0].time)*1000, 9) for s in self.samples[-2:])

    def added(self, edge, index=-1):
        """Change in vertical force on the upper brick, positive for support."""
        sample = self.samples[index]
        if (self.baseline.errors or sample.errors or edge not in sample.reactions
                or edge not in self.baseline.reactions):
            return None
        return sample.reactions[edge].vertical_n - self.baseline.reactions[edge].vertical_n


def _validate(world, index, force_n, offset_mm, seconds):
    import numpy as np

    if world.halted or world.progressive:
        raise RuntimeError("Restore a pre-overload checkpoint before a new ramp")
    if not np.isfinite([force_n, offset_mm, seconds]).all() or seconds < world.model.opt.timestep:
        raise ValueError("Use finite loads, offsets and at least one step of ramp time")
    if index in world.fixed or not 0 <= index < len(world.parts):
        raise ValueError("Choose a movable brick")
    if not any(index in g.ids for g in world.components):
        raise ValueError("The chosen brick is not connected")
    if world.data.body(f"brick{index}").xfrc_applied.any():
        raise ValueError("Clear the test load or restore an unloaded checkpoint first")
    return _ticks(seconds, world.model.opt.timestep)


def _ticks(seconds, dt):
    from math import isclose, isfinite
    if not isfinite(seconds) or seconds < 0 or not isclose(
            round(seconds/dt)*dt, seconds, rel_tol=0, abs_tol=1e-10):
        raise ValueError("Choose a nonnegative duration that is a whole number of steps")
    return round(seconds/dt)


def ramp(world, index, force_n, offset_mm=0., *, seconds=.1, refine=True, observe=None):
    """Positive pushes down, negative pulls up. offset_mm is along world X.

    Start with the target unloaded. On overload replay the ramp from its
    checkpoint at <=0.125 ms. Preserve the final world's timestep for inspection.
    An optional observer receives (world, sample, signed load, baseline) on
    each step, including the refined pass. Observers must not change the world.
    """
    import numpy as np
    _validate(world, index, force_n, offset_mm, seconds)

    def run(coarse=None):
        dt = world.model.opt.timestep
        steps = _ticks(seconds, dt)
        samples, loads = [], []
        for i in range(steps+1):
            u = i/steps
            value = force_n*u*u*(3-2*u)
            world.load(index, (0, 0, -value), (offset_mm, 0, 0))
            sample = world.step()
            samples.append(sample)
            loads.append(value)
            if observe:
                observe(world, sample, value, samples[0])
            if world.first:
                break
        return Trace(samples[0], tuple(samples), tuple(loads), dt, offset_mm, world.unresolved, coarse)

    initial = world.checkpoint()
    result = run()
    if refine and result.last.overloaded and result.timestep > REPLAY_STEP:
        world.restore(initial)
        world.model.opt.timestep /= 2 ** int(np.ceil(np.log2(result.timestep / REPLAY_STEP)))
        result = run(result.last.overloaded)
    return result


@dataclass(frozen=True)
class CollapseTrace(Trace):
    """One continuous run at the world's chosen step, including any free motion."""
    failures: tuple[Failure, ...] = ()
    final_groups: tuple = ()
    config: CollapseConfig = PHASE7

    @property
    def complete(self):
        return not self.unresolved

    @property
    def status(self):
        if not self.complete:
            return "unknown"
        if any(f.split for f in self.failures):
            return "split"
        return "damaged" if self.failures else "holding"

    @property
    def bracket_ms(self):
        """Bound the first release decision even if the run later comes to rest."""
        if not self.failures:
            return None
        t = self.failures[0].sample.time
        if t <= self.baseline.time:
            return None
        return tuple(round((s-self.baseline.time)*1000, 9) for s in (t-self.timestep, t))


def _collapse_steps(world, index, force_n, offset_mm, seconds, follow_s,
                    unload_on_split, unload_on_first):
    """Advance one trial a step at a time, also used by the paired live demo."""
    from .failure import RampLoad
    steps = _validate(world, index, force_n, offset_mm, seconds)
    dt = world.model.opt.timestep
    follow = _ticks(follow_s, dt)
    if unload_on_first:
        unload_on_split = False
    if unload_on_split and not any(index in g and world.fixed.intersection(g) for g in world.groups):
        raise ValueError("Use unload_on_split=False for a free group")
    world.start_collapse()
    world._schedule = RampLoad(index, force_n, offset_mm, world.data.time, dt, steps,
                               unload_on_split, unload_on_first)
    for _ in range(steps+1+follow):
        value = world._schedule.value(world.data.time) if world._schedule else 0.
        yield world.step(), value
        if world.halted:
            break


def _collapse_trace(world, history, offset_mm):
    samples, loads = zip(*history)
    return CollapseTrace(samples[0], samples, loads, world.model.opt.timestep, offset_mm,
                         world.unresolved, failures=world.failures, final_groups=world.groups,
                         config=world.config)


def collapse_ramp(world, index, force_n, offset_mm=0., *, seconds=.1, follow_s=.2,
                  unload_on_split=True, unload_on_first=False, observe=None):
    """Run a signed ramp and then coast. Use a fine timestep from the start.

    Clear the test force after the last ramp sample, or earlier when the loaded
    brick loses its path to the clamp. For a free group set unload_on_split=False.
    Set unload_on_first=True to stop the load at any first grip loss instead.
    An observer sees the just-solved sample and the post-release world.
    """
    history = []
    for sample, value in _collapse_steps(world, index, force_n, offset_mm, seconds, follow_s,
                                          unload_on_split, unload_on_first):
        history.append((sample, value))
        if observe:
            observe(world, sample, value, history[0][0])
    return _collapse_trace(world, history, offset_mm)
