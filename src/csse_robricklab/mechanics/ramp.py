"""Ramp a vertical load with fixed physical timing. Preserve first-event brackets."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .components import Sample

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
        if self.baseline.errors or sample.errors:
            return None
        return sample.reactions[edge].vertical_n - self.baseline.reactions[edge].vertical_n


def ramp(world, index, force_n, offset_mm=0., *, seconds=.1, refine=True, observe=None):
    """Positive pushes down, negative pulls up. offset_mm is along world X.

    Start with the target unloaded. On overload replay the ramp from its
    checkpoint at <=0.125 ms. Preserve the final world's timestep for inspection.
    An optional observer receives (world, sample, signed load, baseline) on
    each step, including the refined pass. Observers must not change the world.
    """
    import numpy as np

    if world.first:
        raise RuntimeError("Restore a pre-overload checkpoint before a new ramp")
    if not np.isfinite([force_n, offset_mm, seconds]).all() or seconds < world.model.opt.timestep:
        raise ValueError("Use finite loads, offsets and at least one step of ramp time")
    if index in world.fixed or not 0 <= index < len(world.parts):
        raise ValueError("Choose a movable brick")
    if not any(index in g.ids for g in world.components):
        raise ValueError("The chosen brick is not connected")
    if world.data.body(f"brick{index}").xfrc_applied.any():
        raise ValueError("Clear the test load or restore an unloaded checkpoint first")

    def run(coarse=None):
        dt = world.model.opt.timestep
        steps = round(seconds/dt)
        if not np.isclose(steps*dt, seconds, rtol=0, atol=1e-10):
            raise ValueError("Choose a duration that is a whole number of steps")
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
