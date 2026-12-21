"""Phase 7. Choose physical grips from one certified, pre-release sample."""

from dataclasses import dataclass, field

from .components import Edge, Sample

POLICY = "largest-relaxation-v1"
TIE_TOLERANCE = 1e-8


def select_releases(sample, components):
    """Return one winning set per affected component, including numerical ties."""
    if sample.errors:
        return ()
    eligible = set(sample.overloaded)
    winners = []
    for group in components:
        scores = {e: sample.reactions[e].relaxation for e in group.grips if e in eligible}
        if scores:
            maximum = max(scores.values())
            winners.append(tuple(e for e, v in scores.items() if maximum-v <= TIE_TOLERANCE))
    return tuple(winners)


@dataclass(frozen=True)
class Failure:
    """One graph edit. A split can happen several edits after the first lost grip."""
    time: float  # simulation time after integration, in seconds
    timestep: float
    selected: tuple[tuple[Edge, ...], ...]
    before: tuple
    after: tuple
    welds_off: tuple
    welds_on: tuple
    applied: tuple  # (brick ID, world force N and torque N m about its centre)
    sample: Sample = field(compare=False, repr=False)
    policy: str = POLICY

    @property
    def removed(self):
        return tuple(sorted(e for winner in self.selected for e in winner))

    @property
    def split(self):
        return len(self.after) > len(self.before)


@dataclass(frozen=True)
class RampLoad:
    """The time and this immutable schedule are enough to resume a driven trial."""
    index: int
    force_n: float
    offset_mm: float
    start: float
    timestep: float
    steps: int
    unload_on_split: bool
    unload_on_first: bool

    def value(self, time):
        tick = round((time-self.start)/self.timestep)
        u = min(1., tick/self.steps)
        return self.force_n*u*u*(3-2*u)

    def finished(self, time, groups, fixed):
        if round((time-self.start)/self.timestep) > self.steps:
            return True
        return self.unload_on_split and not any(
            self.index in group and fixed.intersection(group) for group in groups)
