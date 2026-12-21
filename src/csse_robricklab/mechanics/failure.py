"""Phase 7. Choose physical grips from one certified, pre-release sample."""

from collections import Counter, deque
from dataclasses import dataclass, field
from math import isfinite
from numbers import Real

from .components import Edge, Sample, groups

POLICY = "largest-relaxation-v1"
TIE_TOLERANCE = 1e-8


@dataclass(frozen=True)
class CollapseConfig:
    """Choose once per Assembly. Times are seconds, including the initial wait."""
    rule: str = "largest"
    cooldown_s: float = 0.
    correct_moments: bool = False
    profile: str = "RoBrickLab"

    def __post_init__(self):
        if self.rule not in ("largest", "minimum_cut"):
            raise ValueError("Choose largest or minimum_cut")
        if (isinstance(self.cooldown_s, bool) or not isinstance(self.cooldown_s, Real)
                or not isfinite(self.cooldown_s) or self.cooldown_s < 0):
            raise ValueError("Use a finite nonnegative cooldown_s")
        if type(self.correct_moments) is not bool:
            raise ValueError("Use True or False for correct_moments")
        if self.profile not in ("RoBrickLab", "BrickSim"):
            raise ValueError("Choose RoBrickLab or BrickSim for the brick profile")

    @property
    def policy(self):
        return POLICY if self.rule == "largest" else "bricksim-minimum-cut-v1"


PHASE7 = CollapseConfig()
BRICKSIM = CollapseConfig(rule="minimum_cut", cooldown_s=.05, correct_moments=True,
                          profile="BrickSim")


def _cut_side(edges, source, target):
    """Unit capacity per grip. Parallel grips add capacity in both directions."""
    residual = Counter()
    neighbors = {}
    for i, j in edges:
        residual[i, j] += 1
        residual[j, i] += 1
        neighbors.setdefault(i, set()).add(j)
        neighbors.setdefault(j, set()).add(i)
    while True:
        parent = {source: None}
        queue = deque([source])
        while queue and target not in parent:
            i = queue.popleft()
            for j in neighbors[i]:
                if j not in parent and residual[i, j]:
                    parent[j] = i
                    queue.append(j)
        if target not in parent:
            return set(parent)
        j = target
        while j != source:
            i = parent[j]
            residual[i, j] -= 1
            residual[j, i] += 1
            j = i


def _minimum_cut(group, scores):
    """BrickSim f852149 breakage_selector. Resolve equal cuts by stable ID order."""
    healthy = (e for e in group.grips if e not in scores)
    island = {i: ids[0] for ids in groups(max(group.ids)+1, healthy) for i in ids}
    pairs = {}
    for i, j in scores:
        if island[i] != island[j]:
            pairs[i, j] = tuple(sorted((island[i], island[j])))
    if not pairs:
        return ()
    peak = max(scores[e] for e in pairs)
    candidates = sorted({pair for e, pair in pairs.items() if scores[e] == peak})
    cuts = []
    for i, j in candidates:
        side = _cut_side(pairs.values(), i, j)
        cuts.append(tuple(sorted(e for e, (u, v) in pairs.items() if (u in side) != (v in side))))
    return min(cuts, key=len)


def select_releases(sample, components, config=PHASE7):
    """Return one winning set per eligible group. A warning need not cause a split."""
    if sample.errors:
        return ()
    eligible = set(sample.overloaded)
    winners = []
    for group in components:
        scores = {e: sample.reactions[e].relaxation for e in group.grips if e in eligible}
        if scores and config.rule == "minimum_cut":
            cut = _minimum_cut(group, scores)
            if cut:
                winners.append(cut)
        elif scores:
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
    config: CollapseConfig = PHASE7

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
