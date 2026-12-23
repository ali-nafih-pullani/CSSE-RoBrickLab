"""Compare a whole design or a build in progress against the live, settled connections."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np

from ..assembly import Error
from ..joining import Joint, rotation


@dataclass(frozen=True)
class Verification:
    expected: tuple[Joint, ...]
    observed: tuple[Joint, ...]
    matched: tuple
    missing: tuple
    extra: tuple
    wrong: tuple
    shifted: tuple
    unsupported: tuple
    status: str

    @property
    def ok(self):
        return self.status == "assembled"


def verify(world, ids=None):
    """Require every support of the requested parts, including ones never seated."""
    ids = set(range(len(world.parts))) if ids is None else set(ids)
    if not ids.issubset(range(len(world.parts))):
        raise ValueError("Unknown brick in the requested design")
    expected = {e: joint for e, joint in world.planned.items() if e[1] in ids}
    actual = world.joints
    common = expected.keys() & actual.keys()
    wrong = {e for e in common if expected[e] != actual[e]}
    missing, extra = expected.keys()-actual.keys(), actual.keys()-expected.keys()
    unsupported = set()
    if world.robot:
        rooted = next(group for group in world.groups if 0 in group)
        unsupported = ids.difference(rooted)
    # A link can still be active while the bodies are too far apart or twisted.
    d = world.data
    mj.mj_kinematics(world.model, d)
    shifted = []
    for (i, j), joint in actual.items():
        a, b = world._body[[i, j]]
        frame = d.xmat[a].reshape(3, 3).T
        delta = frame @ (d.xpos[b]-d.xpos[a])
        delta -= joint.offset(world.parts[i].brick, world.parts[j].brick)
        orientation = rotation(-joint.turn) @ frame @ d.xmat[b].reshape(3, 3)
        degrees = np.degrees(np.arccos(np.clip((orientation.trace()-1)/2, -1, 1)))
        if not Error(1000*np.linalg.norm(delta[:2]), 1000*delta[2], degrees).fits():
            shifted.append((i, j))
    if world.unresolved:
        status = "unresolved"
    elif world.halted or (world.last and world.last.overloaded):
        status = "overload"
    elif wrong or extra:
        status = "wrong joint"
    elif missing or unsupported:
        status = "missing joint"
    elif shifted:
        status = "unstable"
    elif world.paused:
        status = "paused"
    else:
        status = "assembled"
    return Verification(tuple(expected[e] for e in sorted(expected)), tuple(actual.values()),
                        tuple(sorted(common-wrong)), tuple(sorted(missing)), tuple(sorted(extra)),
                        tuple(sorted(wrong)), tuple(shifted), tuple(sorted(unsupported)), status)
