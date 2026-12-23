"""Controlled off-center pickup. Compare the stock placement with one ideal offset measurement."""

import argparse
from pathlib import Path
from unittest.mock import patch

import numpy as np

from probe import JawExperiment, JawStrategy, save
from csse_robricklab import jaw_assembly


def run(x, y, correct):
    trial = JawExperiment()
    move = jaw_assembly.move
    offset = np.zeros(3)
    count = 0

    def biased(model, data, pos, *args, **kwargs):
        nonlocal count
        count += 1
        # Both approaches and the vertical lift share a pickup estimate.
        # All placement targets have zero yaw, so the intended tool axes are world-aligned.
        if count <= 3:
            delta = np.array([x, y, 0.]) / 1000
        else:
            delta = -offset if correct else np.zeros(3)
        move(model, data, pos + delta, *args, **kwargs)

    def mark(stage, model, data):
        if stage == "lift":
            rotation = data.site("tool").xmat.reshape(3, 3)
            offset[:] = rotation.T @ (data.site("pickup").xpos - data.site("tool").xpos)
            offset[2] = 0.  # Only correct the two horizontal directions.

    with patch.object(jaw_assembly, "move", biased):
        r = trial.run(JawStrategy(), checkpoint=mark)
    assert not trial.data.warning.number.any()
    err = r.placement
    return dict(pick_x_mm=x, pick_y_mm=y, compensate=int(correct), lift_mm=r.lift_mm,
                measured_x_mm=1000*offset[0], measured_y_mm=1000*offset[1],
                lateral_mm=err.lateral_mm if err else None, angle_deg=err.angle_deg if err else None,
                support_N=r.load_n, outcome=r.outcome)


def cases():
    targets = [(0, 0)] + [(x, 0) for x in (-12, -8, -4, -1, 1, 4, 8, 12)]
    targets += [(0, y) for y in (-3, -1, 1, 3)]
    for x, y in targets:
        for correct in (False, True):
            yield run(x, y, correct)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    folder = parser.parse_args().out
    folder.mkdir(exist_ok=True, parents=True)
    save(folder / "pickup.csv", cases())
