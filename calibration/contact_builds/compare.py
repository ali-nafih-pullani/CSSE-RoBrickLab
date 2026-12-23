"""Run the same twelve inputs as the archived native BrickSim detector replay."""

import csv
from pathlib import Path
from unittest.mock import patch

import mujoco as mj

from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy
from csse_robricklab.joining import ContactMonitor


def repeat(case):
    strategy = JawStrategy(press_mm=float(case["press_mm"]), place_mm=float(case["bias_mm"]),
                           yaw_deg=float(case["yaw_deg"]))
    if case["model"] == "cap":
        trial = JawExperiment(contact=True)
        result = trial.run(strategy)
        return trial.press.first_touch, result.press if result.press and result.press.accepted else None

    # Control from the old review. Pretend only here that the bare support is a stud surface.
    trial = JawExperiment()
    m = trial.model
    monitor = ContactMonitor(m, (trial.stack.base, trial.stack.piece), ("support","piece"))
    monitor.caps[m.geom("support").id] = 0
    original = mj.mj_step
    stage, first, hit = "", None, None

    def mark(name, model, data):
        nonlocal stage
        stage = name

    def step(model, data, nstep=1):
        nonlocal first, hit
        t = data.time
        original(model, data, nstep=nstep)
        if stage == "transfer" and hit is None:
            assert nstep == 1
            for sample in monitor.read(model, data, t):
                if first is None:
                    first = t
                if sample.accepted:
                    hit = sample

    with patch.object(mj, "mj_step", step):
        trial.run(strategy, checkpoint=mark)
    return first, hit


if __name__ == "__main__":
    path = Path(__file__).resolve().parents[1] / "fidelity_review/results/candidates.csv"
    with path.open() as stream:
        cases = list(csv.DictReader(stream))
    assert len(cases) == 12
    for case in cases:
        first, hit = repeat(case)
        assert bool(hit) == (case["candidate"] == "True"), case
        if hit:
            assert (hit.joint.column, hit.joint.row, hit.joint.turn) == (
                float(case["column"]), float(case["row"]), 0)
            assert abs(1000*(hit.time-first)-float(case["first_ms_since_contact"])) < .001
            assert abs(hit.force_n-float(case["force_at_candidate_N"])) < .0001
        print(case["model"], case["press_mm"], case["bias_mm"], case["yaw_deg"],
              "no candidate" if not hit else f"column {hit.joint.column} at {hit.force_n:.4f} N")
    print("All 12 decisions match the archived C++ checker replay.")
