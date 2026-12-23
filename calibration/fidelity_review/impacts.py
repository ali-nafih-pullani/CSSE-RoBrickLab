"""Small controlled changes to the three representative MuJoCo drops. No rendering."""

import argparse
from dataclasses import replace
from pathlib import Path
import sys
import time

from probe import ROOT, Assembly, PHASE7, BRICKSIM, mj, plan, span, save
from csse_robricklab.collapse_demo import stairs
sys.path.insert(0, str(ROOT / "calibration/collapse_comparison"))
from drop_trials import ANGLES, result


def drops():
    for name, angles in ANGLES.items():
        for label, config, dt in [
            ("default", PHASE7, .0005),
            ("default + moment correction", replace(PHASE7, correct_moments=True), .0005),
            ("preset without correction", replace(BRICKSIM, correct_moments=False), .0005),
            ("preset without wait", replace(BRICKSIM, cooldown_s=0.), .0005),
            ("preset at constructor step", BRICKSIM, .002),
        ]:
            row = result(name, angles[0], dt, config)
            print(name, label, row["status"], row["releases"], flush=True)
            yield dict(case=label, **row)


def speed():
    for label, parts in [("pair", stairs(2)), ("span", span()), ("deck", plan())]:
        for dt in (.002, .000125):
            for full in (False, True):
                w = Assembly(parts, config=BRICKSIM, bench=True, timestep=dt)
                w.start_collapse()
                for batch in range(4):
                    start = time.process_time()
                    if full:
                        w.step(200)
                    else:
                        for _ in range(200):
                            mj.mj_step(w.model, w.data)
                    cost = time.process_time() - start
                    assert not w.halted and not w.failures and not w.data.warning.number.any()
                    if batch:
                        yield dict(scene=label, bricks=len(parts), step_ms=1000*dt, batch=batch,
                                   path="full" if full else "motion only",
                                   cpu_ms_per_step=1000*cost/200, cpu_s_per_sim_s=cost/(200*dt))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    folder = parser.parse_args().out
    folder.mkdir(exist_ok=True, parents=True)
    save(folder / "speed.csv", speed())
    save(folder / "impacts.csv", drops())
