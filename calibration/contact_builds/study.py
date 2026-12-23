"""One serial CPU study of placement on the first pier. Write CSV to stdout."""

import argparse
import csv
from dataclasses import asdict
from itertools import product
import json
import sys

from csse_robricklab.jaw_assembly import JawStrategy
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, BRICKSIM
from csse_robricklab.mechanics.build import place
from csse_robricklab.mechanics.manipulation import Limits
from csse_robricklab.mechanics.recording import settings


def trials():
    for force, offset, travel in product((.02, .1, 1.), (0, 1.5, 3, 8), (.2, .45)):
        yield "grip", force, offset, travel, .005, .4
    for response, duration in product((.003, .005, .010), (.2, .8)):
        yield "speed", 1., 0, .2, response, duration


def scene(response=.005):
    return Assembly(span()[:2], tool="jaws", robot=True, config=BRICKSIM, cap_time_s=response)


def run(short=False):
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(("series", "grip_n", "offset_mm", "travel_mm", "cap_time_s", "press_s",
                  "lift_mm", "carried", "slip_mm", "push_n", "touch_ms", "gap_mm", "seconds",
                  "joined", "column", "stud_count", "outcome", "warnings", "unresolved"))
    world = saved = current = None
    for series, force, offset, travel, response, duration in trials():
        if short and (series != "grip" or travel != .2 or (force != 1 and offset != 0)):
            continue
        if current != response:
            world = scene(response)
            saved, current = world.checkpoint(), response
        world.restore(saved)
        strategy = JawStrategy(grip_n=force, press_mm=travel, place_mm=offset, correct=True)
        r = place(world, 1, strategy=strategy, limits=Limits(press_s=duration))
        joint = world.joints.get((0, 1))
        out.writerow((series, force, offset, travel, response, duration, round(r.lift_mm, 4),
                      r.carried, round(r.slip_mm, 4), round(r.peak_n, 5), round(1000*r.touch_s, 3),
                      round(r.press.gap_mm, 4) if r.press else "", round(r.duration_s, 4),
                      bool(joint), joint.column if joint else "", len(joint.studs) if joint else 0,
                      r.outcome, bool(world.first), world.unresolved))
        sys.stdout.flush()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--short", action="store_true", help="six representative cases")
    options.add_argument("--settings", action="store_true", help="print baseline settings and exit")
    args = parser.parse_args()
    if args.settings:
        print(json.dumps(dict(model=settings(scene()), strategy=asdict(JawStrategy(correct=True)),
                              limits=asdict(Limits()), seed=None, sensor="exact", index=1,
                              varied_columns=["grip_n", "offset_mm", "travel_mm", "cap_time_s", "press_s"]),
                         indent=2))
    else:
        run(args.short)
