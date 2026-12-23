"""One-core comparison of seated builds. None of the catalog fields are physical labels."""

import argparse
import csv
from pathlib import Path
import sys

import numpy as np

from csse_robricklab.bricks import Brick, RED
from csse_robricklab.mechanics import Assembly, BRICKSIM
from csse_robricklab.mechanics.components import OVERLOAD_TOLERANCE
from csse_robricklab.structure import Placement

HERE = Path(__file__).resolve().parent
REVIEW = HERE.parent / "fidelity_review"
sys.path.insert(0, str(REVIEW))
from catalog import layouts


def brick(x, y, z, width, depth):
    return Placement(Brick(width, depth, RED.color), x, y, z)


def beams(n, above):
    # Luo et al., Fig. 7. Fixed three-stud support. No table under the free end.
    return [
        brick(0, 0, 0, 3, 1),
        *[brick(8*i, 0, 1, 8, 1) for i in range(n)],
        *[brick(8*i-1, 0, 2 if above else 0, 2, 1) for i in range(1, n)],
    ]


def cases(archive, upstream):
    with (REVIEW / "results/catalog.csv").open() as stream:
        for (name, cells), row in zip(layouts(archive, upstream), csv.DictReader(stream), strict=True):
            if name != row["entry"] or len(cells) != 1+int(row["bricks"]):
                raise ValueError("Check catalog identity and order")
            if len(cells) > 30 or row["connected"] == "0":
                continue
            x0, y0 = cells[0][:2]
            parts = [brick(x-x0, y-y0, z, a, b) for x,y,z,a,b in cells]
            yield "catalog", name, parts, row["current"], row["with_sides"]
    with (REVIEW / "results/beams.csv").open() as stream:
        by_key = {(r["joiners"], int(r["beams"]), r["side_patch"]): r["status"]
                  for r in csv.DictReader(stream) if r["masses"] == "BrickSim"}
    for where in ("above", "below"):
        for n in range(1, 6):
            yield where, str(n), beams(n, where == "above"), by_key[where,n,"0"], by_key[where,n,"1"]


def trial(parts):
    world = Assembly(parts, config=BRICKSIM, contact=True)
    if len(world.groups) != 1:
        raise ValueError("Expected one connected build")
    # Repeat the archived static load, then let MuJoCo apply its own 9.81 m/s².
    forces = np.zeros((len(parts), 6))
    forces[:, 2] = world.mass * 9.8
    _, reactions, error = world.components[0].evaluate(forces, np.eye(3))
    if error:
        static = "unknown"
    else:
        peak = max(r.relaxation for r in reactions.values())
        static = "overload" if peak > OVERLOAD_TOLERANCE else "hold"
    world.start_collapse()
    for _ in range(round(.1/world.model.opt.timestep)):
        world.step()
        if world.halted or world.failures:
            break
    if world.halted or world.unresolved:
        verdict = "unknown"
    else:
        verdict = "release" if world.failures else "intact"
    removed = " ".join(f"{i}-{j}" for i,j in sorted(world.broken))
    return (static, bool(world.first), verdict, removed, round(world.data.time*1000, 4), world.unresolved)


def pull(width, depth, dt):
    """Centered tension only. Remove gravity and stop at the first actual split."""
    parts = [brick(0, 0, k, width, depth) for k in (0, 1)]
    w = Assembly(parts, config=BRICKSIM, contact=True, timestep=dt)
    w.model.opt.gravity[:] = 0.
    force = np.zeros((2, 6))
    low, high = 0., 25.
    for _ in range(24):
        test = (low+high)/2
        # The internal reaction on the upper piece opposes the external pull.
        force[1, 2] = -test
        _, reactions, error = w.components[0].evaluate(force, np.eye(3))
        if error:
            raise RuntimeError(error)
        if reactions[0, 1].relaxation > OVERLOAD_TOLERANCE:
            high = test
        else:
            low = test
    w.start_collapse()
    w.step(round(.06/dt))  # Outlast the new-group wait before applying force.
    previous = 0.
    for k in range(1, round(.5/dt)+1):
        load = 50*k*dt
        w.load(1, (0, 0, load))
        w.step()
        if w.halted or w.unresolved:
            raise RuntimeError("Incomplete pull")
        if w.failures:
            if w.engaged or w.broken != {(0, 1)}:
                raise RuntimeError("Unexpected release")
            return (width, depth, dt*1000, round(low, 5), round(previous, 5), round(load, 5))
        previous = load
    raise RuntimeError("No separation below 25 N")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    tests = parser.add_mutually_exclusive_group(required=True)
    tests.add_argument("--archive", type=Path)
    tests.add_argument("--pull", action="store_true")
    parser.add_argument("--upstream", type=Path, default=HERE.parents[2] / "BrickSim")
    args = parser.parse_args()
    out = csv.writer(sys.stdout, lineterminator="\n")
    if args.pull:
        out.writerow(("columns", "rows", "step_ms", "static_limit_N", "last_held_N", "first_split_N"))
        for width, depth in ((4, 1), (2, 2), (1, 1), (4, 2)):
            for dt in (.001, .00025):
                out.writerow(pull(width, depth, dt))
        sys.exit(0)
    out.writerow(("set", "case", "layout_id", "parts_including_base", "archived_static", "side_experiment",
                  "current_static", "overload_warning", "motion", "removed", "end_ms", "unknown_steps"))
    layout_ids = {}
    for label, name, parts, archived, sides in cases(args.archive, args.upstream):
        # Ignore part numbering. Keep the actual positions and sizes, including the fixed base.
        key = tuple(sorted((p.column, p.row, p.level, p.brick.columns, p.brick.rows) for p in parts))
        layout_id = layout_ids.setdefault(key, len(layout_ids)+1)
        out.writerow((label, name, layout_id, len(parts), archived, sides, *trial(parts)))
        sys.stdout.flush()
