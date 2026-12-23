"""Small, headless comparison experiments. Write to a fresh directory, never to the reference data."""

import argparse
import csv
from dataclasses import replace
from itertools import combinations
import json
from pathlib import Path
import sys
from unittest.mock import patch

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from csse_robricklab.assembly import Experiment, Strategy, measure
from csse_robricklab.bricks import BLUE, RED, Brick, Stack
from csse_robricklab.gripper import normal_force, opening, pad_forces
from csse_robricklab.jaw_assembly import JawExperiment, JawStrategy
from csse_robricklab.layouts import plan, span
from csse_robricklab.mechanics import Assembly, BRICKSIM, PHASE7, collapse_ramp, _bricksim
from csse_robricklab.structure import Placement as P


def save(path, rows):
    rows = list(rows)
    with path.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: round(float(v), 9) if isinstance(v, (float, np.floating))
                             else v for k, v in row.items()})
    print(f"{path.name}  {len(rows)} rows", flush=True)


def jaw_case(label, traces, *, step_ms=1., pad_mu=1.2, ratio=100., column=0, row=0, **kw):
    """Measure all support contacts during approach and pressing, before snap is enabled."""
    trial = JawExperiment(Stack(column=column, row=row))
    m, d = trial.model, trial.data
    m.opt.timestep = step_ms / 1000
    m.opt.impratio = ratio
    for side in ("left", "right"):
        m.geom(side + "_pad").friction[0] = pad_mu
    strategy = JawStrategy(**kw)
    support, piece = m.geom("support").id, m.geom("piece").id
    original = mj.mj_step
    stage, history, poses = ["start"], [], {}

    def mark(name, model, data):
        stage[0] = name
        poses[name] = (opening(data), *pad_forces(model, data),
                       1000 * (data.site("pickup").xpos[2] - data.site("tool").xpos[2]))

    def record(model, data, nstep=1):
        # Only the two moves after transfer are instrumented. Both use single steps.
        if stage[0] != "transfer":
            return original(model, data, nstep=nstep)
        assert nstep == 1
        t = data.time
        original(model, data)
        # With implicitfast, contact forces and transforms here describe the solved step.
        axial = 0.
        for k, contact in enumerate(data.contact):
            a, b = contact.geom
            if (a, b) not in ((support, piece), (piece, support)):
                continue
            if contact.efc_address < 0:
                continue
            wrench = np.empty(6)
            mj.mj_contactForce(model, data, k, wrench)
            # Normal on the piece, projected on the fixed base's +Z axis.
            axial += (1 if b == piece else -1) * contact.frame[2] * wrench[0]
        if axial > 0:
            history.append((t, axial, measure(data, "bottom", "target").height_mm))

    with patch.object(mj, "mj_step", record):
        r = trial.run(strategy, checkpoint=mark)
    assert not d.warning.number.any()
    if label in ("default", "press_0.45", "press_0.7"):
        for t, force, height in history:
            traces.append(dict(case=label, ms_from_first_contact=1000*(t-history[0][0]),
                               axial_N=force, bottom_gap_mm=height))
    p = r.placement
    return dict(case=label, dt_ms=step_ms, pad_mu=pad_mu, impratio=ratio,
                studs=trial.stack.overlap, cap_N=strategy.grip_n, press_mm=strategy.press_mm,
                x_command_mm=strategy.place_mm, yaw_command_deg=strategy.yaw_deg,
                grip_left_N=r.pad_n[0], grip_right_N=r.pad_n[1], grasp_gap_mm=poses["grasp"][0],
                lift_mm=r.lift_mm, lift_slip_mm=poses["grasp"][3]-poses["lift"][3],
                transfer_slip_mm=(poses["grasp"][3]-poses["transfer"][3] if "transfer" in poses else None),
                press_lateral_mm=p.lateral_mm if p else None, press_height_mm=p.height_mm if p else None,
                press_angle_deg=p.angle_deg if p else None,
                max_axial_N=max((h[1] for h in history), default=None),
                ms_ge_1N=sum(h[1] >= 1 for h in history) * step_ms if history else None,
                settled_N=r.load_n, outcome=r.outcome, final_gap_mm=r.final.height_mm,
                active_snap=int(d.eq_active[m.equality("snap").id]))


def jaws(out):
    traces = []
    cases = [("default", {})]
    for key, values in [
        ("press_mm", [0, .1, .3, .4, .45, .55, .7, 1.]),
        ("grip_n", [.004, .01, .02, .05, .1, .2, .3, .5]),
        ("place_mm", [.49, .51, 1.5, 8.]), ("yaw_deg", [1.9, 2.1, 4.]),
        ("pad_mu", [.3, .6]), ("ratio", [1., 10.]), ("step_ms", [.5, .25])
    ]:
        cases += [(f"{key.split('_')[0]}_{v}", {key: v}) for v in values]
    cases += [("two_studs", dict(column=3)), ("one_stud", dict(column=3, row=1)),
              ("near_limit_half_step", dict(press_mm=.4, step_ms=.5)),
              ("near_limit_quarter_step", dict(press_mm=.4, step_ms=.25))]
    save(out / "jaws.csv", (jaw_case(label, traces, **kw) for label, kw in cases))
    save(out / "press_trace.csv", traces)


def snap_examples():
    """Probe the accepted gap and contact force at the instant of a manual or suction join."""
    for gap in (0., .2, .34, .36):
        values = {}

        def mark(stage, m, d):
            if stage == "release":
                values.update(gap=measure(d, "bottom", "target").height_mm,
                              force=normal_force(m, d, "support", "piece"),
                              joined=bool(d.eq_active[m.equality("snap").id]))

        result = Experiment().run(Strategy(gap_mm=gap), checkpoint=mark)
        yield dict(path="pad", requested_gap_mm=gap, actual_gap_mm=values["gap"],
                   support_N=values["force"], joined=values["joined"], outcome=result.outcome)
        w = Assembly([P(BLUE, 0, 0, 0), P(RED, 0, 0, 1)], engaged=(), config=BRICKSIM)
        w.data.joint("brick1_free").qpos[2] += gap/1000
        mj.mj_forward(w.model, w.data)
        force = normal_force(w.model, w.data, "brick0", "brick1")
        try:
            w.connect((0, 1))
            status = "accepted"
        except ValueError as exc:
            status = str(exc)
        yield dict(path="manual BRICKSIM", requested_gap_mm=gap, actual_gap_mm=gap,
                   support_N=force, joined=bool(w.engaged), outcome=status)


def boundary(label, mass_g=2.32, gravity=9.81, inset_mm=.1, arm_mm=20., mu=.2, preload=3.5):
    """Bracket the first rejected milligram with the two-cell component solver."""
    solver = _bricksim.ComponentSolver([(0, 0, 0, 4, 2), (3, 0, 1, 4, 2)],
                                      [mass_g/1000]*2, [(0, 1)], inset=inset_mm/1000,
                                      friction=mu, preload_n=preload)
    offset = arm_mm - (8 + inset_mm)

    def accepted(mg):
        weight = (mass_g/1000 + mg/1e6)*gravity
        moment = -mg/1e6*gravity*offset/1000
        answer = solver.solve([[0, 0, -weight, 0, .024*weight-moment, 0],
                               [0, 0, weight, 0, moment, 0]])
        assert answer.converged and answer.normal_converged and answer.certified
        assert answer.force_error < 1e-6 and answer.torque_error < 1e-7
        return answer.relaxation[0] <= .001

    lo, hi = 0, 250000
    assert accepted(lo) and not accepted(hi)
    while hi - lo > 1:
        mid = (lo + hi)//2
        if accepted(mid):
            lo = mid
        else:
            hi = mid
    return dict(case=label, brick_g=mass_g, gravity=gravity, inset_mm=inset_mm, arm_mm=arm_mm,
                center_offset_mm=offset, clutch_mu=mu, preload_N=preload,
                last_hold_g=lo/1000, first_fail_g=hi/1000)


def statics():
    yield boundary("default")
    yield boundary("mass only", mass_g=2.16)
    yield boundary("gravity only", gravity=9.8)
    yield boundary("faces only at fixed edge distance", inset_mm=0.)
    yield boundary("faces only at fixed center offset", inset_mm=0., arm_mm=19.9)
    yield boundary("BRICKSIM dynamic geometry with static load", mass_g=2.16, inset_mm=0.)
    yield boundary("BrickSim static profile", mass_g=2.16, gravity=9.8, inset_mm=0.)
    for arm in (10., 19., 19.5, 20.5, 21., 24.):
        yield boundary("lever", arm_mm=arm)
    for mu, preload in [(.18, 3.5), (.22, 3.5), (.2, 3.15), (.2, 3.85), (.25, 2.8), (.175, 4.)]:
        yield boundary("clutch", mu=mu, preload=preload)


def staircases():
    """Ideal static gravity loads. Brick 0 is held, and included in the brick count."""
    for spacing in (2, 3):
        for config in (BRICKSIM, PHASE7):
            for count in range(2, 23):
                w = Assembly([P(RED, spacing*i, 0, i) for i in range(count)], config=config)
                b = np.zeros((count, 6))
                g = 9.8 if config == BRICKSIM else 9.81
                b[:, 2] = w.mass*g
                balance, reactions, err = w.components[0].evaluate(b, np.eye(3))
                worst = max((r.relaxation for r in reactions.values()), default=None)
                yield dict(profile=config.profile, gravity=g, bricks=count, offset_studs=spacing,
                           root_moment_Nmm=1000*abs(balance.demand[0, 4]),
                           max_utilization=max((r.utilization for r in reactions.values()), default=None),
                           max_relaxation=worst,
                           status="unknown" if err else "overload" if worst > .001 else "hold",
                           error=err)


def side_counts():
    """Count geometrically touching same-layer rectangle pairs under the full-pitch profile."""
    shapes = json.loads((ROOT / "calibration/collapse_comparison/drop_shapes.json").read_text())
    layouts = {"bridge": plan(), "span": span()}
    for name, spec in shapes.items():
        layouts[name] = [P(Brick(a, b, RED.color), x, y, z) for x, y, z, a, b in spec["cells"]]
    for name, parts in layouts.items():
        w = Assembly(parts, config=BRICKSIM)
        side = []
        for (i, p), (j, q) in combinations(enumerate(parts), 2):
            if p.level != q.level:
                continue
            dx = min(p.column+p.brick.columns, q.column+q.brick.columns)-max(p.column, q.column)
            dy = min(p.row+p.brick.rows, q.row+q.brick.rows)-max(p.row, q.row)
            if (dx == 0 and dy > 0) or (dy == 0 and dx > 0):
                side.append(f"{i}-{j}")
        yield dict(layout=name, count=len(parts), groups=len(w.groups),
                   vertical_pairs=len(w.engaged), side_pairs=len(side), side_ids=" ".join(side))


def bridges():
    """Separate the release rule from the profile, moment transport and cooldown."""
    for name, cfg in [("P7", PHASE7), ("cut only", replace(PHASE7, rule="minimum_cut")),
                      ("preset except rule", replace(BRICKSIM, rule="largest")),
                      ("preset", BRICKSIM)]:
        for target in (10.55, 20.):
            for step in (.5, .125, .0625):
                w = Assembly(span(), bench=True, timestep=step/1000, config=cfg)
                w.step(round(.05/w.model.opt.timestep))
                t = collapse_ramp(w, 3, -target, 24., seconds=.1, follow_s=.04)
                warnings = [(s, f) for s, f in zip(t.samples, t.forces_n) if s.overloaded]
                first = warnings[0] if warnings else None
                yield dict(case=name, target_N=target, step_ms=step, status=t.status,
                           unresolved=t.unresolved, warning_N=-first[1] if first else None,
                           warning_pairs=str(first[0].overloaded) if first else "",
                           release_ms=" | ".join(f"{1000*(f.sample.time-t.baseline.time):.4f}"
                                                 for f in t.failures),
                           lost=" | ".join(str(f.removed) for f in t.failures),
                           groups=str(t.final_groups))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--part", choices=["jaws", "static", "bridge", "all"], default="all")
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    print(f"MuJoCo {mj.__version__}, NumPy {np.__version__}, Python {sys.version.split()[0]}", flush=True)
    if args.part in ("static", "all"):
        save(args.out / "thresholds.csv", statics())
        save(args.out / "geometry.csv", side_counts())
        save(args.out / "stairs.csv", staircases())
        save(args.out / "seating.csv", snap_examples())
    if args.part in ("jaws", "all"):
        jaws(args.out)
    if args.part in ("bridge", "all"):
        save(args.out / "bridges.csv", bridges())


if __name__ == "__main__":
    main()
