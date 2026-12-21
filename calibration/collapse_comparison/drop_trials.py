"""Repeat the three published-shape approximations using either MuJoCo mode."""

import argparse
import csv
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

from csse_robricklab.bricks import Brick, RED
from csse_robricklab.mechanics import Assembly, BRICKSIM, PHASE7
from csse_robricklab.structure import Placement

SHAPES = json.loads(Path(__file__).with_name("drop_shapes.json").read_text())
ANGLES = {"bench": (0, -7, 7), "guitar": (-90, -92, -88), "bookshelf": (0, -2, 2)}


def drop(name, angle, dt, config=BRICKSIM):
    parts = [Placement(Brick(a, b, RED.color), x, y, z)
             for x, y, z, a, b in SHAPES[name]["cells"]]
    world = Assembly(parts, fixed=(), bench=True, timestep=dt, config=config, clearance_mm=144)
    if len(world.groups) != 1:
        raise ValueError("The test shape must start in one piece")
    theta = np.deg2rad(angle)
    c, s = np.cos(theta), np.sin(theta)
    rotation = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    center = world.design.mean(axis=0)
    xyz = (world.design-center) @ rotation.T + center
    xyz[:, 2] += .144 - min(p[2] - abs(rotation[2]) @ world.model.geom(f"brick{i}").size
                            for i, p in enumerate(xyz))
    for i, point in enumerate(xyz):
        world.data.joint(f"brick{i}_free").qpos[:] = np.r_[
            point, np.cos(theta/2), 0, np.sin(theta/2), 0]
    mj.mj_forward(world.model, world.data)
    world.start_collapse()
    world.step(round(.4/dt))
    return world


def result(name, angle, dt, config):
    w = drop(name, angle, dt, config)
    events = []
    for event in w.failures:
        edges = " ".join(f"{i}-{j}" for i, j in event.removed)
        events.append(f"{event.sample.time*1000:.4f} ms {edges}")
    return dict(shape=name, angle_deg=angle, step_ms=dt*1000,
                end_ms=round(w.data.time*1000, 6), status="stopped" if w.halted else "complete",
                releases=" | ".join(events), groups=" | ".join(" ".join(map(str, g)) for g in w.groups),
                errors=" | ".join(w.last.errors))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase7", action="store_true", help="use the original settings")
    parser.add_argument("--all", action="store_true", help="include tilted and alternate-step trials")
    parser.add_argument("--shape", choices=ANGLES)
    args = parser.parse_args()
    writer = None
    for name in ([args.shape] if args.shape else ANGLES):
        for dt in ((.000125, .0005, .0000625) if args.all else (.000125,)):
            for angle in (ANGLES[name] if args.all else ANGLES[name][:1]):
                row = result(name, angle, dt, PHASE7 if args.phase7 else BRICKSIM)
                if writer is None:
                    writer = csv.DictWriter(sys.stdout, fieldnames=row, lineterminator="\n")
                    writer.writeheader()
                writer.writerow(row)
                sys.stdout.flush()


if __name__ == "__main__":
    main()
