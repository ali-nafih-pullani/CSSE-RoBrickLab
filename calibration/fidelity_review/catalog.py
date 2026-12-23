"""Audit small layouts in the public download. No physical verdicts are in these data."""

import argparse
import csv
from itertools import combinations
import json
from pathlib import Path
import tarfile

from diagnostic import HERE, readout


def layouts(path, upstream):
    library = json.loads((upstream / "python/bricksim/topology/lego_library.json").read_text())
    with tarfile.open(path, "r|xz") as archive:
        for entry in archive:
            if entry.name.endswith("/simulator_testset/dataset.json"):
                assert entry.isfile() and entry.size < 20_000_000
                meta = json.load(archive.extractfile(entry))
                break
        else:
            raise ValueError("Missing simulator test catalog")
    small = [r for cat in meta.values() for case in cat.values()
             for r in case.values() if r["num_bricks"] <= 50]
    names = {r["json_fname"].lstrip("/") for r in small}
    found = {}
    with tarfile.open(path, "r|xz") as archive:
        for entry in archive:
            name = entry.name.removeprefix("./")
            if name in names:
                assert entry.isfile() and entry.size < 1_000_000
                found[name] = json.load(archive.extractfile(entry))
    for record in small:
        name = record["json_fname"].lstrip("/")
        grid = found[name]
        cells = []
        for key in sorted((k for k in grid if k.isdigit()), key=int):
            part = grid[key]
            lib = library[str(part["brick_id"])]
            a, b = lib["height"], lib["width"]
            if part["ori"] == 1:
                a, b = b, a
            cells.append((part["x"], part["y"], part["z"], a, b))
        assert len(cells) == record["num_bricks"]
        x, y, z = [min(p[d] for p in cells) for d in range(3)]
        width, depth = [max(p[d]+p[d+3] for p in cells)-lo for d, lo in enumerate((x,y))]
        assert max(width, depth) <= 32
        base = ((width-32)//2, (depth-32)//2, 0, 32, 32)
        yield name, [base] + [(i-x, j-y, k-z+1, a,b) for i,j,k,a,b in cells]


def contacts(cells):
    grips, sides = [], []
    reached = {0}
    for i, j in combinations(range(len(cells)), 2):
        a,b = cells[i], cells[j]
        lo = [max(a[k],b[k]) for k in (0,1)]
        hi = [min(a[k]+a[k+3],b[k]+b[k+3]) for k in (0,1)]
        size = [u-v for u,v in zip(hi,lo)]
        if min(size) > 0:
            assert a[2] != b[2]
            if abs(a[2]-b[2]) == 1:
                grips.append((i,j) if a[2] < b[2] else (j,i))
        elif a[2] == b[2] and min(size) == 0 and max(size) > 0:
            axis = size.index(0)
            left, right = (i,j) if a[axis] < b[axis] else (j,i)
            cx,cy = [(u+v)/2 for u,v in zip(lo,hi)]
            sides.append((left,right,axis,cx,cy,max(size)/2))
    while True:
        before = len(reached)
        for i,j in grips:
            if i in reached or j in reached:
                reached.update((i,j))
        if before == len(reached):
            return grips, sides, before == len(cells)


def verify_small(path, archive, upstream):
    """Compare every connected layout that fits in the unmodified Assembly class."""
    import numpy as np
    from csse_robricklab.bricks import RED, Brick
    from csse_robricklab.mechanics import Assembly, BRICKSIM
    from csse_robricklab.structure import Placement

    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    count = 0
    for (name, cells), row in zip(layouts(archive, upstream), rows, strict=True):
        assert name == row["entry"]
        if len(cells) > 30 or row["connected"] == "0":
            continue
        # Placement needs nonnegative grid positions. Translate every cell together.
        dx, dy = cells[0][:2]
        parts = [Placement(Brick(a, b, RED.color), x-dx, y-dy, z) for x,y,z,a,b in cells]
        w = Assembly(parts, config=BRICKSIM)
        assert len(w.groups) == 1 and len(w.engaged) == int(row["vertical_pairs"])
        load = np.zeros((len(parts),6))
        load[:,2] = w.mass*9.8
        _, reactions, error = w.components[0].evaluate(load, np.eye(3))
        if error:
            assert row["current"] == "unknown", (name,error)
        else:
            v = max(r.relaxation for r in reactions.values())
            assert row["current"] == ("hold" if v <= .001 else "overload"), name
        count += 1
    print(f"Verified {count} connected layouts against the unmodified Assembly static calculation")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--upstream", type=Path, default=HERE.parents[2] / "BrickSim")
    parser.add_argument("--verify", action="store_true", help="check the existing CSV without rebuilding")
    if not __debug__:
        parser.error("Use normal Python so the consistency checks are active")
    args = parser.parse_args()
    if args.verify:
        return verify_small(args.out / "catalog.csv", args.archive, args.upstream)
    args.out.mkdir(exist_ok=True, parents=True)
    rows, payload = [], []
    for idx, (name,cells) in enumerate(layouts(args.archive, args.upstream)):
        grips, sides, connected = contacts(cells)
        rows.append([name,len(cells)-1,len(grips),len(sides),int(connected)])
        if connected:
            payload.append((idx,len(cells),len(grips),len(sides)))
            payload.extend(cells + grips + sides)
    print(f"{len(rows)} small entries. {sum(r[-1] for r in rows)} connected layouts.", flush=True)
    data = "".join(" ".join(map(str,row))+"\n" for row in payload)
    result, = readout("catalog.cpp",data)
    for index,*fields in csv.reader(result.splitlines()):
        assert len(fields) == 6 and len(rows[int(index)]) == 5
        rows[int(index)].extend(fields)
    with (args.out / "catalog.csv").open("x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["entry","bricks","vertical_pairs","side_pairs","connected",
                         "current","extra_grip","utilization","with_sides","extra_grip_sides","utilization_sides"])
        for row in rows:
            if not row[4]:
                row.extend(["disconnected","",""]*2)
            assert len(row) == 11
            writer.writerow(row)


if __name__ == "__main__":
    main()
