"""Optional one-core C++ readout of solver sag and an isolated side-contact comparison."""

import argparse
import csv
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import mujoco as mj

HERE = Path(__file__).resolve().parent
CAL = HERE.parent
sys.path[:0] = [str(CAL / "overhang"), str(CAL.parent / "src")]
from build_solver import CACHE, eigen_headers
from csse_robricklab.bricks import RED
from csse_robricklab.mechanics import Assembly, BRICKSIM
from csse_robricklab.structure import Placement


def readout(program="diagnostic.cpp", data=None):
    # Build an independent diagnostic only. The project module stays untouched.
    header = (CAL / "bricksim/component.hpp").read_text()
    marker = "    int point_count() const"
    if header.count(marker) != 1:
        raise RuntimeError("Review accessor location against this checkout")
    header = header.replace(marker, "    const BreakageSolver& readout() const { return solver_; }\n" + marker)
    CACHE.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as folder:
        tmp = Path(folder)
        (tmp / "component_view.hpp").write_text(header)
        eigen = eigen_headers(tmp)
        binary = tmp / "readout"
        subprocess.run([os.environ.get("CXX", "g++"), "-std=c++23", "-O1", "-march=x86-64-v3",
                        "-DNDEBUG", "-I", eigen, "-I", CAL / "bricksim", "-I", tmp,
                        HERE / program, "-o", binary], check=True)
        return subprocess.check_output([binary], text=True, input=data).strip().split("\n\n")


def weld_sag(n):
    w = Assembly([Placement(RED, 2*i, 0, i) for i in range(n)], config=BRICKSIM, timestep=.0005)
    w.model.opt.gravity[2] = -9.8
    # Deliberately measure the motion constraints only. No decisions or graph edits.
    values = []
    for _ in range(2):
        mj.mj_step(w.model, w.data, nstep=200)
        assert not w.data.warning.number.any()
        values.append(1000*(w.design[-1, 2] - w.pose(n-1)[0][2]))
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    out = parser.parse_args().out
    out.mkdir(exist_ok=True, parents=True)
    stairs, sides, beams = readout()
    with (out / "beams.csv").open("x") as stream:
        stream.write(beams + "\n")
    with (out / "side_contact.csv").open("x") as stream:
        stream.write(sides + "\n")
    with (out / "sag.csv").open("x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        rows = csv.reader(stairs.splitlines())
        writer.writerow([*next(rows), "weld_100ms_mm", "weld_200ms_mm"])
        for row in rows:
            writer.writerow([*row, *weld_sag(int(row[0]))])


if __name__ == "__main__":
    main()
