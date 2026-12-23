"""Feed MuJoCo measurements to the installed BrickSim AssemblyChecker without loading Isaac Sim."""

import argparse
from pathlib import Path
import os
import subprocess
import sys
import tempfile
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from probe import ROOT, JawExperiment, JawStrategy, save
from csse_robricklab import scene
sys.path.insert(0, str(ROOT / "calibration/overhang"))
from build_solver import CACHE, REVISION, eigen_headers


def compile_checker(upstream, tmp):
    """Use checked-in source blocks, dropping module syntax. Do not edit the installed tree."""
    native = upstream / "native/modules/bricksim"
    sha = subprocess.check_output(["git", "-C", upstream, "rev-parse", "HEAD"], text=True).strip()
    if sha != REVISION:
        raise RuntimeError(f"Expected {REVISION}, found {sha}")
    subprocess.run(["git", "-C", upstream, "diff", "--quiet", "HEAD", "--", "native"], check=True)

    def block(path, start="namespace bricksim {", stop="} // namespace bricksim"):
        source = (native / (path + ".cppm")).read_text()
        return source.split(start, 1)[1].split(stop, 1)[0].replace("export ", "")

    checker = block("physx/assembly")
    header = "\n".join([
        "namespace bricksim {", block("core/units"), block("utils/c4_rotation"),
        block("utils/transforms", stop="static_assert("),
        block("core/parts", stop="// ==== Definition of Face"),
        # Only the returned offset and yaw are needed from the graph data structures.
        "struct ConnectionSegment { Eigen::Vector2i offset; YawC4 yaw; };",
        checker.split("struct AssemblyDetectionDebugInfo")[0],
        "class AssemblyChecker {" + checker.split("class AssemblyChecker {")[1], "}"])
    (tmp / "checker.hpp").write_text(header)
    binary = tmp / "checker"
    subprocess.run([os.environ.get("CXX", "g++"), "-std=c++23", "-O1", "-I", eigen_headers(tmp),
                    "-I", tmp, Path(__file__).with_suffix(".cpp"), "-o", binary], check=True)
    return binary


def replay(checker, cap, press, bias, yaw):
    """Keep the original controller. Never commit a connection from this diagnostic."""
    add = scene.add_brick

    def add_cap(world, name, brick, center, **kwargs):
        body = add(world, name, brick, center, **kwargs)
        if cap and name == "support":
            ET.SubElement(body, "geom", name="cap", type="box", mass="0", solref=".005 1",
                          size=".0159 .0079 .00085", pos="0 0 .00565")
        return body

    with patch.object(scene, "add_brick", add_cap):
        trial = JawExperiment()
    m = trial.model
    a, b = m.geom("cap" if cap else "support").id, m.geom("piece").id
    original = mj.mj_step
    stage, history, times = [""], [], []

    def step(model, data, nstep=1):
        if stage[0] != "transfer":
            return original(model, data, nstep=nstep)
        assert nstep == 1
        t = data.time
        original(model, data)
        force = np.zeros(3)
        for k, contact in enumerate(data.contact):
            i, j = contact.geom
            if (i, j) not in ((a, b), (b, a)) or contact.efc_address < 0:
                continue
            wrench = np.empty(6)
            mj.mj_contactForce(m, data, k, wrench)
            force += (1 if j == a else -1) * contact.frame[:3] * wrench[0]
        if force[2] < 0:
            piece = data.body("piece")
            history.append([*(piece.xpos-data.body("support").xpos), *piece.xquat, *force])
            times.append(t)

    def mark(name, model, data):
        stage[0] = name

    with patch.object(mj, "mj_step", step):
        result = trial.run(JawStrategy(press_mm=press, place_mm=bias, yaw_deg=yaw), checkpoint=mark)
    assert not trial.data.warning.number.any() and history
    payload = "".join(" ".join(map(str, row)) + "\n" for row in history)
    answers = subprocess.check_output([checker], input=payload, text=True)
    rows = np.array([list(map(float, s.split())) for s in answers.splitlines()])
    assert rows.shape == (len(history), 8)
    hits = np.where(rows[:, 0] > 0)[0]
    k = hits[0] if hits.size else None
    h = rows[k] if k is not None else [None]*8
    return dict(model="cap" if cap else "body surrogate", press_mm=press, bias_mm=bias, yaw_deg=yaw,
                original_outcome=result.outcome if not cap else None,
                peak_no_new_joint_N=rows[:, 3].max(), candidate=bool(hits.size),
                first_ms_since_contact=(times[k]-times[0])*1000 if k is not None else None,
                column=h[1], row=h[2], force_at_candidate_N=h[3], grid_error_mm=h[4],
                interface_z_mm=h[5], yaw_error_deg=h[6], tilt_deg=h[7])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--upstream", type=Path, default=ROOT.parent / "BrickSim")
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    CACHE.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=CACHE) as folder:
        checker = compile_checker(args.upstream, Path(folder))
        cases = [(.2, 0, 0), (.45, 0, 0), (.45, 1.5, 0), (.45, 3, 0), (.45, 8, 0), (.45, 0, 4)]
        save(args.out / "candidates.csv", (replay(checker, cap, *case)
                                           for cap in (False, True) for case in cases))


if __name__ == "__main__":
    main()
