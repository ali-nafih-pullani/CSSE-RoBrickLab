"""Verify what is shared and what data exist. Read-only, no Isaac Sim or network needed."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]


def sha(data):
    return hashlib.sha256(data).hexdigest()


def source(tree):
    return subprocess.check_output(["git", "-C", tree, "rev-parse", "HEAD"], text=True).strip()


def solver(path):
    code = path.read_text().split("class BreakageSolver {", 1)[1].split("\n};", 1)[0]
    return "class BreakageSolver {" + code + "\n};\n"


def catalog(path):
    # Read only the pinned catalog. Never unpack the archive or deserialize its arrays.
    with tarfile.open(path, "r|xz") as tar:
        for entry in tar:
            if entry.name.removeprefix("./") == "data/lego/data/simulator_testset/dataset.json":
                if not entry.isfile() or entry.size > 20000000:
                    raise ValueError("Unexpected catalog")
                items = json.load(tar.extractfile(entry))
                rows = [r for cat in items.values() for case in cat.values() for r in case.values()]
                return dict(archive_sha256=sha(path.read_bytes()), entries=len(rows),
                            fields=sorted({key for row in rows for key in row}),
                            gt_stable=sum(r.get("gt_stable") is not None for r in rows),
                            up_to_50=sum(r["num_bricks"] <= 50 for r in rows))
    raise ValueError("Missing simulator_testset/dataset.json")


def saved(directory):
    assembly = directory / "assembly-ytZbLNRW"
    joints = json.loads((assembly / "joints.json").read_text())
    suite = ET.parse(directory / "test-ouKuEiKz/tests.xml").getroot().find("testsuite")
    return dict(test_counts={k: int(suite.get(k)) for k in ("tests", "skipped", "failures", "errors")},
                expected_pairs=[[j["expected"][k] for k in ("stud_id", "hole_id")] for j in joints],
                matches=[j["matched"] for j in joints],
                joints_sha256=sha((assembly / "joints.json").read_bytes()),
                console_named_lines=[(i, s) for i, s in enumerate(
                    (assembly / "console.log").read_text().splitlines(), 1)
                    if s.startswith(("Timeout reached: pos_err=", "Final matching joints"))])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, default=ROOT.parent / "BrickSim")
    parser.add_argument("--archive", type=Path)
    parser.add_argument("--saved", type=Path)
    args = parser.parse_args()
    original = solver(args.upstream / "native/modules/bricksim/physx/breakage_solver.cppm")
    local = solver(ROOT / "calibration/bricksim/solver.hpp")
    report = dict(robricklab=source(ROOT), bricksim=source(args.upstream), same_class=original == local,
                  class_sha256=sha(local.encode()), lines=len(local.splitlines()))
    if args.archive:
        report["catalog"] = catalog(args.archive)
    if args.saved:
        report["prior_runs"] = saved(args.saved)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
