"""Repeat both overhang sweeps by calling the same solver from Python."""

import argparse
import csv
from pathlib import Path
import sys

from build_solver import HERE, ROOT, build_python
from verify import LIMITS, MASSES, REFERENCE, verify

OUTPUT = HERE / "outputs/python"
COLUMNS = (
    "profile", "mass_g", "arm_mm", "stable", "converged", "normal_converged", "certified",
    "utilization", "relaxation", "residual", "unbalanced", "peak_axial_N", "peak_lateral_N",
    "vertical_error_N", "moment_error_Nmm", *(f"axial{i}" for i in range(6)),
)


def run(directory: Path):
    if directory.resolve() == REFERENCE.resolve():
        raise ValueError("Choose an output folder separate from the saved results")
    # Load the module built in this checkout, even when using system Python.
    if str(ROOT / "src") not in sys.path:
        sys.path.insert(0, str(ROOT / "src"))
    from csse_robricklab.mechanics import OverhangSolver

    directory.mkdir(parents=True, exist_ok=True)
    with (
        (directory / "sweep.csv").open("w", newline="") as stream,
        (directory / "geometry.txt").open("w") as log,
    ):
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(COLUMNS)
        for profile in LIMITS:
            solver = OverhangSolver(profile)
            log.write(solver.describe())
            for mass in MASSES:
                r = solver.solve(mass, arm_mm=20)
                values = (mass, 20, r.stable, r.converged, r.normal_converged, r.certified,
                          r.utilization, r.relaxation, r.residual, r.unbalanced, r.peak_axial_n,
                          r.peak_lateral_n, r.vertical_error_n, r.moment_error_nmm, *r.axial_n)
                writer.writerow([profile, *(format(v, ".14g") for v in values)])

    if (directory / "geometry.txt").read_text() != (REFERENCE / "geometry.txt").read_text():
        raise ValueError("Contact positions or starting forces differ from the saved setup")
    verify(directory)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="reuse the existing Python build")
    if not parser.parse_args().check:
        build_python()
    run(OUTPUT)
    print(f"Python results in {OUTPUT}")
