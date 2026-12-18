"""Check the reference sweep offline or compare a new run with it."""

import csv
import hashlib
import math
from pathlib import Path

REFERENCE = Path(__file__).resolve().parent / "results"
SWEEP_SHA256 = "1e64ffc91c4462c7087031fa996faf1a853ab7090881eba267d619bddf8def08"
# Last load needing no extra grip, first needing extra grip, last accepted, first rejected.
LIMITS = {
    "RoBrickLab": (80.955, 80.956, 81.043, 81.044),
    "BrickSim": (83.216, 83.217, 83.306, 83.307),
}
MASSES = [*range(106), *(mg / 1000 for mg in range(79500, 84501))]
EXAMPLES = (0, 40, 50, 60, 70, 80, 80.955, 80.956, 81, 81.043, 81.044, 81.05,
            82, 83, 83.216, 83.217, 83.306, 83.307, 84, 90, 100)
FLAGS = ("converged", "normal_converged", "certified")
EXACT = ("profile", "mass_g", "arm_mm", "stable", *FLAGS)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_rows(path):
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    for line, row in enumerate(rows, 2):
        for key in row.keys() - {"profile"}:
            row[key] = float(row[key])
            require(math.isfinite(row[key]), f"{path.name} line {line} has nonfinite {key}")
    return rows


def check_sweep(rows):
    require(len(rows) == len(LIMITS) * len(MASSES), "Wrong number of rows in sweep.csv")
    for i, row in enumerate(rows):
        tag = f"sweep.csv line {i + 2}"
        profile, step = divmod(i, len(MASSES))
        require(row["profile"] == tuple(LIMITS)[profile] and row["mass_g"] == MASSES[step]
                and row["arm_mm"] == 20, f"{tag} has unexpected profile, mass or distance")
        require(all(row[key] == 1 for key in FLAGS), f"{tag} has an unresolved solve")
        require(row["stable"] == (row["relaxation"] <= 0.001), f"{tag} has a wrong verdict")
        for key in ("vertical_error_N", "moment_error_Nmm", "unbalanced", "residual"):
            require(abs(row[key]) < 1e-8, f"{tag} has large {key}")
    for profile, expected in LIMITS.items():
        group = [r for r in rows if r["profile"] == profile]
        # Ignore numerical noise near zero when locating the first extra grip.
        bounds = (
            max(r["mass_g"] for r in group if r["relaxation"] <= 1e-8),
            min(r["mass_g"] for r in group if r["relaxation"] > 1e-8),
            max(r["mass_g"] for r in group if r["stable"]),
            min(r["mass_g"] for r in group if not r["stable"]),
        )
        require(bounds == expected, f"{profile} transition changed to {bounds}")
        print(f"{profile} needs extra grip between {bounds[0]:.3f} and {bounds[1]:.3f} g. "
              f"Last accepted {bounds[2]:.3f} g, first rejected {bounds[3]:.3f} g.")


def compare(actual, expected, label):
    for line, (row, ref) in enumerate(zip(actual, expected, strict=True), 2):
        require(row.keys() == ref.keys(), f"Column mismatch in {label}")
        for key, value in row.items():
            if key in EXACT:
                match = value == ref[key]
            else:
                match = math.isclose(value, ref[key], rel_tol=1e-7, abs_tol=1e-8)
            require(match, f"{label} line {line}, {key} differs ({value} vs {ref[key]})")


def verify(directory=REFERENCE):
    saved = REFERENCE / "sweep.csv"
    require(hashlib.sha256(saved.read_bytes()).hexdigest() == SWEEP_SHA256,
            "The original sweep.csv checksum has changed")
    rows = read_rows(directory / "sweep.csv")
    check_sweep(rows)
    if directory != REFERENCE:
        compare(rows, read_rows(saved), "sweep.csv")

    # Keep one row per selected mass, including both sides of each transition.
    lookup = {(r["profile"], r["mass_g"]): r for r in rows}
    selected = [lookup[profile, mass] for profile in LIMITS for mass in EXAMPLES]
    compare(selected, read_rows(REFERENCE / "selected.csv"), "selected.csv")
    if directory != REFERENCE:
        with (directory / "selected.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=selected[0], lineterminator="\n")
            writer.writeheader()
            for row in selected:
                writer.writerow({k: format(v, ".14g") if isinstance(v, float) else v
                                 for k, v in row.items()})
    print(f"Verified {len(rows):,} solves and {len(selected)} selected rows.")


if __name__ == "__main__":
    verify()
