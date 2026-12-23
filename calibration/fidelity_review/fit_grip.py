"""Fit one effective grip to bracketed two-stud overhang trials. See lab.md for limits."""

import argparse
from collections import defaultdict
import csv
from functools import lru_cache
import math
from pathlib import Path
from statistics import mean

from probe import boundary


def read_trials(path):
    ids, seen = {}, set()
    rows = {"fit": [], "test": []}
    with path.open(newline="", encoding="utf-8-sig") as file:
        for i, row in enumerate(csv.DictReader(file), 2):
            trial, split, lower, upper = [row[k].strip() for k in ("trial", "split", "lower_id", "upper_id")]
            if (not trial or trial in seen or split not in rows or not lower or not upper or lower == upper):
                raise ValueError(f"Check IDs and split on line {i}")
            seen.add(trial)
            for brick in (lower, upper):
                if ids.setdefault(brick, split) != split:
                    raise ValueError(f"Brick {brick} appears in fit and test")
            mass, arm, hold, fail = [float(row[k]) for k in ("upper_g", "arm_mm", "hold_g", "break_g")]
            if not (1 <= mass <= 4 and 10 <= arm <= 23.5 and 0 <= hold < fail and math.isfinite(fail)):
                raise ValueError(f"Check units or bracket on line {i}. See lab.md for the supported fixture")
            rows[split].append((trial, (lower, upper), mass, arm, hold, fail))
    if not rows["fit"]:
        raise ValueError("Provide at least one measured fit bracket. The template is empty")
    return rows


@lru_cache(maxsize=16384)
def predict(mass, arm, preload):
    return boundary("fit", mass_g=mass, arm_mm=arm, preload=preload)["last_hold_g"]


def score(rows, preload, report=False):
    # A pass at the measured breaking mass is a false hold. Resolution is 0.001 g.
    by_pair = defaultdict(list)
    false_holds = inside = 0
    for trial, pair, mass, arm, hold, fail in rows:
        p = predict(mass, arm, preload)
        by_pair[pair].append(max(hold-p, 0., p-fail+.001 if p >= fail else 0.))
        false_holds += int(p >= fail)
        inside += int(hold <= p < fail)
        if report:
            result = "too weak" if p < hold else "false hold" if p >= fail else "inside"
            print(f"  {trial}  predicted {p:.3f} g  observed [{hold:g}, {fail:g}) g  {result}")
    error = mean(mean(v) for v in by_pair.values())
    if report:
        print(f"  {len(by_pair)} pair(s), {len(rows)} brackets, {inside} inside, "
              f"{false_holds} false holds, mean miss {error:.3f} g (equal weight per pair)")
    return error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    if not __debug__:
        parser.error("Use normal Python so the numerical checks are active")
    try:
        rows = read_trials(parser.parse_args().csv)
        grid = {k / 20: score(rows["fit"], k / 20) for k in range(50, 91)}
        best = min(grid.values())
        ties = [x for x in grid if math.isclose(grid[x], best, rel_tol=0, abs_tol=1e-9)]
        choice = min(ties, key=lambda x: (abs(x - 3.5), x))
        print(f"Equally good grid settings (N) {ties}")
        print(f"Chosen effective preload {choice:.2f} N at fixed friction 0.20. "
              f"Nominal grip per point {choice*.2:.3f} N")
        if 2.5 in ties or 4.5 in ties:
            print("Warning — optimum touches the search boundary. Check the fixture and model.")
        for label, trials in rows.items():
            if not trials:
                print("No held-out trials. Fit only.")
                continue
            for name, setting in (("original", 3.5), ("fitted", choice)):
                print(label, name)
                score(trials, setting, report=True)
    except (ValueError, KeyError, TypeError, OSError, AssertionError, RuntimeError) as exc:
        parser.error(str(exc) or "Unresolved calculation. No valid fit")


if __name__ == "__main__":
    main()
