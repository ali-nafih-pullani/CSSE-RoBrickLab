"""Watch the suction arm build the bridge from notebook 05."""

import argparse
from bisect import bisect_right

from csse_robricklab.assembly import Strategy
from csse_robricklab.bricks import Brick, HEIGHT, PITCH
from csse_robricklab.scene import PICK
from csse_robricklab.replay import Replay
from csse_robricklab.structure import Placement, placement_trial, supports


def plan(ties=(1, 5, 9)):
    """Notebook 05, steps 1–6, in placement order."""
    base = Brick(12, 6, ".08 .36 .8 1")
    pier = Brick(2, 4, ".9 .16 .08 1")
    beam = Brick(10, 2, "1 .66 .05 1")
    tie = Brick(2, 4, ".03 .64 .38 1")
    return [
        Placement(base, 0, 0, 0),
        *[Placement(pier, x, 1, level) for level in (1, 2) for x in (1, 9)],
        *[Placement(beam, 1, y, 3) for y in (1, 3)],
        *[Placement(tie, x, 1, 4) for x in ties],
    ]


def pickup_layout(parts):
    """Centre four rows of stock on the pickup side, in assembly order."""
    stock = parts[1:]
    rows = (stock[:4], stock[4:5], stock[5:6], stock[6:])
    gap = .012
    depths = [max(p.brick.rows for p in row) * PITCH for row in rows]
    y = PICK[1] + (sum(depths) + gap * (len(rows) - 1)) / 2
    pickups = []
    for row, depth in zip(rows, depths):
        widths = [p.brick.columns * PITCH for p in row]
        x = PICK[0] - (sum(widths) + gap * (len(row) - 1)) / 2
        for part, width in zip(row, widths):
            center = (x + width / 2, y - depth / 2, HEIGHT / 2)
            pickups.append((part.brick, center))
            x += width + gap
        y -= depth + gap
    return pickups


class Build:
    """One clock across the independent MuJoCo scenes for all placements."""

    def __init__(self, parts):
        self.clips = []
        self.starts = []
        self.duration = 0.
        pickups = pickup_layout(parts)
        for i, part in enumerate(parts[1:], 1):
            below = supports(parts[:i], part)
            if part.level >= 3 and len(below) != 2:
                raise ValueError(f"Move {i} needs two supports")
            name = ("Base", "Pier", "Pier", "Beam", "Tie")[part.level]
            label = f"{name}   level {part.level}   column {part.column}   row {part.row}"
            print(f"{i}/{len(parts)-1}   {label}   pairs {[n for _, n in below]}", flush=True)
            # The active brick becomes free at its own slot. All later bricks
            # remain on the bench at the same coordinates across scene changes.
            trial = placement_trial(parts[:i], part, pickup_center=pickups[i-1][1],
                                    waiting=pickups[i:])
            clip = Replay(trial, Strategy(), return_home=i < len(parts)-1)
            if clip.result.outcome != "assembled":
                raise RuntimeError(f"Move {i} failed: {clip.result.outcome}")
            self.starts.append(self.duration)
            self.clips.append((label, clip))
            self.duration += clip.times[-1]
        self.seek(0)

    def seek(self, seconds):
        self.time = min(max(seconds, 0.), self.duration)
        self.index = bisect_right(self.starts, self.time) - 1
        self.label, self.clip = self.clips[self.index]
        if self.time == self.duration:
            self.clip.seek("finish")
        else:
            self.clip.at_time(self.time - self.starts[self.index])

    def jump(self, delta):
        index = max(0, min(self.index + delta, len(self.starts)-1))
        self.seek(self.starts[index])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ties", nargs="+", type=int, default=[1, 5, 9],
                        help="crosspiece starting columns in assembly order")
    parser.add_argument("--check", action="store_true", help="simulate without opening a window")
    args = parser.parse_args()
    try:
        build = Build(plan(args.ties))
    except (ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    print(f"Assembled {len(build.clips)+1} bricks in {build.duration:.1f} simulated seconds.")
    if not args.check:
        if __package__:
            from .window import watch
        else:  # Running python visualization/bridge.py directly.
            from window import watch
        watch(build)


if __name__ == "__main__":
    main()
