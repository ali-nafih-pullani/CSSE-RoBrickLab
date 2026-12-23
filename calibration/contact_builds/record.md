# Record one build step

[Lessons and results](README.md) · [Study inputs](study.py) · [Press settings](01_join.md)

A result like “1 N worked” is hard to repeat. Did the finger squeeze with 1 N or did the brick push down with 1 N? Save both. Keep the failed attempts too.

## Pick the comparison first

| Setting | Brick size for a 4 × 2 | Mass | When the parts join |
|---|---:|---:|---|
| Original two-brick lesson | 31.8 × 15.8 mm | 2.32 g | Original teaching rule |
| Two-brick `contact=True` | 31.8 × 15.8 mm | 2.32 g | Measured press |
| Shared scene with `PHASE7` and jaws | 31.8 × 15.8 mm | 2.32 g | Measured press |
| Shared scene with `BRICKSIM` and jaws | 32 × 16 mm | 2.16 g | Measured press |

The two-brick experiment isolates the change to joining. For the reference mass table and full faces use the last row. The same sizes and masses feed the robot scene and the strength check. The model puts the balance point at the box center and computes resistance to rotation from a solid box. The stud layer adds no mass. These are assumptions until measured. No hardware preset is claimed.

All four rows have 8 mm pitch and 9.6 mm layers. For the contact runs the collision height above the body is 1.7 mm. The visible studs extend 1.8 mm. Gravity in motion is 9.81 m/s². The earlier reference [static sweep](../overhang/README.md) uses 9.80 m/s² for its BrickSim comparison. The grip calculation between studs uses friction 0.2 and a 3.5 N preload. The fingers use friction 1.2. These numbers serve different jobs.

## Keep a trace

Run from the project root after `./lab solver`. Use a fresh name each time. This writes a compressed text file, one line per sample, under the ignored `.cache` folder. Choose a separate experiment directory to keep long-term records.

```python
from pathlib import Path
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, BRICKSIM
from csse_robricklab.mechanics.recording import record_place

world = Assembly(span()[:2], robot=True, tool="jaws", config=BRICKSIM)
path = Path(".cache/experiments/first-pier.jsonl.gz")
move = record_place(path, world, 1)
print(move.outcome, move.pad_n, move.peak_n)
```

- The first line saves the project revision if available, local edit flag, MuJoCo version, part list, fixed parts, mass, balance point, resistance to rotation, gravity, contact rules, starting state and commands. Archive your local changes with the file if the edit flag is true.
- Each step saves start and end times, arm and finger commands, positions, speeds, opening, pad forces, movement inside the hand and pushes on other objects. It saves the moving bricks' speeds and total energy of motion in joules. Inspect the steps on either side of a join or break for a jolt.
- Each press includes the two orientations, relative position, contact locations and force directions. The reading belongs to the **start** of that step. The new connection appears at its **end**. Post-step positions and speeds include that step of motion.
- The last line has the outcome, verified joints and any breaks. A thrown error is recorded as an error. For your own noisy measurement pass `sensor=...`, describe it with `sensor_settings=...` and provide its `seed`. You set the random generator in that callback. The built-in reading is exact and uses no randomness.

```python
import gzip, json
with gzip.open(path, "rt") as stream:
    first = json.loads(next(stream))
    print(first["model"]["config"])
    for line in stream:
        row = json.loads(line)
        if row.get("joins"):
            print("Time", row["end_s"], "s")
            print("Push", row["joins"][0]["press"]["force_n"], "N")
```

## Change one setting

Pass `limits=Limits(press_s=.8)` to `place` or `record_place` for a slower last 2.2 mm command. Import `Limits` from `csse_robricklab.mechanics.manipulation`. Pass `cap_time_s=.010` when creating an `Assembly` for a softer contact layer. MuJoCo combines that time with the other surface's setting.

The defaults are 0.4 s for the last move, 0.2 mm extra travel and a 1 mm limit on that extra travel. The motion has a fixed end time including a settling interval. The controller stops the descent on a qualifying press or when a single support reaches 2 N. It pauses for 2 mm of slide, loss of a finger during carrying, or a 2 N obstruction during pickup or descent. These are software settings for comparisons. A discrete physics step can overshoot a stop value. They are unsuitable as real robot safety limits.
