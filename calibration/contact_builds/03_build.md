# 3 · Build with the fingers in one scene

[Open lesson 14](../../notebooks/14_jaw_bridge.ipynb) · [Run settings and logs](record.md) · [All four lessons](README.md)

A beam has two ends. If a pier is missing, the missing end must carry **zero** load. The plan cannot hold it up.

Run `./lab solver` once. In the project Python, try this small bridge.

```python
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, BRICKSIM
from csse_robricklab.mechanics.build import place

world = Assembly(span(), robot=True, tool="jaws", config=BRICKSIM)
for part in (1, 2, 3):
    result = place(world, part)
    print(part, result.outcome, sorted(world.engaged))
    if result.outcome != "assembled":
        break
```

1. The blue base is fixed. Two red piers and one yellow beam wait on the table. The same arm, fingers and loose parts stay in the scene. The jaws only hold the brick by friction.
2. The arm lifts 80 mm. It checks both fingers. The default move measures the brick and corrects its aim. To set your own grip, pass `strategy=JawStrategy(grip_n=1, correct=True)` from `csse_robricklab.jaw_assembly`.
3. Every millisecond the simulation checks the forces on existing joints. Then it looks for new ones. A good press joins the two groups. Each overlapping stud between them gets counted. The model rejects two bricks trying to occupy the same space.
4. The fingers open, lift away and wait another 0.1 s. The next move starts from there. Check [the result](04_verify.md) before continuing.

| Part | Studs that held after withdrawal | First qualifying push | Maximum movement inside the fingers during transfer and approach |
|---|---|---:|---:|
| Left pier | 8 on the base | 1.008 N | 0.096 mm |
| Right pier | 8 on the base | 1.014 N | 0.128 mm |
| Beam | 4 on each pier | 1.004 N on one pier | 0.111 mm |

**Finding** — Either pier can go first. Both orders ended with four connections. A single qualifying push on one pier joins the beam to both compatible supports. This follows the connected group rule. It does not show that each end separately experienced 1 N. The strength calculation uses all four joints. Three invisible links keep the four bodies moving together.

## What happens if something gives way?

The default pauses on the first overload. Call `world.start_collapse()` **before the first placement** to allow joints to break. The BrickSim preset waits 50 ms on a new group. A warning can occur during that wait. Inspect `world.first`, `world.failures` and `world.unresolved`. The controller pauses on a break or an incomplete check. A stopped hand may still hold the brick.

A released brick may still cover the studs. Turning the contact box back on immediately would push it up. The old pair must separate before that top can accept a new press. In a stationary test the center settled down about **0.007 mm** after release. In a separate test a 3 N press joined an upper brick while the lower overhang broke.

The simulation uses short, stiff links to bring the detected faces together. It leaves the positions and speeds alone at the instant of a change. The following motion can still add a short jolt. A free pair kept its combined speed apart from gravity in the centered test. This does not establish energy accuracy for all impacts.

The small bridge has finger clearance. Closely spaced beams may block the fingers. Try a different order or grip before assuming a larger plan will work. `robot=True, contact=True, tool="pad"` tests a suction pickup in the same scene. The older suction lessons keep their original behavior.
