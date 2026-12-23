# Build with the jaws and check the landing

**Start here for new gripping experiments.** The simulated fingers can lift, slip, miss and connect in the wrong place. The robot can build a small bridge in one scene. The result tells you **which studs actually joined** and whether they stayed in place after the hand left.

[Expected accuracy and physical comparisons](accuracy.md) · [What changed and how it was tested](checks.md) · [Settings and recording](record.md) · [Original review](../fidelity_review/README.md) · [Physical calibration](../fidelity_review/lab.md)

**Verified in MuJoCo 3.4.0.** All 184 tests passed. All four new notebooks ran in fresh kernels. The detector matched 12 archived BrickSim checker cases.

## Try it

Run from the [project folder](../../README.md) after setup. These examples run without a viewer.

```bash
./lab demo --tool jaws --mode contact --pick-mm 4
./lab demo --tool jaws --mode contact --pick-mm 4 --correct-grasp
./lab demo --tool jaws --mode contact --place-mm 8
```

Open one lesson at a time. Use **Shift + Enter** from the top. Lessons 14 and 15 need the optional solver. Run `./lab solver` once first. The earlier lessons keep their original defaults.

| Run | What to try | Simple guide |
|---|---|---|
| [`./lab notebook 12`](../../notebooks/12_contact_joining.ipynb) | Hover above the studs. Then press with the fingers. | [1 · Detect the press](01_join.md) |
| [`./lab notebook 13`](../../notebooks/13_grasp_offset.ipynb) | Pick up 4 mm off center. Measure where the brick sits in the hand. | [2 · Correct the grip](02_grasp.md) |
| [`./lab notebook 14`](../../notebooks/14_jaw_bridge.ipynb) | Build two piers and a beam. Move a push from the middle to the right. | [3 · Keep one scene](03_build.md) |
| [`./lab notebook 15`](../../notebooks/15_verify_build.ipynb) | Spot a wrong connection. Lift and place the same brick again. | [4 · Check and recover](04_verify.md) |

## What worked

- **Contact.** A pad that stopped 2 mm above the body made no connection. The centered jaws reached 1.012 N. The first qualifying push came 46 ms after touch.
- **Grip correction.** One simulated reading after lift reduced the 4 mm pickup case from a 3.973 mm landing error to 0.034 mm before seating. A 3 mm sensor error made it miss again.
- **Building.** The beam found both piers in either build order. The finished bridge had four connections and 24 matched stud pairs. The hand was free.
- **Scoring.** A pier 8 mm off target held firmly on the wrong studs. The checker caught it. After manual release the robot picked up the same loose pier and placed it correctly without rewinding.

![The red pier can hold eight studs in the wrong column.](studs.svg)

## A successful lift can still fail

In the [first 24 cases](study.csv) the same red pier went through three squeezes, four landing offsets and two press distances. **All 24 lifts and transfers worked. Only four placements passed.** The inputs deliberately include poor commands, so these counts cannot estimate the robot's usual success rate.

| Per finger | Reached the target area | Correct after withdrawal | What happened |
|---|---:|---:|---|
| 0.02 N | 8/8 | 0/8 | The pier moved in the grip. The fingers hit the support. |
| 0.10 N | 8/8 | 0/8 | The same stop occurred. A deeper command did not fix the slip. |
| 1.00 N | 8/8 | 4/8 | 0 and 1.5 mm worked. 3 mm missed. 8 mm joined one column over. |

The two press distances were 0.2 and 0.45 mm. At 1 N per finger the first good press stopped both commands early. On the weak pickups, the hand moved about 1.7–1.8 mm around the brick while pushing. The push through the studs stayed below 1 N. A force on the outside of the fingers cannot count as a click.

**Try next** — Compare a new grasp against these same cases. Save the settings and the failed attempts. After the easy bridge, try your own layout with more room around the fingers. Check `world.verify()` after the last move.

## Where the model stops

The stud surface is one thin box. Clicking in is a rule followed by a stiff link. The fingers and the force thresholds have not been calibrated on your hardware. The pickup reading is exact unless you add error. A manual disconnect removes a simulated joint. It does not measure a real pulling force.

The installed BrickSim comparison covers the [archived press decisions](compare.py) and the existing [strength tests](../overhang/README.md). No fresh Isaac Sim run or physical experiment was needed for these software checks. Side pressure inside a connected group, thin plates, automatic path planning around neighboring bricks and physical calibration remain separate work. See the [remaining priorities](../fidelity_review/plan.md#5--make-the-structure-carry-load-in-the-right-places).
