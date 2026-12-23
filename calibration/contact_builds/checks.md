# Checks and additional findings

[Start here](README.md) · [Settings used for the pier study](settings.json) · [Raw results](study.csv) · [How to record a placement](record.md)

On 22 December 2026 I checked the existing project **before editing the simulator**. I then repeated the checks with the new experiments. I used the local project based on `b9e5427`, Python 3.10, MuJoCo 3.4.0, NumPy 2.2.6 and the existing native solver. The installed [BrickSim source](https://github.com/intelligent-control-lab/BrickSim/tree/f8521493083f5d17942f0acff7d33564ded8b846) stayed unchanged.

**Final result — 184 tests passed, zero skipped.** The original 162 tests still pass. The 22 new tests cover measured contact, pickup correction, shared builds, wrong connections and recovery. The strength sweep again matched all 10,214 cases and 42 selected rows.

## Before and after

| Check | What I observed |
|---|---|
| Baseline | All 162 tests passed before implementation. The saved strength sweep passed 10,214 cases and 42 selected rows. |
| Old commands | The jaws passed with 0.467 N. The pad could attach across a 0.309 mm gap with zero support force. |
| New pair mode | A real hover at 2 mm failed to join. A 0.34 mm command now reaches the new top layer. The resulting push of 1.013 N explains why it can join. |
| Original checker | All 12 archived decisions matched, including accepted offsets, times and forces. Six cases use the bare support as a control. Six use the added contact layer. |
| Pickup correction | A 4 mm pickup error gave a 3.973 mm miss. One exact reading reduced it to 0.034 mm. With 3 mm added sensor error the miss was 2.974 mm. |
| Persistent jaws | Both pier orders gave four joints. The beam had four matching studs per end. The final groups contained all four parts. The shared suction version also joined both ends. |
| Recovery | A wrong eight-stud joint was detected, manually detached and corrected by the fingers. Restoring a saved wrong build retained its 8 mm offset. |
| Repetition | Six selected cases repeated exactly at the precision of the saved CSV, including slide, push, timing, outcome and the observed column. |
| Four lessons | 12–15 ran to completion in separate local Jupyter kernels. Clean notebooks contain no saved output. |

The baseline took 137.22 s. The last full run took 248.26 s on a shared machine. These timings include different numbers of tests and changes in server load. A previous run exposed the rollback issue described below. An intermediate rerun ended early with a termination signal. The final run completed normally.

The old commands still use the original teaching rules. In the two-brick comparison only the contact mode adds a top box and requires a push. For the shared bridge and the study, I also chose the `BRICKSIM` masses and full face dimensions.

## What the pressure tests revealed

Read the first 24 rows in [study.csv](study.csv) as a set of deliberate challenges. Each starts from the same saved scene with a fixed base and one red pier. The 1 N test has four correct seats, two missed seats and two strong wrong seats. In the other 16 tests the outside of the fingers met an obstruction. The controller paused with the hand in place. These attempts did not complete withdrawal. There were no unresolved strength checks.

The last six rows change how quickly the robot presses and how soft the top box is. The commanded distance is 2.2 mm. Shorter duration means a faster command. The contact response setting is the time given to the top box in MuJoCo. Larger means softer here. Each cell below gives **time from first touch to a good press** and **gap between brick bodies at that moment**.

| Top box setting | 0.2 s command | 0.8 s command |
|---|---|---|
| 3 ms | 16 ms · 1.561 mm | 77 ms · 1.515 mm |
| 5 ms | 24 ms · 1.484 mm | 106 ms · 1.425 mm |
| 10 ms | 43 ms · 1.278 mm | 166 ms · 1.210 mm |

**All six joined.** The gap at detection changed by 0.35 mm and the wait changed by 150 ms. A pass by itself cannot tell us whether the push feels right. Record force, distance and time in the physical trial. A single qualifying step is enough for the current model.

## Other checks that changed the implementation

- **One click, two supports.** One qualifying contact can join two groups. We include all compatible face overlaps at once. There is no second press requirement on the other end of the beam. Two bricks occupying the same cell and two separately fixed groups are rejected.
- **Unexpected support.** In a separate fixture I moved a loose part over an unplanned support and turned it 90°. The strength check used the newly observed eight-stud joint. The design check flagged the extra joint. The measured marker now turns with the body in the two-brick replay as well.
- **Tilt and shape order.** Rotating a pair together by 30° left the relative tilt near zero. Reversing the shape order and normal returned the same reading. The contact box has zero mass. The pair's mass and resistance to rotation stayed unchanged.
- **Open joints only.** A partly built stack originally left an extra 1.7 mm gap above an already seated layer. A loose part could fall into the press. The start height now counts loose interfaces only.
- **Several changes at once.** A 3 N press on a top brick broke a lower overhang and made a new joint in the same step. Removing one beam joint while the rest stayed together still failed the complete design check.
- **Conservation check.** Two freely moving bricks squeezed together by equal opposing forces preserved their combined velocity after accounting for gravity. A stationary, unloaded release settled by about 0.007 mm. These cover two simple cases. Rapid impacts need further testing.
- **Recovery.** A checkpoint restores the clock, finger force limits, targets, active links, actual offsets, temporary collision exclusions, release history and attempted parts. An older test that forces a failure during a connection change caught a regression in the restore call. The fix keeps its original call pattern.
- **Before lifting.** Missing, tilted and unreachable stock now stop the move. The test removes the part below the table, tilts it by about 11° or moves it beyond the arm's reach. In all three cases the arm stays still.

## Repeat the checks

After [setup](../../README_INSTALL.md), run one command at a time from the project root. Numerical work here used one low-priority logical CPU, one numerical thread and no GPU. The notebooks below use local Jupyter kernels. The older graphical lessons and an Isaac Sim application were left closed.

```bash
./lab solver --check
./lab test -q -rs
./lab python tests/run_notebook.py 12 13 14 15
./lab python calibration/contact_builds/compare.py
./lab python calibration/contact_builds/study.py --settings
./lab python calibration/contact_builds/study.py --short
```

With a fresh checkout, build the optional solver using `./lab solver` first. The [build notes](../fidelity_review/reproduce.md) describe compiler requirements. A full study runs the arm 30 times. To repeat it, omit `--short` and redirect the output to a new CSV. Compare the columns with [study.csv](study.csv). The [settings file](settings.json) lists the defaults. Each row overrides the five named inputs. The original source revision is the parent of the local work. The local edit flag is intentional.

## Where the four priorities live

The [written plan](../fidelity_review/plan.md) starts with fixed references. The teaching sequence introduces those settings where you use them.

| Written priority | Implementation | Practice |
|---|---|---|
| 1 · Fix the reference and record the run | [Resolved settings and step log](../../src/csse_robricklab/mechanics/recording.py), [reference values](record.md), [repeatable study](study.py) | 12 and 14 |
| 2 · Detect the press | [Contact shapes](../../src/csse_robricklab/scene.py), [press detector](../../src/csse_robricklab/joining.py) and [12 reference cases](compare.py) | 12 |
| 3 · Change the build during motion | [Connected groups](../../src/csse_robricklab/mechanics/seating.py), [world and checkpoints](../../src/csse_robricklab/mechanics/multibrick.py) | 14 and 15 |
| 4 · Grip, correct, check and retry | [Grasp reading](../../src/csse_robricklab/gripper.py), [motion and stops](../../src/csse_robricklab/mechanics/manipulation.py), [design check](../../src/csse_robricklab/mechanics/verification.py) | 13–15 |

The [pair tests](../../tests/test_joining.py), [measurement tests](../../tests/test_grasp_offset.py) and [shared scene tests](../../tests/test_contact_build.py) are executable examples. The earlier [physical guide](../fidelity_review/lab.md) explains how to measure your parts. None of the counts here estimates real-world accuracy.
