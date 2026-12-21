# Does Phase 7 collapse like BrickSim?

**Phase 7.1 update** · [Optional BrickSim preset and 27 repeat drops](phase71.md). The results below describe the unchanged Phase 7 default and the earlier rule-only experiment.

**The two systems can produce similar pieces through different sequences of breaks.** In nine controlled load cases, the release rules agreed on the final groups in seven. They agreed on the sequence of releases in three. The physical drop tests remain unconfirmed for Phase 7.

[Release trials](results/release_trials.csv) · [Drop trials](results/drop_trials.csv) · [BrickSim video](https://intelligent-control-lab.github.io/BrickSim/resources/drop_tests.mp4) · [Broader comparison](../mujoco_vs_bricksim.md)

## Three kinds of evidence

| Evidence | What it can tell us |
| --- | --- |
| BrickSim's published video and paper | What happened to physical builds and in the authors' simulator. |
| Local drops using three similar designs | How far the current Phase 7 model gets under comparable conditions. The exact video builds and release poses are unverified. |
| Two release rules tested in MuJoCo | Which differences follow from the choice of joints and waiting time. The full Isaac Sim engine was outside this test. |

## 1. What happened in the published drops?

The authors dropped three builds onto a rigid table from roughly 15 brick heights. Their [project page](https://intelligent-control-lab.github.io/BrickSim/) reports the results. The [paper, Figure 7](https://arxiv.org/pdf/2603.16853v1#page=7) shows the comparison. I also checked the [original video](https://intelligent-control-lab.github.io/BrickSim/resources/drop_tests.mp4) at its on-screen times of 0.000, 0.217, 0.250 and 0.383 seconds.

| Build | Physical test | Authors' BrickSim run | Phase 7 candidate at a 0.125 ms step |
| --- | --- | --- | --- |
| Bench | Two pieces, near the middle of the seat | Two pieces in the same region | Stopped at 173.0 ms before any confirmed release. |
| Guitar | Neck and body separated | Neck and body separated | A grip at the neck released at the 171.375 ms check. Groups of 9 and 10 bricks formed. The next balance problem stopped the run at 177.5 ms. |
| Bookshelf | One piece | One piece | Stopped at 172.75 ms before any confirmed release. |

By the 0.383 s frame, the three outcomes are easy to see in both rows of the video. The two halves of the simulated bench still touch. The physical halves have moved farther apart.

The video establishes the visible split locations. It cannot resolve which internal grip failed first. The authors' **97.2%** result covers a separate static test of 250 structures. It gives no accuracy estimate for the order or timing of breaks.

### How the local drops were set up

The public release did not give me a verified mapping from the three video scenes to brick IDs. I selected close shapes from [StableText2Brick](https://huggingface.co/datasets/AvaLovelace/StableText2Brick/tree/fd4c7b12cf925325665b7d1117615a18f1296b7a/data) by their outlines, dimensions and visible features. Examples include the seat supports, the narrow guitar neck and the hole near the top of the bookshelf. These choices were made before testing their collapse.

| Candidate | Bricks | Width × depth in studs, then layers | Structure ID in the training data |
| --- | ---: | --- | --- |
| Bench | 30 | 18 × 4, 4 layers | `81392175-4d98-4df0-a11e-22642de22321` |
| Guitar | 19 | 6 × 2, 18 layers | `b5f7d1f1-8771-4314-bf3a-bf8145c344fa` |
| Bookshelf | 26 | 18 × 2, 9 layers | `61d58f67-bfac-4907-84fd-49342f9e13ef` |

Read the `bricks` entries in file order. Subtract the minimum grid coordinates. Swap X and Y, including the dimensions, if the build is deeper than wide. Use each row as one fully seated rectangular brick. Check that the starting assembly is connected. The bench and bookshelf are in training file 00000. The guitar is in file 00002.

Release each assembly from rest without a clamp. Put the lowest box corner 144 mm above a flat bench. This approximates 15 layers of 9.6 mm. Set gravity to 9.81 m/s². Keep the project's default joint and contact settings. Rotate the whole assembly about world Y before release.

- Bench angles were −7°, 0° and +7°. Bookshelf angles were −2°, 0° and +2°.
- Guitar angles were −92°, −90° and −88°. A rotation of −90° puts the neck horizontal.
- Each angle ran at steps of 0.5, 0.125 and 0.0625 ms. The target duration was 400 ms.

**All 27 runs stopped with an unbalanced load.** The guitar lost the same neck joint in all nine trials. The other 18 trials stopped before a break. A stopped trial cannot establish that the object survived. The angle and time changes test sensitivity. They do not represent 27 independent physical experiments.

### Why these runs stopped

The [balance check](../../src/csse_robricklab/mechanics/components.py) adds up forces and turning effects. During impact, the simulated brick centres can move slightly away from their planned positions. The check uses the planned distances. Even a small difference can change the total turning effect enough to stop the run.

For each baseline test I recalculated that total using the positions at the checked step. All values below are in N·mm. Smaller values mean closer balance.

| Group that stopped the test | Planned positions | Allowed maximum | Measured positions |
| --- | ---: | ---: | ---: |
| Bench | 0.03003 | 0.02743 | 0.000058 |
| Guitar neck | 0.01447 | 0.01290 | 0.000192 |
| Bookshelf | 0.04696 | 0.04098 | 0.000009 |

**A separate diagnostic** shifted each turning effect to the planned centre before passing it to the solver. It added the cross product of the position difference and force. The numerical limits stayed the same. The change was confined to a temporary copy.

At both 0.25 and 0.125 ms, the bookshelf reached 300 ms intact. The bench split into groups of 14 and 16. The guitar split into groups of 9 and 10. The latter two runs still stopped soon after the split. The position difference explains part of the issue. Further checks are needed after separation. These six rows are marked `moment shift diagnostic` in the [drop data](results/drop_trials.csv). They are excluded from the Phase 7 totals.

## 2. What changes if we use BrickSim's release code?

A grip connects two bricks. A group is a set of bricks joined through grips. Both methods check how much extra grip the structure would need to hold. Both use a strict limit of 0.001 in the source revision tested.

| Choice | Phase 7 | BrickSim revision f852149 |
| --- | --- | --- |
| Which grips release? | Release the worst overload per group. Include ties within 0.00000001. | Keep together every pair still linked through healthy grips. For the worst remaining overload, find the smallest set of overloaded grips that separates its ends. |
| Can one end of a bridge fail while the other end still connects it to the base? | Yes. A path through the other pier can survive. | The selector skips the overloaded end when a healthy path still connects its two bricks. |
| How soon can the next release happen? | After the next physics step. | The default wait is 50 ms for a group after its connections change. It can be adjusted. |
| What if a numerical check fails? | Pause and mark the trial incomplete. | The monitor skips a solve that fails to converge. It also exposes a separate warning setting for imbalance. The checks differ. |

Read the [Phase 7 selector](../../src/csse_robricklab/mechanics/failure.py), [BrickSim selector](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_selector.cppm#L83-L124), [choice of cuts](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_selector.cppm#L265-L297), [default settings](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L217-L234) and [monitor](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_monitor.cppm#L237-L257). These are source defaults. The exact settings used in the authors' video are unconfirmed.

### Nine controlled cases

I compiled the upstream C++ selection code from the revision used by this project. A small adapter supplied brick IDs, connected pairs and the calculated scores. It replaced module imports, the container interfaces and one range insertion with standard C++ equivalents. The selection calculations were unchanged. I reproduced the monitor's waiting rule separately. Both sides used the same MuJoCo motion, load instructions, strength calculation and balance checks.

| Test at 0.125 ms | Phase 7 | BrickSim selector with 50 ms wait | Same final groups? |
| --- | --- | --- | --- |
| Two studs, 82 g equivalent | Released at 0.7954 N | Same | Yes |
| Bridge, central pull toward 20 N | Both ends at 16.790 N | Same | Yes |
| Bridge, 24 mm right, toward 20 N | Right then left, at 10.525 and 10.562 N | Both together at 10.600 N | Yes |
| Bridge, 24 mm left, toward 20 N | Left then right | Both together | Yes |
| Bridge, 24 mm right, toward 10.60 N | Right then left | Both together near 10.574 N | Yes |
| Bridge, 24 mm right, toward 10.55 N | Both ends released in two steps | All grips stayed on | **No** |
| Six-brick staircase, push toward 0.35 N | Two releases 39 ms apart. Three groups. | One release. Two groups. | **No** |
| Ten bricks, lift crosspiece 8 | Two grips together. One loose crosspiece. | Same | Yes |
| Ten bricks, lift beam 5 | Four grips lost in two pairs | All four together | Yes |

Three different measures answer three different questions.

| Measure | Agreement |
| --- | ---: |
| Same bricks in each final group | 7 of 9 |
| Same grips chosen on the first overloaded sample | 4 of 9 |
| Same ordered sets of released grips, including which went together | 3 of 9 |

The counts stayed the same at 0.0625 ms. These are selected examples. Four are variations of the same off-centre bridge test. The counts measure consistency on this small set. They do not estimate real-world accuracy.

### Why the two disagreements matter

**An off-centre pull.** A pull toward 10.55 N overloads one end first. Phase 7 removes it. The other end then takes the load and fails. BrickSim's selector keeps the first end attached because the other path is healthy. The full pull ends before both ends qualify together. Turning off the waiting time makes no difference here.

**A staircase.** Both sides release joint 0–1 at the 25.5 ms check. Phase 7 loses joint 3–4 at 64.5 ms. Only 39 ms have passed. The second overload is gone by the time the 50 ms wait ends. Removing that wait reproduces both releases. Across all nine tests, the no-wait version matches eight final groupings and four sequences.

### Reading the data

The [54 load trials](results/release_trials.csv) cover nine inputs, two time steps and three rules. Each starts after 50 ms of settling. Positive targets push down. Negative targets pull up. The force rises smoothly over 100 ms, or 80 ms for the staircase. The test stops loading when the loaded brick loses its path to the clamp. The staircase keeps loading through the split. Each run follows motion for another 160 ms after the scheduled ramp.

Times in the release columns are the start of the checked step. A release takes effect one step later. A vertical bar separates events or groups. A space separates pairs that were lost together, or bricks in the same group. The last groups of an incomplete run are provisional.

All local measurements used Windows, Python 3.12.4, MuJoCo 3.2.0 and NumPy 1.26.4. WSL access was denied. The Windows build of the pinned MuJoCo 3.4.0 failed to initialise reliably. No project simulation code or tolerances changed.

## What to verify next

First check how the load and its turning effect move between measured and planned positions, especially just after a split. Then rerun the three drops with the authors' exact build files and starting poses. Record the first lost grip, the order of later releases, each final group and where it lands. Those checks can distinguish a similar-looking collapse from the same physical prediction.
