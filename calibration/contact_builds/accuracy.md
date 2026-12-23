# How accurate should I expect the simulator to be?

**23 December 2026** · RoBrickLab `51e1880` · [BrickSim `f852149`](https://github.com/intelligent-control-lab/BrickSim/tree/f8521493083f5d17942f0acff7d33564ded8b846) · MuJoCo 3.4.0

**Use it to compare ways to pick, place and recover.** Expect the closest agreement on which studs joined given the same push and position. Have less confidence in exact forces, partially inserted bricks and structures that depend on sideways support.

## What 97.2% means

[Wen et al., revised Table II and Fig. 6](https://arxiv.org/pdf/2603.16853v2#page=6) tested whether 250 finished physical builds stood under their own weight.

| What happened on the table | BrickSim predicted standing | BrickSim predicted collapse |
|---|---:|---:|
| Stood | 232 | 0 |
| Collapsed | 7 | 11 |

- 243 of 250 predictions were correct. Always predicting standing would have scored 232/250, or 92.8%.
- Of the **18 actual collapses**, BrickSim caught **11 (61%)**. Of the **239 predicted to stand**, 7 fell (2.9%). The two percentages answer different questions.
- Suppose half your designs fall and the same two success rates apply. Overall agreement would be about **81%**. That is a worked example of how the mix matters. We do not know either rate for your hardware.
- A more cautious warning at 0.8 caught all 18 but falsely flagged 15 good designs. That is a screening score. [RoBrickLab's release rule](../fidelity_review/findings.md#why-the-same-solver-gives-different-strengths) uses a different quantity.

The [available catalog](../fidelity_review/results/evidence.json) lacks the individual physical outcomes. Multiplying a software agreement rate by 97.2% would have no statistical basis.

## Where the current implementation agrees

| Test | Result | What it establishes |
|---|---|---|
| [Archived original checker](compare.py) | 12/12 decisions matched on replay | Same joining decision for these inputs. Six use the stud surface and six are bare-box controls. Isaac Sim could generate different forces. |
| [Seated builds](accuracy.csv) | 51 intact, 5 released. All matched the local static calculation. | Two paths through the same strength model agree under gravity. |
| [Previous drops](../fidelity_review/results/drops_340.csv) | The bench and guitar split. The bookshelf stayed together. | Same broad outcomes as [BrickSim and the physical drops](https://arxiv.org/pdf/2603.16853v2#page=7). Three approximate designs, each simulated nine ways. |
| [Jaw tests](study.csv) | All 24 challenge cases lifted. Four finished correctly. | A lift alone gives a misleading score. The cases deliberately include weak grips and bad targets. |

I ran the 56 connected catalog entries that fit the 30-part limit. After removing repeated geometry there were **34 distinct layouts**. Four released. Adding side pressure in the [earlier experimental calculation](../fidelity_review/catalog.cpp) changed two of those four to holding. No physical verdicts are known for those cases.

## Two useful warnings from real bricks

**1. The model can miss the benefit of bracing.** In [Luo et al., Fig. 7](https://www.cs.columbia.edu/~yonghao/siga15/luo-Legolization.pdf#page=7), long bricks were joined end to end. I repeated the layout with a fixed three-stud support.

| First beam count that caused failure | Real build | Current MuJoCo | Experimental calculation with side pressure |
|---|---:|---:|---:|
| Connectors underneath | 5 | 5 | 5 |
| Connectors on top | 11 | 5 | 10 |

With the connectors on top, the lower edges can push against each other. The current model misses this support inside a connected group. These are reconstructions of a separate experiment. Matching the count also leaves room for error in which joint breaks first.

**2. Pulling force can be substantially underestimated.** I pulled a fully seated 1 × 4 straight up through its center. The [static limit](pull.csv) was **11.21 N**. With 0.25 ms simulation steps it held at 11.20 N and split at 11.2125 N. The [installed contact pattern](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/connections.cppm#L144-L150) gives four contacts per stud. Four studs × four contacts × 0.70 N gives about 11.2 N for this symmetric pull.

[Barančoková, 2024, Fig. 38 and Table 7](https://www.vut.cz/www_base/zav_prace_soubor_verejne.php?file_id=270094#page=46) reports three straight pulls for the 1 × 4 × 1 case. They ranged from **15.89 to 27.27 N**, averaging **22.13 N**. Our estimate is about 49% below that mean. The lab used taller gripping pieces, a glued adapter and a slow displacement test. Our model uses two regular bricks and a centered force. This independent comparison is a warning about the scale of the error. It cannot supply a correction factor for other bricks.

**Keep the forces separate.** A finger squeezes the side. A downward push triggers a simulated connection at 1 N. Pulling upward tests how firmly the joint holds. All three require separate measurements. [BrickSim itself](https://arxiv.org/pdf/2603.16853v2#page=7) skips partial insertion. Its [92.5% scripted result](https://arxiv.org/pdf/2603.16853v2#page=8) used a simulated Franka. The real UR5e success rate remains unknown.

## Repeat the checks

Use the [project setup](../../README_INSTALL.md), compiled solver and [downloaded catalog](../fidelity_review/reproduce.md). Run from the repository root. The scripts print CSV and leave saved results alone.

```bash
./lab python calibration/contact_builds/compare.py
./lab python calibration/contact_builds/accuracy.py --archive .cache/bricksim_dataset.tar.xz
./lab python calibration/contact_builds/accuracy.py --pull
```

- The catalog uses a fixed full-height 32 × 32 support. All joints start seated. The local static check uses 9.80 m/s². MuJoCo uses 9.81 m/s², 1 ms steps and the BrickSim preset. I stopped at the first release or 100 ms. The 50 ms wait explains the release times. This short test cannot detect slow failures. Identical part sizes and positions share a layout ID regardless of part numbering.
- Each pull starts from rest without gravity. After 60 ms I increased the centered force by 50 N per second. The two time steps check numerical sensitivity. The static check instead searches directly for the force limit. The included 2 × 4 result has no matching physical measurement here.
- I ran these checks on one low-priority CPU core. I did not launch Isaac Sim or operate a robot. The physical numbers come from the cited studies.

For the next physical check, repeat a centered 2 × 4 placement, a near miss and a one-stud offset with the same parts. Record slide during lift, push versus depth, which studs stayed joined after withdrawal and the pull needed to separate them. Test on fresh pairs after fitting. [Bench guide and measurement sheets](../fidelity_review/lab.md).
