# Can I trust RoBrickLab for my next build?

> This review records the baseline before the new contact and jaw experiments. See [the implementation, lessons 12–15 and updated results](../contact_builds/README.md). The original demos remain available.

**22 December 2026** · RoBrickLab `b9e5427` · [BrickSim `f852149`](https://github.com/intelligent-control-lab/BrickSim/tree/f8521493083f5d17942f0acff7d33564ded8b846) · MuJoCo 3.4.0

**Keep MuJoCo.** You can already compare pickup strategies, plan build orders and study loads on seated bricks. The strongest match is the calculation of how much a joint can carry. The largest gap for your work is deciding **whether the robot actually made the right joint**.

[Four-page illustrated guide (PDF)](quick-guide.pdf) · [What I measured](findings.md) · [What to change first](plan.md) · [Physical calibration](lab.md) · [Repeat the tests](reproduce.md)

| Your question | What you can trust today | Where to draw the line |
|---|---|---|
| Can the jaws lift and carry a brick? | Simulated contact, friction, slip and loss of grip | Absolute squeeze settings and success rates on hardware are unknown |
| Did the brick seat correctly? | The demo checks a planned pose and a simple rule | A pad placed a brick across a 0.309 mm gap with zero support force |
| Can I develop different builds? | Plan, check reach and compare small fixed designs | The persistent robot builder uses suction. A wrong connection or an unexpected support needs explicit detection |
| Will it break? | Useful for comparing loads in the tested shapes, especially the two-stud overhang | Adjacent bricks cannot brace each other sideways inside the current strength model |
| Can I train a robot? | Good starting point for scripted baselines and small tests | Fix the success signal, observations and speed before scaling up |

## Two results change the priorities

![The current collision box starts at the body. BrickSim uses a second box covering the studs.](figures/joining.png)

**Fix joining first.** Your default jaw press settled at **0.467 N** and passed. A stronger **1.053 N** press failed the demo's upper limit. The installed BrickSim checker requires at least **1 N** during contact. A temporary 1.7 mm contact layer let it detect the default press. Changing just the force setting would miss the geometry problem. [See the replay](findings.md#what-the-jaws-actually-did).

![The lower-connector build fails at five beams in each test. The upper one fails at five in the current calculation, ten with side pressure and eleven in a published physical test.](figures/beams.png)

**Add side contact before ranking braced builds.** In [Luo et al., Fig. 7](https://www.cs.columbia.edu/~yonghao/siga15/luo-Legolization.pdf#page=7), moving the connectors above the beams helped a lot. Your current calculation missed this benefit. A small isolated change recovered most of it. This earlier experiment is separate from the BrickSim benchmark. The green column is a proposed change. Across [209 other layouts with clear decisions](findings.md#does-side-support-matter-on-ordinary-layouts), adding side pressure changed only two verdicts.

## How close to the physical studies?

- **Strength calculation** — All 1,203 lines of the main solver class matched. All 10,214 saved load cases reproduced. These check the software against its own reference.
- **Real structures** — [Wen et al., revised Table II](https://arxiv.org/pdf/2603.16853v2#page=6) report 243/250 correct. They caught **11 of the 18** actual collapses. The [available catalog](results/evidence.json) lacks the individual real outcomes needed to score RoBrickLab. Its physical accuracy is **unknown**.
- **Drops** — With the optional `BRICKSIM` setting, all 27 runs reproduced. The bench and guitar split. The bookshelf stayed together. These are three approximate designs, each tried nine ways.
- **Robot** — The paper's robot success rates come from simulated Franka trials. A saved local Franka demo finished with 3 of 4 intended joints. Neither measures real UR5e performance.

![Reconstructed drop shapes. Final connected groups are shown in blue and orange.](figures/drops.png)

## First experiment to run

**Measure the brick after lifting.** I aimed 4 mm off center along its length. The robot still lifted it. Measuring its offset inside the jaws once and adjusting the wrist reduced the placement miss from **3.97 to 0.033 mm**. This is a [best-case trial with perfect sensing](findings.md#a-better-first-gripping-algorithm).

Pick a 2 × 4 with the jaws. Move it one stud off target. Press and let go. A joint one stud away can be perfectly strong and still ruin the build. Score the lift, the **actual** connected studs and the final design separately. Repeat with the correct target, a near miss and no press.

Use [the implementation plan](plan.md) to make those cases distinguishable. Use [the bench guide](lab.md) to learn the required forces. No robot, GPU job or new physical experiment was run for this review. The [test log and methods](reproduce.md) distinguish new CPU runs from prior recordings.
