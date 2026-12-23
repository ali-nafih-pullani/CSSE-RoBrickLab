# Evidence behind the verdict

[Overview](README.md) · [Changes](plan.md) · [Bench guide](lab.md) · [Methods](reproduce.md)

Three questions need different tests. **Does it lift?** Watch the fingers and the brick. **Does it join?** Check which studs actually engage. **Does it hold?** Apply a load after release. A pass at one stage tells little about the next.

## What the real studies establish

| Evidence | Result | Meaning for this project |
|---|---|---|
| [March preprint](https://arxiv.org/abs/2603.16853v1) | 150/150 stable-or-unstable calls | Earlier method and sample. Keep separate from the revision |
| [December revision, Table II](https://arxiv.org/pdf/2603.16853v2#page=6) | 232/232 standing builds and 11/18 collapses correct, up to 50 bricks | 97.2% overall. Saying “stands” every time would already get 92.8%. Missed collapses matter most |
| [More cautious cutoff, Fig. 6](https://arxiv.org/pdf/2603.16853v2#page=6) | At 0.8 the authors caught all 18 collapses but flagged 15 good builds too | Choose how costly each mistake is. Do not copy 0.8 into the release code |
| [Dynamic examples, Fig. 8](https://arxiv.org/pdf/2603.16853v2#page=7) | Three physical drops from about 15 brick heights. Bench and guitar broke, bookshelf survived | Good checks for the broad failure pattern. No distribution of measured impact forces or release times here |
| [Robot study, Table III](https://arxiv.org/pdf/2603.16853v2#page=8) | 200 simulated single-brick trials in Isaac Lab. Scripted Franka 92.5%, learned by imitation 39.5% | Different robot, controller, start poses and goal. No physical UR5e grasp rate |

The paper's ordinary MuJoCo example in [Fig. 2](https://arxiv.org/pdf/2603.16853v2#page=2) lacks this project's special joint calculation. It cannot settle how well RoBrickLab works.

I checked the [download used by the installed version](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/python/bricksim/structures.py#L41-L53). Of 3,358 catalog entries, 373 have at most 50 bricks. **Zero** have the `gt_stable` field that the [evaluation script](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/experiments/evaluate_stability.py#L470-L495) checks. A flag named `stable_with_plate` cannot be assumed to be a physical observation. The [archive inventory](results/evidence.json) identifies the file examined. I could not verify the exact 250 cases or their support conditions from these materials.

The [installed evaluation script](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/experiments/evaluate_stability.py#L420-L440) adds a 32 × 32 base by default. The [static tool](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/tools/static_solve.cpp#L156-L201) balances gravity at part 0 and rejects disconnected layouts. Physically, a fixed base can supply a turning force. A loose base can tip. Record the actual fixture before comparing verdicts.

## What the jaws actually did

![Support force versus commanded extra travel. The local acceptance band ends before BrickSim’s force criterion begins.](figures/press.png)

The [jaw experiment](../../src/csse_robricklab/jaw_assembly.py#L35-L126) squeezes the actual sides. It asks for an 80 mm lift, checks for at least 75 mm and checks both pads. It then measures the support once, after settling. “Overload” at this stage means the lesson rejected a press above 0.70 N. No structural failure calculation made that decision.

| Extra travel | Peak before decision | Settled | Jaw verdict | Native checker on the same body contacts¹ |
|---:|---:|---:|---|---|
| 0 mm | 0.040 N | 0.040 N | Too little | Below 1 N |
| 0.20 mm | 0.471 N | 0.467 N | Attached | No candidate |
| 0.30 mm | 0.699 N | 0.692 N | Attached | Below 1 N |
| 0.45 mm | 1.068 N | 1.053 N | Too much | Candidate after 94 ms |
| 0.70 mm | 1.781 N | 1.745 N | Pose error | Outside the replay set |

¹ The 0.20 and 0.45 mm rows used the original C++ decision code. “Below 1 N” follows directly from the measured peak. For the body-only replay I treated body contacts as possible stud contacts. Real BrickSim requires a designated top shape. This isolates the decision rule. [Jaw trials](results/jaws.csv) · [Trace](results/press_trace.csv) · [12 checker replays](results/candidates.csv)

### Why adding a contact surface matters

The local [scene](../../src/csse_robricklab/scene.py#L22-L36) draws 1.8 mm studs with collisions disabled. The [original model](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/usd/author.cppm#L208-L283) has a second box covering the whole top, 1.7 mm high. Loose bricks meet earlier. A seated layer is still 9.6 mm high.

- I added only this thickness over the local support in memory. At 0.20 mm travel the [original checker](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/assembly.cppm#L14-L140) proposed joining **46 ms** after first loaded contact. The force was 1.012 N. The faces were 1.465 mm apart.
- With a 0.45 mm press, 1.5 mm sideways error was accepted. A 3 mm error failed. An 8 mm error found the **next column**. A 4° turn also passed in the centered test. These are candidates, before any joint is applied.
- The [paper](https://arxiv.org/pdf/2603.16853v2#page=4) describes a vertical distance of 1.7 ± 1 mm. The installed code checks −5 to +1 mm **relative to 1.7 mm**, or −3.3 to +2.7 mm between interface planes. The lower limit accommodates numerical overlap. It is not a measured insertion depth.
- The local 0.45 mm body-only press had about **0.285 mm of box overlap** at rest. The paper's height rule would fail there. The code's wider lower limit explains the candidate.

The [contact callback](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/contact_callbacks.cppm#L164-L289) adds normal pushes for each matching pair, divides the accumulated push by step duration and checks the direction into the studs. MuJoCo's [contact force function](https://mujoco.readthedocs.io/en/3.4.0/APIreference/APIfunctions.html#mj-contactforce) already returns force. Dividing 1 N by a 0.001 s step again would give a spurious 1,000.

### Can it actually grip?

The moving brick weighs about 0.0228 N. For two ideal flat pads, available upward friction is roughly twice the per-finger squeeze times the pad friction factor. At 0.01 N and 1.2 this gives **0.024 N**. Almost no allowance remains for acceleration or tilt. At 0.02 N it gives **0.048 N**.

| Per-finger cap | Observed lift | Downward slip by transfer | Settled support | Outcome |
|---:|---:|---:|---:|---|
| 0.01 N | ≈0 mm | — | — | Lost grip |
| 0.02 N | 79.99 mm | 0.161 mm | 0.063 N | Lifted, press too weak |
| 0.10 N | 79.99 mm | 0.004 mm | 0.247 N | Attached |
| 1.00 N | 79.99 mm | 0.004 mm | 0.467 N | Attached |

The [fingers](../../src/csse_robricklab/gripper.py) have a 2–36 mm opening, limited actuator force, flat pads and resistance to twisting. A command limits the motor. Impact can give a different pad reading. The simulated cap is **per finger**.

- Reducing the [slip-suppression setting](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html#option-impratio) from 100 to 1 raised transfer slip from 0.004 to 0.040 mm. Support load fell from 0.467 to 0.317 N. Numerical settings affect the apparent grip.
- At a 1 N squeeze, changing the pad friction factor from 1.2 to 0.3 barely changed the result. Test near slip. Easy lifts hide parameter errors.
- At 1, 0.5 and 0.25 ms steps the default settled loads were 0.467, 0.473 and 0.476 N. A 0.49 mm command produced 0.521 mm actual error and failed. Use measured poses.
- One and eight planned studs both passed at about 0.46 N. The lesson cannot measure how insertion effort changes with stud count.

### A better first gripping algorithm

The [stock jaw controller](../../src/csse_robricklab/jaw_assembly.py#L79-L126) reads the true pickup site. It normally starts with perfect knowledge. I deliberately aimed off center, then tried a simple correction from the [Franka demo](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/demos/demo_assembly.py#L255-L255). After lifting, measure where the brick sits between the fingers. Shift the wrist target by the opposite amount.

| Pickup error | Lateral miss before the snap | With one measurement after lift |
|---|---:|---:|
| Centered | 0.037 mm | 0.033 mm |
| 1 mm along the long edge | 0.970 mm | 0.033 mm |
| 4 mm along the long edge | 3.969 mm | 0.033 mm |
| 8 mm along the long edge | 7.969 mm | 0.033 mm |
| 3 mm across the width | 0.118 mm | 0.034 mm |

The fingers tend to center the brick **across** its width. They leave most of the error **along** its length. All 13 starting positions lifted. The current press test passed in 5/13 original trials and 13/13 corrected trials. These [26 paired runs](results/pickup.csv) used hand-picked offsets, a fixed orientation and exact simulated positions. This measures the potential benefit of sensing. Repeat with camera noise and slip during transfer before estimating any real success rate.

The [robot scene](../../src/csse_robricklab/scene.py#L54-L79) compensates gravity and changes the arm's damping. Each [move](../../src/csse_robricklab/robot.py#L52-L77) interpolates joint angles and normally holds for another 0.55 s. A smooth joint motion can curve the tool path into a neighbor. Check actual tool clearance, tracking error and peak load during faster builds.

### The shortcut that matters for planning

[Pad pickup](../../src/csse_robricklab/assembly.py#L101-L145) switches on a software link when the pose fits. At a requested 0.34 mm early release it attached with a measured 0.309 mm gap and 0 N. [Manual connect](../../src/csse_robricklab/mechanics/multibrick.py#L180-L220) also accepted a stationary 0.34 mm gap with `BRICKSIM`. It rejected 0.36 mm. Useful for setting up fixtures, unsafe as a robot success signal. [Measurements](results/seating.csv)

[Notebook 05's builder](../../src/csse_robricklab/structure.py) freezes previous placements and uses one support as the snap target. [The persistent builder](../../src/csse_robricklab/mechanics/build.py) can connect a beam to several planned supports. It uses suction, checks loads and must stop building before progressive failure begins. The jaws still have a separate two-brick path. [The full bridge test](../../tests/test_multibrick.py#L221-L245) exercises 14 seated interfaces and nine motion links. It does not exercise a nine-step jaw build.

## Which part of BrickSim was transferred?

| Feature | Installed BrickSim | RoBrickLab |
|---|---|---|
| Entry to a joint | Physical contact, nearest 8 mm grid corner, nearest quarter turn, positive overlap, ≤2 mm sideways error, ≤5° each in tilt and turn, ≥1 N | Planned pair. Usually 0.5 mm sideways, 0.35 mm in height and 2° combined. Manual seating also checks relative speed |
| Other supports | One accepted contact can [induce all consistent joints](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/assembly_closure.cppm) between the two groups | Predetermined adjacent levels. Swapping dimensions can represent a layout. The [native adapter](../bricksim/contacts.hpp#L19-L24) accepts zero relative turn |
| Shape under load | A PhysX body per brick, with [a tree and extra links](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/physics_graph.cppm#L62-L70) to limit drift | One MuJoCo body per brick. Each group links to a central brick or clamp. The persistent path filters internal collisions |
| Load estimate | [Fit one group motion](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L941-L997) from all parts. Use change in momentum and outside pushes. Reuse solver state | [Same-step accelerations and forces](../../src/csse_robricklab/mechanics/multibrick.py#L294-L355), remove artificial links, use root orientation. Cache geometry, solve afresh |
| Grip and support | Stud contacts resist pulling and twisting. [Touching faces in all directions](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L733-L756) can push | Same central solver. [Component inputs](../bricksim/component.hpp#L48-L113) contain horizontal support faces only |
| Uncertain result | [Monitor](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_monitor.cppm#L203-L259) skips a failed solve. Some incomplete checks can still produce reported results | [Extra balance checks](../../src/csse_robricklab/mechanics/components.py#L126-L178). Progressive mode stops on errors. The two-brick [dynamic path](../../src/csse_robricklab/mechanics/dynamics.py) records unresolved steps and continues |
| Failure during building | [Breaks then new contacts](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/physics_graph.cppm#L322-L361) can change connections during motion | Inspect-first mode halts on overload. Progressive mode can split repeatedly but cannot rejoin until reset |

Both models simplify insertion to a change of state. Neither predicts a complete force-versus-depth curve, a jammed half-inserted stud or plastic damage.

Three different kinds of friction enter this problem.

- **Loose bricks** — The [upstream shape description](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/usd/author.cppm#L238-L279) writes static and sliding values of 0.5 and 0.4 for the body, 1.0 and 0.8 for the top. I read 1.0 for sliding on the local jaw scene's body and bench. Authored values alone cannot establish the combined friction in a running engine. Compare a tilted plane, a sliding brick and a small bounce with the same surfaces.
- **Finger pads** — The local pads set 1.2 for sliding and resist turning. Vary this with measured squeeze and jaw opening. The upstream Franka tool and these educational fingers differ.
- **Seated studs** — Both use 0.20 internally. This value applies to contact inside the joint. Changing it cannot fix a missed pickup.

Both use a centered [solid box approximation](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/brick_part.cppm#L287-L301) for resistance to rotation. A hollow brick with the right total mass can still spin differently. Measure rotation if throw, impact or twist becomes important.

## Why the same solver gives different strengths

[The numerical class](../bricksim/solver.hpp#L349-L1551) matches [upstream](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_solver.cppm#L433-L1635) after removing the module export. The surrounding code chooses the contacts, loads and release rule.

A stud touches the inner wall at several points. The nominal grip per point is 0.2 × 3.5 N = 0.70 N. Actual squeeze redistributes. In this [two-stud example](../overhang/results/geometry.txt) it ranges from 2.82 to 3.98 N before loading. Six points cannot simply be counted as a 4.2 N tip load. They must resist turning too.

The 0.70 N has a physical origin. [Luo et al., Appendix A](https://www.cs.columbia.edu/~yonghao/siga15/luo-Legolization.pdf#page=12) used 70 arrangements, three repeats and 10 g increments. Their combined estimate is about 0.702 N per contact point. It gives a starting value. The study does not report a measured 81.043 g breaking load for this fixture.

![The 20 mm load distance is measured from the right edge of the fixed brick.](figures/lever.png)

| One change from the local setup | Last accepted added mass |
|---|---:|
| Original 2.32 g brick, 31.8 × 15.8 mm, gravity 9.81 | 81.043 g |
| Only mass becomes 2.16 g | 81.108 g |
| Only gravity becomes 9.80 | 81.127 g |
| Only faces become 32 × 16 mm, still 20 mm past the edge | 83.157 g |
| Same larger faces and 2.16 g, gravity 9.81 as in the multi-brick preset | 83.221 g |
| All three changes, as in the BrickSim static profile | 83.306 g |

These are [local calculations](results/thresholds.csv). Most of the 2.263 g difference comes from the support geometry. Holding the distance from the edge fixed also shifts the load relative to the center by 0.1 mm. Holding the center offset at 11.9 mm instead gives 83.575 g for the faces-only change.

- Moving the load **0.5 mm** farther changes 81.043 to 79.066 g. A real 80 g trial could reverse with that small error. The last three decimals describe the search resolution.
- Raising either the friction factor or starting squeeze by 10% gives 89.241 g. The pairs 0.20 × 3.5, 0.25 × 2.8 and 0.175 × 4.0 all give 81.043 g here. One hanging test cannot identify them separately.
- Two scores matter. **Utilization** asks how close the busiest contact is to its limit. **Relaxation** asks how much extra grip the entire joint would need. [At both 50 and 80 g](../overhang/results/selected.csv), utilization rounds to 1 while relaxation is zero. The [installed static tool](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/tools/static_solve.cpp#L193-L200) checks relaxation against 0.001. At 81.043 g it is 0.000993. At 81.044 g it is 0.001005. A paper screening cutoff and a release decision serve different purposes.

## Two tests that expose missing behavior

### Bracing sideways

In the [earlier physical comparison](https://www.cs.columbia.edu/~yonghao/siga15/luo-Legolization.pdf#page=7), each long brick is 1 × 8. A 1 × 2 spans each seam. The first beam rests on three studs. With connectors above, the lower edges can press together as the row bends. With connectors below, the open side pulls apart.

![First failing beam count with and without side contact.](figures/beams.png)

I reconstructed the layout, held the first support fixed and added gravity. The current column uses RoBrickLab's vertical contact model with the BrickSim mass table and full faces. A temporary calculation inserted four push-only points per touching end face. It reused the same grip settings. Substituting the measured beam and connector masses in Luo's Table 1 gave the same first failing counts. [All lengths](results/beams.csv)

The remaining error matters. Above, the modified model failed one beam early at the base. Below, the model's largest overload was between the first connector and **first** beam. The reported failure was at the **second** beam. A worst score in a static calculation need not predict the first moving break. This is a reconstruction of another study that also supplied a grip estimate. Treat it as supporting evidence, not an independent BrickSim reproduction.

The [bench has 33 possible side pairs, bookshelf 13, guitar zero](results/geometry.csv). These are geometrical opportunities. Actual gaps may keep them apart. In a separate [symmetric squeeze test](results/side_contact.csv), a 1 N inward push on each neighbor sent 0.880 N through the side patch. Pulling outward sent zero. At 20 N inward the decision changed from overload to hold. These are virtual test loads only.

### Does side support matter on ordinary layouts?

I checked [all 373 small layouts](results/catalog.csv) in the download. With a fixed 32 × 32 base, 163 had disconnected parts. I left them out of the strength comparison. Of the 210 connected layouts, all had neighboring faces. This test uses the local numerical solver directly. It skips motion and robot placement.

| Under gravity | Layouts |
|---|---:|
| Both versions hold | 185 |
| Both versions overload | 22 |
| Current overload becomes hold with side pressure | 2 |
| Current result unknown, overload with side pressure | 1 |

Side pressure changed **2 of 209** clear decisions. Both builds had 27 bricks. The change in the highest utilization was at least 0.10 on 15 layouts. The long beam is a useful stress test. Its large effect is uncommon in this sample. **Keep jaw and joining work first.** Include side support before deciding which braced design is stronger. Only real outcomes can tell us whether the changes improved accuracy.

The current 30-part limit leaves room for 29 bricks plus the base. Only 97 of the 373 fit by count, including 56 connected layouts. For consistency both variants used a full-height fixed base. The [upstream importer](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/python/bricksim/topology/voxel_grid.py#L213-L255) uses a one-plate-high base. This comparison isolates side support. It does not reproduce the exact upstream benchmark.

### Sag in a long staircase

![The strength model bends under load. The MuJoCo positions stay almost fixed.](figures/sag.png)

The [authors fitted bending](https://arxiv.org/pdf/2603.16853v2#page=6) using 21 bricks offset by **two** studs. RoBrickLab's [stair demo](../../src/csse_robricklab/collapse_demo.py#L25-L28) offsets **three**. This changes both leverage and overlap.

With two studs of offset and the first brick included and fixed, the [static preset holds through 21 and rejects 22](results/stairs.csv). The local profile rejects 21. At three studs of offset the first rejections are 10 and 9 respectively. The paper does not give a measured failure count for this test.

At 21 bricks the solver's internal estimate of the last center's drop is **15.51 mm**. The displayed MuJoCo links alone moved **0.0000245 mm**. These [two outputs](results/sag.csv) answer different questions. The first uses a small-motion approximation, especially uncertain near failure. The second keeps the planned stack almost rigid. No published height series was available to compute an error. For tight placement, check predicted sag before sending the next brick to the planned height.

## How a collapse is chosen

[Phase 7](../../src/csse_robricklab/mechanics/failure.py) removes the most overloaded joint, including close ties. The optional preset follows the [native selection idea](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_selector.cppm). It keeps healthy paths intact, then chooses a smallest overloaded set that separates the group. Exact ties may resolve differently. It also waits 50 ms after a group changes, including at the start.

| Test at 0.125 ms steps | Phase 7 | Change only the selection rule | Full preset |
|---|---|---|---|
| Pull toward 10.55 N, 24 mm off center | Right then left, beam free | Warning, beam stays | Warning, beam stays |
| Pull toward 20 N, same point | Separate checks at 51.750 and 51.875 ms | Both at 52.000 ms | Both at 52.000 ms |

The target rises over 100 ms. At 20 N target the first warning is near **10.52 N**. At a 0.5 ms step both ends already warn together. At 0.125 ms only one warns first. The delay between successive Phase 7 releases shrinks with the step. Do not interpret that delay as a measured crack speed. [24 controlled pulls](results/bridges.csv) · [Earlier selection tests](../collapse_comparison/README.md)

### What the drops show

[All 27 runs](results/drops_340.csv) matched the saved rows, including joint IDs and times. The three replicas started 144 mm above a plane. Each had three angles and three time steps. The first central checks at 0.125 ms were **178.750 ms** on the bench and **171.375 ms** on the guitar. The bookshelf stayed together through 400 ms. A simple free fall takes about 171 ms from this height. Physics explains much of the timing even before any grip is tested.

[Changing one setting](results/impacts.csv) at 0.5 ms showed why runs finish. All three defaults stopped on an unbalanced load. Correcting where the turning forces act allowed all three to finish. Disabling only that correction in the preset stopped all three again. Removing only the wait left the broad outcomes unchanged here.

The original study stepped at 1/60 s, roughly 16.7 ms. The local assembly permits up to 2 ms. Different contact durations change peaks. The [selected builds](../collapse_comparison/README.md) are approximations. Matching final groups cannot establish matched impact histories or physical accuracy.

## Practical speed

[One-core timings](results/speed.csv) below are CPU seconds needed for one simulated second. The scenes were already assembled and quiet. No rendering, robot or training was included.

| Scene | Full checks at 2 ms | Full checks at 0.125 ms | Motion only at 0.125 ms |
|---|---:|---:|---:|
| Two bricks | 0.28 | 4.45 | 0.08 |
| Four-brick span | 0.38 | 5.99 | 0.15 |
| Ten-brick deck | 0.65 | 10.51 | 0.36 |

Fine steps are practical for short checks. Use them around difficult contacts and for final verification. A motion-only run disables critical failure logic. The paper's 1.3 ms refers to one static solve. It cannot be compared directly to a second of robot motion.
