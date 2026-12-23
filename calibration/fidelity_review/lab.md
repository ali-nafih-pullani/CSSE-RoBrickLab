# Calibrate with real bricks

[Overview](README.md) · [Evidence](findings.md) · [Code plan](plan.md) · [Run the tools](reproduce.md)

**Start with a bench fixture and no robot.** Separate four effects. The fingers hold the brick. The studs resist insertion. A seated joint resists pulling apart. A long build bends. Changing one number to fix all four will hide errors.

These are proposed measurements. The worked examples are calculations or invented readings. No hardware values were measured here.

**Before loading anything** — Use rated instruments, a secured fixture, a guard and a catch for falling parts or weights. Keep hands away from the load path. Stop on damage, fixture movement, clipping or unexpected motion. For later robot trials, have the lab assess the whole application, including the tool, trapping and ejected parts. Verify safeguards and stop functions with the responsible operator. Follow the [UR5e risk guidance](https://www.universal-robots.com/manuals/EN/PDF/SW5_25_1/user-manual-UR5e-PDF_online/710-965-00_UR5e_User_Manual_en_Global.pdf#page=182) and the manual for your installation. Simulation numbers here are **never hardware safety limits**.

## 1 · Prepare measurements you can trust

- Label each brick. Record brand, batch, wear, previous insertions and damage. Weigh individually. Measure length, width, body and stud height. Measure pitch across several gaps and divide. For example, 56 mm across seven gaps gives 8 mm per gap.
- A pilot could use **12 different pairs** of 2 × 4 bricks. Choose 8 pairs for fitting and lock away 4 for testing. Include new and used pieces in each set. Reserve whole build shapes too. Repeating one pair 12 times measures repeatability and wear.
- Use a scale, calipers, a fixed base, a vertical guide, a force gauge and a side camera with a scale in the plane of motion. A dial indicator helps with small movements. Include a stationary marker on the base.
- Zero each sensor with its fixture installed. Check several known loads in the same direction before and after the session. A 50 g check mass exerts about 0.4905 N. Log drift, noise and resolution. A 1 g increment is only **0.00981 N**. Use weighed masses if the force gauge cannot resolve it.
- Run an empty tool motion and a push against a rigid reference. Measure flex in the fixture, pads and support. If the tool moved 0.60 mm and the fixture moved 0.15 mm, the remaining motion is at most 0.45 mm. Measure the brick faces directly when possible.
- Save raw, time-stamped readings and video. Use a visible event recorded by both systems. A 30 fps video gives a frame every 33 ms. It cannot resolve a 5 ms peak. Check the sensor bandwidth and increase sampling until the metric is repeatable. For instance, 1 kHz gives five samples in 5 ms.

**Blank sheets** — [Parts](templates/parts.csv) · [One row per trial](templates/trials.csv) · [Time samples](templates/trace.csv) · [Hanging weights](templates/overhang.csv). Use unique trial IDs. Record units, reference axes, the true application point and hardware settings with the files. In the trace, record one body or sensor frame per row. Leave missing values blank. Keep failed attempts.

## 2 · Measure the gripper on loose bricks

| Test | What to measure | What to change in simulation |
|---|---|---|
| Open and close with no part | Real opening, time delay, speed, finger symmetry | Jaw stops, actuator response and delay |
| Close on a suitable instrumented spacer at different openings | Force per finger versus command, pad compression, release | Force limit and pad softness. Check whether the instrument reports one jaw or the pair |
| Pull a loose gripped brick straight down with a gauge | Extra force just before first slip, including direction and tilt | Pad friction. Repeat at several squeezes, then test a sideways pull and a twist |
| Lift, carry, stop and lower | Actual lift, drift in the jaws, rotation and loss of contact | Controller speed, acceleration, twisting resistance and damping |

**Example** — Each pad exerts 0.5 N. A 2.32 g brick starts sliding at an extra downward pull of 0.38 N. The pads supported 0.38 + 0.0228 = 0.403 N. A first friction estimate is 0.403 ÷ (2 × 0.5) ≈ **0.40**. Include attached hardware weight once. If the gauge already gives total downward load, use that total directly. Unequal jaws or rolling need a separate check.

Test around the first slip. An easy lift reveals little about friction. Compare measured force with **actual pad contact readings** in MuJoCo, including the motion. Record the numerical slip setting `impratio` alongside them.

## 3 · Measure seating before pull-out

1. Fix the lower brick. Use the guided upper holder and measure its own weight separately. Start with a centered, aligned pair.
2. Record force and the distance between the bottom of the upper body and the top of the lower body. Mark first stud contact, peak, final gap, unloading and release.
3. Define a seated reference using fully inserted pairs. Check both edges for tilt. After withdrawing the tool, inspect the actual stud locations and depth. On separate samples, verify retention with a small repeatable pull previously shown to leave good joints intact. A brick resting on studs can look successful.
4. Repeat with 8, 4, 2 and 1 overlapping studs, several controlled speeds and small alignment errors. Include a deliberately wrong column, blocked fit and unsuccessful presses. Stop a jam within the fixture's approved limits.
5. Compare complete force versus depth curves. Separate the fingers slipping from the joint inserting. Report how often each contact, peak and final gap led to a real seat.

If successful and failed presses both reach 1 N, a single cutoff cannot distinguish them. Try depth and duration too. If partial seating is common, add a state between first touch and full grip. Keep this measured model separate from the [installed detector](findings.md#why-adding-a-contact-surface-matters).

## 4 · Measure how much a joint can carry

![Two-stud overhang. The outside edge of the fixed support is the origin of the load distance.](figures/lever.png)

Use two fully seated 2 × 4 bricks. Shift the top one three columns along its length, with no sideways shift. Two studs engage. Keep the lower brick fixed without crushing its walls.

1. Mark the lower brick's right edge. Put the **vertical line of the load** 20 mm beyond it, centered across the width. Check from the side. The top center lies 24 − 15.9 = 8.1 mm past that edge for a 31.8 mm body.
2. Weigh the hanger and attachments. Include their mass in every reading. Keep their combined center at the marked distance. If masses act at different points, add each mass times its distance separately.
3. Start well below the expected failure load. Increase slowly without impact. Use one dwell time, for example 10 s per step. Record the last load that stayed and the first that separated. Note the side that opened, elapsed time and any slipping of the fixture.
4. Start with broad steps on pilot parts. Narrow the interval on newly seated trials, for example from 5 g to 1 g steps. If a pair holds 80 g and releases at 82 g, report **80 to 82 g**. If the test stops before failure, keep it as “at least” in the trial sheet.
5. Vary arm length, for example 15 and 20 mm for fitting and 22 mm for testing. Randomize the order. Re-seat for each repeat. Record the wear count. Compare the spread across pairs separately from repeat runs on a pair.

**Worked load** — 75 g plus a 5 g hanger gives 80 g. This pushes down with 0.7848 N. At 20 mm that gives 15.696 N·mm of turning effect. The brick adds about 0.184 N·mm. Total **15.88 N·mm**. An arm error of 0.5 mm adds about 0.39 N·mm, equivalent to 2 g at 20 mm. Correct the fixture before changing grip.

### Use the optional fitting tool

Copy [overhang.csv](templates/overhang.csv). Each row needs a unique trial name, `fit` or `test`, both brick IDs, measured upper mass, arm length, last held and first failed total added masses. Use grams and millimeters. The two sets must share no brick IDs.

```bash
./lab python calibration/fidelity_review/fit_grip.py path/to/your/overhang.csv
```

Use the [solver environment](reproduce.md). In the review shell substitute `review_python` for `./lab python`. This tool only handles the centered two-stud fixture above, fixed 8 mm pitch, 31.8 × 15.8 mm faces and 9.81 m/s². Its search covers 1–4 g upper bricks and arms of 10–23.5 mm. Use only complete brackets with the same test protocol. For different geometry, lever attachments or incomplete trials, adapt the load model first.

- It keeps stud friction at 0.20 and tries starting squeezes from 2.50 to 4.50 N in 0.05 N steps. This is **one effective setting**. Different combinations can give the same answer.
- It minimizes the average distance outside the measured intervals. A prediction at the breaking mass counts as a false hold. Each ordered brick pair gets equal weight. Ties favor the value nearest 3.5 N. A boundary optimum warrants review.
- It prints the original and fitted predictions separately. No simulator setting is changed. Keep the full set of tied values and rerun the model at the extremes. Lock the choice before reading the held-out results.

**Invented example tested with the tool** — A 2.32 g upper brick held 76 g and failed at 78 g at 20 mm. The same pair held 100 g and failed at 103 g at 15 mm. The tool chose 3.30 N. It predicted 76.36 and 101.81 g. A fresh pair might fail at 76 g. That would be a **false hold**, even with a perfect fit on the first pair.

**Check other directions.** Use guided straight pull, sideways force, twisting and an off-center pull on fresh seatings. Change overlap and orientation. Measure the force or turning effect at first slip and separation. If only twisting is wrong, investigate the contact locations and direction dependence. Avoid increasing every grip to correct one direction.

## 5 · Calibrate sag independently

![Compare measured heights to the solver's bending estimate. The nearly rigid motion links barely sag.](figures/sag.png)

- Match the [paper's staircase](https://arxiv.org/pdf/2603.16853v2#page=6). Use 2 × 4 bricks and **two** columns of offset per layer. Document how the first brick is fixed and counted. Add one at a time, up to 21 if it stays together. Catch failures. Stop if the build becomes unsafe.
- After each addition, withdraw the tool and measure the last center height, both end heights and the base marker after the same wait. Record any time-dependent droop. Subtract the measured base shift. Use the actual unloaded stack spacing.
- Example with 10 bricks including the first — the ideal final center is 9 × 9.6 = 86.4 mm above the first. A measured 86.0 mm gives **0.4 mm sag**. Compare the same center, not the top stud.
- Fit one overall softness factor to reliable sub-failure heights. Start from the [shared flex settings](../bricksim/contacts.hpp#L256-L267) of 0.067 mm/N for stud directions and 0.0067 mm/N for face points. A larger value means more movement for the same force. Keep their ratios initially. Expose these inputs and the solver displacement before fitting. Check the full height curve, including a different offset and span.

If real sag is twice the estimate in a lightly loaded section, try twice the softness and recompute. Near failure the relation can change sharply. MuJoCo's link drift and the solver's bending estimate serve different purposes.

## 6 · Validate on unseen parts and builds

Freeze the settings and write down predictions first. Use the same fixture, speed and observation window as the simulated task. Try a centered column, a long side-braced row with connectors above and below, a beam on two piers, then a different bridge. Record each intermediate step. A finished bridge may be strong even when the half-built bridge fails.

| Score | What to publish |
|---|---|
| Grip and seat | Attempt counts, lift, slip in mm, correct stud position after retreat, peak force and failures by stage |
| Strength | Last hold and first failure per pair, number inside, typical and worst miss, first broken pair |
| Sag | Measured minus predicted height by length and repeated-measurement spread |
| Complete build | Correct final joints, missed collapses, false alarms, unknowns, retries and time |
| Optional impacts, last | Same shape, release height, pose and surface. Measure first contact, first split, final groups and timing uncertainty on video |

A model that says “holds” on every trial can look good when few structures break. If 2 of 5 real failures are missed, report **2/5 missed** even if it passed 95 other builds. With a small sample, keep the counts visible. A clean pilot cannot certify safety.

If a held-out result changes your settings, that case becomes training data. Set aside new parts for the next check. Only then compare robot strategies on the lab's approved setup.
