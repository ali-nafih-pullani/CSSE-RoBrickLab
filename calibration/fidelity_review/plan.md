# A practical route to reliable builds

> Implementation update — [Run settings, contact detection, changing connections, jaw builds and independent checks](../contact_builds/README.md) are available in the new experiment mode. This page preserves the original proposals.

[Overview](README.md) · [Evidence](findings.md) · [Bench guide](lab.md) · [Methods](reproduce.md)

Start with **one honest pick, press and release**. Then let a beam find two supports. Try a whole bridge only after both work. Keep the teaching demos intact. The changes below are proposals.

## Use the right path today

The commands below assume [project setup](../../README_INSTALL.md). On the reviewed machine, you can also use `review_python -m csse_robricklab.demo` in place of `./lab demo` after defining the [low-priority helper](reproduce.md#reuse-the-project-setup).

| Question | Existing entry point | Limit |
|---|---|---|
| Can I pick up the brick? | `./lab demo --tool jaws --grip-n 0.02` | Read the lift and slip separately from the final press verdict |
| How sensitive is the press? | `./lab demo --tool jaws --press-mm 0.45` | The default `geometric` mode uses the lesson's snap rule |
| What if I add a weight? | `./lab demo --tool jaws --mode predict --mass-g 82` | The weight is hypothetical |
| Should the snap release under a prescribed weight? | Same command with `--mode bricksim` | [A static two-stud check](../../src/csse_robricklab/demo.py#L30-L56) after retraction, using RoBrickLab dimensions |
| What about loads during motion? | [Two-brick experiment](../../src/csse_robricklab/mechanics/dynamics.py) with `dynamic=True` | Currently two 2 × 4 bricks, column 3, row 0 |
| What about several bricks? | [Assembly](../../src/csse_robricklab/mechanics/multibrick.py#L72-L120) with `config=BRICKSIM` | Optional masses, face sizes, turning-force correction, release rule and wait. No robot contact detector |

I ran both 82 g examples. In `predict` the jaws placed the brick and the solver warned of overload. In `bricksim` the weight was applied and the snap broke. Both started with the same **0.459 N** seated press. That number measures how hard the robot pressed. It does not tell you how much weight the joint can carry.

Here is a short test I ran. Use the [review environment](reproduce.md) or the project Python with the solver built.

```python
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, BRICKSIM, collapse_ramp

world = Assembly(span(), bench=True, timestep=.000125, config=BRICKSIM)
world.step(400)  # 50 ms
trial = collapse_ramp(world, 3, -10.55, 24., seconds=.1, follow_s=.04)
print(trial.status, trial.unresolved, bool(world.first), trial.final_groups)
```

This pulls upward 24 mm off center. It printed `holding 0 True ((0, 1, 2, 3),)`. The beam stayed on, all checks finished and **there was an overload warning**. Log all three facts. Passing `engaged=()` starts with loose bricks. Omitting it here pre-assembles the span. For other loads, call `start_collapse()` once before loading. The ramp already does this for you.

## 1 · Give the experiment a fixed reference

**Why** — A 0.1 mm change at the support shifted the predicted load by about 2 g. Two scripts called “BrickSim” can run different tests.

- Keep separate, named settings for the existing lesson, the installed reference and eventually your measured parts. Save the resolved numbers beside each run. Include the commit, random seed, time step, tool, fixture, controller and sensor settings.
- Give every part its actual dimensions, mass, balance point and resistance to rotation. Reuse these values in robot motion, collision and strength calculations. Keep visual stud height, contact height and seated layer spacing separate.
- For reference comparisons use 8 mm pitch, 9.6 mm layers, 1.7 mm top contact, the [mass table](../bricksim/contacts.hpp#L30-L70) and full faces. Use 9.80 m/s² for the upstream static case. Record 9.81 for the current dynamic case. Keep pad friction separate from stud friction.
- Start a permanent check set with [these thresholds](results/thresholds.csv), [jaw runs](results/jaws.csv), [checker decisions](results/candidates.csv) and [bridge pulls](results/bridges.csv). Include failures. Save the time of each physics step and each controller command.

**Ready when** — Two runs with identical settings agree on loaded parts, forces, verdicts and events. Changing one setting has a traceable effect.

## 2 · Detect the actual joint during each press

![A second contact box changes when a press starts.](figures/joining.png)

**Why** — The current lesson knows where the brick was meant to go. A robot can miss by one stud and make a strong, wrong connection.

1. Add a separate, massless collision box above the lower brick in [scene.py](../../src/csse_robricklab/scene.py) and the multi-brick model. Mark eligible top and bottom shapes. Keep drawn studs out of collision for the reference model. Check that the added box leaves mass and rotational inertia unchanged.
2. After each solved step, save the contact points, orientations and normal forces together, **before** refreshing the physics or enabling a link. Sum only top-to-bottom contacts for that pair. Project onto the lower brick's own stud direction. A finger squeeze or table force cannot count as a press. Reverse the sign consistently if the shape order flips.
3. Match [the installed checker](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/assembly.cppm#L54-L140). Use the nearest grid **corner**, nearest quarter turn, overlap and the [measured limits](findings.md#why-adding-a-contact-surface-matters). Return both IDs, column, row and turn. Keep paper and installed height limits selectable for comparison.
4. Save the first qualifying step. A controller can stop pushing then. Sweep contact stiffness and speed before fixing either. A 1 N push lasting 1 ms and a steady 1 N push pass the same instantaneous threshold. Keep duration and depth in the log. Add sustained contact or insertion resistance in a separate measured model if experiments justify it.
5. Keep `connect()` as a fixture helper. Require detected contact for robot-made joints. Let the task scorer compare **observed** and intended connections after withdrawal.

**Ready when** — The 12 replays agree on detection and offsets. A hovering brick never seats. Test no overlap, flipped contact order, a tilted support, yaw near 90°, and distances just inside and outside 2 mm. Deliberately move by 8 mm. This must log a neighboring joint and fail the intended placement.

## 3 · Let the build change while the robot is moving

**Why** — An unexpected support can carry load. A damaged bridge may change while a finger is still pressing.

- Separate the desired design from the current list of connections in [multibrick.py](../../src/csse_robricklab/mechanics/multibrick.py). Compute the actual grid relationship between the two connected groups. When one contact qualifies, collect every compatible, overlapping stud joint between them. Reject inconsistent loops and overlapping solids.
- Decide releases using the solved loads, then consider joins using valid contacts. Apply each change to the whole group together. Rebuild links and collision filters. Keep external contacts live. Suppress internal contact forces already carried by the joint model.
- Seat the pair at the correct layer spacing. Limit pose corrections. Track speed and energy before and after each change. Respect fixed supports. Preserve the combined motion of free groups except for measured external pushes and energy lost in seating.
- A re-enabled top box can overlap by 1.7 mm at release. Test a controlled separation path before restoring full contact. Prevent a fresh snap from the same press. For the physical model, require separation and another press. Save all state for reset, undo and replay.

**Ready when** — A centered beam finds both piers in either order. Removing a pier changes the support list. A weak connection can break during pressing. No brick jumps away from a stationary unloaded release. Pick up, move and reseat a detached brick without resetting the world.

## 4 · Use the two fingers in the persistent world

**Why** — A perfect suction pickup hides slip. With friction, a successful lift can still change the pose in the jaws.

| Change | Benefit | Check |
|---|---|---|
| Bring [gripper.py](../../src/csse_robricklab/gripper.py) and its force-limited fingers into [build.place](../../src/csse_robricklab/mechanics/build.py). Disable the tool-to-brick weld for jaw trials | Drops, jams and weak grips can occur | Log left and right force, opening and slip throughout transfer |
| Estimate the brick's pose within the jaws after lift. Aim using that offset | Less systematic placement error | Compare identical picks with correction on and off |
| Approach slowly near contact. In simulation, stop on a detected seat, blocked motion, slip or a configured force, travel or time limit | Avoid pushing blindly through contact | Test a missing brick, obstructed target and tilted brick |
| Open, withdraw, observe again and compare all expected joints. Retry only after checking what remains | Detect failure hidden by the tool | Require the correct connections after a fixed observation interval and the next placement |

The [installed Franka demo](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/demos/demo_assembly.py#L407-L536) uses a measured grasp offset and commands 0.5 mm extra travel. This is a position command. Your [UR5e controller](../../src/csse_robricklab/robot.py) has different tracking errors. Copy the offset correction idea. Measure the required travel independently.

**First study** — Use 3 squeeze caps (0.02, 0.1, 1 N per jaw), 4 target biases (0, 1.5, 3, 8 mm) and 2 press travels (0.2, 0.45 mm). That gives **24 simulated cases**. Follow with mirrored offsets, 4° and 6° turns, changed approach speeds and randomized pickup errors. Repeating an unchanged deterministic command adds little information.

Report picks, transfers, correct seats, false seats, losses after withdrawal, time and peak force separately. Example with invented counts — 19 lifts from 20 attempts, 17 seats, 14 correct after withdrawal. That is **70% end-to-end**, even though pickup reached 95%.

## 5 · Make the structure carry load in the right places

Do this before comparing different designs. It can proceed alongside the jaw work.

| Priority | What to implement | Expected effect and test |
|---|---|---|
| Side support | Extend [component.hpp](../bricksim/component.hpp#L48-L113). Store each contact face with its own direction, center, corners and two part IDs. Rotate forces and turning effects back into the common frame | Side faces push only when compressed. Reproduce [inward and outward loads](results/side_contact.csv) and the [beam counts](results/beams.csv). Test both horizontal axes. A side contact adds no stud connection |
| Actual gaps | Start with touching grid faces for reference. Separately test measured clearance. Two 31.8 mm bodies on 32 mm centers leave 0.2 mm | A gap carries no pressure until closed. Check for double counting when two groups touch |
| Orientation and height | Replace the [zero-turn restriction](../bricksim/contacts.hpp#L19-L24). Carry quarter turns and height in 3.2 mm plate units through overlap, mass, contact points and collision | A rotated copy gives rotated forces and the same strength. Test a crossed beam, thin plate and corner stud |
| Free supports | Distinguish a clamped root, a base on a table and a free build. Include the baseplate actually used | Predict tipping and sliding separately from a joint opening. Test a strong overhang that tips the whole base |
| Sag | Expose predicted positions only when the strength solver converges and needs no extra grip. Compare a height marker with the motion model | Warn if sag approaches the next placement clearance. Validate slow bending before feeding it back into contact. Never add bending twice |
| Larger builds | Replace one collision bit per brick and the pool of every possible pair link. Use a group lookup and reusable active links | The [current ceiling](../../src/csse_robricklab/mechanics/multibrick.py#L81-L132) is 30. Test at least 50 parts plus any separate fixture. Check memory, repeated splits and resets |

## 6 · Check moving loads independently

**Why** — Slightly flexible motion links put opposite forces at slightly different points. A 10 N push acting 0.1 mm away adds **1 N·mm** of turning effect. The default stopped on all three central drops.

1. Keep the preset's [turning-force correction](../../src/csse_robricklab/mechanics/multibrick.py#L291-L335) for comparison. Check it independently. Compare each group's change in motion with outside pushes over the same time. Account for gravity, applied loads, fingers, table and fixture. Remove only artificial links.
2. Start with rest on a clamp, free fall, steady spin and a known off-center load. Free fall should need almost no internal support. Include a rotated copy. Compare individual brick loads with the one-motion fit in [upstream breakage](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L941-L997).
3. Compare 0.5, 0.25 and 0.125 ms at the same physical speed and command times. Halve again near a change. Record peak and total push over time. **2 N for 1 ms and 1 N for 2 ms** both deliver 0.002 N·s. A threshold can still produce different decisions.
4. Repeat with each release rule, then change only the 50 ms wait. Include a short pulse inside the wait, a near tie, a closed loop and two separate groups. A hidden failure inside the wait deserves a warning.
5. Keep errors as **unknown** in every path. Preserve the first bad step, force imbalance and solver status. Replay from the last clean state. Do not silently drop bad runs or loosen checks to finish a test.

**Suggested starting checks** — Same joint and final groups after halving the step. On smooth loads, aim for less than 5% change in the first warning force. Investigate disagreements and mark borderline cases uncertain. These are engineering targets, independent of physical validation.

## 7 · Compare the engines, then compare with real bricks

Use one small scene at a time on a reserved machine for the Isaac runs. Save identical part lists, orientation conventions, base attachments, gravity and initial velocities.

| Comparison | Keep identical | Record |
|---|---|---|
| Strength only | Exact contact geometry and forces, with and without side contact | Point count, support reactions, first rejected load and location |
| Detector only | The same time series of poses and contact forces | First accepted step and exact joint. Use the existing [replay](monitor.py) |
| Full contact | Same prescribed tool path, first on a fixed pair and then two supports | Force versus depth, time of joining, slip, speed change and failures |
| Whole robot | Same task and target distribution. Match the tool if possible | Actual executed path, correct final design, failures by stage and time |
| Physical benchmark | Obtain the authors' 250 IDs, real outcomes, fixtures and exact drop builds and poses | Missed collapses, false alarms, unknowns, split pairs and video timing |

Compare outcomes at shared **times**. Keep the original step for each engine first. Report any retuned settings separately. If the labeled set stays unavailable, publish a smaller measured set with the [bench protocol](lab.md). Label the result by that set's name and size.

## Later · Reinforcement learning

- First freeze a scripted controller and a set of easy, borderline and impossible starts. Hold out entire designs, including a bridge with an unseen span.
- Expose timed observations a real robot could sense. Include jaw opening, tool motion, estimated brick pose and noisy delayed forces where available. Keep exact joint IDs and hidden solver values for scoring.
- Start with small motion corrections and jaw commands. Reward the right connection surviving withdrawal. Penalize drops, excessive push, collisions and timeout. Test hovering, an 8 mm wrong seat and repeatedly pressing for reward.
- Measure resets and steps per second **with** failure checks. [Timings](findings.md#practical-speed) show why this matters. Reuse the last solver state only for unchanged groups. Recheck difficult cases from scratch. Validate any faster training model against the detailed one.
- Vary parameters within measured ranges. Compare against the scripted baseline on the same unseen starts. Report success, false holds, retry count and time by design. Keep all early training in simulation.
