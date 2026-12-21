# Phase 6 and Phase 7 · What changes after the first overload?

**Pick Phase 6 to find the first weak joint. Pick Phase 7 to see what survives.** Both modes are available in the same project. Phase 6 remains the default.

[Run the comparison](../notebooks/09_phase6_vs_phase7.ipynb) · [Try six experiments](../notebooks/10_progressive_collapse.ipynb) · [Python guide](mujoco.md#progressive-collapse) · [Compare with BrickSim](mujoco_vs_bricksim.md)

## Start with one bridge

A beam sits on two red piers. Both piers grip a blue base. The base is brick 0. The left and right piers are 1 and 2. The beam is 3. Joint **2–3** means the grip between the right pier and the beam.

Pull the beam up 24 mm to the right of its centre. Increase the pull smoothly toward 20 newtons (N) over 100 milliseconds (ms). In both modes the right end reaches its limit first. The pull has only reached **10.525 N** at that point.

| Moment in the run | Grips | Welds | Groups | What the bridge can do |
| --- | ---: | ---: | ---: | --- |
| Start in either mode | 4 | 3 | 1 | Both piers hold the beam down. |
| Phase 6 pauses | 4 | 3 | 1 | Inspect the overloaded right end. Nothing has been released. |
| Phase 7 releases 2–3 | 3 | 3 | 1 | The left end still holds. The right pier can push up on the beam. |
| Stop the pull here | 3 | 3 | 1 | The weakened bridge survives this test. |
| Keep pulling instead | 2 | 2 | 2 | The left end releases too. The beam is free. Both feet still grip the base. |

A **grip** is a physical connection in the model. A **weld** is a software link that keeps bricks moving together. A **group** contains bricks joined by a path of grips. A loose brick counts as a group of one.

The starting bridge has four grips and only three welds. One weld links the base directly to the beam. There are no studs between them. Removing a physical grip can leave every weld in place.

## What happens at each check?

```mermaid
flowchart TD
    A["Advance one step"] --> B{"All groups checked?"}
    B -->|No| C["Phase 7 pauses as unknown"]
    B -->|Yes| D{"Any overload?"}
    D -->|No| E["Continue while time remains"]
    D -->|Yes| F{"Which mode?"}
    F -->|"Phase 6"| G["Pause with all grips"]
    F -->|"Phase 7"| H["Release the worst grip or ties in each affected group"]
    H --> I{"Did a group split?"}
    I -->|No| J["Keep the remaining paths"]
    I -->|Yes| K["Let the pieces move and collide"]
    J --> E
    K --> E
    E --> A
```

The diagram shows the Phase 7 response to an incomplete check. Phase 6 records missing checks and can continue looking for a confirmed overload. The differences are listed below.

### Why the left foot stays on

Each grip gets a score called `relaxation`. This is the extra grip the calculation needs, expressed as a fraction of the reference grip. A score **above 0.001** is an overload. The score has no units. A higher score means a larger shortfall.

| Start of checked step | Upward pull | Grips above the limit | Phase 7 releases |
| ---: | ---: | --- | --- |
| 51.750 ms | 10.525 N | Right beam end 2–3 scored 0.004230 | 2–3 |
| 51.875 ms | 10.562 N | Left foot 0–1 scored 4.066858. Left beam end 1–3 scored 9.276825. | 1–3 |
| Following steps | 0 N | The beam has lost its last path to the base. Both feet stay within their limits. | None |

The second check flags **two** grips. The left beam end needs more extra grip. Phase 7 releases it first. That ends the pull on the base. Releasing both flagged grips would have removed a foot that could survive.

The decision uses the load at the start of the step. The release happens at the end. With 0.125 ms steps, the two releases took effect at 51.875 and 52.000 ms. The clocks in the notebooks show check times. These times describe this simulation. A gap of one step can come from the rule itself.

## What stays the same?

| Part of the simulation | Shared behaviour |
| --- | --- |
| Motion | MuJoCo moves each brick. The scene keeps the same bodies, robot, controls and clock. |
| Brick shapes | Rectangular bricks sit on an 8 mm grid. A layer is 9.6 mm tall. Each side is inset 0.1 mm. Studs are visible. Box surfaces handle collisions. |
| Mass and gravity | A stud position adds 0.29 g. A 2 × 4 brick has a mass of 2.32 g. The examples use gravity of 9.81 m/s². |
| Supported designs | Parallel, fully seated bricks. Up to 30 bricks per scene. At most one fixed brick in a connected group. |
| Assembly | Start with seated bricks, supply selected joints or seat loose stock. The multi-brick robot builder uses suction. Finish the build before a collapse test. |
| Seating | A planned pair must overlap. Manual seating checks position, angle and relative speed. Seating can join several supports in one step. |
| Holding links | A clamped group uses the clamp as its centre. A free group uses a brick near its centre of mass. Every other member has one link to that centre. |
| Strength | The same C++ calculation distributes forces across all joints in each group. The defaults use 3.5 N of squeeze and a friction factor of 0.2. |
| Loads | Both include gravity, acceleration, applied forces, turning effects, real contacts and the tool. They exclude the artificial holding links from the outside forces. |
| Balance | A clamp can supply a reaction. A loose piece must balance without one. A loose single brick still moves in MuJoCo. It needs no grip check. |
| Touching surfaces | Inside one group, a face without grip can push. It cannot pull. Separate pieces can collide. The same contact is counted once. |
| Overload check | The numerical checks must pass. Using all the available grip can still be acceptable. A score exactly equal to 0.001 passes. |
| Force input | A positive ramp pushes down. A negative ramp pulls up. The horizontal offset is measured from the moving brick's centre along the room's X direction. |
| Replay | Both can restore a saved state in the same world. Both report the first overload and the reaction at each available joint. |
| Earlier lessons | The two-brick releases from Phases 4 and 5 still work. The Phase 6 pause applies to the multi-brick `Assembly` class. |

## What changes?

| Question | Phase 6 | Phase 7 |
| --- | --- | --- |
| How do I start? | Use `Assembly.step()` or `ramp()`. | Call `start_collapse()` before direct stepping. Or call `collapse_ramp()`, which starts the mode for you. |
| What ends a normal run? | The first confirmed overload or the requested end time. | The requested end time. Motion can continue after every grip is gone. |
| What happens to an overloaded grip? | It stays active. The first sample records every overloaded grip. | In each affected group, release the grip with the largest score. Include eligible grips within 0.00000001 of that maximum. |
| What if separate groups fail together? | Record the overloaded grips and pause. | Choose from the same check in each group. Apply all those choices together. |
| What if a second grip is close to failure? | Inspect its load in the paused scene. | Take another physics step and measure again. There is no waiting period or required number of overloads. |
| Can a bridge lose just one grip? | Only by an explicit intervention before the pause. | Yes. A grip can fail even while another path keeps the group together. |
| What if a group splits? | Manual changes can create separate groups. | Rebuild the remaining links and restore collisions across the split automatically. No kick or extra gap is added. |
| Can a fragment break later? | Automatic release is off. | Yes. Surviving grips are checked as each piece moves and lands. |
| Can a broken grip return? | Manual seating is available while the world is running. | Broken grips stay off for the trial. Restore an earlier state to undo damage. |
| Can I keep building? | Yes, until the first overload. | Finish seating first. Robot placement, manual connection and manual removal are blocked during the trial. |
| When does the ramp stop applying force? | The applied value remains available at the pause or end. Restore or clear it before a new ramp. | By default, clear it after the peak or when the loaded brick loses its path to the clamp, whichever comes first. |
| Can I change that rule? | Use a custom force history with `load()`. | Stop at the first loss with `unload_on_first=True`. Keep driving through splits with `unload_on_split=False`. Use the latter for a free group. |
| What about other forces? | Manual loads persist until changed. | Same. The ramp clears only its own test force. It leaves forces on other bricks and the robot controls alone. |
| What about time after loading? | No extra time in `ramp()`. | `follow_s` adds time after the scheduled ramp. It defaults to 0.2 s. Early unloading leaves more time to coast. |
| Does it replay at a smaller step? | By default, a coarse overload triggers a replay at 0.125 ms or finer. The first set is kept in `coarse_edges`. | One continuous run uses the chosen step. Repeat the whole trial at a finer step to compare order and groups. |
| What if a check fails? | Count it and retain `last_error`. An unresolved gap prevents a reliable first-event window. | Pause all groups. Remove no grip on that step. Keep earlier events and mark the trial `unknown`. |
| What if MuJoCo warns or a release fails? | A numerical warning raises an error. | Restore the state before that step, pause and raise the error. A partial release is discarded. |
| How do I know if stepping can continue? | The first overload sets `halted`. More steps return the paused sample. | `first` is history. Inspect `halted` separately. A normal release leaves the world running. |
| What does a checkpoint retain? | The scene, connections, loads, timing, placement history and check results. | Also preserve the mode, release history, first failure and remaining load schedule. A saved mid-ramp state can resume with `step()`. |
| What does the result mean? | `holding`, `overload`, `unknown`, or `separate` when there are no reactions. | `holding` means no new loss. `damaged` means loss without a split. `split` means a split occurred. `unknown` takes priority over earlier events. |
| What does it cost? | A first-event test can finish early. Automatic replay adds work. | Saving each step for recovery, checking survivors and keeping the full trace cost extra time and memory. |

Two improvements apply to both modes in the updated code. A bench uses the lowest occupied level to set height. Renumbering the bricks no longer moves the bench through the base. A free assembly can also start above it with `clearance_mm`. Restore now preserves the saved acceleration used to start the next calculation.

## Results you can reproduce

These are simulated outcomes. Unless stated otherwise, the examples settle for 50 ms, then use 0.125 ms steps and a 100 ms ramp. The stated target may never be reached. Default unloading stops the force when the loaded brick separates from the clamp.

| Test | Phase 6 | Phase 7 |
| --- | --- | --- |
| Two studs, 80 g equivalent at 20 mm | Holds at 0.78480 N. | Holds. One grip remains. |
| Same pair, 82 g equivalent | Pauses at about 0.79539 N. | The joint releases. The upper brick tilts about 24° by the end of the run with 160 ms of follow-up. |
| Four bricks, 1 N push at centre | Each foot takes about 0.50 N extra. | Same under load. The force then clears. |
| Four bricks, pull at −24 mm | The left end is first. | Left then right. Reversing the offset reverses the order. |
| Same pull at centre | Both ends overload near 16.79 N. | Both ends release together. The feet stay attached. |
| Six steps, push toward 0.35 N over 80 ms | Pauses at joint 0–1. | Keep pushing the moving top brick. Joints 0–1 and 3–4 release about 39 ms apart. The groups are 0, 1–2–3 and 4–5. |
| Ten bricks, pull beam 5 toward 40 N | Pauses at 3–5 and 4–5. | At 22.395 N the front beam loses two grips. At 22.469 N the rear beam loses two more. The deck stays together. Two groups of five remain. |
| Ten bricks, pull crosspiece 8 instead | Its two grips reach the limit. | Only brick 8 splits off. Twelve grips and eight welds remain. |

Additional Phase 7 tests show why motion alone is a poor guide. A free three-brick staircase dropped 20 mm tipped about **21.7°** with every joint intact. A four-brick staircase dropped 144 mm lost its bottom joint. A loose brick striking an overhang from a 9.6 mm gap left it attached at an initial 1 m/s. At 2 m/s it broke the grip.

### Check the step size

| Step | First right-end check | Next left-end check | Final groups |
| ---: | ---: | ---: | --- |
| 2 ms | 52.000 ms | 54.000 ms | Base with piers, loose beam |
| 0.125 ms | 51.750 ms | 51.875 ms | Same |
| 0.0625 ms | 51.6875 ms | 51.7500 ms | Same |

This table uses the +24 mm pull. It lists releases selected by Phase 7. A coarse check can flag both ends even when only one is selected. Compare the order, joint IDs and groups before quoting times. If the fine runs disagree, report the uncertainty.

**A case that stayed unresolved.** Pulling beam 5 at +30 mm toward 40 N produced two releases. The next checks could not balance the loose deck. This happened at both 0.125 and 0.0625 ms. The result is `unknown`. The two recorded releases are useful. The eventual landing remains open.

## How to read the records

- `trace.failures` contains one entry per release step. `event.sample.overloaded` lists candidates. `event.removed` lists the actual losses. `event.selected` separates choices by group.
- `event.before` and `event.after` show membership. `event.split` reports a new group. `welds_off` and `welds_on` show how the holding links changed.
- `event.applied` lists nonzero applied forces and turning effects in world axes. Contact forces enter the calculation separately. An impact can break a joint with an empty applied-force list.
- `trace.bracket_ms` bounds the first overload check relative to the ramp. `event.sample.time` and `event.time` are seconds on the simulation clock. `event.timestep` gives the step duration.
- `trace.added(edge)` compares a joint's vertical reaction with the first sample. A missing reaction gives `None`. A face that can still push can have a reaction after grip loss.
- `world.broken` lists every lost grip. `world.events` keeps manual seating and removal separate. `trace.final_groups` describes the last recorded state. Check `trace.complete` before using it as a final outcome.

## Verification and limits

The [tests](../tests/test_collapse.py) cover release, impact, replay, symmetry, group changes and recovery from errors. The [bridge tests](../tests/test_multibrick.py) also load the same scene after a robot build. The [original plan](phase7.md) explains the design choices. The [release rule](../src/csse_robricklab/mechanics/failure.py) is named `largest-relaxation-v1`.

The examples ran on Windows with MuJoCo 3.2.0 and NumPy 1.26.4. The robot check needed a temporary translation of the weld syntax for that older engine. The notebook scenes ran directly. WSL access was denied. The project's pinned MuJoCo 3.4.0 and NumPy 2.2.6 still need a native run.

| Check | Result |
| --- | --- |
| Direct solver and multi-brick checks | 51 passed. These include all 23 new collapse cases. |
| Notebook checks | Both new lessons ran in fresh kernels. Lesson 08 ran with the robot adapter. All 11 notebooks passed format checks. All four live presets ran and replayed. |
| Wider suite with the temporary robot adapter | 142 passed and 3 failed. The Bash notebook refresh test was excluded. The totals overlap with the direct run. |

The [earlier verification](verification.md) reported the same three failures. Two small differences exceeded the force or turning tolerances. A jaw press produced a position error instead of the expected overload. The jaw result changes a placement decision. No project tolerances were loosened.

Run the following from the configured project folder.

```bash
./lab solver
./lab test -q -rs
./lab notebook 09
./lab notebook 10
```

The model has no gradual stud withdrawal, wear, cracking or automatic reattachment. A repeated calculation can check software consistency. Only physical experiments can test the strength, order of release and observed motion of real bricks.
