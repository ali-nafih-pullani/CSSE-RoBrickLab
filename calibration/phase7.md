# Phase 7 · Progressive structural collapse

**Goal.** After a joint loses grip, keep the same MuJoCo scene running. Recalculate which connections still carry the load, let separated groups move and collide, and record how the failure develops. A run can end with an intact structure, local damage, several fragments or an unresolved result.

This is the original design plan. The opt-in mode is now available. See [running Phase 7](mujoco.md#progressive-collapse), [results and remaining checks](phase6_vs_phase7.md) and [the comparison with BrickSim](mujoco_vs_bricksim.md). [Phase 6](mujoco.md#dynamic-assemblies) remains the default. Physical validation belongs to Phase 8.

## Start with the four-brick bridge

The [span](../src/csse_robricklab/layouts.py) has a base (0), two piers (1 and 2) and a beam (3). Its four physical joints are (0,1), (0,2), (1,3) and (2,3). Three MuJoCo welds keep the group together. The weld from the base to the beam, (0,3), has no corresponding stud connection.

| State | Physical grips | Active structural welds | What should happen |
| --- | ---: | ---: | --- |
| Intact span | 4 | 3 | Both piers can support the beam. |
| Right beam end loses grip | 3 | 3 | The path through the left pier still connects the beam. The right face can push but cannot pull. |
| Left beam end subsequently loses grip | 2 | 2 | The beam becomes a separate body. Restore collisions with both piers and continue integrating. |

This sequence is a test case under a sustained pull. If the force disappears after the first event, a new solve may leave the remaining three grips intact.

### Numerical evidence for the design

I ran the existing [C++ component solver](bricksim/component.hpp) on the intact span and on the same span with the right beam end replaced by a compression-only face. All 24 static solves converged and passed certification. The most useful cases are below. The numbers are dimensionless relaxation values. Values above 0.001 indicate overload.

| Upward force and X offset from beam centre | Left foot | Right foot | Left beam end | Right beam end |
| --- | ---: | ---: | ---: | ---: |
| 10.48 N at +24 mm, intact | 0 | 0 | 0 | 0 |
| 10.50 N at +24 mm, intact | 0 | 0 | 0.000178 | **0.001647** |
| 10.50 N at +24 mm, right grip removed | **4.036920** | 0 | **9.216046** | Face only |
| 16.79 N at centre, intact | 0 | 0 | **0.001712** | **0.001712** |

At 10.50 N the right end is the only initial overload. Removing it puts both the left foot and left beam end over capacity. Releasing the beam can unload the foot. This is why a stale list of overloaded joints could destroy too much of the bridge. These fixed-pose calculations illustrate redistribution. The dynamic sequence still needs a MuJoCo test.

To reproduce the table, use the standard span cells, 0.29 g per stud, 0.1 mm inset, default grip and gravity 9.81 m/s². For upward force F and offset x in metres, let P be one pier's weight and B the beam's weight. The two piers each demand +P along Z. The beam demands B − F along Z and +Fx about Y. The clamped base balances these with −2P − B + F along Z and −Fx about Y. All other components are zero. Use the same demands for both graphs.

## 1. Decide which grips fail

Implement a pure selector in `mechanics/failure.py`. Operate on lower-to-upper physical edges in `Assembly.engaged`. Artificial welds, suction grips, clamps and compression-only faces cannot be selected.

1. Use the existing [component checks](../src/csse_robricklab/mechanics/components.py) for finite results, convergence, certification and force and moment balance. Keep the strict threshold `relaxation > 0.001`. A contact at 100% utilization can still hold.
2. In each connected group choose the largest certified relaxation above the threshold. In independent groups make decisions from the same unmodified sample. Apply the selections together.
3. If several eligible edges share the maximum within a provisional absolute tolerance of 10⁻⁸, record and release the tied set together. Compare each value directly with the maximum. Keep the threshold strict. Test symmetry, small perturbations, timestep refinement and brick renumbering. Report an ambiguous order if the tie changes under refinement.
4. Allow loss of grip inside a loop even if the group stays connected. Record a split only when the connected components actually change. Broken grips stay off for the rest of the trial. A checkpoint restore can recover the original state.
5. Evaluate later failures only after the next physics step. Never remove another edge using the old reaction forces. Start without a cooldown or a required number of consecutive overloaded samples. Test sensitivity to short impacts before introducing any delay.

This is a proposed RoBrickLab policy. [Wen et al., Section VI-C](https://arxiv.org/pdf/2603.16853v2#page=6) describe a small disconnecting set of overloaded connections containing the worst offender. The single overloaded right end in the table cannot disconnect this loop by itself. RoBrickLab can represent local grip loss because Phase 6 already handles compression-only faces. Save the policy name and version so Phase 8 can compare this choice with upstream behavior.

## 2. Integrate release into the physics loop

Keep the current C++ equilibrium solver and bindings. The Python layer already receives per-joint reactions, relaxation and numerical diagnostics. Most of the work belongs in [multibrick.py](../src/csse_robricklab/mechanics/multibrick.py).

| Stage | Implementation |
| --- | --- |
| Prepare | Verify a clean starting state. Keep Phase 6's stop behavior until the user explicitly enables progressive failure. Fix free bench placement by using the lowest occupied level for Z. Preserve the robot's base convention and any specified drop clearance. |
| Measure | Save the step start time, apply the scheduled load, advance with `mj_step` once and read `_measure` before any extra forward pass. Retain the sample and original topology. |
| Validate | If any component is unresolved, pause the progressive run with an incomplete result and no releases on that tick. Check errors even when another group reports an overload. On a MuJoCo numerical warning, stop and retain the last valid checkpoint. |
| Commit | Compute the new engaged set in memory. Prepare all survivor components, faces, structural welds and collision masks using `_configure`. Apply once at the post-step boundary. On failure restore the previous valid state without publishing a partial event. |
| Continue | Refresh derived data with `mj_forward` after saving the evidence. Let the next step compute new contacts, inertia and load sharing. Continue through free flight, impact and settling, including when no grips remain. |

**Invariants at the release boundary**

- Keep the same model, data, body IDs, time, poses, velocities and robot controls across the graph edit. Add no separation impulse or artificial gap. Check linear and angular momentum immediately either side of the edit, before integrating again.
- With N bricks and C groups including singletons, exactly N − C structural welds are active. Count the structural equality mask separately from robot suction. Preserve each group's clamp if present. A freed group balances without an invented support.
- Each lost face within a connected group may carry compression only. Across groups restore MuJoCo box collisions and remove that face from the internal solver. Verify contacts are counted once. Check penetration and energy changes on the first subsequent step.
- Each release removes at least one engaged edge. A trial without new seating can lose at most the initial number of grips. An intact fragment can subsequently fail on impact.

## 3. Preserve the existing API and add replay

Proposed public usage after implementation, with a preassembled bridge or a completed robot build.

```python
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, collapse_ramp

world = Assembly(span(), bench=True, timestep=0.000125)
world.step(400)  # 50 ms to settle
ready = world.checkpoint()
for x in (-24, 0, 24):
    world.restore(ready)
    run = collapse_ramp(world, index=3, force_n=-20, offset_mm=x,
                        seconds=0.1, follow_s=0.5, unload_on_split=True)
    print(x, run.complete, run.failures, run.final_groups)
```

- Add `world.start_collapse()` for direct stepping from a clean checkpoint. The new `collapse_ramp` helper enables it internally. Start before applying the test load. If Phase 6 already stopped at an overload, restore the unloaded checkpoint and rerun. Keep [ramp](../src/csse_robricklab/mechanics/ramp.py) and notebook 08 in Phase 6 mode.
- Separate `first` (historical sample) from `halted` (whether stepping may continue). Audit current guards in `step`, `connect`, `disconnect`, [place](../src/csse_robricklab/mechanics/build.py) and the ramp helper. Initially complete robot seating before arming collapse. Block new seating and manual graph edits during a collapse trial. Preserve the existing manual interventions in Phase 6.
- Use a separate immutable failure history alongside the existing placement event tuples. Save the start time of the solved step, release boundary time, timestep, applied wrench and frame, candidate scores, selected edges, ties, group membership before and after, active weld changes and diagnostic flags. Record observed opening, tipping and final motion separately from grip loss.
- Extend `Checkpoint` to capture mode, halted state, first event, failure history, broken edges, solver coverage and load schedule progress. Restore the graph, masks, integration state including warm start, pending loads and timing. Verify replay from both sides of a release. The current restore reconstructs `first` from the last sample, which loses earlier failures once motion continues.

### Loads and timing

Use the Phase 6 convention of positive downward force and negative upward force. Keep the existing smooth ramp and world-axis offset for parity. Define exactly when the test load is removed. By default stop the bridge pull when the loaded brick loses its path to the clamped base. Clear the driver's force before the next step. A lost grip that leaves that path intact does not stop the pull. For free assemblies use an explicit duration or a physical contact, since there is no clamp path. Never clear unrelated forces or robot commands.

Run the full input history at the chosen timestep. For reference bridge trials begin at 0.125 ms and repeat at 0.0625 ms from the same pre-load state. Include coarse 2 ms results as diagnostics. Recheck apparent holds during impacts. Compare first failure, ordered releases, timing intervals and final connected groups. If the finer runs disagree on the outcome, flag timestep sensitivity. Avoid interpreting a one-step delay as a measured physical delay. Publish only one selected replay history.

## 4. Implementation order and acceptance tests

| Milestone | Work and completion check |
| --- | --- |
| 7.1 · Baseline | Reproduce the [verification checks](verification.md) on pinned MuJoCo 3.4.0. Add the bench permutation regression. Check that the base bottom is at zero in either order. Preserve existing solver results and Phase 6 stop behavior. |
| 7.2 · Selection | Unit-test no overload, equality at 0.001, one winner, exact and near ties, mirrored and renumbered layouts, unrelated groups, an unresolved solve and a compression-only face. Reproduce the static table as a fixture. |
| 7.3 · First release | On the two-stud overhang, reproduce the slow 81.043 g hold and 81.044 g overload at 20 mm. Use the Phase 6 equivalent force at 11.9 mm from the upper centre. Confirm a single release, continuing motion, no reattachment and no velocity jump at the edit. |
| 7.4 · Redistribution | Exercise the four-brick span. A 1 N push holds. Offset pulls mirror, a centred pull preserves symmetry, and a stopped pull can leave a weakened bridge intact. Demonstrate at least one multi-step cascade using fresh solves. Check the surviving foot after beam separation. |
| 7.5 · Motion and replay | Verify free fall, contact after separation, impact on a second group, intact tipping, a robot-built ten-brick bridge and a controlled drop. Check replay before and after the first failure, including `step(n)` versus n single steps. Inject a failed reconfiguration and verify rollback. |
| 7.6 · Demonstration | Add `tests/test_collapse.py`, export the API, document it in [mujoco.md](mujoco.md) and add a short notebook 09 with a held span, a one-sided cascade and a centred pull. Update `lab`, the notebook runner and the repository index. Use actual simulated poses for motion and show the joint graph beside them. |

Run `./lab solver`, `./lab test -q -rs` and `./lab python tests/run_notebook.py` in the configured Ubuntu environment. Require all mechanics tests to execute, the existing calibration sweep to match, and notebooks 06–09 to complete. Keep prior compatibility failures visible until retested on the pinned build.

**Phase 7 is complete** when a certified load can cause successive releases in one uninterrupted simulation, surviving fragments respond to fresh loads, restored trials reproduce the events, and incomplete or timestep-sensitive results are clearly identified. Physical validation, tuning the failure policy and reinforcement-learning throughput remain later work.
