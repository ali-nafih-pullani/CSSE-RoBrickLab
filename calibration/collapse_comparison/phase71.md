# Phase 7.1 · Choosing a collapse mode

**Phase 7 stays the default.** Choose the optional BrickSim preset to study when a whole piece can separate. Run [notebook 11](../../notebooks/11_collapse_modes.ipynb) to see both modes on the same clock.

```bash
./lab solver
./lab notebook 11
```

Restart any open kernel after rebuilding. The new preset uses the brick mass table in the compiled solver.

## One bridge, two outcomes

![Grips after three checks of a 20 N pull](bridge_steps.svg)

Pull brick 3 upward, 24 mm to the right of its centre. Let the force rise for 100 ms. The times below start at the beginning of the pull. A check at 51.750 ms changes the grips at 51.875 ms with the 0.125 ms step.

| Test | Phase 7 | BrickSim preset |
| --- | --- | --- |
| 20 N pull | Right at 51.750 ms, left at 51.875 ms | Both at 52.000 ms |
| 10.55 N pull | Right at 95.750 ms, left at 95.875 ms | No break |
| Six stairs, 0.35 N push | Groups of 1, 3 and 2 | Groups of 1 and 5 |
| Ten bricks, 40 N pull | Two grips, then two more | Four grips together |

In the gentle pull, the right support still reaches the beam through the base and the left support. The preset keeps the bridge intact. In the stronger pull, both ends become overloaded. Losing both is the smallest change that frees the beam.

On the stairs the preset releases grip 0–1 at the 26.750 ms check. With the wait set to zero, grip 3–4 also goes at 64.125 ms. The gap is 37.375 ms. With a 50 ms wait, that brief overload passes. Both runs use the same masses, dimensions and release rule.

These values come from the MuJoCo simulations in this project. The upstream authors did not run these bridge and staircase tests. The examples use 50 ms of settling and 160 ms of follow-up. The staircase push rises over 80 ms and continues through the first split. The ten-brick test pulls on the centre of brick 5.

## Four independent choices

```python
from dataclasses import replace
from csse_robricklab.mechanics import Assembly, PHASE7, BRICKSIM, collapse_ramp
from csse_robricklab.layouts import span

rule_only = replace(PHASE7, rule="minimum_cut")
no_wait = replace(BRICKSIM, cooldown_s=0.0)
impact_only = replace(PHASE7, correct_moments=True)

world = Assembly(span(), config=BRICKSIM, bench=True, timestep=.000125)
world.step(400)
trial = collapse_ramp(world, 3, -10.55, 24, follow_s=.16)
print(trial.config, trial.status, trial.final_groups)
```

| Choice | Phase 7 | BrickSim preset |
| --- | --- | --- |
| `rule` | `"largest"` · largest overload and ties within 0.00000001 | `"minimum_cut"` · keep healthy paths, then find the smallest set of overloaded grips that separates the ends of a worst eligible grip |
| `cooldown_s` | 0 | 0.05 seconds per newly built or changed group |
| `profile` | `"RoBrickLab"` · 0.29 g per stud, 0.1 mm inset on each side | `"BrickSim"` · BrickSim mass table or its estimate for other sizes, full nominal width |
| `correct_moments` | `False` | `True` · account for small shifts during impact |

Both presets keep gravity at 9.81 m/s², the grip friction setting at 0.2 and the initial squeeze at 3.5 N. Both keep the overload threshold above 0.001. The brick profile sets the moving mass, collision box and grip footprint together. A 2 × 4 changes from 2.32 g to 2.16 g and from 31.8 mm to 32 mm long. Its height stays at 9.6 mm. Decorative studs do not collide. Build a fresh world when switching the profile.

The wait starts when a connected group forms. Time spent settling counts. A break starts new clocks for the changed groups. Other groups keep their clocks. The wait rounds to the nearest whole simulation step. A warning during the wait does not remove a grip or clear the load. Only a current overload can cause a break.

For each group, the new rule first joins bricks linked by healthy grips. It ignores a warning inside one such set. Each remaining overloaded grip counts once, including parallel paths. For exact ties at the highest eligible overload, the smallest split wins. Local brick order decides any remaining tie. BrickSim can choose a different equal option.

### Why the impact check changes

A hit can briefly shift two joined bricks by a few hundredths of a millimetre. The grip calculation expects them at their planned locations. That small offset changes how far a force acts from the centre of a brick, and therefore how much it turns the brick.

The new option moves the turning calculation to the planned centres. It treats each pair of opposite weld forces as acting at their midpoint. The correction keeps the measured forces and the real table contact. It leaves the balance limits in place. A failed check still stops the trial with an unknown result. [The test](../../tests/test_collapse_modes.py) gives three bricks a 0.03 mm shift and a 0.002 radian twist. It checks both the remaining turning error and the individual forces.

## Drop tests

**All 27 preset trials reached 400 ms.** The original 27 Phase 7 trials stopped after impact. A stop gives no final prediction. The preset changes four settings together, so this comparison alone cannot assign all the improvement to one change.

| Build | Published physical and BrickSim result | MuJoCo preset, 9 trials per shape | First release check at the central angle and 0.125 ms step |
| --- | --- | --- | --- |
| Bench | Two pieces near the middle | 14 + 16 bricks every time | 178.750 ms · grips 14–24 and 15–24 |
| Guitar | Neck and body separate | 9 + 10 bricks every time | 171.375 ms · grip 8–9 |
| Bookshelf | One piece | 26 bricks together every time | No break |

The broad pattern agrees across the three examples. The local shapes are close matches from a public dataset. The exact video builds and starting poses remain unconfirmed. These numbers do not establish matching break times, flight paths or landing positions. The 400 ms end is a fixed observation time. Some pieces can still be moving.

The release height is 144 mm above a rigid flat table. Each shape starts from rest. Bench angles are −7°, 0° and +7°. Guitar angles are −92°, −90° and −88°. Bookshelf angles are −2°, 0° and +2°. Each angle runs at 0.5, 0.125 and 0.0625 ms per step. The stored results used MuJoCo 3.2.0 on Windows. The [Linux repeat on MuJoCo 3.4.0](../fidelity_review/reproduce.md) reproduced every row, including the times.

- [All 27 runs](results/phase71_drops.csv) · groups and release times at the start of the checked step. A vertical bar separates events or groups. A space separates simultaneous releases or bricks in a group.
- [Original trials](README.md) · shape selection, published video, physical results and original Phase 7 stops.
- [Local geometry](drop_shapes.json) · original structure IDs from [StableText2Brick](https://huggingface.co/datasets/AvaLovelace/StableText2Brick/tree/fd4c7b12cf925325665b7d1117615a18f1296b7a/data). Each row lists column, row, level, width and depth in the normalized grid. The row number starting at zero is the brick ID.
- [Repeat script](drop_trials.py) · three central drops by default. Add `--all` for the full set, `--phase7` for the original settings or `--shape guitar` for one shape.

```bash
./lab python calibration/collapse_comparison/drop_trials.py
./lab python calibration/collapse_comparison/drop_trials.py --all
./lab test -q tests/test_collapse_modes.py
```

## What still differs from BrickSim

Both engines move individual bricks. RoBrickLab links each group to a central brick or clamp. The installed BrickSim uses [a tree and extra constraints in PhysX](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/physics_graph.cppm#L62-L70). It [estimates one group motion](../fidelity_review/findings.md#which-part-of-bricksim-was-transferred) for the load calculation. Table contacts, impact forces and motion after a split can differ. This project checks seated, parallel rectangular bricks. It uses a fresh strength calculation on each step. BrickSim can reuse the previous solution. A close result here does not replace physical validation.

The preset follows BrickSim revision `f852149`. See the [release rule](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_selector.cppm), [per-group wait](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_monitor.cppm#L237-L257), [default settings](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L217-L234) and [local copy of the mass table](../bricksim/contacts.hpp).
