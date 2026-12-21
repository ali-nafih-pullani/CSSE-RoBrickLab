# Test a two-brick connection in MuJoCo

Use the robot to seat an overhanging brick, then test a load after the tool lifts away. The lower 2×4 is clamped. The upper 2×4 extends three columns along +X, leaving two studs engaged and six clutch contacts. The [RoBrickLab fixture](overhang/fixture.hpp) assumes full seating, a 2.32 g upper brick and gravity of 9.81 m/s².

## Compare the three modes

After [project setup](../README.md#quick-start), run `./lab solver` once to [build and verify the optional module](overhang/README.md#repeat-the-experiment). The default geometric mode runs without it.

| Command | Expected result |
| --- | --- |
| `./lab demo --column 3` | Original geometric snap, no strength check |
| `./lab demo --mode predict --mass-g 82` | Assembled, with a hypothetical overload |
| `./lab demo --mode bricksim --mass-g 80` | Load applied, snap holds |
| `./lab demo --mode bricksim --mass-g 81.043` | Snap holds at relaxation 0.00099336 |
| `./lab demo --mode bricksim --mass-g 81.044` | Snap releases at relaxation 0.00100466 |
| `./lab demo --mode bricksim --mass-g 80 --arm-mm 24` | Same 80 g farther out, snap releases |

Add `--tool jaws` to use the parallel jaws. The two solver modes select column 3 automatically. Both accept finite, nonnegative `--mass-g` and `--arm-mm`. The defaults are 0 g and 20 mm beyond the support edge. Other brick geometries and extra supports fall outside this fixture.

### Watch the release

```bash
./lab demo --mode bricksim --mass-g 82 --viewer
./lab demo --mode bricksim --mass-g 82 --gif outputs/overhang.gif
```

Select **4 Side** and **Load** in the viewer. The white arrow shows the added mass. Use the arrow keys to step through the tip or **Space** to play. **M** switches between the seated BrickSim prediction and the current MuJoCo contacts. The GIF slows the load stage to show the tip. In prediction mode, choose **Finish** to read the hypothetical result.

### Run from Python

```python
from csse_robricklab.assembly import Experiment
from csse_robricklab.bricks import Stack
from csse_robricklab.mechanics import Overhang

for grams in (40, 80, 82):
    load = Overhang(mass_g=grams, arm_mm=20, breakable=True)
    trial = Experiment(Stack(column=3), overhang=load)
    result = trial.run()
    print(grams, result.outcome, result.final.angle_deg)
    if result.stability:
        print(result.stability.verdict, result.stability.moment_nmm)
```

Use `breakable=False` for prediction only. The same `overhang` argument works with `JawExperiment`. A failed placement skips the load and returns `stability=None`. An unresolved numerical solve gives `verdict="unknown"`, records `stability.error`, and leaves the snap and mass unchanged. Successful calculations expose the [native diagnostics](overhang/README.md#read-and-check-the-files) on `stability.solution`.

## How the load reaches the brick

1. After a successful snap and retraction, the [overhang check](../src/csse_robricklab/mechanics/overhang.py) calls the C++ solver once for the prescribed static load. The displayed moment includes the upper brick's weight. At 80 g and 20 mm the total is **15.880 N·mm** about the support edge.
2. In breakable mode, MuJoCo adds a point mass rigidly attached to the upper brick at mid-height and centred across its width. At a 20 mm arm it sits **11.9 mm from the upper brick's centre**. The simulation [recomputes model constants after changing mass](https://mujoco.readthedocs.io/en/3.4.0/programming/simulation.html#mjmodel-changes), so the added weight and inertia follow the brick after detachment. The point has no collision shape. The snap uses higher impedance in this mode to keep the seated pose under load.
3. The [native decision](overhang/load.hpp) requires convergence, settled normal forces and certification. Relaxation above 0.001 releases the snap. At 80 g the busiest contact reaches 100% utilization and the connection still holds.
4. MuJoCo advances another half second with box collisions active. A broken connection stays off until a fresh trial. Replay restores the point mass as well as the snap when seeking. The panel retains the prediction for the seated pose throughout the fall.

Run `./lab test -q tests/test_solver.py tests/test_overhang.py` after building. The 0.001 g bracket describes the numerical sweep. [Physical validation](README.md#3-check-a-prediction-with-fresh-bricks) is still needed.

## Placement rules

| Question | Current rule | Where to look |
| --- | --- | --- |
| Do any studs line up? | Count shared cells on the planned grid. A three-column offset leaves 1 × 2 cells. | [`Stack.overlap`](../src/csse_robricklab/bricks.py) |
| Is the brick seated? | Allow up to 0.5 mm sideways, 0.35 mm in height and 2° in angle. Suction needs overlap and a passing pose. | [`Error.fits` and `Experiment.run`](../src/csse_robricklab/assembly.py) |
| Did the jaws press enough? | Also require a settled support force of 0.20–0.70 N. | [`seating_check`](../src/csse_robricklab/jaw_assembly.py) |
| What holds the brick? | Boxes collide. Studs are visual. The `snap` weld holds the placed piece to one support. | [`add_brick` and `build_model`](../src/csse_robricklab/scene.py) |
| Can earlier placements move? | The bridge planner finds every support, chooses the first as its anchor and fixes earlier bricks. | [`supports` and `placement_trial`](../src/csse_robricklab/structure.py) |

The two uses of **0.70 N** have different meanings. The jaw check measures the total downward press at placement. BrickSim uses about 0.70 N as a starting estimate of grip at **one** internal contact. Copying that number into a MuJoCo friction setting would also mix a force in newtons with a unitless coefficient.

## Dynamic loads

Phase 5 keeps the same clamped pair and reads the load at every attached step. Rebuild the extension with `./lab solver` and restart the kernel. [Notebook 07](../notebooks/07_dynamic_weld.ipynb) contains the [recording](../media/dynamic_weld.gif) and live controls. Recreate it with `./lab dynamic --gif outputs/dynamic_weld.gif`.

The comparison copies the seated state and applies the same UR5e joint commands in both simulations. Both use the stiffer snap and the same contact probe. The left side keeps the original permanent attachment rule. Only the right side can release. After release the forces can differ because the robot is pushing on a moving brick.

| Experiment | What to look for |
| --- | --- |
| `./lab dynamic --depth-mm .05` | A gentle press leaves both welds on |
| `./lab dynamic --depth-mm .20` | At 20 mm past the edge, only the Phase 5 brick tips |
| `./lab dynamic --depth-mm .20 --arm-mm 10` | Bringing the probe closer leaves both welds on |
| `./lab dynamic --action tap` | A brief impact can release the snap between display frames |
| `./lab dynamic --action pull` | The suction grip remains attached as the snap releases |

### Transfer forces to BrickSim

The [step monitor](../src/csse_robricklab/mechanics/dynamics.py) reads MuJoCo's dynamics from the same physics step. The effective load on the free joint is

```text
qfrc_smooth + Jᵀ × external constraint forces − M × qacc
```

The smooth force includes applied loads and subtracts bias, which accounts for gravity and velocity-dependent effects. The monitor projects the remaining constraint forces through the Jacobian. These include jaw, probe, suction and collision reactions. It excludes the snap and the supporting face between the two connected bricks because BrickSim solves those internally. Subtracting the inertial term removes the load spent accelerating the piece. See [MuJoCo's equations of motion](https://mujoco.readthedocs.io/en/3.4.0/computation/index.html) and [mass matrix multiplication](https://mujoco.readthedocs.io/en/3.4.0/APIreference/APIfunctions.html#mj-mulm).

The free joint sits at the upper brick's centre. Its rotational components are transformed to the world axes aligned with the fixture. The [native solver](overhang/load.hpp) receives total force in N and torque in N·m via `solve_wrench`. It balances the fixed base without adding gravity again. A certified overload disables the snap for the next step. An unresolved step is recorded and leaves the snap on. A release sample remains available as `trial.weld.failure`.

```python
from csse_robricklab.assembly import Experiment
from csse_robricklab.bricks import Stack

trial = Experiment(Stack(column=3), dynamic=True)
result = trial.run()
if result.outcome == "assembled":
    trial.weld.step(trial.data, nstep=50)
    print(trial.weld.last.wrench, trial.weld.unresolved)
```

The same option works with `JawExperiment`. To keep checking after placement, use `trial.weld.step` or pass `weld=trial.weld` to `robot.move` or `robot.hold`. Direct calls to `mj_step` bypass the monitor.

### Validate the load

Run `./lab test -q tests/test_dynamic_weld.py`. A slowly ramped vertical force at 20 mm reproduces the 81.043 g hold and 81.044 g release. An off-centre sideways push checks all three torque components against the cross product of position and force. In free fall, the measured load on the connection drops to zero.

A sudden step can excite the compliant weld and change the peak. The displayed press force is the measured contact normal. The full solver input also includes shear, moments and inertia, so the robot's release force can differ from a static hanging weight.

The probe contacts the brick's collision box. Studs remain visual in MuJoCo. BrickSim evaluates a fully seated connection at each instant. The impact and pull examples are simulations awaiting physical validation.

## Dynamic assemblies

[Notebook 08](../notebooks/08_dynamic_bridge.ipynb) introduces Phase 6. Run `./lab solver` after updating and restart the kernel.

```python
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, ramp
from csse_robricklab.mechanics.build import place

bridge = Assembly(span(), robot=True)
for part in (1, 2, 3):
    place(bridge, part)
    if bridge.first or bridge.unresolved:
        raise RuntimeError(bridge.first or bridge.last_error)
ready = bridge.checkpoint()
for offset in (0, 24):
    bridge.restore(ready)
    trace = ramp(bridge, 3, 1, offset)
    print(trace.status, trace.added((0, 1)), trace.added((0, 2)))
bridge.restore(ready)
pull = ramp(bridge, 3, -20, 24)
print(pull.status, pull.last.overloaded, pull.bracket_ms, pull.unresolved)
```

A positive ramp presses down. A negative ramp pulls up. The horizontal offset is measured in millimetres from the loaded brick's centre along world X. `added` subtracts the initial reaction, including the bridge's own weight. The 1 N push splits about equally at the centre, then about 0.15 N left and 0.85 N right at +24 mm.

The same four-brick bridge has different physical grips and software links.

| What the links represent | Connected pairs | Count |
| --- | --- | ---: |
| Physical grips between touching bricks | Base to each pier, then each pier to the beam | 4 |
| MuJoCo welds that keep the bridge together | Base to each pier and base to beam | 3 |

Use the [side-by-side demo](../notebooks/09_phase6_vs_phase7.ipynb) to see the physical grips change.

### Which joints count?

- Each ID indexes the plan. A joint is a pair of IDs in lower, upper order. The clamped base is 0 by default. `Assembly(span())` starts with all overlapping supports seated. `robot=True` starts with loose stock and seats all available supports together after each successful pickup.
- Every movable brick keeps its own body. [Assembly](../src/csse_robricklab/mechanics/multibrick.py) uses one weld from a central brick or clamp to every other member of each group. The four-brick bridge has three welds and four stud connections. The ten-brick bridge has nine welds and fourteen connections.
- The [strength calculation](bricksim/component.hpp) includes every seated joint in one solve per connected group per step. Internal box collisions are off. Touching faces in the same group can carry compression even without stud grip. Separate groups, the bench and the robot retain normal MuJoCo contact.
- Use `fixed=()` for free flight, add `bench=True` for a table, or set `engaged=()` to start with loose parts at the planned locations. `connect((1, 3), (2, 3))` checks alignment and relative speed before committing either joint. `disconnect((2, 3))` is a manual intervention. Both operations update welds and collisions together.

### Loads and results

Each tick uses acceleration and forces from that same MuJoCo solve. The required internal force is mass times acceleration minus smooth and external forces. The calculation also includes the turning effect about each brick centre. It excludes the artificial holding welds, keeps tool and contact forces, rotates into common brick axes and balances a clamp only when one exists. Free groups must balance on their own. `bridge.load(i, force_n, offset_mm, torque_nm)` sets a persistent force and couple in world axes.

The [monitor](../src/csse_robricklab/mechanics/components.py) checks convergence, certification and force and moment balance. A failed check records an unknown sample in `last_error` and increments `unresolved`. A certified relaxation above 0.001 stops the run and retains every overloaded joint at that step in `first.overloaded`. A later call to `step` returns the same event. Restore an earlier checkpoint to try a different load.

The [ramp](../src/csse_robricklab/mechanics/ramp.py) repeats an overload with steps of at most 0.125 ms, preserving the original joint set in `coarse_edges`. The time window spans the last clear sample and the first overload, relative to the start of the ramp. Gaps suppress that window. A coarse overload that disappears on replay gives an unknown result. Refinement leaves the world at the smaller step until restoration.

### Limits

Use parallel, fully seated rectangular bricks, at most 30 per scene and one clamp per connected group. MuJoCo uses boxes, with studs for display. RoBrickLab uses 0.29 g per stud and trims 0.1 mm from each side. [BrickSim](bricksim/README.md) supplies the grip model. Its reference mass and dimensions can differ.

Run `./lab test -q tests/test_multibrick.py` for the [checks](../tests/test_multibrick.py). The [physical checks](README.md#3-check-a-prediction-with-fresh-bricks) are still needed before treating a prediction as measured strength.

## Progressive collapse

Use [notebook 09](../notebooks/09_phase6_vs_phase7.ipynb) to compare the modes. Try [notebook 10](../notebooks/10_progressive_collapse.ipynb) for drops, partial damage and a moving staircase.

```python
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, collapse_ramp

bridge = Assembly(span(), bench=True, timestep=0.000125)
bridge.step(400)
ready = bridge.checkpoint()
for stop in (True, False):
    bridge.restore(ready)
    trial = collapse_ramp(bridge, 3, -20, 24, unload_on_first=stop)
    print(trial.status, trial.final_groups)
    for event in trial.failures:
        print(event.sample.time, event.time, event.removed, event.after)
    if not trial.complete:
        print(trial.last.errors)
```

The first time is the start of the checked step. The second is when the grip changes. Both are in seconds from the start of the simulation. Subtract `trial.baseline.time` to get seconds from the start of the ramp.

The ramp lasts 0.1 s by default. It stops loading when the target loses its last path to a clamp. Use `unload_on_first=True` to stop at the first release anywhere. Use `unload_on_split=False` to keep loading through a split or to load a free group. The test force clears after the peak at the latest. The default `follow_s=0.2` adds 0.2 s after the scheduled ramp. Use whole numbers of steps for both durations.

For a custom test, finish building first. Call `bridge.start_collapse()` once. Set the force with `bridge.load(...)` and call `bridge.step()`. A manual force persists until you change it. For a drop, use `fixed=(), bench=True, clearance_mm=20`. Inspect `bridge.failures` for the history and `bridge.halted` for a stop. A fresh ramp needs a fresh world or a restored pre-load checkpoint.

Run `./lab test -q tests/test_collapse.py tests/test_multibrick.py`. Read the [release rules and measured results](phase6_vs_phase7.md) before interpreting a break.

## Optional Phase 7.1 settings

Rebuild with `./lab solver` and restart the kernel. Open [notebook 11](../notebooks/11_collapse_modes.ipynb) with `./lab notebook 11`. Leave out `config` to keep Phase 7. The optional profile changes the brick masses and sizes when the world is built. The release rule takes effect only after you start collapse.

```python
from dataclasses import replace
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly, PHASE7, BRICKSIM, collapse_ramp

for settings in (PHASE7, BRICKSIM, replace(BRICKSIM, cooldown_s=0.)):
    world = Assembly(span(), bench=True, timestep=.000125, config=settings)
    world.step(400)
    trial = collapse_ramp(world, 3, -20, 24)
    print(trial.config, trial.status, [f.removed for f in trial.failures])
```

`world.first` holds the first overload warning. It can precede a break or pass without one. Use `trial.failures` for actual releases. Check `trial.complete` before using the final groups. See the [settings, limits and drop trials](collapse_comparison/phase71.md). Run `./lab test -q tests/test_collapse_modes.py` for the new checks.
