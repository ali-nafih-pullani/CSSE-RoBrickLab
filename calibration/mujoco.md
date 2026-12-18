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

## Further work for larger structures

Loose supports, multiple load paths and progressive failure need further work.

### Keep track of all the supports

```text
                    Beam
                  /      \
           2 studs        2 studs
              /              \
          Left pier       Right pier
              \              /
                Fixed base
```

A beam can send load through either pier. If the left joint breaks, the right joint may still hold. Recalculate the remaining connections before deciding what else comes loose. The two-brick test only covers one joint. A bridge needs a calculation for every brick in the connected group together.

### Pass the right loads to the solver

- At rest, include each brick's weight and any external pushes. Record where each force acts. A 1 N push 20 mm from the edge adds 20 N·mm of turning effect.
- During motion, include changes in linear and angular momentum. Use forces and moments in the same coordinate system and time interval. Count each load once. The artificial forces that keep an internal weld closed are already being solved for.
- For a fixed base, include the opposing force and turning effect from its fixture. For a loose base, allow the whole assembly to tip. The [load calculation](overhang/load.hpp) assumes a clamp.
- Keep the original load calculation available for comparison with [BrickSim's moving-body calculation](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L932-L1004).

### Release connections in a structure

Give every brick that could fall a free joint. Prepare switchable [MuJoCo welds](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html#equality-weld) for candidate connections. Keep the list of stud connections separate from the welds that hold a group together.

When the solver confirms an overload, update that list, release the affected weld through `data.eq_active` and restore collisions between newly separate groups. Avoid attaching the same pair again until it has separated and passed a fresh seating check. Let MuJoCo advance one step. The brick may fall, tip or come to rest on another support.

Use the [physical checks](README.md#3-check-a-prediction-with-fresh-bricks) before trusting these predictions for a real build. A single fixed mass limit would miss changes in support, lever length and direction of the applied force.
