# From a successful snap to a connection that can break

**Today** the robot checks whether it placed the brick well enough to snap. **The proposed next step** asks whether the stud connections can still hold after each change in load.

For example, the same placement can pass with 80 g or 82 g added later. With a fixed base and the weight 20 mm past the edge, the [standalone calculation](overhang/README.md) predicts a hold at 80 g and an overload at 82 g. The current MuJoCo simulation has no rule that releases the brick at either load.

## Compare the two paths

A *weld* is MuJoCo's way of keeping two objects together. The left path decides when to turn it on. The right path also decides when to turn it off.

```text
          CURRENT PLACEMENT                       PROPOSED EXTENSION

            UR5e controller                        UR5e controller
                   │                                      │
                   ▼                                      ▼
       ┌───────────────────────┐              ┌─────────────────────────┐
       │        MuJoCo         │              │         MuJoCo          │
       │ Arm and gripper move  │              │ Arm and gripper move    │
       │ Bricks touch and move │              │ Gravity and collisions  │
       └───────────┬───────────┘              │ move the bricks         │
                   │                          └────────────┬────────────┘
         At placement time                                 │
                   ▼                          At placement, use the same
          Do studs overlap?                   seating checks on the left
           Is the pose close?                              │
        Jaw press in range too?                            ▼
             /           \                    ┌─────────────────────────┐
           Yes            No                  │ Track every connection  │
            │              │                  │ Which bricks touch?     │
            ▼              ▼                  │ Which studs engage?     │
       Turn on weld    Leave loose            └────────────┬────────────┘
            │              │                               │
            └──────┬───────┘                    Positions, forces and
                   │                              turning effects
                   ▼                                       ▼
       ┌───────────────────────┐              ┌─────────────────────────┐
       │ Release and lift away │              │ BrickSim-style solver   │
       │ Check the final pose  │              │ Share loads among studs │
       │ A load cannot trigger │              │ Allow small bends       │
       │ a weld release        │              │ Check grip and balance  │
       └───────────┬───────────┘              └────────────┬────────────┘
                   │                                       ▼
                   │                              Can it still hold?
                   │                                /             \
                   │                              Yes              No
                   │                               │                │
                   │                           Keep weld     Release weld
                   │                               │                │
                   │                               └────────┬───────┘
                   ▼                                        ▼
           Next MuJoCo step                        Next MuJoCo step
                                                Recheck as loads change
```

The proposed diagram shows one connection and a successful calculation. If the calculation fails to finish, record an unknown result and investigate it. A numerical failure alone gives no evidence that a brick broke.

## What the repository does today

| Question | Current rule | Where to look |
| --- | --- | --- |
| Do any studs line up? | Count shared cells on the planned grid. A three-column offset leaves 1 × 2 cells. | [`Stack.overlap`](../src/csse_robricklab/bricks.py) |
| Is the brick seated? | Allow up to 0.5 mm sideways, 0.35 mm in height and 2° in angle. Suction needs overlap and a passing pose. | [`Error.fits` and `Experiment.run`](../src/csse_robricklab/assembly.py) |
| Did the jaws press enough? | Also require a settled support force of 0.20–0.70 N. | [`seating_check`](../src/csse_robricklab/jaw_assembly.py) |
| What holds the brick? | Boxes collide. Studs are visual. The `snap` weld holds the placed piece to one support. | [`add_brick` and `build_model`](../src/csse_robricklab/scene.py) |
| Can earlier placements move? | The bridge planner finds every support, chooses the first as its anchor and fixes earlier bricks. | [`supports` and `placement_trial`](../src/csse_robricklab/structure.py) |

The two uses of **0.70 N** have different meanings. The jaw check measures the total downward press at placement. BrickSim uses about 0.70 N as a starting estimate of grip at **one** internal contact. Copying that number into a MuJoCo friction setting would also mix a force in newtons with a unitless coefficient.

## A practical route to integration

### 1. Predict without changing motion

After a successful placement, record the grid positions, brick sizes, masses and every support. Start with the same fixed pair as the [overhang test](overhang/README.md). Ask the solver for its prediction alongside the existing placement result. Compare 0 g, 80 g and 82 g before letting that answer affect motion.

### 2. Keep track of all the supports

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

### 3. Pass the right loads to the solver

- At rest, include each brick's weight and any external pushes. Record where each force acts. A 1 N push 20 mm from the edge adds 20 N·mm of turning effect.
- During motion, include changes in linear and angular momentum. Use forces and moments in the same coordinate system and time interval. Count each load once. The artificial forces that keep an internal weld closed are already being solved for.
- For a fixed base, include the opposing force and turning effect from its fixture. For a loose base, allow the whole assembly to tip. The [test driver](overhang/sweep.cpp) assumes a clamp.
- Keep the original load calculation available for comparison with [BrickSim's moving-body calculation](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L932-L1004).

### 4. Let the physics engine handle the fall

Give every brick that could fall a free joint. Prepare switchable [MuJoCo welds](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html#equality-weld) for candidate connections. Keep the list of stud connections separate from the welds that hold a group together.

When the solver confirms an overload, update that list, release the affected weld through `data.eq_active` and restore collisions between newly separate groups. Avoid attaching the same pair again until it has separated and passed a fresh seating check. Let MuJoCo advance one step. The brick may fall, tip or come to rest on another support.

Use the [physical checks](README.md#3-check-a-prediction-with-fresh-bricks) before trusting these predictions for a real build. A single fixed mass limit would miss changes in support, lever length and direction of the applied force.
