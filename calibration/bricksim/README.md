# BrickSim source used by the experiments

[BrickSim revision f852149](https://github.com/intelligent-control-lab/BrickSim/tree/f8521493083f5d17942f0acff7d33564ded8b846) supplies the C++ calculations. The [MIT licence](LICENSE) covers the copied and adapted code. The [overhang guide](../overhang/README.md) gives the build command and explains the physics.

## What came from upstream

- [`solver.hpp`](solver.hpp) contains the original [`BreakageSolver` class](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_solver.cppm#L433-L1635). We use C++ headers and a local warning printer in place of module imports and omit the JSON converters. The numerical class body is unchanged.
- [`contacts.hpp`](contacts.hpp) adapts [brick masses](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/brick_part.cppm#L12-L57), [dimensions](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/units.cppm), [stud contact locations](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/connections.cppm#L124-L191) and [initial squeeze](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L829-L887). The contact routine returns a list and supports parallel bricks at zero relative rotation.
- The [upstream stability rule](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/tools/static_solve.cpp#L193-L200) accepts a solved, connected structure when every joint stays within the [overload tolerance](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_solver.cppm#L37-L40).

## What this repository supplies

The [fixture](../overhang/fixture.hpp) constructs two rectangular bricks directly. It adapts BrickSim's [coordinate transforms](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L688-L731), supplies the four corners of their shared face and checks that two studs give six contacts.

The [driver](../overhang/sweep.cpp) adds a hanging weight to the usual gravity calculation. It supplies forces and turning effects for the upper brick and the equal opposing reaction at the fixed base. Each row starts with a fresh solver state. The saved results come from this standalone calculation. Running the full Isaac Sim scene or a MuJoCo controller is unnecessary.

## Keeping the calculation reproducible

The [runner](../overhang/run.py) pins the [Eigen archive](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/source_deps.toml) and the [compatibility patch](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/sdk_patches/eigen.patch) by SHA-256. It builds in a temporary directory. If changing the solver version, keep the old reference data, check the licence, and compare the old and new predictions before recording a new baseline.
