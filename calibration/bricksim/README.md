# BrickSim source used by the experiments

[BrickSim revision f852149](https://github.com/intelligent-control-lab/BrickSim/tree/f8521493083f5d17942f0acff7d33564ded8b846) supplies the C++ calculations. The [MIT licence](LICENSE) covers the copied and adapted code. The [overhang guide](../overhang/README.md) gives the build command and explains the physics.

## What came from upstream

- [`solver.hpp`](solver.hpp) contains the original [`BreakageSolver` class](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_solver.cppm#L433-L1635). We use C++ headers and a local warning printer in place of module imports and omit the JSON converters. The numerical class body is unchanged.
- [`contacts.hpp`](contacts.hpp) adapts [brick masses](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/brick_part.cppm#L12-L57), [dimensions](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/units.cppm), [stud contact locations](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/core/connections.cppm#L124-L191) and [initial squeeze](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage.cppm#L829-L887). The contact routine returns a list and supports parallel bricks at zero relative rotation.
- The [upstream stability rule](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/tools/static_solve.cpp#L193-L200) accepts a solved, connected structure when every joint stays within the [overload tolerance](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/breakage_solver.cppm#L37-L40).

## How Python runs a load

The [Python module](../../src/csse_robricklab/mechanics/__init__.py) calls the [C++ interface](../../native/bricksim/bindings.cpp) directly. The original solver keeps its [two-brick geometry](../overhang/fixture.hpp). Phase 6 uses [ComponentSolver](component.hpp) to build the contacts for an entire connected group, including additional faces that can push without gripping. Both reuse the same numerical solver. Each load starts with a fresh calculation.

```text
Python test ───┐
               ├─► Weight and distance ─► BrickSim ─► Hold or overload
C++ test ──────┘                               │
                                               └─► Six contact forces
```

[Both tests share one calculation](../overhang/load.hpp). It applies gravity and the added weight, then balances the force and turning effect at the clamp. [The Python test](../overhang/run_python.py) calls the solver once per load. [The C++ test](../overhang/sweep.cpp) does the same without Python.

## Build inputs

[The build script](../overhang/build_solver.py) checks downloaded files before use. It uses [Eigen 5.0.0](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/source_deps.toml) with [BrickSim's patch](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/sdk_patches/eigen.patch). The Python build also uses pybind11 2.12.0. It puts the compiled file beside the Python module. Git ignores that file.
