# RoBrickLab verification through Phase 6

For the newer contact detector, grip correction, shared jaw scene and recovery tests, see the [contact build checks](contact_builds/checks.md).

**22 December 2026 update.** A [later Linux run](fidelity_review/reproduce.md) at `b9e5427` passed all 162 tests on the pinned MuJoCo 3.4.0. The compatibility issues below describe the earlier setup.

Review completed 2026-12-20 · Working tree at HEAD `c7e0f856` · [Physical checks](README.md#3-check-a-prediction-with-fresh-bricks)

**Later update.** This report records the original Phase 6 behaviour. [Phase 7](phase6_vs_phase7.md) adds progressive release and fixes the bench height issue below. The earlier test counts refer to the original review.

**Verdict.** The native solver reproduces the saved overhang experiment. The main MuJoCo behaviors worked in a compatibility run, with three test failures. Sign-off on the pinned simulation is still open. No new physical measurements or upstream Isaac Sim runs entered this review.

## What ran

WSL launch returned `Wsl/E_ACCESSDENIED`. The available Windows MuJoCo could not parse the project's site welds. I used an isolated copy and checked 92 source, model and notebook files byte for byte against the working tree. The build used Python 3.12.4, MinGW GCC 13.2, Eigen 5.0.0 with the repository patch and pybind11 2.12.0. All three cached build inputs matched the hashes in [build_solver.py](overhang/build_solver.py).

| Phase | Evidence | Result |
| --- | --- | --- |
| 1 · Python binding | Fresh native module, both profiles, invalid input, changed grip, repeated solves | 10/10 solver tests including the Phase 2 sweep |
| 2 · Reproduction | Independently built the standalone C++ driver and Python extension. Ran each against [the reference](overhang/results/sweep.csv) with [verify.py](overhang/verify.py). | Each matched 10,214 rows within the checker tolerances, all decisions exactly, 42 selected rows and the geometry log. |
| 3 · Prediction only | Compared suction and jaw simulations with and without a hypothetical 82 g load | Same final state arrays, time and placement outcome. Both reported overload in prediction mode. |
| 4 · Two bricks | Real payload in the simulation, snap release, replay, reset, invalid seats and unresolved solves | 26/26 combined Phase 3–4 tests passed in the compatibility run. |
| 5 · Dynamic loading | Force ramps, off-centre torque, free fall, jaw release, press, tap and pull | 17/19 passed in the compatibility run. Two unloaded residual checks failed. |
| 6 · Multiple bricks | Component sweep, free groups, compression-only faces, load sharing, manual graph changes, replay, first overload and ten-brick robot build | 18/18 non-robot tests passed without translation. All 20 passed with the adapter, including 14 physical joints held by 9 welds. |

**Two test runs overlap.** With MuJoCo 3.2.0 and NumPy 1.26.4, 28 tests ran directly and passed (10 solver and 18 multi-brick). For wider coverage, a temporary harness translated the site welds into body welds using the two local anchor positions and relative quaternion for the older engine. The compatibility suite had **119 passes, 3 failures and 1 deselection**. It included 73 passes out of 75 mechanics tests. No assertions, project sources or reference results were changed. All nine notebooks passed schema validation. Kernel execution and the Bash notebook refresh test remain unchecked.

### Compatibility failures to reproduce on MuJoCo 3.4.0

| Test | Observed on 3.2.0 | Expected |
| --- | --- | --- |
| [Zero-load ramp](../tests/test_dynamic_weld.py) | Residual Y torque of 2.386 × 10⁻¹⁰ N·m | Absolute error ≤ 10⁻¹⁰ N·m |
| [Jaw release](../tests/test_dynamic_weld.py) | Vertical force −0.022758997 N | −0.022759200 N within about 2.3 × 10⁻⁸ N |
| [0.45 mm jaw press](../tests/test_gripper.py) | `pose error`, height error −0.359 mm and load 0.622 N | Pose within ±0.35 mm and load above 0.70 N, giving `overload` |

The first two residuals are small. The third changes the seating decision. These failures do not establish regressions in the pinned environment. Recheck the contact and settling traces before changing tolerances. The [3.4.0 weld specification](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html#equality-weld) supports the project's original site syntax.

## Independent checks

- At 20 mm past the support edge, the RoBrickLab profile held at 81.043 g and rejected 81.044 g. The BrickSim profile held at 83.306 g and rejected 83.307 g. Maximum absolute force and moment errors in both fresh sweeps were 6.31 × 10⁻¹³ N and 1.51 × 10⁻¹¹ N·mm or less. These figures describe numerical agreement.
- Compared [solve_wrench](overhang/load.hpp) with [ComponentSolver](bricksim/component.hpp) on 1,000 additional six-axis inputs per profile. All 2,000 solved and agreed on the verdict. Maximum absolute relaxation difference was below 1.6 × 10⁻¹⁵. Both paths use the same numerical core. This checks signs, torque origins and geometry mapping.
- For reproducibility, use NumPy `default_rng(42)`, RoBrickLab first, then BrickSim, without resetting the generator. Per trial draw three independent vectors uniformly on [−1, 1]³. Use the first as force F in N, multiply the second by (16, 8, 4.8) mm for the offset r and the third by 0.003 N·m for the free couple. Set T = r × F + couple in SI units. The lower and upper internal demands are (F, T + d × F) and (−F, −T), with d = (0.024, 0, 0.0096) m. See [the fixture test](../tests/test_multibrick.py) for profile masses and insets.
- In the four-brick span a 1 N push split 0.500/0.500 N at the centre and 0.147/0.853 N at +24 mm. Moving to −24 mm reversed the reactions. A 100 ms ramp towards a 20 N upward pull at +24 mm tagged both ends at 2 ms. At 0.125 and 0.0625 ms only the right beam end overloaded first. The finer bracket was 10.487–10.506 N. The sign of the offset reversed the failing side. These are simulated loads.

## Findings before collecting data

1. **Fix bench placement under renumbering.** [Assembly.__init__](../src/csse_robricklab/mechanics/multibrick.py) translates all three axes relative to part 0. In a free span with a bench, putting the beam first moves the base bottom from 0 to −19.2 mm. Initial contacts went from 4 to 16. The existing permutation test has no bench. Set the bench datum from the lowest occupied level or an explicit fixture pose. Test both orders after mapping IDs back, including clearances, first-step contacts and reactions.
2. **Make uncertainty visible in trial results.** [DynamicWeld.step](../src/csse_robricklab/mechanics/dynamics.py) correctly retains the weld on an uncertified step and records the error. [finish_placement](../src/csse_robricklab/assembly.py) can still return `assembled`. Injecting an exception on every `solve_wrench` call gave that outcome with 625/625 suction and 1,550/1,550 jaw checks unresolved. Store placement success separately from solver coverage. A gap prevents certifying survival or the first event across that gap. Keep later confirmed events with a timing qualifier.
3. **Separate stability from grip.** [Sample.status](../src/csse_robricklab/mechanics/components.py) reports joint capacity. A free staircase of three 2×4s, each shifted three columns, still read `holding` after 1 s with about 21.7° of base tilt. A free-standing benchmark needs pose and support observations, even when every joint stays engaged.
4. **Preserve event semantics.** [ramp](../src/csse_robricklab/mechanics/ramp.py) refines detected overloads. A coarse run that misses a transient never triggers replay. For impact tests replay the entire input at finer steps, including apparent holds. A Phase 6 overload leaves the welds enabled. No multi-brick separation or collapse was demonstrated.

The bench issue can be reproduced without a robot or compatibility adapter after building the extension.

```python
from csse_robricklab.bricks import HEIGHT
from csse_robricklab.layouts import span
from csse_robricklab.mechanics import Assembly

for order in ([0, 1, 2, 3], [3, 0, 2, 1]):
    world = Assembly([span()[i] for i in order], fixed=(), bench=True)
    bottom = world.pose(order.index(0))[0][2] - HEIGHT / 2
    print(order, round(1000 * bottom, 3), "mm")
```

## Sign-off on the pinned environment

From the [configured Ubuntu checkout](../README_INSTALL.md), run the unmodified project with its locked dependencies. Record the revision, build log, dependency versions, skip reasons and test results. Confirm that the solver tests ran and notebooks 06–08 executed.

```bash
./lab python -c "import mujoco, numpy; print(mujoco.__version__, numpy.__version__)"
./lab solver
./lab test -q -rs
./lab python tests/run_notebook.py
```

Expected versions are MuJoCo 3.4.0 and NumPy 2.2.6. A clean run establishes software behavior on that build. The [physical checks](README.md#3-check-a-prediction-with-fresh-bricks) address the separate question of predictive accuracy.
