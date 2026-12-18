# Two studs holding a 2×4 overhang

**How much extra mass can we hang 20 mm past the edge?** About **81 g** with RoBrickLab's brick dimensions. At 80 g the studs can hold. At 82 g they cannot supply enough grip to stop the brick turning.

The lower brick is clamped. The upper brick is fully pressed on, three columns to the right. Every load starts from the same position. This is a calculation with [published calibration values](../README.md#where-the-numbers-came-from). We have no physical measurements of this particular pair.

```text
Side view                                      Added mass
                              Brick weight         ↓
                                    ↓              │
                 ┌─────────────────────────────────────┐
                 │             Upper 2×4               │
                 └─────────────────────────────────────┘
  ─ ─ ─ ─ ─ ─ ─ ─┬─────────┐        │              │
       Fixed     │  Grip   │        │              │
       lower 2×4 │  here   │        │              │
  ─ ─ ─ ─ ─ ─ ─ ─┴─────────┘        │              │
                           ▲← 8.1 mm→              │
                     Support edge                  │
                           └──────── 20 mm ────────┘
```

## Repeat the experiment

From the repository root, use Python 3.10 or later. To check the saved data offline, run

```bash
python3 calibration/overhang/verify.py
```

To **compile and run the actual solver** and compare every row with the saved data, run

```bash
python3 calibration/overhang/run.py
```

Tested on Ubuntu 24.04 under WSL with GCC 13.3. The build uses `g++` 13 or later, an x86-64-v3 capable CPU, `curl` and `patch`. On Ubuntu 24.04 the compiler and tools are available through `sudo apt install g++ curl patch`. To select a version explicitly, prefix the run command with `CXX=g++-13`.

The first run downloads Eigen 5.0.0 and BrickSim's small compatibility patch. It checks both file hashes before use. Later runs reuse `calibration/.cache/`. The driver writes only to the cache and `overhang/outputs/`. It runs without a robot, MuJoCo, Isaac Sim or a Python package install.

### Expected results

All masses below are **additional**. The first pair of numbers brackets the point where the contacts need extra grip. The next two columns apply BrickSim's small numerical allowance.

| Inputs | Grip limit between | Last accepted | First rejected |
| --- | ---: | ---: | ---: |
| RoBrickLab | 80.955–80.956 g | 81.043 g | **81.044 g** |
| BrickSim | 83.216–83.217 g | 83.306 g | **83.307 g** |

The test takes 0.001 g steps near the limit. Those digits describe the calculation. The accuracy of a prediction for real bricks still needs a physical test.

- [Selected results](results/selected.csv) give 21 examples per model.
- [Complete results](results/sweep.csv) contain 10,214 calculations. Each model gets 106 whole-gram loads from 0 to 105 g and 5,001 loads from 79.500 to 84.500 g. The five loads from 80 to 84 g in whole grams appear in both passes.
- [Contact positions and starting forces](results/geometry.txt) show the exact arrangement used by the driver. Coordinates are in metres relative to the centre of the overlap.

## How the calculation works

### 1. Find the two supporting studs

The centres of adjacent studs are 8 mm apart. A three-column offset moves the top brick by **3 × 8 = 24 mm**. One column of two studs remains engaged. The load acts straight down, halfway across the width.

| Input | RoBrickLab | BrickSim |
| --- | ---: | ---: |
| Length × width | 31.8 × 15.8 mm | 32 × 16 mm |
| Upper brick mass | 2.32 g | 2.16 g |
| Gravity | 9.81 m/s² | 9.80 m/s² |
| Upper centre beyond lower edge | 24 − 15.9 = 8.1 mm | 24 − 16 = 8 mm |
| Stud centres behind lower edge | 3.9 mm | 4 mm |

The [fixture](fixture.hpp) records the inputs used for this comparison. Changes to the main simulation do not silently change this experiment. The BrickSim dimensions give the studs slightly longer arms to resist turning. Its upper brick also weighs a little less.

### 2. Work out how hard the load tries to turn the brick

The turning effect, or **torque**, equals force times distance from the edge. For the RoBrickLab brick, use kilograms for mass and millimetres for distance.

| Contribution | Calculation | Torque |
| --- | --- | ---: |
| Upper brick | 0.00232 × 9.81 × 8.1 | 0.184 N·mm |
| Added 80 g | 0.080 × 9.81 × 20 | 15.696 N·mm |
| Combined | 0.184 + 15.696 | **15.880 N·mm** |

Moving the same 80 g to 10 mm halves its contribution. The upper brick still contributes 0.184 N·mm.

### 3. Work out how the studs resist turning

As the free end moves down, the attached end tries to lift. The support pushes up at the edge. Friction around the studs pulls the lifting end down. Each stud touches two walls and one round tube, giving **six contact points**.

The plastic squeezes each stud before a weight is added. BrickSim starts from 3.5 N of squeeze per point and lets the forces settle until the brick has no sideways push or twist. The result depends on the directions of the walls and tubes.

For this centred load, each point can resist an upward pull of about **0.2 × its squeeze force**. For example, 0.2 × 2.817 N gives 0.563 N at an end wall. A sideways load would use some of the same grip.

The stud radius is 2.4 mm. Starting at the stud centre, the end wall is one radius farther from the edge. The side wall is level with the centre. The tube touches diagonally, about 2.4 ÷ √2 = 1.697 mm closer to the edge.

| Contact on each stud | Squeeze | Available grip | Distance behind edge | Turning effect of both contacts |
| --- | ---: | ---: | ---: | ---: |
| End wall | 2.817 N | 0.563 N | 6.300 mm | 7.098 N·mm |
| Side wall | 3.500 N | 0.700 N | 3.900 mm | 5.460 N·mm |
| Round tube | 3.983 N | 0.797 N | 2.203 mm | 3.510 N·mm |

As a hand check, multiply each grip by its distance and by two studs, then add the three contributions. Using unrounded forces gives **16.068 N·mm**. Taking away the brick's own 0.184 N·mm leaves about 15.884 N·mm for the added load.

```text
Added mass at the grip limit ≈ (16.068 − 0.184) / (9.81 × 20)
                             ≈ 0.081 kg ≈ 81 g
```

This short calculation works for the centred, fixed pair. The [C++ driver](sweep.cpp) supplies the loads to BrickSim. The solver finds the individual forces at every load without using 81 g as an input threshold.

### 4. Follow the load from one contact to the next

The point farthest behind the edge lifts most when the brick starts to turn. It reaches its grip limit first. The other points can still take more load.

| Added mass | End wall | Side wall | Tube | What happens |
| ---: | ---: | ---: | ---: | --- |
| 0 g | 0.011 N | 0.005 N | 0.002 N | Only the upper brick pulls down |
| 40 g | 0.454 N | 0.243 N | 0.094 N | The busiest point uses about 81% of its grip |
| 50 g | 0.563 N | 0.305 N | 0.118 N | The end wall is at its limit |
| 80 g | 0.563 N | 0.700 N | 0.754 N | The tube can still take more |
| 80.955 g | 0.563 N | 0.700 N | 0.797 N | Almost all grip is used |

Values are per point, rounded to 0.001 N. The two studs share this centred load equally.

### 5. Decide whether the connection holds

**`utilization`** reports how much of its grip the busiest point uses. A value of 1 means one point has reached its limit. At 50 g that point is the end wall, and the connection still holds.

**`relaxation`** answers a different question. How much extra grip would each point need for the whole connection to balance? BrickSim expresses the answer as a fraction of 0.70 N and allows a small numerical margin of 0.001. That margin is 0.0007 N per point.

| Added mass | `relaxation` | Decision |
| ---: | ---: | --- |
| 80.955 g | 0 | Holds without extra grip |
| 81.000 g | 0.00050749 | Inside the allowance |
| 81.043 g | 0.00099336 | Last accepted load |
| 81.044 g | 0.00100466 | First overload |

An overload means the contacts cannot hold this pose within the allowed margin. Predicting where the brick lands requires a [motion simulation](../mujoco.md).

## Read and check the files

- `mass_g` and `arm_mm` give the added mass and distance beyond the edge. `stable` is 1 for hold and 0 for overload.
- `axial0` and `axial4` are end-wall pulls, `axial1` and `axial3` are side-wall pulls, and `axial2` and `axial5` are tube pulls, all in newtons. `peak_axial_N` and `peak_lateral_N` give the largest pull and sideways friction force.
- `converged`, `normal_converged` and `certified` must all equal 1. They check that the calculation finished, the squeezing forces settled and the required extra grip was verified.
- `residual` and `unbalanced` measure remaining numerical errors. `vertical_error_N` and `moment_error_Nmm` independently add up forces and turning effects. Both sums should be near zero.

All 10,214 saved calculations passed. The largest force imbalance was below 7 × 10⁻¹³ N. The largest torque imbalance was below 1.6 × 10⁻¹¹ N·mm.

[The checker](verify.py) checks the saved file's fingerprint, the load sequence, both transitions, the example rows and balance errors below 10⁻⁸ in the recorded units. A rerun also compares every column. Decisions and input values must match exactly. Small rounding differences in forces are allowed. On the original toolchain the full CSV has SHA-256 `1e64ffc91c4462c7087031fa996faf1a853ab7090881eba267d619bddf8def08`.

[How to calibrate with real bricks](../README.md) · [Solver source and licence](../bricksim/README.md) · [Future MuJoCo connection checks](../mujoco.md)
