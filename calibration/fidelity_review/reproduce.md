# How to repeat the review

[Overview](README.md) · [Results](findings.md) · [Improvement plan](plan.md) · [Bench guide](lab.md)

## What ran on 22 December 2026

| Check | Result | Scope |
|---|---|---|
| RoBrickLab `b9e54274e3ee67317170491ade726e45eeea6b7b` | **162 passed** in 305.46 s elapsed | Project tests on Linux, Python 3.10.12, MuJoCo 3.4.0, NumPy 2.2.6. No skips |
| [Saved overhang sweep](../overhang/verify.py) | 10,214 solves, 42 selected rows and geometry passed | Both profiles. The 42 rows are a subset |
| [Software and data inventory](results/evidence.json) | Same 1,203-line class, 3,358 catalog entries | Matches the class text after removing module export. Excludes surrounding geometry and engine integration |
| [MuJoCo drops](results/drops_340.csv) | All 27 rows byte-identical to [the Windows reference](../collapse_comparison/results/phase71_drops.csv) | Optional preset. Same three approximations, different angles and step sizes |
| [Prior Isaac results](results/evidence.json) | 20 recorded tests passed. A separate Franka demo ended with 3 of 4 target joints | Existing recordings on this device. No fresh full Isaac Sim run or physical test |

The installed [BrickSim checkout](https://github.com/intelligent-control-lab/BrickSim/tree/f8521493083f5d17942f0acff7d33564ded8b846) was clean. Its prebuilt native manifest names `aca10913481e558983bc17de3ad8a3c2cbef8341`. A Git comparison with `f852149` showed only a README change.

The saved demo missed the joint from part 3 to 4, offset (1, 0), turn 0. It also logged a late position error of 0.0627 m, or 62.7 mm, at timeout. Two earlier timeouts preceded successful joints. The log cannot establish why the last one failed. A single sequence cannot estimate a success rate. The saved XML and joint records come from `test-ouKuEiKz` and `assembly-ytZbLNRW` in the local results directory. Only selected fields are included.

## Reuse the project setup

Run from the repository root in a Bash shell. For the standard project setup, follow [installation](../../README_INSTALL.md) and build the optional solver with `./lab solver`. For this review I used a private Python environment under the ignored `.cache` directory. No system packages, production source, global shell configuration or Isaac installation were changed. I did not run the interactive notebook suite.

The scripts are single-process. The heavy commands used low priority, a single allowed logical CPU, one numerical thread and no GPU. Run one command at a time. Select an available CPU within your allocation. On this host I used 73. Use fresh output directories to avoid overwriting data.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export CUDA_VISIBLE_DEVICES="" PYTHONPATH="$PWD/src"
review_cpu=73
review_py="$PWD/.cache/review-py/bin/python"   # or your compatible .venv/bin/python
review_python() {
    nice -n 18 taskset -c "$review_cpu" timeout 1200 "$review_py" "$@"
}
review=calibration/fidelity_review
mkdir -p outputs
out=$(mktemp -d outputs/review.XXXXXXXX)
```

<details>
<summary>Exact local dependencies and compiler workaround</summary>

Use these only when reproducing this host setup. For an existing environment, skip creating and installing it again. The default compiler lacked C++23 support. The existing Conda GCC 14.3 toolchain needed the matching Ubuntu Python header path. Keep these exports in the review shell.

```bash
/usr/bin/python3 -m venv .cache/review-py
review_python -m pip install --only-binary=:all: mujoco==3.4.0 numpy==2.2.6 \
    pillow==11.3.0 glfw==2.11.1 PyOpenGL==4.0.0 pytest==8.4.2 ipywidgets==8.1.9 nbformat==5.11.1

toolchain="$HOME/anaconda3/envs/hrgym_p310"
export CXX="$toolchain/bin/g++"
export LD_LIBRARY_PATH="$toolchain/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
include=.cache/review-include/x86_64-linux-gnu
mkdir -p "$include"
test -e "$include/python3.10" || ln -s /usr/include/x86_64-linux-gnu/python3.10 "$include/python3.10"
export CPLUS_INCLUDE_PATH="$PWD/.cache/review-include"
```

The [build script](../overhang/build_solver.py) checks downloaded Eigen 5.0.0, its upstream patch and pybind11 2.12.0. The native numerical builds target x86-64-v3. The next command builds the ignored Python extension in this checkout and writes fresh sweep files to `calibration/overhang/outputs/python`. Use a separate checkout if another process is building there.

```bash
review_python calibration/overhang/run_python.py
```
</details>

## Choose the tests you need

Start with the short static check. Use normal Python with assertions enabled. The solver module must match the selected interpreter. The two optional C++ diagnostics also need the compiler environment above or an equivalent modern toolchain.

```bash
review_python "$review/probe.py" "$out" --part static
review_python "$review/probe.py" "$out" --part jaws
review_python "$review/pickup.py" "$out"
review_python "$review/monitor.py" "$out" --upstream ../BrickSim
review_python "$review/probe.py" "$out" --part bridge
review_python "$review/diagnostic.py" "$out"
```

| Script | Saved files | How to interpret them |
|---|---|---|
| [probe.py](probe.py) | [19 thresholds](results/thresholds.csv), [84 staircases](results/stairs.csv), [5 shapes](results/geometry.csv), [8 gap tests](results/seating.csv) | Static gravity and a clamped root. Overhang search halves the interval 0–250 g down to 0.001 g. All required numerical checks must pass |
| Same script | [34 jaw settings](results/jaws.csv), [1,715 samples](results/press_trace.csv), [24 bridge pulls](results/bridges.csv) | Loaded contacts on approach and press. Time starts at first positive push. A negative gap means box overlap. Bridge release times start at the ramp |
| [pickup.py](pickup.py) | [26 pickups](results/pickup.csv) | Same pickup error on approach and lift. Correction reads the true horizontal offset once after lift. No noise or change in yaw |
| [monitor.py](monitor.py) and [monitor.cpp](monitor.cpp) | [12 original checker replays](results/candidates.csv) | Compiles the pinned C++ detector and its helpers in a temporary directory. Uses a minimal result type. Feeds measured poses and forces from MuJoCo. No PhysX solver, merge or feedback from a new joint |
| [diagnostic.py](diagnostic.py) and [diagnostic.cpp](diagnostic.cpp) | [Sag](results/sag.csv), [side pushes](results/side_contact.csv), [beam rows](results/beams.csv) | Temporary read-only access to the local C++ solver. Adds four points on each touching beam end. Uses gravity 9.8 and normalized rotations. No production code change |

The checker replay uses local 31.8 × 15.8 mm geometry, 2.32 g mass and 1 ms steps. The extra layer is one massless 1.7 mm box on the fixed support. Peaks **after** a candidate could be much lower if a joint were activated. Body-only replay pretends that the bottom body contact qualifies for the checker. That is a diagnostic control.

Sag uses the final brick center in the solver's internal displacement vector relative to fixed brick zero. Only solutions with no extra grip and successful balance checks were used. It is an approximation to elastic displacement. For comparison I advanced only the stiff MuJoCo links at 0.5 ms, recording 100 and 200 ms. The two paths are intentionally separate.

## Longer checks, one at a time

```bash
review_python calibration/overhang/run_python.py --check
review_python -m pytest -q --disable-warnings --tb=short
review_python "$review/impacts.py" "$out"
review_python calibration/collapse_comparison/drop_trials.py --all > "$out/drops_340.csv"
cmp "$out/drops_340.csv" calibration/collapse_comparison/results/phase71_drops.csv
```

- [impacts.py](impacts.py) writes [15 variations](results/impacts.csv) and [36 timing samples](results/speed.csv). Timings are the median of three 200-step batches after one warm-up batch. Process CPU time excludes time waiting on other users. Hardware and scene affect speed.
- The [27-drop script](../collapse_comparison/drop_trials.py) took longer than the initial 600 s limit. The first 24 rows were complete. I used the same `result()` function for the three remaining bookshelf angles at 0.0625 ms, then compared the entire CSV. All rows matched. I repeated three **central** Phase 7 controls at 0.5 ms within the variation study. The [full Phase 7 comparison](../collapse_comparison/results/drop_trials.csv) predates this review.
- To regenerate the six PNGs from **saved** tables, use [figures.py](figures.py) with Matplotlib 3.10.0. [brief.py](brief.py) creates the [four-page guide](quick-guide.pdf) using those images and the report's text. Both scripts replace their respective outputs in this folder. I used the host's Matplotlib with Lato installed. New trial files in `$out` stay separate.

## Source and data checks

```bash
review_python "$review/evidence.py" --upstream ../BrickSim \
    --archive .cache/bricksim_dataset.tar.xz \
    --saved ../.bricksim-f852149/results > "$out/evidence.json"
```

Both optional inputs are specific to this machine. Omit `--saved` elsewhere. The [public archive](https://www.cs.cmu.edu/~haoweiw/bricksim_downloads/bricksim_dataset.tar.xz) is identified by its checksum in [evidence.json](results/evidence.json). Omit `--archive` for source comparison only. The [reader](evidence.py) examines the test catalog directly without unpacking the dataset. Missing labels in that catalog say nothing about private records or future releases.

### Optional layout sweep

```bash
review_python "$review/catalog.py" "$out" .cache/bricksim_dataset.tar.xz
review_python "$review/catalog.py" "$out" .cache/bricksim_dataset.tar.xz --verify
```

[catalog.py](catalog.py) reads only the JSON geometry and the installed part library. It selects all 373 catalog entries of at most 50 bricks. It swaps footprint dimensions for rotated pieces, seats every vertical overlap and centers the layout on a fixed 32 × 32 support. Each entry has a unique path. Only 210 form a single connected group. Empty force fields on the other 163 mean that no group solve was attempted.

[catalog.cpp](catalog.cpp) runs the local static calculation twice on each connected layout. Both runs use full faces, table masses, 9.80 m/s² and the same full-height base surrogate. The second adds [push-only faces](side.hpp) in both horizontal directions. Contact corners follow the actual overlap. Uncertified, unbalanced or unfinished solutions are unknown. One 48-brick case failed certification without the extra faces. All other pairs of verdicts were clear. [Complete results](results/catalog.csv)

The standalone script avoids the motion engine's part-count limit. The `--verify` command constructs the original MuJoCo scenes for all 56 connected layouts small enough to fit. Their static checks agreed with the 56 corresponding unmodified-face verdicts. This checks the calculation before adding side support. The test does not measure real-world correctness.

[Wen et al., revised paper](https://arxiv.org/abs/2603.16853v2) · [Project and videos](https://intelligent-control-lab.github.io/BrickSim/) · [Luo et al., beam test](https://www.cs.columbia.edu/~yonghao/siga15/luo-Legolization.pdf#page=7) · [MuJoCo 3.4 physics settings](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html#option)
