# CSSE RoBrickLab

CSSE RoBrickLab simulates a UR5e robot arm in MuJoCo. Sixteen notebooks cover motion, gripping, contact forces, bridge building and progressive collapse.

<p align="center">
  <a href="visualization/README.md">
    <img src="media/bridge_assembly.gif" alt="A UR5e lifts nine bricks from the right side of the bench and builds red piers, yellow beams and green crosspieces on a blue base." width="600">
  </a>
</p>

**[Run the interactive bridge demo](visualization/README.md)** with `./lab bridge` after setup. Press **Space** to play.

**[Build with the two fingers](calibration/contact_builds/README.md)** in lessons 12–15. Try `./lab demo --mode contact --tool jaws --pick-mm 4 --correct-grasp` for one measured press. Earlier lessons keep their original settings.

**[How close is this to BrickSim and real bricks?](calibration/contact_builds/accuracy.md)** See the [original illustrated review](calibration/fidelity_review/README.md), [improvements for jaw builds](calibration/fidelity_review/plan.md) and [physical calibration guide](calibration/fidelity_review/lab.md).

[GitHub](https://github.com/ali-nafih-pullani/CSSE-RoBrickLab) · [Installation from scratch](README_INSTALL.md) · [Notebooks](#notebooks) · [Repository layout](#repository-layout) · [Viewer](#viewer)

## Quick start

On Ubuntu 22.04 or 24.04 LTS, install `python3`, `python3-venv` and the [desktop dependencies](README_INSTALL.md#1-install-system-packages). Run these commands from the repository root with internet access. Setup selects the system Python automatically, normally 3.10 on Ubuntu 22.04 and 3.12 on Ubuntu 24.04.

```bash
./lab setup
./lab demo
./lab notebook 00
```

The demo should print `assembled (8 planned stud pairs)`. Open the local JupyterLab link printed in the terminal. Stop the server with **Ctrl+C**.

## Run directly with Python

After the one-time `./lab setup`, run either column from the project root. The Python commands use the same environment and accept the same demo and bridge flags. The launcher also redirects caches and Jupyter settings to the project folder. Direct Python commands use your normal settings.

| Launcher | Python equivalent |
| --- | --- |
| `./lab bridge` | `.venv/bin/python visualization/bridge.py` |
| `./lab bridge --check` | `.venv/bin/python visualization/bridge.py --check` |
| `./lab bridge --ties 1 4 7 9` | `.venv/bin/python visualization/bridge.py --ties 1 4 7 9` |
| `./lab demo` | `.venv/bin/python -m csse_robricklab.demo` |
| `./lab demo --tool jaws --viewer` | `.venv/bin/python -m csse_robricklab.demo --tool jaws --viewer` |
| `./lab demo --gif outputs/suction.gif` | `.venv/bin/python -m csse_robricklab.demo --gif outputs/suction.gif` |
| `./lab solver` | `.venv/bin/python calibration/overhang/run_python.py` |
| `./lab solver --check` | `.venv/bin/python calibration/overhang/run_python.py --check` |
| `./lab dynamic` | `.venv/bin/python -m csse_robricklab.load_demo` |
| `./lab notebook 05` | `.venv/bin/python -m jupyterlab --no-browser notebooks/05_bridge.ipynb` |
| `./lab test -q` | `.venv/bin/python -m pytest -q` |
| `./lab python tests/run_notebook.py` | `.venv/bin/python tests/run_notebook.py` |

For another lesson, replace `notebooks/05_bridge.ipynb` with its path from the table below. If you activate the environment with `source .venv/bin/activate`, you can shorten `.venv/bin/python` to `python`.

## Notebooks

Start with 00. Select **CSSE RoBrickLab (.venv)** and run cells in order with **Shift + Enter**. Each notebook works independently. After changing an earlier step, restart the kernel and run all cells.

| Command | Notebook | Exercise |
| --- | --- | --- |
| `./lab notebook 00` | [00 · Motion in MuJoCo](notebooks/00_fundamentals.ipynb) | Drop a block and turn a robot joint |
| `./lab notebook 01` | [01 · Suction assembly](notebooks/01_assembly.ipynb) | Lift a brick and correct a placement error |
| `./lab notebook 02` | [02 · Parallel-jaw control](notebooks/02_gripper_control.ipynb) | Set the finger gap and verify a grasp |
| `./lab notebook 03` | [03 · Placement with jaws](notebooks/03_jaw_assembly.ipynb) | Compare overlap, alignment and pressing force |
| `./lab notebook 04` | [04 · Contact forces](notebooks/04_visualization.ipynb) | Replay a placement and measure contact loads |
| `./lab notebook 05` | [05 · Multi-brick bridge](notebooks/05_bridge.ipynb) | Build two piers, span the gap and join the beams |
| `./lab notebook 06` | [06 · Breakable welds](notebooks/06_breakable_weld.ipynb) | Compare 80 g and 82 g, then move the load closer to the support |
| `./lab notebook 07` | [07 · Dynamic welds](notebooks/07_dynamic_weld.ipynb) | Press, tap or pull on the same overhang with permanent and breakable welds |
| `./lab notebook 08` | [08 · Dynamic bridge](notebooks/08_dynamic_bridge.ipynb) | Build in one scene, move a load between piers and find the first overloaded joint |
| `./lab notebook 09` | [09 · Phase 6 vs Phase 7](notebooks/09_phase6_vs_phase7.ipynb) | Run two simulations side by side and replay each break |
| `./lab notebook 10` | [10 · Progressive collapse](notebooks/10_progressive_collapse.ipynb) | Try two to ten bricks and tell tipping, damage and splitting apart |
| `./lab notebook 11` | [11 · Choose a collapse mode](notebooks/11_collapse_modes.ipynb) | Compare Phase 7 and the optional BrickSim preset live. Change the wait and replay each break |
| `./lab notebook 12` | [12 · Did the studs meet?](notebooks/12_contact_joining.ipynb) | Compare hovering, pressing and landing one stud off |
| `./lab notebook 13` | [13 · Where is the brick?](notebooks/13_grasp_offset.ipynb) | Measure the pickup error and adjust the hand |
| `./lab notebook 14` | [14 · Build a bridge with jaws](notebooks/14_jaw_bridge.ipynb) | Place both piers and a beam in one scene. Test two loads |
| `./lab notebook 15` | [15 · Check the actual studs](notebooks/15_verify_build.ipynb) | Spot a wrong connection, lift the brick again and retry |

Notebooks 06–11 and 14–15 use the [optional BrickSim solver](calibration/overhang/README.md#repeat-the-experiment). Run `./lab solver` once after updating to Phase 7.1. Restart any open kernel.

### Saving notebooks

Run and save normally. After `./lab setup`, Git keeps code, Markdown, attachments, cell IDs, exercise tags and the project kernel. Outputs, execution counts, widget state and editor settings stay in your local files.

Use `git diff -- notebooks/` to review lesson edits. If Git lists a notebook as modified after a run with an empty diff, use `./lab refresh-notebooks`. This also enables the filter in an existing clone. It refreshes only notebooks whose filtered contents already match the Git index.

![Bridge with a blue base, red piers, yellow beams and green crosspieces](media/bridge.png)

In VS Code, open the repository folder. Choose **Select Kernel → Python Environments** and select `.venv/bin/python`. The first code cell of notebook 00 should print `CSSE RoBrickLab environment ready.`

## Repository layout

```text
CSSE RoBrickLab/
├── lab                       Setup and launch commands
├── notebooks/                Lessons 00–15
├── src/csse_robricklab/      Simulation, assembly and viewer
│   └── assets/ur5e/          Robot model and meshes
├── calibration/              Standalone brick experiments and reference results
├── native/bricksim/          Connects Python to the C++ solver
├── media/                    Images and recordings
├── visualization/            Interactive bridge replay and testing notes
├── scripts/                  Notebook cleanup for Git
├── tests/                    Tests and notebook runner
├── pyproject.toml            Package and dependencies
├── uv.lock                   Pinned versions
└── README_INSTALL.md         Installation and first run
```

## Viewer

Run `./lab bridge` to watch all nine placements from notebook 05 in one desktop window. The window opens on the bench with all nine loose bricks laid out on the right and the blue base on the left. Press **Space** to play. Select **1** for the arm, **2** for the bench or **3** for the bridge. Press **End** to inspect the finished structure.

See the [bridge visualization and testing notes](visualization/README.md) for timeline controls, custom crosspieces and headless checks.

### Single placements

```bash
./lab demo --viewer
./lab demo --tool jaws --viewer
```

**Grip** connects the suction pad to the piece. **Pad contact** indicates that both jaw pads touch the piece. **Snap** connects the piece to the support. A loose brick can rest on the support.

[Suction recording](media/assembly.gif) · [Jaw recording](media/parallel_jaws.gif)

For contact forces, open the jaw viewer. Select **Press** and **3 Brick**. Enable **Forces**, **X-ray** and **Point IDs**.

![Jaw contacts and support load during pressing](media/contact_inspector.png)

Arrows show force direction. Colour indicates magnitude from blue at 0 N to red at 0.30 N or above. Circles and squares mark opposite sides. Diamonds mark the bottom. The support load sums the perpendicular forces at the bottom contacts.

| Action | Control |
| --- | --- |
| Play or pause / restart | Space / Home |
| Select a stage | Click a stage or drag the timeline |
| Step / change speed | Left or right arrow / S |
| Orbit / pan / zoom | Left-drag / right-drag / scroll |
| Select a camera | 1–5 |
| Inspect / cycle contacts | Click a marker / Tab |
| Points / forces / IDs | P / F / N |
| Transparency / collision shapes | T / C |
| Close | Esc |

## Experiments

Change one setting per run. Add `--viewer` to inspect the result.

```bash
./lab demo --place-mm 1              # Miss the target by 1 mm
./lab demo --column 3                # Plan a three-column overhang
./lab demo --tool jaws --grip-n .004 # Reduce grip force
./lab demo --tool jaws --press-mm 0  # Remove extra pressing travel
```

The model uses box contacts and visual studs. Welds simulate suction and attachment. The jaws grip by friction and require a support load of 0.20–0.70 N to attach. In the bridge, earlier placements stay fixed. These rules do not predict physical connection strength.

### Test a breakable overhang

The default `--mode geometric` keeps the original snap rules. To test connection strength with either gripper, [build the optional BrickSim solver](calibration/overhang/README.md#repeat-the-experiment) once. The build checks all 10,214 saved cases.

```bash
./lab solver
./lab demo --mode predict --mass-g 82
./lab demo --mode bricksim --mass-g 81.043
./lab demo --mode bricksim --mass-g 81.044 --viewer
./lab demo --mode bricksim --tool jaws --mass-g 80 --arm-mm 24
```

Both modes use a fixed 2×4 base and a 2×4 piece offset by three columns. **Predict** reports the static verdict and leaves motion unchanged. **BrickSim** adds the mass after the tool retracts and releases the snap on a certified overload. At the default 20 mm past the edge, 81.043 g holds and 81.044 g breaks in the model.

In the viewer select **4 Side** and **Load**, then press **Space** to watch the response. Select **Finish** for the prediction-only result. **M** switches between BrickSim and MuJoCo contacts.

[Two-brick simulation and Python examples](calibration/mujoco.md) · [Standalone solver](calibration/overhang/README.md#try-a-load-in-python) · [Calibration guide](calibration/README.md)

### Break a weld with the UR5e

![The same press leaves the permanent weld on and releases the Phase 5 weld](media/dynamic_weld.gif)

In [notebook 07](notebooks/07_dynamic_weld.ipynb), select **Run live** to simulate both welds side by side. Change the press distance or try **Fast tap** and **Pull**. The charts show the measured tool force. BrickSim checks the [full force and torque](calibration/mujoco.md#dynamic-loads) at each attached physics step.

```bash
./lab notebook 07
./lab dynamic                         # Headless press at 20 mm
./lab dynamic --arm-mm 10             # Same travel, closer to the support
./lab dynamic --action pull
./lab dynamic --action tap --gif outputs/tap.gif
```

### Load a bridge

Run `./lab notebook 08` after rebuilding the solver. [Phase 6](calibration/mujoco.md#dynamic-assemblies) checks all joined faces together, including both ends of a beam. It pauses on the first confirmed overload with all welds still active. The live demo lets you move the load, switch from pushing to pulling and replay individual steps.

### Follow a collapse

Open `./lab notebook 09`. Select **Bridge** and **Run live**. Watch the right end release first. Tick **Unload at first break** and run it again. The left end can survive. Open `./lab notebook 10` to try a falling staircase and a ten-brick deck.

Phase 7.1 keeps the original settings. To try the optional preset, pass `config=BRICKSIM` when you create an `Assembly`, then use `collapse_ramp` or `start_collapse()`. [Notebook 11](notebooks/11_collapse_modes.ipynb) shows both settings side by side. See the [settings and drop tests](calibration/collapse_comparison/phase71.md) for what matches BrickSim.

Read [how to run Phase 7](calibration/mujoco.md#progressive-collapse), [what changed since Phase 6](calibration/phase6_vs_phase7.md) and [how this project compares with BrickSim](calibration/mujoco_vs_bricksim.md).

## Tests and recordings

```bash
./lab test -q
./lab python tests/run_notebook.py
./lab demo --gif outputs/suction.gif
./lab demo --tool jaws --gif outputs/parallel_jaws.gif
```

The notebook runner uses a fresh kernel for each lesson and leaves the files unchanged. It skips 06–11 and 14–15 if the optional solver is missing. To run just the new lessons, use `./lab python tests/run_notebook.py 12 13 14 15`.

The [MuJoCo Menagerie UR5e](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/universal_robots_ur5e) model and meshes retain their [original licence](src/csse_robricklab/assets/ur5e/LICENSE).
