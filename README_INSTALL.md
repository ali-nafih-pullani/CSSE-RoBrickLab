# CSSE RoBrickLab installation

These commands target **Ubuntu 22.04 or 24.04 LTS Desktop, x86-64**. Use a terminal with administrator access and an internet connection. Run each line in order in the same terminal.

## 1. Install system packages

```bash
sudo apt update
sudo apt install -y ca-certificates git python3 python3-venv
sudo apt install -y libgl1 libgl1-mesa-dri libegl1 libegl-mesa0 libglfw3 libxrandr2 libxinerama1 libxcursor1 libxi6 fonts-dejavu-core
git --version
/usr/bin/python3 --version
```

Expect Python 3.10 on Ubuntu 22.04 and Python 3.12 on Ubuntu 24.04. Both releases use the same commands.

## 2. Clone the repository

Clone [CSSE RoBrickLab](https://github.com/ali-nafih-pullani/CSSE-RoBrickLab) into your projects folder.

```bash
mkdir -p "$HOME/projects"
cd "$HOME/projects"
git clone https://github.com/ali-nafih-pullani/CSSE-RoBrickLab.git "CSSE RoBrickLab"
cd "CSSE RoBrickLab"
ls
```

The folder should contain `lab`, `pyproject.toml` and `notebooks`. For an extracted ZIP, skip the clone and open a terminal in the folder containing those files.

## 3. Create the Python environment

```bash
chmod +x lab
./lab setup
./lab python --version
./lab python -c "import sys, mujoco, csse_robricklab; print(sys.executable, mujoco.__version__)"
```

Setup prints the selected interpreter. It checks `/usr/bin/python3` first, then tries the installed system versions 3.12, 3.11 and 3.10 in that order. The selected interpreter must support `venv` and `ensurepip`. Setup leaves the system Python unchanged.

Setup installs uv in `.bootstrap`, creates `.venv`, installs the locked dependencies and registers the project kernel. The check should print a path ending in `.venv/bin/python` and MuJoCo version `3.4.0`. No activation is required.

After an Ubuntu upgrade, close running notebooks and viewers, repeat step 1 and rerun `./lab setup`. When the Python minor version changes, uv recreates `.venv` from the lockfile. Any packages installed manually in that environment will need to be reinstalled. Confirm that `./lab python --version` matches the interpreter printed during setup, then restart JupyterLab.

For direct Python commands after setup, see [Run directly with Python](README.md#run-directly-with-python).

## 4. Run both tools

```bash
./lab demo
./lab demo --tool jaws
```

Both commands should report `assembled`. To open the desktop viewer, run the following command. Press **Space** to play and **Esc** to close.

```bash
./lab demo --tool jaws --viewer
```

## 5. Start the notebooks

```bash
./lab notebook 00
```

Open the local link printed in the terminal. Select **CSSE RoBrickLab (.venv)**. Press **Shift + Enter** to run the first code cell. Expect `CSSE RoBrickLab environment ready.`

Continue with notebooks 01–05 in the JupyterLab file browser. Stop the server with **Ctrl+C** in the terminal and confirm if prompted.

For [contact and gripping experiments](calibration/contact_builds/README.md), lessons 12–13 work after setup. Run `./lab solver` and restart the kernel for lessons 14–15.

For notebooks 06–11, [build the solver](calibration/overhang/README.md#repeat-the-experiment) with `./lab solver` first. Rebuild once after updating to Phase 7.1. Restart your kernel. Use `./lab notebook 07` for two bricks or `./lab notebook 08` for the [live bridge experiment](notebooks/08_dynamic_bridge.ipynb). Run `./lab notebook 09` to compare Phases 6 and 7. Try `./lab notebook 10` for [progressive collapse](notebooks/10_progressive_collapse.ipynb) and `./lab notebook 11` for the [optional BrickSim preset](notebooks/11_collapse_modes.ipynb).

## 6. Start a later session

```bash
cd "$HOME/projects/CSSE RoBrickLab"
./lab notebook 01
```

Replace `01` with the required [notebook number](README.md#notebooks).

## Troubleshooting

- **Wrong Python path** — Select the project’s `.venv/bin/python` in the notebook kernel menu. Restart the kernel and run all cells.
- **Missing package** — Run `./lab setup` from the repository root and restart the kernel.
- **Rendering error** — On a desktop, try `MUJOCO_GL=glfw ./lab notebook 00`. To skip rendering, restart the kernel and set `pictures = False` before importing MuJoCo.
- **No display** — Use `./lab demo` without `--viewer`.
