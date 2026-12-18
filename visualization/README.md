# Watch the bridge assembly

From the repository root, run `./lab setup` once if you have not installed the lab. Then choose either command in a desktop terminal.

```bash
./lab bridge
# Or run the Python script directly
.venv/bin/python visualization/bridge.py
```

The terminal lists each placement while MuJoCo simulates the build. The window opens paused when all moves have succeeded. Press **Space** to play. The default sequence lasts about 90 seconds at normal speed.

The bench view opens with the blue base on the left. All nine loose bricks sit on the right, with a 12 mm gap between grid footprints. The robot picks each brick from its own position. Its spot stays empty after pickup.

![Initial bench with the blue base and nine separate bricks](../media/bridge_start.png)

Moves 1–4 stack the red piers, 5–6 span them with yellow beams and 7–9 join the beams with green crosspieces. The overlay names the current move and phase. Each white line on the timeline marks the next pickup sequence.

| Control | Action |
| --- | --- |
| Space | Play, pause or replay from the end |
| 1 / 2 / 3 | Full arm / workbench / bridge close-up |
| Up / Down | Jump to the start of the next / previous placement |
| Left / Right | Step back / forward by 0.1 simulated seconds |
| Home / End | Pause at the start / finished bridge |
| S | Cycle through 1×, 2×, 4×, 0.25× and 0.5× |
| Click or drag the bottom bar | Seek across the whole build |
| Left-drag / right-drag / scroll | Orbit / pan / zoom |
| Esc | Close the window |

## Test a change

1. Run `./lab bridge --check` to simulate without a display. Expect ten bricks including the base. Each pier placement should report `[8]` stud pairs. Each beam and crosspiece should report `[4, 4]` across two supports.
2. Run `./lab bridge` again after changes. Press **2** to check pickup and transfer. After four moves, the two yellow beams and three green crosspieces should still be in their original positions. Jump to move 5 with **Up** four times from the start. Press **3** and **Space** to watch the first beam land. Pause and use the arrow keys to inspect alignment.
3. Press **End** in the bench view and check that the pickup side is empty. Press **3** and orbit around the bridge. Check the six-column opening, both beam ends and the three crosspieces.
4. Run `./lab test -q tests/test_bridge.py tests/test_structure.py` for regression checks.

For the four-crosspiece exercise in [notebook 05](../notebooks/05_bridge.ipynb), use the same starting columns in both commands. Expect eleven bricks.

```bash
./lab bridge --check --ties 1 4 7 9
./lab bridge --ties 1 4 7 9
```

The same checks work without the launcher.

```bash
.venv/bin/python visualization/bridge.py --check
.venv/bin/python visualization/bridge.py --check --ties 1 4 7 9
.venv/bin/python visualization/bridge.py --ties 1 4 7 9
.venv/bin/python -m pytest -q tests/test_bridge.py tests/test_structure.py
```

For other layouts, edit `plan()` in [bridge.py](bridge.py) and relaunch. Notebook edits do not automatically change this plan. A blocked placement, missing support or failed snap stops preparation before the window opens. Check the terminal for the failing placement.

The viewer uses the notebook's suction controller and fixes previous placements at their planned coordinates. It adds a simulated return home between moves to connect the separate scenes. Waiting bricks stay fixed until their turn. Each scene frees one brick at its original bench position. To change the spacing or row order, edit `pickup_layout()` in [bridge.py](bridge.py). This replay checks placement and alignment. It cannot establish bridge strength.
