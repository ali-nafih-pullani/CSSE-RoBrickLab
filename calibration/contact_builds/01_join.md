# 1 · Let the studs feel the press

[Open lesson 12](../../notebooks/12_contact_joining.ipynb) · [All four lessons](README.md)

A brick can rest on top of the studs without clicking in. The new mode waits for a push and checks where the holes actually landed.

![Contact starts at the 1.7 mm top layer. The seated layers are 9.6 mm apart.](../fidelity_review/figures/joining.png)

```bash
./lab demo --mode contact --tool jaws
./lab demo --mode contact --tool jaws --place-mm 3
./lab demo --mode contact --tool pad --gap-mm 2
```

Use `JawExperiment(contact=True)` or `Experiment(contact=True)` in Python. The original lessons keep their previous settings. The pad still uses suction to pick up the brick.

1. An invisible, weightless 1.7 mm box covers the support's studs. The drawn studs stay 1.8 mm high.
2. During the approach, add up the pushes from that box against the upper brick. Count only the part along the studs. A finger squeeze does not count. Read force and pose from the same step.
3. Find the nearest 8 mm grid corner and quarter turn. Require at least one overlapping stud, at most 2 mm of sideways error and at most 5° each of turn error and tilt. Require **at least 1 N**.
4. Stop at the first qualifying sample. Move the link target to the observed seat. Hide internal collisions. The link brings the faces together. The requested target stays unchanged for scoring.

The [installed settings](https://github.com/intelligent-control-lab/BrickSim/blob/f8521493083f5d17942f0acff7d33564ded8b846/native/modules/bricksim/physx/assembly.cppm) allow 1 mm above and 5 mm below the first contact height. Use `rule=JoinRule(penetration_mm=1)` from [joining.py](../../src/csse_robricklab/joining.py) to try the paper's tighter range. In the demo an invalid press stops at twice the required force. This is a simulation guard. No hardware limits were measured.

| Test | Result in MuJoCo 3.4.0 |
|---|---|
| Centered jaws | 1.012 N after 46 ms. Eight studs joined |
| Aim 3 mm to the side | Stopped between studs. Stayed loose |
| Aim 8 mm to the side | Six studs joined the next column. Task failed |
| Release the pad 2 mm high | No press. Brick rested on the studs with about 1.69 mm of space between bodies |

**Finding** — The old 0.34 mm early release joined with zero force. The same command now reaches the new top layer and pushes with about 1.01 N. To test a real hover, stop above the studs. The 1 N setting comes from the simulator. The click remains an approximation.

I ran [12 comparisons](compare.py) against the archived C++ checker decisions. The decisions, accepted offsets, first detection times and forces matched. Six are controls where bare body contact stands in for stud contact. This tests the decision rule separately from Isaac Sim's motion. The contact pair lesson ends after placement. For strength after placement, use [the persistent build](03_build.md).
