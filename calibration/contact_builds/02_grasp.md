# 2 · Measure the brick after lifting

[Open lesson 13](../../notebooks/13_grasp_offset.ipynb) · [All four lessons](README.md)

A good lift can still be off center. If the brick sits **4 mm left** of the fingers, aim the fingers **4 mm right** of the desired spot.

![Top view of the same grip before and after correcting the hand position.](grasp.svg)

```bash
./lab demo --tool jaws --mode contact --pick-mm 4
./lab demo --tool jaws --mode contact --pick-mm 4 --correct-grasp
```

[JawStrategy](../../src/csse_robricklab/jaw_assembly.py) accepts `pick_mm` along the long edge and `pick_y_mm` across the brick at pickup. Set `correct=True` to take one measurement after a successful lift. The two-brick lesson leaves it off by default so you can compare.

The [measurement](../../src/csse_robricklab/gripper.py) uses the center of the fingers as its origin. It travels and turns with the hand. The controller compensates the measured turn, rotates the offset to the new direction and subtracts it from the goal. The press controls height separately. A deliberate `place_mm` shift still moves the goal.

| Same 4 mm pickup error | Miss before the link activates | Outcome |
|---|---:|---|
| Aim with the hand center | 3.973 mm | Between studs |
| Measure once | 0.034 mm | Joined |
| Add 0.5 mm to the sensor reading | 0.479 mm | Joined |
| Add 3 mm to the reading | 2.974 mm | Between studs |

**Finding** — Across the short edge, a commanded −3 mm miss left only −0.064 mm in the fingers. Closing the jaws centered the brick. Correcting by the requested error would have made it worse.

The default reading uses exact simulated poses. The `sensor` callback in the notebook lets you test errors. Motion after the measurement can still cause slip. Compare the error at the press. Checking only after the link has pulled the brick into place hides the benefit.
