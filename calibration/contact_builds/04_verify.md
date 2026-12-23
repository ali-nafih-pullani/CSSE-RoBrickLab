# 4 · Check the actual studs and recover

[Open lesson 15](../../notebooks/15_verify_build.ipynb) · [All four lessons](README.md)

A solid connection can be in the wrong place. On the wide blue base the red pier can move one full column to the right and still hold with eight studs.

![Top view of two eight-stud connections one column apart.](studs.svg)

| Landing | First base stud | Studs joined | Build result |
|---|---|---:|---|
| Aim at the mark | (1, 1) | 8 | Correct |
| Aim 3 mm to the right | None | 0 | Between studs |
| Aim 8 mm to the right | (2, 1) | 8 | Wrong joint |

Numbers start at zero. A row such as `(2, 1, 0, 0)` means the bottom brick's stud at column 2, row 1 meets the top brick's hole at column 0, row 0. The checker compares the two brick numbers, the turn, the grid corner and **every pair**. A count alone missed the last error.

## Read the result

- `move.outcome` reports the whole attempt, including a failed lift, a blocked finger or a broken support.
- `move.verification` checks the requested parts so far. It includes all required supports underneath those parts. Each successful move checks the earlier work again.
- `world.verify()` checks the **whole** design now. Use `world.verify(world.attempted)` while building.
- `world.joints[0, 1].studs` shows which studs carry that joint. `world.planned[0, 1].studs` is the plan.

| Field | What to look for |
|---|---|
| `missing` | A required connection never formed or broke |
| `extra` | Two parts connected where the plan expected no joint |
| `wrong` | The right two parts joined at the wrong offset or angle |
| `shifted` | A link exists but the bodies moved too far apart or twisted |
| `unsupported` | A requested part has no path to the fixed base |

The settled check allows 0.5 mm sideways, 0.35 mm in height and 2° of tilt or rotation. These are the project's previous placement tolerances. The initial press has a wider window. This distinction gives the link time to seat. A solver error or a stopped overload cannot pass. Read `world.first` separately for brief warnings during the 50 ms wait.

## Choose a recovery

Save `before = world.checkpoint()` just before picking up a part.

1. **Wrong but seated.** Pause. Inspect the connections. The next pick is blocked if earlier work is wrong. In the simple unarmed example, use `world.disconnect((0, 1))` to remove that single joint. This is a manual simulation intervention. It does not simulate prying. Wait for the part to settle. Use `place(world, 1)` to lift it clear and press again. The clock keeps running.
2. **Loose after withdrawal.** Check where it landed and whether both fingers can reach it. A retry of that part uses its current pickup location.
3. **Blocked, dropped, broken or uncertain.** The controller pauses. Inspect the recorded state. Use `world.restore(before)` for a controlled comparison. Change one command before retrying. This rewinds simulated time and all parts in that scene. It cannot undo a real robot move.

**Finding** — The 8 mm error survived withdrawal. After manual detachment, the real simulated fingers picked up that same brick and corrected it without resetting the world. In a separate bridge test the beam could lose one joint yet remain connected to the base through its other end. The missing joint still failed verification.

The checker sees the simulator's internal connections. On hardware you will need an independent measurement. See [the physical calibration guide](../fidelity_review/lab.md).
