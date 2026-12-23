# How much can a brick connection hold?

[Contact and jaw builds](contact_builds/README.md) · [Results from 24 grip tests](contact_builds/study.csv) · [Record a new experiment](contact_builds/record.md)

[Illustrated fidelity review](fidelity_review/README.md) · [Calibration steps and measurement sheets](fidelity_review/lab.md) · [Repeat the tests](fidelity_review/reproduce.md)

A brick can hang past an edge because the studs grip the inside of the brick above. A weight at the far end tries to lift the other end off the studs. **Move the same weight twice as far from the edge and it has twice the turning effect.**

In our first experiment, we fix the lower 2×4 brick, slide the upper one three columns across and press it fully into place. Two studs grip it. We add weight 20 mm past the edge. With RoBrickLab's dimensions, BrickSim predicts that **80 g holds and 82 g overloads the connection**.

**Calibration** means using real measurements to choose values for a model. Here we reuse values from published experiments. We ran the calculation again and checked the results. We have yet to measure the strength of our own bricks.

[Try a load in Python](overhang/README.md#try-a-load-in-python) · [See the 42 example rows](overhang/results/selected.csv) · [Run the overhang in MuJoCo](mujoco.md)

## The idea in one minute

```text
             What did real bricks do?
                         │
          ┌──────────────┴──────────────┐
          ▼                             ▼
   Hang weights until             Build a staircase
   the bricks separate            and measure its height
          │                             │
   Estimate how much              Estimate how much
   the studs can grip             the joints can bend
          │                             │
          └──────────────┬──────────────┘
                         ▼
           Use both in the calculation
                         │
             Add one chosen load
                         ▼
          Can the contacts keep the brick
         from moving down AND rotating?
                 /               \
               Yes                No
                │                  │
          Record hold       Record overload
                 \                /
                  Test another load
                         │
                         ▼
         Compare with new physical trials
```

The first two measurements come from published work. The middle steps are what [our experiment](overhang/README.md) runs. The last step is the next physical test.

## Where the numbers came from

### 1. Measure grip with hanging weights

[Luo and colleagues, Appendix A](https://www.cg.it.aoyama.ac.jp/yonghao/siga15/luo-Legolization.pdf#page=12) fixed one brick, attached another and added weights in 10 g steps. They varied the brick size, the number of studs in contact and the position of the weight. They repeated 70 arrangements three times each.

They used the last mass that held and its distance from the edge to estimate a common grip force. They chose the value that best matched the turning effects across the trials. The result was about **0.70 N per contact point**. A stud can touch several places inside a brick.

BrickSim represents grip as the squeeze multiplied by a friction factor. It uses a factor of 0.2, so the starting squeeze is **0.70 ÷ 0.2 = 3.5 N**. The weight tests tell us the product. They cannot tell us both numbers separately.

For example, 10 g acting 20 mm from the edge adds about 1.96 N·mm of turning effect. The same 10 g at 10 mm adds only 0.98 N·mm. Recording the mass alone would lose half the story.

### 2. Measure bending with a staircase

[Wen and colleagues, Section VII](https://arxiv.org/pdf/2603.16853v2#page=6) built a staircase from 21 real 2×4 bricks. Each brick extended two studs beyond the previous one. They measured the height after each addition. A small bend at each connection becomes easier to see at the end of a long staircase.

They adjusted how much the contacts yield under a given force until the calculated heights matched the measurements. The published value for a stud contact is **0.067 mm per newton**. In the model a 0.5 N pull at one contact would stretch it by about 0.034 mm before slip. The flat faces compress one tenth as much under the same force.

The authors fitted one overall scale and chose the relative values. [BrickSim's source](bricksim/contacts.hpp) explains why changing all these values by the same factor changes the predicted bending while leaving the static load limit unchanged.

### 3. Check a prediction with fresh bricks

The [worked example](overhang/README.md#how-the-calculation-works) shows how the model uses that grip and bending to share the load. To calibrate a local set of bricks, keep measurements and predictions in separate files.

1. Clamp the lower brick. Use the same offset and measure the distance from its edge to the load centre. Include the hanger in the added mass.
2. Increase the load slowly. Record the last mass that held and the first that separated. If 80 g holds and 85 g separates, the observation gives a range of 80–85 g.
3. Repeat with several pairs. Record the pair, wear, seating, offset, distance and any tipping of the base. A loose base can tip with the studs still connected.
4. On some pairs, try several starting grip values in the model. For each value, calculate how far each prediction misses the measured range. Count a prediction inside the range as a zero miss. Choose the value with the smallest average miss.
5. Reserve other pairs and another distance to check that choice. Report how often the prediction lands inside the measured range and how often the model says “hold” when the bricks actually separate.

An 81 g prediction lies inside that hypothetical range. A 95 g prediction misses it by at least 10 g.

## Add another experiment

Give each experiment its own folder under `calibration/`. Keep its question, setup, units, command and interpretation in a local `README.md`. Put the checked data in `results/` and new runs in `outputs/`, which Git ignores. Record measurements separately from calculated results. Link the new guide here.

- [`overhang/`](overhang/README.md) contains the fixed-base test, examples and saved data.
- [`bricksim/`](bricksim/README.md) contains the shared C++ solver, contact calculations and licence.
- [`mujoco.md`](mujoco.md) shows how the prediction controls a two-brick snap in MuJoCo.
- [`verification.md`](verification.md) records the Phase 1–6 checks and remaining issues.
- [Phase 7](mujoco.md#progressive-collapse) follows joint releases and motion after a split. See also the [original plan](phase7.md).
- [Phase 6 vs Phase 7](phase6_vs_phase7.md) compares the two modes and their test results.
- [MuJoCo vs BrickSim](mujoco_vs_bricksim.md) compares the two implementations and their limits.
- [Collapse comparison](collapse_comparison/README.md) checks BrickSim's published drops and runs both release rules on the same nine loads.
