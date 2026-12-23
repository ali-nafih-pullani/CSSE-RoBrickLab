# RoBrickLab in MuJoCo and the full BrickSim simulator

> The comparison below predates the [contact and jaw experiments](contact_builds/README.md). In the new mode RoBrickLab can discover and check joints while the arm moves. [See which comparisons passed](contact_builds/checks.md).

This comparison covers Phase 7. The [updated review](fidelity_review/README.md) also tests the Phase 7.1 preset, the installed BrickSim contact checker and jaw pickup errors. All 27 preset drops finished on MuJoCo 3.4.0.

**Choose RoBrickLab to investigate a particular joint or repeat a controlled load. Choose BrickSim to study how a robot discovers, makes and breaks connections during contact.** Both can simulate collapse. Only BrickSim has published physical tests for the assemblies in its benchmark. Our own validation is still open.

[Try the live comparison of our two modes](../notebooks/09_phase6_vs_phase7.ipynb) · [Explore collapses](../notebooks/10_progressive_collapse.ipynb) · [See the BrickSim demonstrations](https://intelligent-control-lab.github.io/BrickSim/)

**New measurements.** The [collapse comparison](collapse_comparison/README.md) tests BrickSim's release code inside MuJoCo. Seven of nine cases left the same bricks connected. Three followed the same release sequence. All 27 Phase 7 drops using similar designs stopped early.

## What is being compared?

| Name | What it means here |
| --- | --- |
| RoBrickLab | This project through Phase 7. MuJoCo moves the robot and bricks. Python manages the joints and trials. C++ checks the grip. |
| BrickSim | The full system from Carnegie Mellon. Isaac Sim and PhysX handle motion and contact. BrickSim adds rules for joining, loading and breaking bricks. |
| The shared calculation | RoBrickLab uses the C++ strength calculation from [BrickSim revision f852149](bricksim/README.md). The numerical class is shared. The code around it differs. |
| The local “BrickSim” profile | A second set of mass, dimension and gravity values for one fixed two-brick test. Choosing it in Python still runs the local calculation. |

**Evidence.** The RoBrickLab examples below ran locally. The BrickSim side uses the [authors' project page](https://intelligent-control-lab.github.io/BrickSim/), their [published method](https://arxiv.org/pdf/2603.16853v2), the [earlier detailed description](https://arxiv.org/html/2603.16853v1) and the [source repository](https://github.com/intelligent-control-lab/BrickSim). The full Isaac Sim project was not run here. The paper and the source revision can differ. The report identifies which one supports each comparison.

## What the two systems share

Imagine holding a ruler over a table edge. Press down on the free end. The table pushes up underneath. Your hand must also keep the supported end from lifting. Brick faces and studs play similar roles.

| Shared idea | Why it matters |
| --- | --- |
| Separate motion and grip | The motion engine predicts where each brick goes. A separate calculation checks whether the studs can hold the pieces together. |
| Keep a list of joined pairs | Touching and gripping are different. After a break, a brick can rest on a neighbour without being attached. |
| Use simple boxes for collisions | Both avoid simulating every stud rubbing against a hollow wall. This saves work. It also leaves out some catching and scraping during a fall. |
| Hold joined pieces together | Software links keep the intended shape. Ordinary collisions within a joined group are suppressed. |
| Check all the load paths | Two piers can share a beam. A joint can carry more load after its neighbour gives way. |
| Include turning effects | A 1 N push 20 mm from an edge produces 20 N·mm of turning effect. At 10 mm it produces 10 N·mm. |
| Model contact and grip separately | A face can push. A seated connection can also resist pulling, sideways motion and twisting. |
| Account for motion | A falling stack needs little support during free fall. Landing can load the same joints sharply. |
| Update after a failure | The next step uses the surviving connections. Pieces that separate can move and collide. |
| Simplify insertion | Connection state changes in steps. Neither approach models every stage of a stud slowly sliding out of its socket. |

### Why the shared code matters

The local [source notes](bricksim/README.md) identify the original files and the changes. RoBrickLab keeps the numerical body of BrickSim's `BreakageSolver`. It adapts the contact geometry and supplies a [Python interface](../native/bricksim/bindings.cpp). The [group calculation](bricksim/component.hpp) builds inputs for all grips in a connected group.

One reference setting uses a squeeze of **3.5 N** and a friction factor of **0.2**. Their product is **0.70 N per contact point**. A stud can touch several points. The local two-stud example has six points. Multiplying six by 0.70 N does not give the safe load at the tip. The points also have to resist rotation.

The [calibration notes](README.md#where-the-numbers-came-from) explain the published measurements. In one experiment, 21 real bricks formed a staircase. The measured bend helped set a value of 0.067 mm per newton for a stud contact. This describes a small local movement used in the strength calculation. The drawn bricks still move as rigid pieces.

## How bricks join

| Question | RoBrickLab through Phase 7 | BrickSim's published method |
| --- | --- | --- |
| Where do candidate joints come from? | A plan gives each brick a column, row and level. The program finds overlapping faces on neighbouring levels. | Each step examines touching bricks. It looks for compatible studs and sockets. |
| How does a joint form? | Start already seated, request a connection, or place stock with the robot. | A monitor accepts a contact when the geometry and pressing force meet its rules. |
| Which rotations work? | The multi-brick solver expects parallel bricks with zero relative rotation. A plan can swap a rectangle's width and length. | The monitor matches the nearest quarter turn. A single-stud joint also has fixed rotation in the published model. |
| How close must the bricks be? | Manual seating allows up to 0.5 mm sideways, 0.35 mm in height and 2° of relative rotation. | The paper uses 2 mm sideways and 1 mm vertically. Tilt and yaw each have a 5° allowance. |
| Where is height measured? | Relative to the fully seated design position. | Relative to a pre-engagement height of 1.7 mm in the paper. |
| How does speed matter? | Manual seating allows at most 10 mm/s of relative motion and 0.5 radians/s of relative rotation. | The published rule checks geometry and the average contact force over the step. |
| How much pressing force is needed? | The multi-brick suction builder has no universal minimum press. A separate two-brick jaw lesson accepts 0.2–0.7 N after alignment. | The paper requires compression above 1 N along the direction of insertion. The threshold is adjustable. |
| Can a fallen piece join again? | Phase 7 keeps every lost grip off until reset. New seating and manual removal are blocked during collapse. | The contact monitor can create connections during motion. A later contact must meet its criteria. Touching alone is insufficient. |

**Example.** A horizontal error of 0.8 mm exceeds RoBrickLab's manual seating limit. It lies within the paper's 2 mm allowance. That alone cannot predict a successful BrickSim placement. Height, rotation, overlap and pressure still matter. The two vertical limits also refer to different starting heights.

The [local seating checks](../src/csse_robricklab/mechanics/multibrick.py), [suction builder](../src/csse_robricklab/mechanics/build.py) and [jaw lesson](../src/csse_robricklab/jaw_assembly.py) serve different exercises. The paper describes its monitor in [Sections IV and V](https://arxiv.org/html/2603.16853v1#S5). Its settings are examples from the study. They are not universal properties of LEGO bricks.

## How the load reaches a joint

| Part | RoBrickLab | BrickSim |
| --- | --- | --- |
| Motion engine | MuJoCo. One body per brick. Each trial owns its scene. | PhysX inside Isaac Sim. Each brick has its own body. |
| Shape information | Store the planned centres. Keep the active subset of possible grips. | Store the relative position and orientation along each connection. Check that different paths agree. |
| Holding links | One central brick links to the others. A group of ten needs nine links. A fixed brick is the centre when present. | The paper adds links between distant bricks to help loads travel along long chains. A fixed random seed makes those extra choices repeatable. Its reported setting is four neighbours. |
| Free or supported | A clamp supplies the missing support. A free group must balance on its own. At most one clamp per group is allowed. | The published calculation uses motion and external effects on each part. The benchmark includes free drops and unsupported structures. |
| What gets measured? | Read acceleration and forces from the same MuJoCo step. Remove the effect of artificial links. Keep gravity, external loads, real contacts and the tool. | The paper uses changes in motion and the pushes received over the step. Dividing a push accumulated over time by the step length gives an average force. |
| Where is the load applied? | A scripted force can follow a brick at a fixed offset in room coordinates. Direct forces and turning effects are also available. | Contact reports supply loads during manipulation. Users can also interact with the scene through the simulator. |
| Where does strength come from? | The local C++ solver shares the load across the active grips and faces. It starts a fresh calculation with cached geometry. | The authors describe solving for internal loads in each joined group. The strength code used by this project comes from the linked native revision. |
| What changes after a split? | Rebuild group membership, active welds and collision settings. Preserve motion at the instant of release. | The connection manager updates the rigid links and collision settings for the next physics step. |

A small example shows why time matters. A push totalling 0.002 N·s over 2 ms averages 1 N. The same total over 1 ms averages 2 N. Two engines can distribute a contact over different times. Matching the peak setting on a slider cannot guarantee the same measured force.

## How failure is chosen

**This is the most important difference for a bridge.** Two programs can agree that a joint is overloaded and still release different joints.

| Decision | RoBrickLab Phase 7 | BrickSim evidence |
| --- | --- | --- |
| When is a joint overloaded? | Use the extra grip requested by the solver. A score above 0.001 qualifies after the numerical checks pass. | The copied native solver uses the same 0.001 allowance. The paper explains overload using a demand-to-capacity score above 1. The two numbers have different meanings. |
| Which joint goes first? | Choose the largest extra-grip score in each affected group. Equal scores within 0.00000001 release together. | Section VI-C describes starting with the worst overloaded connection. Find the smallest set of overloaded connections containing it that separates the group. |
| Must a failure separate the group? | No. A single grip can fail while a second path keeps the structure together. | Yes. The native selector skips an overloaded grip when a healthy path still connects its ends. |
| What happens next? | Recheck after the next motion step. A face inside the group can still push. Across groups, ordinary box collisions resume. | BrickSim checks each step. Its default settings block another break for 50 ms in a group whose connections just changed. |
| What if the calculation is inconclusive? | Pause all groups. Record `unknown`. Keep earlier releases. Restore the previous state if the edit itself fails. | The reviewed sources do not establish an equivalent user-facing stop and recovery rule. |
| Can the user inspect the first overload? | Phase 6 pauses with all grips. Phase 7 records the same first check and continues. | The full simulator demonstrates continuous assembly and breakage. This review did not establish an equivalent two-mode switch. |

See the [local release rule](../src/csse_robricklab/mechanics/failure.py), [native tolerance](bricksim/solver.hpp) and [paper's selection rule](https://arxiv.org/html/2603.16853v1#S6.SS3). The [source checks and paired trials](collapse_comparison/README.md) explain the effect of the 50 ms setting.

### One bridge, two possible interpretations

The four-brick bridge has a base, two piers and a beam. Pull upward 24 mm to the right of centre. In the local fixed-position calculation, **10.50 N** gives the right end a score of **0.001647**. The left end scores **0.000178**. Only the right end exceeds 0.001.

- **RoBrickLab** can release that right end. Three grips remain. Stop the pull immediately and the weakened bridge can stay in one piece.
- **BrickSim's selector** keeps the right end attached while the healthy path through the left pier remains. In a local test with a 10.55 N target, this kept the bridge together. Phase 7 detached the beam.
- **A physical test** could pull until the right end first loosens. Stop and inspect both ends. Then repeat while continuing the pull. Count surviving grips as well as fallen pieces.

In the local moving test, the right end released near 10.525 N. The next check released the left end near 10.562 N. Both feet survived. The [Phase 6 and 7 report](phase6_vs_phase7.md) explains why.

## What the numbers can tell us

### Same solver, different reference inputs

Both columns below come from the [local two-brick experiment](overhang/README.md#expected-results). The lower brick is fixed. Two studs grip the upper brick. The force acts 20 mm beyond the support edge.

| Input or result | RoBrickLab profile | BrickSim reference profile |
| --- | ---: | ---: |
| Mass of a 2 × 4 brick | 2.32 g | 2.16 g |
| Body length × width | 31.8 × 15.8 mm | 32 × 16 mm |
| Gravity | 9.81 m/s² | 9.80 m/s² |
| Load offset from upper centre | 11.9 mm | 12.0 mm |
| Last accepted added mass | 81.043 g | 83.306 g |
| First rejected added mass | 81.044 g | 83.307 g |
| Decision at 82 g | Overload | Hold |

The gap is **2.263 g**, about **2.8%** of the lower limit. Several inputs changed together. The table cannot assign the gap to one cause. Both columns use the same local calculation. No engine speed or accuracy ranking follows from this experiment.

### Software checks and real builds answer different questions

| Evidence | What it supports | What it leaves open |
| --- | --- | --- |
| RoBrickLab recalculated 10,214 saved cases across two profiles. | The local calculation repeats the reference results. | How often real connections will fail. |
| The local six-brick staircase split twice, about 39 ms apart. | Phase 7 can follow damage after the first piece separates. | Whether the same real staircase breaks there or at that time. |
| The authors tested 250 physical assemblies of up to 50 bricks. | BrickSim correctly classified 232 stable and 11 unstable builds. That is 243 of 250, or 97.2%. | This is a static test. It gives no accuracy percentage for a moving bridge or for RoBrickLab. |
| Of 18 unstable builds, BrickSim missed 7. | The model detected about 61% of the unstable cases. A high overall score can hide missed failures. | The failure rate for a new collection of designs. |
| The authors lowered their decision threshold to 0.8. | They caught all 18 unstable cases. They also flagged 15 stable ones. | Which threshold suits this project. The value 0.8 belongs to their scoring system. |
| The authors dropped a bookshelf, a bench and a guitar from about 15 brick heights. | The bookshelf stayed together. The other two split at the observed locations. Motion after the split differed somewhat. | Performance across other shapes, heights and surfaces. |

The benchmark figures above come from the [authors' current results](https://intelligent-control-lab.github.io/BrickSim/). The earlier preprint reports a smaller study. The figures here use a single published set of 250 builds. The [RoBrickLab checks](verification.md) describe local software verification.

## Practical advantages and disadvantages

| Area | RoBrickLab advantage | RoBrickLab limitation | BrickSim advantage | BrickSim limitation or open question |
| --- | --- | --- | --- | --- |
| Setup | The new notebooks can run on a CPU without a 3D viewer. | The optional solver requires a native build. The supported instructions target Ubuntu and a suitable processor. | Integrates with an existing Isaac Sim setup. | The [current installation guide](https://github.com/intelligent-control-lab/BrickSim) specifies x86-64 Linux and a compatible NVIDIA driver. |
| Learning | Inspect one force, one release or one saved state. Jump to every break in the replay. | The notebook view simplifies depth and can hide a rear brick. Use the numbered diagram. | Interactive 3D scenes, direct manipulation and recorded demonstrations. | A controlled comparison needs a matching scene, load and measurement setup. |
| Building | Plans make repeated trials easy. The same UR5e can build and load the bridge in one scene. | The multi-brick builder uses planned suction placements. The jaw exercise is separate. | Contact-driven placement supports less scripted tasks and quarter turns. | Several geometry and force settings can change whether a placement succeeds. |
| Damage | Study a weakened loop, a full split or an interrupted pull. | The local rule is a modelling choice. It can leave a partly damaged group that never reconnects. | Published demonstrations cover assembly, disassembly and collapse. | The paper's separation rule gives less guidance on local damage in a loop. |
| Scale | Small scenes have clear joint IDs and repeatable checkpoints. | A limit of 30 bricks applies. Full histories and frequent checks cost memory and time. | The static benchmark includes builds of up to 50 bricks. | A benchmark size gives no universal maximum for dynamic scenes. |
| Performance | A test can run without rendering. You can select the step size. | A 0.125 ms step means 8,000 steps per simulated second. No real-time rate is promised. | The authors report 1.3 ms per static solve on average. Their three drops met a 16.7 ms frame budget. | Those figures depend on their scenes and hardware. A static solve, a physics step and a displayed frame are different units of work. |
| Robot learning | Scripted loads and saved states are useful for repeatable exercises. | Large-scale training and throughput testing remain Phase 9 work. | The project shows teleoperation, one-arm and two-arm tasks, and an Isaac Lab learning example. | Those results use specific robots and tasks. They cannot establish success on this UR5e bridge. |
| Evidence | The code and saved reference data let you inspect individual decisions. | This project's physical testing remains Phase 8 work. | The authors compared physical builds and dynamic drops. | Seven unstable builds were missed in the static set. Three drop examples give limited coverage. |

## How to compare the two fairly

1. **Start with the same pair.** Match brick dimensions, mass, gravity, overlap, clamp and force point. Record whether the distance is measured from the edge or the centre.
2. **Check a quiet load first.** Compare 80 g and 82 g at 20 mm. Record the last hold and the first overload. Keep the grip settings fixed.
3. **Try the four-brick loop.** Apply the same timed pull at 0 and ±24 mm. Stop at the first release in one trial. Continue in another. Record the force actually applied.
4. **Compare motion separately.** Use the same drop height and surface. Measure the first lost grip, the order of later losses, the final groups and where the pieces land.
5. **Repeat with smaller steps.** Report missing checks and ambiguous ties. Use the same hardware and rendering settings for speed tests. Compare elapsed time for one second of simulated motion.
6. **Build the physical examples.** Keep some designs aside when choosing parameters. Test those later. Count missed failures separately from false alarms.

For this project, the most informative next experiment is the interrupted pull. The two ends can look seated after one has lost grip. A close view of each end and a force reading could distinguish that case from an intact bridge.
