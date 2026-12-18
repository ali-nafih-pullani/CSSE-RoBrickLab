"""Drive the same UR5e trajectory against permanent and breakable snaps."""

import argparse
from copy import copy
import os
from pathlib import Path


class Comparison:
    """Two independent MuJoCo states starting at the same successful placement."""

    def __init__(self, action="press", arm_mm=20., depth_mm=.20):
        from .assembly import Experiment
        from .bricks import HEIGHT, Stack
        from .robot import move

        if action not in ("press", "tap", "pull"):
            raise ValueError("Choose press, tap or pull")
        if not (0 <= arm_mm <= 24 and 0 <= depth_mm <= .5):
            raise ValueError("Use 0–24 mm from the edge and 0–0.5 mm of press travel")
        self.action, self.arm_mm, self.depth_mm = action, arm_mm, depth_mm
        trial = Experiment(Stack(column=3), dynamic=True)
        placement = trial.run()
        if placement.outcome != "assembled":
            raise RuntimeError(f"Placement failed ({placement.outcome})")
        m, d = trial.model, trial.data
        if action == "pull":
            self.target = d.site("pickup").xpos.copy()
        else:
            self.target = d.site("target").xpos + [(arm_mm - 8.1) / 1000, 0, HEIGHT]
        move(m, d, self.target + [0, 0, .005], .6, weld=trial.weld)
        if trial.weld.failure or trial.weld.unresolved:
            raise RuntimeError("The initial placement must be stable and certified")
        self.model, self.old, self.new = m, copy(d), d
        self.weld = trial.weld
        self.weld.reset()
        self.start = d.time
        self.stage = "Ready"
        self.forces = (0., 0.)
        self.history = [self.forces]
        self.peaks = (0., 0.)
        self.release_n = None

    def _commands(self):
        from .robot import targets

        def segment(stage, offset_mm, duration, settle):
            self.stage = stage
            point = self.target + [0, 0, offset_mm / 1000]
            yield from targets(self.model, self.new, point, duration, settle=settle)

        if self.action == "pull":
            yield from segment("Approach", 0, .5, .45)
            grip = self.model.equality("grip").id
            self.old.eq_active[grip] = self.new.eq_active[grip] = True
            yield from segment("Suction pull", 5, .6, .35)
        else:
            if self.action == "press":
                yield from segment("Approach", .1, .45, .35)
                yield from segment("Press", -self.depth_mm, .8, .2)
            else:
                yield from segment("Tap", -1, .12, .09)
            yield from segment("Retract", 5, .35, .25)

    def _force(self, data):
        from .gripper import normal_force
        from .mechanics.dynamics import measure_wrench

        if self.action == "pull":
            return float(measure_wrench(self.model, data).interaction_n[2])
        return normal_force(self.model, data, "probe", "piece")

    def run(self, observe=None):
        """Step both worlds together. Optional rendering is independent of checks."""
        import mujoco as mj

        if self.new.time != self.start:
            raise RuntimeError("Create a fresh comparison for each run")
        if observe:
            observe(self)
        for i, command in enumerate(self._commands(), 1):
            self.old.ctrl[:6] = self.new.ctrl[:6] = command
            mj.mj_step(self.model, self.old)
            self.weld.step(self.new)
            self.forces = self._force(self.old), self._force(self.new)
            self.history.append(self.forces)
            self.peaks = tuple(map(max, self.peaks, self.forces))
            failed = self.weld.failure
            if failed and self.release_n is None:
                self.release_n = self.forces[1]
            if observe:
                if failed and self.new.time - failed.time < .11:
                    if self.new.time - failed.time < .003 or i % 4 == 0:
                        observe(self)
                elif i % 20 == 0:
                    observe(self)
        for data in (self.old, self.new):
            mj.mj_forward(self.model, data)
            if data.warning.number.any():
                raise RuntimeError("MuJoCo reported a numerical warning during the comparison")
        self.stage = "Finish"
        if observe:
            observe(self)
        return self

    def summary(self):
        from .assembly import measure

        lines = []
        for label, data, peak in zip(("Permanent", "Phase 5"), (self.old, self.new), self.peaks):
            angle = measure(data, "bottom", "target").angle_deg
            state = "on" if data.eq_active[self.weld.snap] else "off"
            lines.append(f"{label:10}  Weld {state:3}   Peak {peak:.3f} N   Tilt {angle:.2f}°")
        if self.weld.failure:
            lines.append(f"Released at {self.release_n:.3f} N   "
                         f"Relaxation {self.weld.failure.solution.relaxation:.6f}")
        lines.append(f"{self.weld.checks} checks   {self.weld.unresolved} unresolved")
        return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--action", choices=("press", "tap", "pull"), default="press")
    parser.add_argument("--arm-mm", type=float, default=20., help="press or tap distance past edge")
    parser.add_argument("--depth-mm", type=float, default=.2, help="commanded extra travel for press")
    parser.add_argument("--gif", type=Path, help="save a slow-motion comparison")
    args = parser.parse_args()
    if args.gif:
        os.environ.setdefault("MUJOCO_GL", "egl")
    try:
        demo = Comparison(args.action, args.arm_mm, args.depth_mm)
        if args.gif:
            from .load_view import record
            record(demo, args.gif)
        else:
            demo.run()
    except (ModuleNotFoundError, ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    print(demo.summary())


if __name__ == "__main__":
    main()
