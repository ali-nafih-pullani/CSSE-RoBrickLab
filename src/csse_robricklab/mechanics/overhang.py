"""Static BrickSim check after the robot has seated and released a fixed pair."""

from dataclasses import dataclass, field
from math import isclose, isfinite

from ._bricksim import LoadResult, OverhangSolver


@dataclass(frozen=True)
class Stability:
    """Prediction at the seated pose, retained even after the piece falls."""

    mass_g: float
    arm_mm: float
    moment_nmm: float
    solution: LoadResult | None
    applied: bool
    error: str | None = None

    @property
    def verdict(self):
        if self.solution is None:
            return "unknown"
        return "stable" if self.solution.stable else "overloaded"

    @property
    def pulls(self):
        """Axial forces in N at the matching contacts on the two studs."""
        if self.solution is None:
            return ()
        a = self.solution.axial_n
        return (("End wall", a[0], a[4]), ("Side wall", a[1], a[3]), ("Tube", a[2], a[5]))

    def summary(self):
        """Text for the terminal and notebook inspector."""
        label = "Applied" if self.applied else "Hypothetical"
        lines = [
            f"BrickSim   {self.verdict.upper()}   2×4 pair   column 3   2 studs   6 contacts",
            f"{label} mass {self.mass_g:g} g   Arm {self.arm_mm:g} mm   "
            f"Edge torque {self.moment_nmm:.3f} N·mm",
        ]
        r = self.solution
        if r is None:
            lines.append(f"Solver unresolved, snap unchanged. {self.error}")
        else:
            lines.append(f"Converged {r.converged}   Certified {r.certified}   "
                         f"Utilization {r.utilization:.6f}   Relaxation {r.relaxation:.8f}")
            for name, first, second in self.pulls:
                lines.append(f"{name:10}  {first:.4f}, {second:.4f} N axial")
        return "\n".join(lines)


@dataclass(frozen=True)
class Overhang:
    """Centred downward load beyond the right edge of the clamped 2×4 base.

    By default the load is hypothetical. With breakable=True, add the mass
    after retraction and let the certified BrickSim decision control the snap.
    """

    mass_g: float
    arm_mm: float = 20.
    breakable: bool = False
    _solver: OverhangSolver = field(default_factory=OverhangSolver, init=False,
                                    repr=False, compare=False)

    def __post_init__(self):
        if not all(isfinite(x) and x >= 0 for x in (self.mass_g, self.arm_mm)):
            raise ValueError("Mass and distance must be finite and nonnegative")

    def payload_x(self, stack, fixed=()):
        """Check the native fixture and locate the load in the piece frame."""
        if (fixed or (stack.column, stack.row) != (3, 0)
                or any((b.columns, b.rows) != (4, 2) for b in (stack.base, stack.piece))):
            raise ValueError("BrickSim requires two 2×4 bricks at column 3, row 0, with a fixed base")
        if self.breakable:
            return stack.base.half_size[0] + self.arm_mm / 1000 - stack.offset[0]
        return None

    def evaluate(self, model, data, mark, observe):
        """Solve once for this static load. An unresolved load cannot break a weld."""
        # The native RoBrickLab profile includes the upper brick's own weight.
        gravity = -model.opt.gravity[2]
        piece_kg = model.body("piece").mass[0]
        centre_mm = 1000 * (model.site("target").pos[0] - model.geom("support").size[0])
        if (tuple(model.opt.gravity) != (0, 0, -9.81)
                or not isclose(piece_kg, .00232) or not isclose(centre_mm, 8.1)):
            raise ValueError("MuJoCo must match the calibrated RoBrickLab mass, gravity and offset")
        if self.breakable and not isclose(
                model.body("payload").pos[0] * 1000, self.arm_mm - centre_mm, abs_tol=1e-9):
            raise ValueError("Build a new trial when changing the payload position")
        moment = gravity * (piece_kg * centre_mm + self.mass_g / 1000 * self.arm_mm)
        try:
            solution = self._solver.solve(self.mass_g, self.arm_mm)
        except RuntimeError as exc:
            return Stability(self.mass_g, self.arm_mm, moment, None, False, str(exc))

        if self.breakable:
            # Keep the standalone calibration usable without importing MuJoCo.
            import mujoco as mj
            from ..robot import hold, motion_steps
            from ..scene import set_payload_mass

            set_payload_mass(model, self.mass_g / 1000)
            # The native solver checks convergence and certification, then tests
            # relaxation against its tolerance. Peak utilization can reach 1 safely.
            if not solution.stable:
                data.eq_active[model.equality("snap").id] = False
            mj.mj_forward(model, data)
            mark("load")
            # Resolve the initial tip in the replay. Sampling never gates physics.
            hold(model, data, motion_steps(model, .5), observe, stride=motion_steps(model, .004))
        return Stability(self.mass_g, self.arm_mm, moment, solution, self.breakable)
