"""Transfer a MuJoCo step's external wrench to the clamped two-brick solver."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np

from ._bricksim import LoadResult, OverhangSolver


@dataclass(frozen=True)
class Wrench:
    """World axes about the upper brick centre, in N and N·m."""

    force_n: np.ndarray
    torque_nm: np.ndarray
    interaction_n: np.ndarray  # contact, suction and applied forces, before gravity/inertia


def measure_wrench(model, data):
    """Read the just-solved step, before any subsequent forward pass.

    qfrc_smooth includes applied loads and minus bias (including gravity).
    Add external constraint forces, then subtract M qacc. The free joint's
    angular coordinates are local to the piece. Its origin is the brick COM.
    """
    rows = data.efc_force.copy()
    kind, index = data.efc_type, data.efc_id
    snap = model.equality("snap").id
    rows[(kind == int(mj.mjtConstraint.mjCNSTR_EQUALITY)) & (index == snap)] = 0
    # BrickSim solves the supporting face along with stud grip. Exclude both
    # normal and friction rows of that interface, including pyramidal contacts.
    if data.ncon:
        a, b = model.geom_bodyid[data.contact.geom].T
        top, base = model.body("piece").id, model.body("support").id
        internal = ((a == top) & (b == base)) | ((a == base) & (b == top))
        contact = np.flatnonzero(kind >= int(mj.mjtConstraint.mjCNSTR_CONTACT_FRICTIONLESS))
        rows[contact[internal[index[contact]]]] = 0

    external = np.zeros(model.nv)
    if data.nefc:
        mj.mj_mulJacTVec(model, data, external, rows)
    inertia = np.empty(model.nv)
    mj.mj_mulM(model, data, inertia, data.qacc)
    start = model.joint("piece_free").dofadr[0]
    net = (data.qfrc_smooth + external)[start:start+6]
    effective = net - inertia[start:start+6]
    interaction = net[:3] + data.qfrc_bias[start:start+3]
    rotation = data.body("piece").xmat.reshape(3, 3)
    return Wrench(effective[:3], rotation @ effective[3:], interaction)


@dataclass(frozen=True)
class LoadSample:
    time: float
    wrench: Wrench
    solution: LoadResult | None
    error: str | None = None


class DynamicWeld:
    """Check every attached physics step. A release lasts until a new trial."""

    def __init__(self, model):
        if not hasattr(OverhangSolver, "solve_wrench"):
            raise RuntimeError("Rebuild with ./lab solver and restart the Python kernel.")
        if (model.body("support").dofnum[0] or model.body("piece").dofnum[0] != 6
                or not np.allclose(model.site("target").pos, [.024, 0, .0048])
                or any(not np.allclose(model.geom(name).size, [.0159, .0079, .0048])
                       for name in ("support", "piece"))
                or mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "fixed_0") >= 0):
            raise ValueError("Dynamic BrickSim requires a fixed 2×4 pair at column 3, row 0")
        self.model = model
        self.snap = model.equality("snap").id
        self.solver = OverhangSolver()
        self.reset()

    def reset(self):
        self.last = self.failure = self.last_error = None
        self.checks = self.unresolved = 0

    def step(self, data, nstep=1):
        """Advance the simulation, retaining the release sample after separation."""
        if nstep < 1:
            raise ValueError("nstep must be positive")
        for i in range(nstep):
            if not data.eq_active[self.snap]:
                mj.mj_step(self.model, data, nstep=nstep-i)
                return
            time = data.time
            mj.mj_step(self.model, data)
            load = measure_wrench(self.model, data)
            self.checks += 1
            try:
                result = self.solver.solve_wrench(load.force_n, load.torque_nm)
            except (RuntimeError, ValueError) as exc:
                self.last = self.last_error = LoadSample(time, load, None, str(exc))
                self.unresolved += 1
                continue
            self.last = LoadSample(time, load, result)
            if not result.stable:
                data.eq_active[self.snap] = False
                self.failure = self.last
