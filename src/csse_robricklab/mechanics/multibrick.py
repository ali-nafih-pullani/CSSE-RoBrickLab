"""One MuJoCo world. Inspect the first overload or follow successive releases."""

from dataclasses import dataclass
from itertools import combinations
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from ..bricks import HEIGHT, PITCH, STUD
from ..layouts import pickup_layout
from ..scene import BASE, HOME, add_brick, robot_scene, vec
from .components import Component, Sample, centers, evaluate, groups, interfaces
from .failure import PHASE7, CollapseConfig, Failure, RampLoad, select_releases


@dataclass(frozen=True)
class Checkpoint:
    model: object
    state: np.ndarray
    engaged: frozenset
    timestep: float
    checks: int
    unresolved: int
    last: Sample | None
    last_error: Sample | None
    events: tuple
    first: Sample | None
    progressive: bool
    halted: bool
    failures: tuple[Failure, ...]
    schedule: RampLoad | None
    group_since: tuple


def _model(parts, fixed, position, design, timestep, robot, bench, mass, inset):
    if robot:
        root = robot_scene(dynamic=True)
        world = root.find("worldbody")
    else:
        root = ET.Element("mujoco")
        ET.SubElement(root, "option", integrator="implicitfast")
        world = ET.SubElement(root, "worldbody")
        if bench:
            ET.SubElement(world, "geom", name="bench", type="plane", size="0 0 .05")
    root.find("option").attrib.update(timestep=str(timestep), tolerance="1e-12")
    eq = ET.SubElement(root, "equality")
    for i, part in enumerate(parts):
        body = add_brick(world, f"brick{i}", part.brick, position[i], movable=i not in fixed)
        # One bit per brick. Bit 0 stays available for bench and robot contacts.
        size = (part.brick.columns*PITCH/2-inset, part.brick.rows*PITCH/2-inset, HEIGHT/2)
        body.find("geom").attrib.update(contype=str(2 << i), conaffinity=str((2 << len(parts))-1),
                                        mass=str(mass[i]), size=vec(size))
        if robot and i not in fixed:
            ET.SubElement(body, "site", name=f"top{i}", pos=vec([0, 0, HEIGHT/2 + STUD]),
                          rgba="0 0 0 0")
            ET.SubElement(eq, "weld", name=f"grip{i}", site1="tool", site2=f"top{i}",
                          active="false", solref=".005 1")
    # Explicit design offsets keep the stock locations out of the weld targets.
    for i, j in combinations(range(len(parts)), 2):
        if i in fixed and j in fixed:
            continue
        ET.SubElement(eq, "weld", name=f"link{i}_{j}", body1=f"brick{i}", body2=f"brick{j}",
                      relpose=vec([*(design[j]-design[i]), 1, 0, 0, 0]), active="false",
                      solref=".005 1", solimp=".9999 .9999 .001")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Assembly:
    """IDs index the plan. Each instance owns its model, contact masks and state.

    Omit engaged to seat all overlaps. Pass engaged=() for loose parts.
    With robot=True the base is fixed and stock begins on the right.
    """

    def __init__(self, parts, *, fixed=(0,), engaged=None, timestep=.002, robot=False,
                 bench=False, friction=.2, preload_n=3.5, clearance_mm=0., config=PHASE7):
        if not isinstance(config, CollapseConfig):
            raise TypeError("Pass PHASE7, BRICKSIM or a CollapseConfig")
        self._config = config
        self.parts = tuple(parts)
        n = len(self.parts)
        if not 1 <= n <= 30:
            raise ValueError("Use 1 to 30 bricks per scene")
        self.fixed = frozenset(fixed)
        if not self.fixed.issubset(range(n)) or (robot and self.fixed != {0}):
            raise ValueError("Invalid fixture. Robot builds need one fixed base at index 0")
        if not 0 < timestep <= .002:
            raise ValueError("Use a positive step of at most 2 ms")
        self.robot = robot
        self.possible = interfaces(self.parts)
        self.design = centers(self.parts)
        self.design += BASE - self.design[0]
        if not np.isfinite(clearance_mm) or clearance_mm < 0 or (clearance_mm and self.fixed):
            raise ValueError("Use a nonnegative drop clearance with fixed=()")
        if bench or clearance_mm:
            self.design[:, 2] += HEIGHT/2 + clearance_mm*.001 - self.design[:, 2].min()
        if config.profile == "BrickSim":
            from . import _bricksim
            if not hasattr(_bricksim, "brick_mass_kg"):
                raise RuntimeError("Run ./lab solver and restart the kernel for Phase 7.1")
            self.mass = np.array([_bricksim.brick_mass_kg(p.brick.columns, p.brick.rows)
                                  for p in self.parts])
            inset = 0.
        else:
            self.mass = np.array([.00029*p.brick.columns*p.brick.rows for p in self.parts])
            inset = .0001
        self._settings = friction, preload_n, inset
        position = self.design.copy()
        if robot:
            if engaged:
                raise ValueError("Seat stock with place() in robot mode")
            engaged = ()
            for i, (_, center) in enumerate(pickup_layout(self.parts), 1):
                position[i] = center
        self.model = m = _model(self.parts, self.fixed, position, self.design, timestep, robot,
                                bench, self.mass, inset)
        self.data = d = mj.MjData(m)
        if robot:
            d.qpos[:6] = HOME
            d.ctrl[:6] = HOME
        self._body = np.array([m.body(f"brick{i}").id for i in range(n)])
        self._geom = np.array([m.geom(f"brick{i}").id for i in range(n)])
        self._moving = np.array([i for i in range(n) if i not in self.fixed], dtype=int)
        self._dof = m.body_dofadr[self._body[self._moving], None] + np.arange(6)
        self._links = {(i, j): m.equality(f"link{i}_{j}").id
                       for i, j in combinations(range(n), 2)
                       if not (i in self.fixed and j in self.fixed)}
        self._artificial = np.zeros(m.neq, dtype=bool)
        self._artificial[list(self._links.values())] = True
        self._link_ends = np.zeros((m.neq, 2), dtype=int)
        for edge, eqid in self._links.items():
            self._link_ends[eqid] = edge
        self._cache = {}
        self.events = []
        self.checks = self.unresolved = 0
        self.last = self.last_error = self.first = None
        self.progressive = self.halted = False
        self.failures = ()
        self._schedule = None
        self._group_since = {}
        self._configure(frozenset(self.possible if engaged is None else engaged))
        mj.mj_forward(m, d)

    @property
    def config(self):
        return self._config

    def _configure(self, engaged):
        """Prepare and validate the entire graph before changing any active constraint."""
        if not engaged.issubset(self.possible):
            raise ValueError("Each connection needs overlapping studs on adjacent levels")
        groups_now = tuple(groups(len(self.parts), engaged))
        components, welds = [], []
        masks = np.empty(len(self.parts), dtype=np.int32)
        for ids in groups_now:
            mask = (2 << len(self.parts)) - 1 - sum(2 << i for i in ids)
            masks[list(ids)] = mask
            if len(ids) == 1:
                continue
            anchors = self.fixed.intersection(ids)
            if len(anchors) > 1:
                raise ValueError("At most one clamp per connected group")
            grips = tuple(sorted(e for e in engaged if e[0] in ids))
            key = ids, grips
            if key not in self._cache:
                faces = tuple(e for e in self.possible if e not in engaged
                              and e[0] in ids and e[1] in ids)
                self._cache[key] = Component(self.parts, self.mass, ids, grips, faces,
                                             next(iter(anchors), None), *self._settings)
            group = self._cache[key]
            components.append(group)
            welds.extend(tuple(sorted((group.root, i))) for i in ids if i != group.root)

        # Cached components are unique by membership and grips. A rebuild
        # starts a new wait only for the groups whose connections changed.
        self._group_since = {g: self._group_since.get(g, self.data.time) for g in components}
        self.engaged, self.groups = engaged, groups_now
        self.components, self.welds = tuple(components), tuple(welds)
        self.model.geom_conaffinity[self._geom] = masks
        self.model.body_conaffinity[self._body] = masks
        self.data.eq_active[self._artificial] = False
        for edge in welds:
            self.data.eq_active[self._links[edge]] = True

    def _check_pose(self, i, j):
        d = self.data
        a, b = self._body[[i, j]]
        r, s = d.xmat[[a, b]].reshape(2, 3, 3)
        delta = r.T @ (d.xpos[b]-d.xpos[a]) - (self.design[j]-self.design[i])
        if (np.linalg.norm(delta[:2]) > .0005 or abs(delta[2]) > .00035
                or np.trace(r.T @ s) < 1 + 2*np.cos(np.deg2rad(2))):
            raise ValueError(f"Bricks {i} and {j} are not aligned")
        velocities = np.empty((2, 6))
        for row, body in zip(velocities, (a, b)):
            mj.mj_objectVelocity(self.model, d, mj.mjtObj.mjOBJ_BODY, body, row, 0)
        relative = velocities[1] - velocities[0]
        relative[3:] -= np.cross(velocities[0, :3], d.xpos[b] - d.xpos[a])
        if np.linalg.norm(relative[3:]) > .01 or np.linalg.norm(relative[:3]) > .5:
            raise ValueError("Wait for the bricks to settle before seating")

    def connect(self, *edges):
        """Seat all supplied lower/upper pairs at one boundary or leave the graph alone."""
        if self.halted or self.progressive:
            raise RuntimeError("Restore a pre-overload checkpoint first")
        if not edges or not set(edges).issubset(self.possible):
            raise ValueError("No matching stud overlap")
        mj.mj_forward(self.model, self.data)
        for i, j in edges:
            self._check_pose(i, j)
        self._change(self.engaged.union(edges), "seat")

    def disconnect(self, *edges):
        """Explicit experiment intervention. Overload never calls this method."""
        if self.halted or self.progressive:
            raise RuntimeError("Restore a pre-overload checkpoint first")
        if not edges or not set(edges).issubset(self.engaged):
            raise ValueError("Unknown connection")
        self._change(self.engaged.difference(edges), "manual removal")

    def _change(self, new, action):
        prior = self.engaged
        self._configure(new)
        self.events.append((self.data.time, action, tuple(sorted(prior ^ new))))
        self.last = None
        mj.mj_forward(self.model, self.data)

    def checkpoint(self):
        flag = mj.mjtState.mjSTATE_INTEGRATION
        state = np.empty(mj.mj_stateSize(self.model, flag))
        mj.mj_getState(self.model, self.data, state, flag)
        return Checkpoint(self.model, state, self.engaged, self.model.opt.timestep, self.checks,
                          self.unresolved, self.last, self.last_error, tuple(self.events),
                          self.first, self.progressive, self.halted, self.failures, self._schedule,
                          tuple(self._group_since.items()))

    def restore(self, saved):
        if saved.model is not self.model:
            raise ValueError("Restore a checkpoint from this assembly")
        self.model.opt.timestep = saved.timestep
        self._configure(saved.engaged)
        self._group_since = dict(saved.group_since)
        mj.mj_setState(self.model, self.data, saved.state, mj.mjtState.mjSTATE_INTEGRATION)
        self.checks, self.unresolved = saved.checks, saved.unresolved
        self.last, self.last_error = saved.last, saved.last_error
        self.first, self.progressive, self.halted = saved.first, saved.progressive, saved.halted
        self.failures, self._schedule = saved.failures, saved.schedule
        self.events = list(saved.events)
        # Warning counters are cumulative and outside mjSTATE_INTEGRATION.
        self.data.warning.number[:] = 0
        # Forward dynamics may overwrite the acceleration used to seed the next solve.
        warmstart = self.data.qacc_warmstart.copy()
        mj.mj_forward(self.model, self.data)
        self.data.qacc_warmstart[:] = warmstart

    @property
    def broken(self):
        return frozenset(e for event in self.failures for e in event.removed)

    def start_collapse(self):
        """Enable releases before loading. Restore a checkpoint to undo this choice."""
        if self.halted or self.unresolved or self.progressive:
            raise RuntimeError("Restore a clean pre-load checkpoint before arming collapse")
        if not self.engaged:
            raise ValueError("Seat at least one joint before arming collapse")
        self.progressive = True

    def _release(self, sample):
        """Commit all independent decisions together, without another integration."""
        dt = self.model.opt.timestep
        # BrickSim rounds positive waits to the nearest whole physics step.
        wait = int(self.config.cooldown_s/dt + .5)
        ready = (g for g, since in self._group_since.items()
                 if round((self.data.time-since)/dt) >= wait)
        winners = select_releases(sample, ready, self.config)
        if not winners:
            return False
        removed = frozenset(e for chosen in winners for e in chosen)
        if not removed or not removed <= self.engaged:
            raise RuntimeError("No matching certified grip to release")
        before, welds = self.groups, set(self.welds)
        applied = tuple((i, tuple(row)) for i, row in
                        enumerate(self.data.xfrc_applied[self._body]) if row.any())
        self._configure(self.engaged - removed)
        self.failures += (Failure(
            self.data.time, self.model.opt.timestep, winners, before, self.groups,
            tuple(sorted(welds.difference(self.welds))), tuple(sorted(set(self.welds)-welds)),
            applied, sample, self.config.policy, self.config),)
        return True

    def _correct_moments(self, internal, rotations, link_rows):
        """Transport the measured turning forces to the rigid design centres."""
        d = self.data
        positions = d.xpos[self._body]
        for group in self.components:
            ids, root = group.indices, group.root
            delta = positions[ids] - positions[root] - group.arms @ rotations[root].T
            internal[ids, 3:] += np.cross(delta, internal[ids, :3])
        # Each MuJoCo weld has three translational rows then three angular
        # rows. Its equal and opposite forces act at slightly different points.
        # Move both to their midpoint. Keep the angular rows and real contacts.
        xyz = link_rows.reshape(-1, 6)[:, :3]
        moment = .5 * np.cross(d.efc_pos[xyz], d.efc_force[xyz])
        ends = self._link_ends[d.efc_id[xyz[:, 0]]]
        for endpoint in ends.T:
            np.add.at(internal[:, 3:], endpoint, -moment)

    def _measure(self, time):
        """Read the just-solved dynamics before refreshing any derived quantities."""
        m, d = self.model, self.data
        # Same-component collision rows are absent by construction. Retain all
        # actual contacts plus the robot grip. Drop only the artificial welds.
        rows = d.efc_force.copy()
        eq = np.flatnonzero(d.efc_type == int(mj.mjtConstraint.mjCNSTR_EQUALITY))
        link_rows = eq[self._artificial[d.efc_id[eq]]]
        rows[link_rows] = 0
        external = np.zeros(m.nv)
        if d.nefc:
            mj.mj_mulJacTVec(m, d, external, rows)
        inertia = np.empty(m.nv)
        mj.mj_mulM(m, d, inertia, d.qacc)
        internal = np.zeros((len(self.parts), 6))
        internal[self._moving] = (inertia - d.qfrc_smooth - external)[self._dof]
        rotations = d.xmat[self._body].reshape(-1, 3, 3)
        internal[:, 3:] = np.einsum("ijk,ik->ij", rotations, internal[:, 3:])
        if self.config.correct_moments:
            self._correct_moments(internal, rotations, link_rows)
        return evaluate(self.components, internal, rotations, time)

    def _tick(self):
        m, d = self.model, self.data
        time, schedule = d.time, self._schedule
        if schedule:
            if m.opt.timestep != schedule.timestep:
                raise RuntimeError("Keep the scheduled timestep until the load ends")
            self.load(schedule.index, (0, 0, -schedule.value(time)), (schedule.offset_mm, 0, 0))
        mj.mj_step(m, d)
        if d.warning.number.any():
            raise RuntimeError("MuJoCo numerical warning. Restore a checkpoint.")
        if self.components:
            self.last = self._measure(time)
            self.checks += 1
        else:
            self.last = Sample(time, {}, (), (), ())
        if self.last.errors:
            self.last_error = self.last
            self.unresolved += 1
            if self.progressive:
                self.halted = True
                return
        released = False
        if self.last.overloaded:
            if self.first is None:
                self.first = self.last
            if not self.progressive:
                self.halted = True
                return
            released = self._release(self.last)
        if schedule and ((schedule.unload_on_first and released)
                         or schedule.finished(d.time, self.groups, self.fixed)):
            self.load(schedule.index, (0, 0, 0))
            self._schedule = None
        if released:
            # Preserve the solved sample above. Refresh contacts for the new graph.
            mj.mj_forward(m, d)
            if d.warning.number.any():
                raise RuntimeError("MuJoCo warning during release")

    def step(self, nstep=1):
        """Advance up to nstep ticks. In Phase 7 inspect failures for intermediate events."""
        if type(nstep) is not int or nstep < 1:
            raise ValueError("Expected a positive whole number of steps")
        for _ in range(nstep):
            if self.halted:
                break
            saved = self.checkpoint() if self.progressive else None
            try:
                self._tick()
            except Exception:
                if saved is not None:
                    self.restore(saved)
                    self.halted = True
                raise
        return self.last

    def load(self, index, force_n, offset_mm=(0, 0, 0), torque_nm=(0, 0, 0)):
        """Set a persistent world force at a world offset from this brick's COM."""
        if index in self.fixed or not 0 <= index < len(self.parts):
            raise ValueError("Apply the test load to a movable brick")
        values = np.asarray([force_n, offset_mm, torque_nm], dtype=float)
        if values.shape != (3, 3) or not np.isfinite(values).all():
            raise ValueError("Expected three finite XYZ vectors")
        force, offset, torque = values
        self.data.xfrc_applied[self._body[index]] = np.r_[force, torque + np.cross(offset*.001, force)]

    def pose(self, index):
        """Current world centre and orientation, including the latest integration."""
        mj.mj_kinematics(self.model, self.data)
        body = self._body[index]
        return self.data.xpos[body].copy(), self.data.xmat[body].reshape(3, 3).copy()
