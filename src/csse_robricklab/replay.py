"""Rewindable samples of a completed simulation, including exact checkpoints."""

from bisect import bisect_right
from copy import copy

import mujoco as mj
import numpy as np

from .scene import reset, set_payload_mass


class Replay:
    """Record a trial once. Rebuild derived contacts in a separate display state."""

    def __init__(self, trial, strategy, *, return_home=False):
        self._press = getattr(trial, "press", None)
        if self._press:
            self._press.reset(trial.model)
        self.model = copy(trial.model)
        self.data = mj.MjData(self.model)
        self.times = []
        self.stages = {}
        self._states = []
        self.index = 0
        payload = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_BODY, "payload")

        def sample(model, data):
            state = np.empty(mj.mj_stateSize(model, mj.mjtState.mjSTATE_INTEGRATION))
            mj.mj_getState(model, data, state, mj.mjtState.mjSTATE_INTEGRATION)
            # Jaw limits and the added point mass belong to MjModel, not MjData.
            mass = model.body_mass[payload] if payload >= 0 else None
            # The measured seat and the internal collision filters can change mid-trial.
            seat = None
            if self._press:
                marker = model.site("seat")
                seat = (marker.pos.copy(), marker.quat.copy(),
                        model.geom_conaffinity[self._press.geoms].copy(),
                        model.body_conaffinity[self._press.monitor.bodies].copy())
            item = (state, model.actuator_forcerange.copy(), mass, seat)
            if self.times and data.time == self.times[-1]:
                self._states[-1] = item
            else:
                self._states.append(item)
                self.times.append(data.time)

        def mark(name, model, data):
            sample(model, data)
            self.stages[name] = len(self.times) - 1

        # Both controllers reset the scene at the beginning of each run.
        reset(trial.model, trial.data)
        mark("start", trial.model, trial.data)
        home = trial.data.site("tool").xpos.copy()
        self.result = trial.run(strategy, observe=sample, checkpoint=mark)
        if return_home and self.result.outcome == "assembled":
            from .robot import move
            # Connect successive placements without teleporting the arm.
            self.stages["return"] = self.stages.pop("finish")
            move(trial.model, trial.data, home, 1.2, observe=sample, weld=trial.weld)
        mark("finish", trial.model, trial.data)
        self.seek(0)

    def seek(self, frame):
        """Load a checkpoint name or a zero-based sample number."""
        if isinstance(frame, str):
            frame = self.stages[frame]
        if not 0 <= frame < len(self.times):
            raise IndexError(frame)
        self.index = frame
        state, limits, mass, seat = self._states[frame]
        if seat is not None:
            marker = self.model.site("seat")
            marker.pos[:], marker.quat[:] = seat[:2]
            self.model.geom_conaffinity[self._press.geoms] = seat[2]
            self.model.body_conaffinity[self._press.monitor.bodies] = seat[3]
        if mass is not None:
            set_payload_mass(self.model, mass)
        self.model.actuator_forcerange[:] = limits
        mj.mj_setState(self.model, self.data, state, mj.mjtState.mjSTATE_INTEGRATION)
        mj.mj_forward(self.model, self.data)
        return self

    def at_time(self, seconds):
        return self.seek(max(0, bisect_right(self.times, seconds) - 1))

    @property
    def stage(self):
        return next(key for key in reversed(self.stages) if self.stages[key] <= self.index)

    @property
    def stability(self):
        """Only show the static verdict from the point of evaluation onward."""
        if self.stage in ("load", "return", "finish"):
            return self.result.stability
        return None
