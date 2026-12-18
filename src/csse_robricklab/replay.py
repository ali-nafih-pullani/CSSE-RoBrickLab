"""Rewindable samples of a completed simulation, including exact checkpoints."""

from bisect import bisect_right
from copy import copy

import mujoco as mj
import numpy as np

from .scene import reset


class Replay:
    """Record a trial once. Rebuild derived contacts in a separate display state."""

    def __init__(self, trial, strategy, *, return_home=False):
        self.model = copy(trial.model)
        self.data = mj.MjData(self.model)
        self.times = []
        self.stages = {}
        self._states = []
        self.index = 0

        def sample(model, data):
            state = np.empty(mj.mj_stateSize(model, mj.mjtState.mjSTATE_INTEGRATION))
            mj.mj_getState(model, data, state, mj.mjtState.mjSTATE_INTEGRATION)
            # Jaw force limits change during a trial and belong to MjModel.
            item = (state, model.actuator_forcerange.copy())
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
            move(trial.model, trial.data, home, 1.2, observe=sample)
        mark("finish", trial.model, trial.data)
        self.seek(0)

    def seek(self, frame):
        """Load a checkpoint name or a zero-based sample number."""
        if isinstance(frame, str):
            frame = self.stages[frame]
        if not 0 <= frame < len(self.times):
            raise IndexError(frame)
        self.index = frame
        state, limits = self._states[frame]
        self.model.actuator_forcerange[:] = limits
        mj.mj_setState(self.model, self.data, state, mj.mjtState.mjSTATE_INTEGRATION)
        mj.mj_forward(self.model, self.data)
        return self

    def at_time(self, seconds):
        return self.seek(max(0, bisect_right(self.times, seconds) - 1))

    @property
    def stage(self):
        return next(key for key in reversed(self.stages) if self.stages[key] <= self.index)
