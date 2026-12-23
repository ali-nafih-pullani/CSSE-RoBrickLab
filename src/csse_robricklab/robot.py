"""Small Cartesian moves for a downward-facing UR5e tool."""

import mujoco as mj
import numpy as np


class Unreachable(ValueError):
    """The arm could not reach a requested point from its current posture."""


def solve_ik(model, seed, xyz, yaw=0.0):
    """Solve in a scratch state so planning never moves the live robot."""
    scratch = mj.MjData(model)
    scratch.qpos[:6] = seed[:6]
    tool = scratch.site("tool")
    jac = np.empty((6, model.nv))
    desired = np.array([np.cos(yaw / 2), 0., 0., np.sin(yaw / 2)])
    current = np.empty(4)
    error = np.empty(6)
    for _ in range(60):
        mj.mj_fwdPosition(model, scratch)
        error[:3] = xyz - tool.xpos
        mj.mju_mat2Quat(current, tool.xmat)
        mj.mju_subQuat(error[3:], desired, current)
        error[3:] = tool.xmat.reshape(3, 3) @ error[3:]
        if np.linalg.norm(error) < 1e-8:
            return scratch.qpos[:6].copy()
        mj.mj_jacSite(model, scratch, jac[:3], jac[3:], tool.id)
        arm = jac[:, :6]
        # Damped least squares limits the step near singular configurations.
        delta = arm.T @ np.linalg.solve(arm @ arm.T + 1e-5 * np.eye(6), error)
        scratch.qpos[:6] = np.clip(scratch.qpos[:6] + np.clip(delta, -.2, .2),
                                   *model.actuator_ctrlrange[:6].T)
    raise Unreachable(f"No reachable solution from this seed for {xyz}")


def motion_steps(model, seconds):
    """Require a finite duration that rounds to at least one physics step."""
    steps = seconds / model.opt.timestep
    if not np.isfinite(steps) or round(steps) < 1:
        raise ValueError("Duration must span at least one simulation step after rounding")
    return round(steps)


def hold(model, data, steps, observe=None, *, stride=20, weld=None):
    """Keep actuator commands fixed and optionally sample the motion."""
    if not observe:
        stride = steps
    for start in range(0, steps, stride):
        count = min(stride, steps - start)
        if weld is None:
            mj.mj_step(model, data, nstep=count)
        else:
            weld.step(data, count)
        if observe:
            observe(model, data)
    mj.mj_forward(model, data)


def targets(model, data, xyz, duration, yaw=0.0, *, settle=.55):
    """Yield the joint targets for a smooth move and a settling interval."""
    steps = motion_steps(model, duration)
    start = data.ctrl[:6].copy()
    goal = solve_ik(model, start, xyz, yaw)
    dt = model.opt.timestep
    for i in range(1, steps + round(settle / dt) + 1):
        t = min(i / steps, 1.)
        yield start + (goal - start) * (t * t * (3 - 2 * t))


def move(model, data, xyz, duration, yaw=0.0, observe=None, *, weld=None, press=None):
    """Smooth joint targets, then hold still while the position servos settle."""
    for i, target in enumerate(targets(model, data, xyz, duration, yaw), 1):
        time = data.time
        data.ctrl[:6] = target
        if weld is None:
            mj.mj_step(model, data)
        else:
            weld.step(data)
        if press is not None and press.step(model, data, time):
            break
        if observe and i % 20 == 0:
            observe(model, data)
    mj.mj_forward(model, data)
