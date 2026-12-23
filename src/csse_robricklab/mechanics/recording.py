"""One optional, streamed experiment record. No files are created by normal placement."""

from dataclasses import asdict, is_dataclass
import gzip
import json
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from ..bricks import PITCH, HEIGHT, STUD
from ..jaw_assembly import JawStrategy
from ..joining import CAP
from .build import place
from .manipulation import Limits


def _version():
    root = Path(__file__).resolve().parents[3]
    try:
        def git(*args):
            return subprocess.check_output(["git", *args], cwd=root, text=True,
                                           stderr=subprocess.DEVNULL, timeout=3).strip()
        return dict(commit=git("rev-parse", "HEAD"), local_edits=bool(git("status", "--porcelain")))
    except (OSError, subprocess.SubprocessError):
        return dict(commit=None, local_edits=None)


def settings(world):
    """Report the compiled model used by the robot. Distances are in metres here."""
    m = world.model
    friction, preload, inset = world._settings
    pieces = []
    for i, part in enumerate(world.parts):
        b, g = m.body(f"brick{i}"), m.geom(f"brick{i}")
        pieces.append(dict(id=i, goal=asdict(part), fixed=i in world.fixed,
                           size_m=(2*g.size).tolist(), mass_kg=float(b.mass[0]),
                           center_of_mass_m=b.ipos.tolist(), inertia_kg_m2=b.inertia.tolist(),
                           inertia_quat=b.iquat.tolist(), friction=g.friction.tolist(),
                           response=g.solref.tolist()))
    return dict(mujoco=mj.__version__, source=_version(), reference="BrickSim f852149",
                config=asdict(world.config), progressive=world.progressive, tool=world.tool,
                robot=world.robot, timestep_s=m.opt.timestep, gravity=m.opt.gravity.tolist(),
                pitch_m=PITCH, layer_m=HEIGHT, visible_stud_m=STUD,
                contact_m=CAP if world.contact else None, inset_m=inset, stud_friction=friction,
                preload_n=preload, join_rule=asdict(world.monitor.rule) if world.contact else None,
                cap_response=m.geom("brick0_cap").solref.tolist() if world.contact else None,
                pad_friction=m.geom("left_pad").friction.tolist() if world.tool == "jaws" else None,
                parts=pieces)


def _encode(obj):
    if is_dataclass(obj):
        return asdict(obj)
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.generic):
        return obj.item()
    raise TypeError(type(obj).__name__)


def record_place(path, world, index, *, strategy=JawStrategy(correct=True), limits=Limits(),
                 sensor=None, sensor_settings=None, seed=None, observe=None):
    """Write a settings line, one line per physics step and a result. Refuse to overwrite."""
    if not world.contact:
        raise ValueError("Recording requires a contact build")
    if sensor and sensor_settings is None:
        raise ValueError("Describe the supplied sensor in sensor_settings")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(path, "xt", encoding="utf-8", compresslevel=1) as stream:
        def write(**row):
            stream.write(json.dumps(row, default=_encode, separators=(",", ":"), allow_nan=False)+"\n")

        saved = world.checkpoint()
        write(kind="settings", index=index, model=settings(world), strategy=strategy, limits=limits,
              seed=seed, sensor=sensor_settings if sensor else "exact", initial_state=saved.state,
              initial_finger_limits=saved.finger_limits, initial_joints=list(world.joints.values()),
              initial_layout=world.layout, blocked=sorted(saved.blocked), initial_time=world.data.time)
        m, d = world.model, world.data
        mv = np.empty(m.nv)
        motion = world._dof
        seen = len(world.joins)

        def sample(w, stage, pads, width, slip, block):
            nonlocal seen
            # Rigid brick motion only. Exclude the arm and fingers.
            mj.mj_mulM(m, d, mv, d.qvel)
            moving_v = d.qvel[motion]
            kinetic = .5*np.sum(moving_v*mv[motion])
            speed = np.linalg.norm(moving_v[:, :3], axis=1)
            write(kind="step", start_s=w.last.time, end_s=d.time, stage=stage, ctrl=d.ctrl,
                  qpos=d.qpos, qvel=d.qvel, pads_n=pads, opening_mm=width, slip_mm=slip,
                  obstruction_n=block, presses=w.presses, joins=w.joins[seen:],
                  edges=sorted(w.engaged), status=w.last.status, overload=w.last.overloaded,
                  errors=w.last.errors, speed_m_s=speed, brick_kinetic_j=kinetic)
            seen = len(w.joins)
        try:
            result = place(world, index, strategy=strategy, limits=limits, sensor=sensor,
                           observe=observe, record=sample)
        except Exception as exc:
            write(kind="error", time=d.time, message=str(exc))
            raise
        # A Failure contains raw arrays and a map with pair keys. Save only its decision here.
        write(kind="result", result={k: v for k,v in vars(result).items() if k != "failures"},
              failures=[(f.time, sorted(f.removed)) for f in result.failures],
              final_joints=list(world.joints.values()))
        return result
