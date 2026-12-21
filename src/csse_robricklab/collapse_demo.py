"""Notebook 09–10. Compare two real MuJoCo scenes without an OpenGL window."""

from dataclasses import dataclass
from time import sleep

import numpy as np

from .bricks import BLUE, RED, PITCH, HEIGHT
from .layouts import span, plan
from .mechanics import Assembly, collapse_ramp
from .mechanics.components import interfaces
from .mechanics.ramp import REPLAY_STEP
from .structure import Placement

# Each preset defines a brick, signed peak force, X offset and ramp duration.
# Pulls are negative, just as in notebook 08.
CASES = {
    "Overhang": (1, .82, 11.9, .1),
    "Bridge": (3, -20., 24., .1),
    "Staircase": (5, .35, 11.9, .08),
    "Ten bricks": (5, -40., 0., .1),
}


def stairs(count):
    return [Placement(BLUE if i == 0 else RED, 3*i, 0, i) for i in range(count)]


def _scene(case, dt):
    parts = {"Overhang": lambda: stairs(2), "Bridge": span,
             "Staircase": lambda: stairs(6), "Ten bricks": plan}[case]()
    w = Assembly(parts, bench=True, timestep=dt)
    w.step(round(.05/dt))
    if w.first or w.unresolved:
        raise RuntimeError("The initial structure failed its check.")
    return w


def pairs(edges):
    return ", ".join(f"{i}–{j}" for i, j in edges) or "none"


def _count(n, name):
    return f"{n} {name}{'s' if n != 1 else ''}"


@dataclass(frozen=True)
class View:
    time_ms: float
    force_n: float
    poses: tuple
    grips: int
    groups: int
    lost: tuple
    alert: tuple
    unknown: bool


def _view(world, start, force):
    poses = tuple(world.pose(i) for i in range(len(world.parts)))
    return View((world.last.time-start)*1000, force, poses, len(world.engaged),
                len(world.groups), tuple(sorted(world.broken)),
                world.last.overloaded, bool(world.unresolved))


@dataclass(frozen=True)
class Comparison:
    parts: tuple
    case: str
    offset_mm: float
    frames: tuple
    changes: tuple
    trace: object

    def summary(self):
        old, new = self.frames[-1]
        print(f"Phase 6   {_count(old.grips, 'grip')}   {_count(old.groups, 'group')}   "
              f"{'incomplete' if old.unknown else 'paused' if old.alert else 'finished'}")
        print(f"Phase 7   {_count(new.grips, 'grip')}   {_count(new.groups, 'group')}   {self.trace.status}")
        for event in self.trace.failures:
            elapsed = (event.sample.time-self.trace.baseline.time)*1000
            print(f"{elapsed:8.4f} ms    lost {pairs(event.removed)}    "
                  f"{_count(len(event.after), 'group')}")
        if not self.trace.complete:
            print("Check incomplete. " + " ".join(self.trace.last.errors))


def compare(case="Bridge", *, force_n=None, offset_mm=None, stop_early=False,
            timestep=REPLAY_STEP, follow_s=.16, live=None):
    """Drive identical worlds until Phase 6 pauses. Keep all release frames."""
    index, force, x, seconds = CASES[case]
    force = force if force_n is None else force_n
    x = x if offset_mm is None else offset_mm
    old, new = _scene(case, timestep), _scene(case, timestep)
    start = new.data.time
    stride = max(1, round(.004/timestep))
    total = round((seconds+follow_s)/timestep)
    frames, changes = [], []
    frozen = None

    def record(world, sample, value, baseline):
        nonlocal frozen
        if not old.halted:
            old.load(index, (0, 0, -value), (x, 0, 0))
            old.step()
            if old.halted:
                frozen = _view(old, start, value)
        tick = round((sample.time-start)/timestep)
        event = len(world.failures) > len(changes)
        if tick % stride and tick != total and not event and not world.halted:
            return
        if event:
            changes.append(len(frames))
        frame = frozen or _view(old, start, value), _view(world, start, value)
        frames.append(frame)
        if live:
            live(world.parts, frame, event)

    trace = collapse_ramp(new, index, force, x, seconds=seconds, follow_s=follow_s,
                          unload_on_split=case != "Staircase", unload_on_first=stop_early,
                          observe=record)
    return Comparison(new.parts, case, x, tuple(frames), tuple(changes), trace)


# The projection below uses the simulated position and rotation of each brick.
# The large numbers identify bricks. Studs are decorative, as in the actual MJCF.
_CORNERS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
_FACES = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
          (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
_INK = "#142f48"
_RED = "#b93235"
_TEAL = "#007263"


def _text(x, y, label, size=14, colour=_INK, anchor="start", bold=False):
    return (f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{colour}" '
            f'font-weight="{700 if bold else 400}" text-anchor="{anchor}">{label}</text>')


def _picture(parts, view, index, offset):
    # Fixed camera and scale for the entire replay, including the fall.
    pitch = .32
    yaw = .37 if len(parts) == 10 else .20
    right = np.array([np.cos(yaw), np.sin(yaw), 0])
    near = np.array([np.sin(yaw)*np.cos(pitch), -np.cos(yaw)*np.cos(pitch), np.sin(pitch)])
    up = np.cross(near, right)
    axes = np.stack((right, -up), axis=1)
    lo = min(p.column for p in parts)
    hi = max(p.column+p.brick.columns for p in parts)
    base = parts[0]
    centre = view.poses[0][0] + np.array([
        ((lo+hi)/2-base.column-base.brick.columns/2)*PITCH, 0., -HEIGHT/2])
    scale = min(352/((hi-lo+2)*PITCH), 132/((max(p.level for p in parts)+1)*HEIGHT+.017))

    def project(p):
        return (p-centre) @ axes * scale + [210, 215]

    out = ['<path d="M22 224 H398" stroke="#bccfda" stroke-width="2"/>']
    order = sorted(range(len(parts)), key=lambda i: (parts[i].level, view.poses[i][0] @ near))
    markers = []
    for i in order:
        brick = parts[i].brick
        pos, rot = view.poses[i]
        rgb = np.fromstring(brick.color, sep=" ")[:3]*255
        coords = project((_CORNERS * brick.half_size) @ rot.T + pos)
        facing = near @ rot
        for k, ids in enumerate(_FACES):
            if facing[k//2]*(1 if k % 2 else -1) <= 0:
                continue
            points = " ".join(f"{x:.2f},{y:.2f}" for x, y in coords[list(ids)])
            colour = "#%02x%02x%02x" % tuple((rgb*(.69, .90, 1.)[k//2]).astype(int))
            out.append(f'<polygon points="{points}" fill="{colour}" stroke="#162b40" '
                       'stroke-width=".8" stroke-linejoin="round"/>')
        # Number on the front face.
        x, y = project(pos-rot[:, 1]*brick.half_size[1])
        out.append(_text(x, y+4, i, 12, _INK if rgb[1] > 170 else "white", "middle", True))
        if facing[2] > 0 and brick.columns*brick.rows <= 24:
            top = np.asarray(list(brick.studs()))
            top[:, 2] = HEIGHT/2
            for x, y in project(top @ rot.T + pos):
                out.append(f'<ellipse cx="{x:.1f}" cy="{y:.1f}" rx="{.002*scale:.1f}" '
                           f'ry="{.002*scale*facing[2]:.1f}" fill="#ffffff" fill-opacity=".29"/>')
    for lower, upper in view.lost or view.alert:
        a, b = parts[lower], parts[upper]
        mid = (max(a.column, b.column)+min(a.column+a.brick.columns, b.column+b.brick.columns))/2
        pos, rot = view.poses[lower]
        row = max(a.row, b.row)
        x, y = project(pos + rot @ [(mid-a.column-a.brick.columns/2)*PITCH,
                                     (row-a.row-a.brick.rows/2)*PITCH, HEIGHT/2])
        if len(parts) == 10:
            # Keep the two beam markers clear of the pier ID below them.
            y -= 4
            x += -5 if mid < (lo+hi)/2 else 5
        markers.extend([f'<circle cx="{x:.2f}" cy="{y:.2f}" r="8" fill="{_RED}" stroke="white"/>',
                        _text(x, y+4, "×" if view.lost else "!", 14, "white", "middle", True)])
    if abs(view.force_n) > .00001:
        pos, rot = view.poses[index]
        x, y = project(pos+rot[:, 2]*HEIGHT/2+[offset*.001, 0, 0])
        if len(parts) == 10:
            y -= 23  # clear the crosspieces above the loaded beam
        tip, tail = (y-6, y-36) if view.force_n > 0 else (y-36, y-6)
        dy = -8 if view.force_n > 0 else 8
        markers.append(f'<path d="M{x} {tail} V{tip} m-6 {dy} L{x} {tip} l6 {dy}" '
                       f'fill="none" stroke="{_TEAL}" stroke-width="3"/>')
    return "".join(out+markers)


def _connections(parts, view):
    """Lay out the physical paths from the base on the left to the top on the right."""
    nodes = {}
    levels = max(p.level for p in parts)
    for level in range(levels+1):
        ids = [i for i, p in enumerate(parts) if p.level == level]
        for j, i in enumerate(ids):
            nodes[i] = (210+(level-levels/2)*min(66, 308/levels), 353+32*(j-(len(ids)-1)/2))
    out = ['<path d="M20 302 H400" stroke="#c7d7e2"/>']
    for a, b in interfaces(parts):
        x, y = nodes[a]
        u, v = nodes[b]
        broken = (a, b) in view.lost
        colour = _RED if broken or (not view.lost and (a, b) in view.alert) else _TEAL
        dash = ' stroke-dasharray="4 4"' if broken else ""
        out.append(f'<path d="M{x} {y} L{u} {v}" stroke="{colour}" stroke-width="2.5"{dash}/>')
    for i, (x, y) in nodes.items():
        out.append(f'<circle cx="{x}" cy="{y}" r="11" fill="{_INK}"/>')
        out.append(_text(x, y+4, i, 12, "white", "middle", True))
    return "".join(out)


def _panel(parts, view, phase, index, offset):
    if view.unknown:
        status = "Incomplete check"
    elif phase == 6 and view.alert:
        status = "Paused at overload"
    elif view.lost:
        status = "Split" if view.groups > 1 else "Damaged"
    else:
        status = "Holding"
    colour = _RED if view.alert or view.unknown else _TEAL
    load = "No load"
    if view.force_n:
        action = "Push" if view.force_n > 0 else "Pull"
        load = f"{action} {abs(view.force_n):.3f} N on brick {index}"
    message = ("Lost " + pairs(view.lost) if view.lost else
               "Overload at " + pairs(view.alert) if view.alert else "All grips present")
    return "".join([
        '<rect x="3" y="3" width="414" height="404" rx="14" fill="#f3f7fa"/>',
        _text(20, 32, f"PHASE {phase}", 14, _INK, bold=True),
        _text(400, 32, status, 16, colour, "end", True),
        _text(20, 57, f"{view.time_ms:.4f} ms", 14),
        _text(400, 57, load, 14, _INK, "end"),
        _picture(parts, view, index, offset),
        _text(20, 261, f"{_count(view.grips, 'grip')}   /   {_count(view.groups, 'group')}",
              16, _INK, bold=True),
        _text(20, 286, message, 14, _RED if view.lost or view.alert else _TEAL),
        _connections(parts, view),
    ])


def _board(parts, case, offset, frame):
    index = CASES[case][0]
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 840 410" width="100%" '
            'style="max-width:920px" role="img" aria-label="Phase 6 and Phase 7 simulation">'
            '<g font-family="Arial">' +
            _panel(parts, frame[0], 6, index, offset) + '<g transform="translate(420,0)">' +
            _panel(parts, frame[1], 7, index, offset) + '</g></g></svg>')


def snapshot(run, frame=-1):
    """Static twin view for users who run the notebook without widgets."""
    from IPython.display import SVG
    return SVG(_board(run.parts, run.case, run.offset_mm, run.frames[frame]))


def live_demo(case="Bridge"):
    """Run fresh physics on click. Slow the display around changes in grip."""
    import ipywidgets as w

    scene = w.Dropdown(options=list(CASES), value=case, description="Test")
    strength = w.FloatSlider(description="Peak (N)", readout_format=".2f", continuous_update=False)
    offset = w.IntSlider(description="Point (mm)", min=-32, max=32, step=8, continuous_update=False)
    early = w.Checkbox(value=False, description="Unload at first break", indent=False)
    run = w.Button(description="Run live", icon="play", button_style="success")
    replay = w.Button(description="Replay", icon="repeat", disabled=True)
    board = w.HTML()
    scrub = w.IntSlider(description="Frame", min=0, max=0, disabled=True,
                        layout=w.Layout(width="95%"), continuous_update=True)
    jump = w.Dropdown(description="Jump to", options=[], disabled=True)
    note = w.Label()
    recorded = None

    def preview(*_):
        if run.disabled:
            return
        scrub.disabled = replay.disabled = jump.disabled = True
        jump.options = []
        name = scene.value
        world = _scene(name, REPLAY_STEP)
        view = _view(world, world.last.time, 0.)
        board.value = _board(world.parts, name, 0, (view, view))
        note.value = "Run a fresh trial. Negative values pull up. Positive values push down."

    def select(*_):
        run.disabled = True
        try:
            name = scene.value
            strength.min, strength.max = -40, 40
            strength.value = CASES[name][1]
            strength.min, strength.max, strength.step = {
                "Overhang": (0, 1.2, .01), "Staircase": (0, .6, .01),
                "Bridge": (-20, 1, 1), "Ten bricks": (-40, 1, 1)}[name]
            offset.value = 24 if name == "Bridge" else 0
            offset.layout.display = "" if name in ("Bridge", "Ten bricks") else "none"
            early.value = False
        finally:
            run.disabled = False
        preview()

    def seek(*_):
        if recorded is not None and not scrub.disabled:
            board.value = snapshot(recorded, scrub.value).data
            if jump.value != scrub.value:
                jump.index = None

    def go_to(change):
        if not jump.disabled and change.new is not None:
            scrub.value = change.new

    def play(button):
        nonlocal recorded
        for item in (scene, strength, offset, early, run, replay, jump, scrub):
            item.disabled = True
        name = scene.value
        x = offset.value if name in ("Bridge", "Ten bricks") else CASES[name][2]
        note.value = "Running both scenes…" if button is run else "Replaying recorded frames…"

        def show(parts, frame, changed):
            board.value = _board(parts, name, x, frame)
            sleep(.42 if changed else .022)

        try:
            if button is run:
                recorded = None
                recorded = compare(name, force_n=strength.value, offset_mm=x,
                                   stop_early=early.value, live=show)
            else:
                for i, frame in enumerate(recorded.frames):
                    show(recorded.parts, frame, i in recorded.changes)
            t = recorded.trace
            last = len(recorded.frames)-1
            scrub.max = last
            scrub.value = last
            jump.options = [("Start", 0), *[(f"Break {i+1}", k)
                             for i, k in enumerate(recorded.changes)], ("End", last)]
            jump.index = len(jump.options)-1
            note.value = (f"{_count(len(t.failures), 'release step')}. Phase 7 finished. Drag to inspect."
                          if t.complete else "Stopped. " + " ".join(t.last.errors))
        except Exception as exc:
            note.value = str(exc)
            raise
        finally:
            for item in (scene, strength, offset, early, run):
                item.disabled = False
            replay.disabled = jump.disabled = scrub.disabled = recorded is None

    scene.observe(select, names="value")
    for item in (strength, offset, early):
        item.observe(preview, names="value")
    run.on_click(play)
    replay.on_click(play)
    scrub.observe(seek, names="value")
    jump.observe(go_to, names="value")
    select()
    wrap = w.Layout(flex_flow="row wrap", align_items="center")
    return w.VBox([w.HBox([scene, strength, offset], layout=wrap),
                   w.HBox([run, replay, jump, early], layout=wrap), board, scrub, note])
