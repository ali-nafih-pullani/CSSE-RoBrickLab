"""Small, display-independent experiments for notebook 08."""

from time import sleep

from .assembly import Experiment
from .bricks import BLUE, RED, Stack
from .layouts import span
from .mechanics import Assembly, ramp
from .mechanics.ramp import REPLAY_STEP
from .structure import Placement

JOINTS = {(0, 1): "left foot", (0, 2): "right foot",
          (1, 3): "left beam end", (2, 3): "right beam end"}


def joint_names(edges):
    return " + ".join(JOINTS[e] for e in edges) or "none"


def compare_pair():
    """Replay the same smooth, 1 N push on the original two-stud overhang."""
    old = Experiment(Stack(column=3), dynamic=True)
    if old.run().outcome != "assembled":
        raise RuntimeError("The Phase 5 robot missed its placement")
    new = Assembly([Placement(BLUE, 0, 0, 0), Placement(RED, 3, 0, 1)])
    new.step(50)
    trace = ramp(new, 1, 1, 11.9, seconds=.6, refine=False)
    for i in range(301):
        x = i/300
        value = x*x*(3-2*x)
        # Both tests push 20 mm past the base edge, 11.9 mm from the brick centre.
        old.data.body("piece").xfrc_applied[:] = [0, 0, -value, 0, .0119*value, 0]
        old.weld.step(old.data)
        if old.weld.failure:
            break
    if old.weld.unresolved or trace.unresolved:
        raise RuntimeError("At least one load could not be checked")
    return [("Phase 5", "overload" if old.weld.failure else "holding",
             "on" if old.data.eq_active[old.weld.snap] else "off"),
            ("Phase 6", trace.status, "on" if new.data.eq_active.any() else "off")]


def _frame(sample, baseline, value, offset, pull, unknown=False):
    """Side view of span(). Show actual force changes, with no invented deflection."""
    ink, teal, red = "#132e47", "#007667", "#ba203f"
    elapsed = (sample.time - baseline.time)*1000
    if sample.overloaded:
        verdict, colour = "Stop at " + joint_names(sample.overloaded), red
        if unknown:
            verdict += " (earlier gap)"
    elif unknown or sample.errors:
        verdict, colour = "Incomplete check", "#8c5300"
    else:
        verdict, colour = "Holding", teal
    x = 380 + offset*5
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 760 326" width="100%" '
        'style="max-width:820px" role="img" aria-label="Bridge with added force at each pier">',
        '<rect width="760" height="326" rx="14" fill="#f3f7fa"/>',
        f'<g font-family="DejaVu Sans, sans-serif" fill="{ink}" font-size="15">',
        f'<text x="22" y="30" font-weight="bold">{elapsed:.3f} ms</text>',
        f'<text x="738" y="30" text-anchor="end" fill="{colour}" font-weight="bold">{verdict}</text>',
        '<path d="M22 44H738" stroke="#ccdae5"/>',
    ]

    def block(left, top, count, fill, label, text_colour="white"):
        for i in range(count):
            svg.append(f'<rect x="{left+9+i*40}" y="{top-7}" width="22" height="10" '
                       f'rx="2" fill="{fill}"/>')
        svg.extend([f'<rect x="{left}" y="{top}" width="{count*40}" height="37" rx="3" fill="{fill}"/>',
                    f'<text text-anchor="middle" x="{left+count*20}" y="{top+24}" '
                    f'fill="{text_colour}" font-weight="bold">{label}</text>'])

    block(140, 191, 12, "#245ea8", "0    Fixed base")
    block(180, 153, 2, "#c34739", "1")
    block(500, 153, 2, "#c34739", "2")
    block(180, 115, 10, "#f5bf42", "3    Beam", ink)
    for edge, name in JOINTS.items():
        side = 220 if "left" in name else 540
        level = 153 if "beam" in name else 191
        failed = edge in sample.overloaded
        fill = red if failed else ("#9aaebb" if edge not in sample.reactions else ink)
        svg.append(f'<rect x="{side-39}" y="{level-3}" width="78" height="6" rx="3" fill="{fill}"/>')
        if failed:
            svg.append(f'<circle cx="{side}" cy="{level}" r="11" fill="{red}" stroke="white" '
                       f'stroke-width="2"/><text x="{side}" y="{level+5}" fill="white" '
                       'text-anchor="middle" font-weight="bold">!</text>')

    start, end, tip = (104, 60, 10) if pull else (60, 104, -10)
    label_x, align = (x+18, "start") if offset <= 0 else (x-18, "end")
    svg.extend([
        f'<path d="M{x} {start} V{end} m-8 {tip} L{x} {end} l8 {tip}" fill="none" '
        f'stroke="{teal}" stroke-width="4" stroke-linejoin="round"/>',
        f'<text x="{label_x}" y="87" fill="{teal}" text-anchor="{align}" font-weight="bold">'
        f'{"Pull" if pull else "Push"} {abs(value):.2f} N</text>',
    ])
    for side, edge, label in [(220, (0, 1), "Left pier"), (540, (0, 2), "Right pier")]:
        now, before = sample.reactions.get(edge), baseline.reactions.get(edge)
        number = "unknown"
        if now and before:
            delta = now.vertical_n-before.vertical_n
            number = f"{delta if abs(delta) >= .005 else 0.:+.2f} N"
        svg.append(f'<text x="{side}" y="256" text-anchor="middle">{label}</text>'
                   f'<text x="{side}" y="282" text-anchor="middle" font-size="22" '
                   f'font-weight="bold">{number}</text>')
    svg.append('<text x="380" y="310" text-anchor="middle" font-size="13">'
               'Change at each foot   /   + more push   /   − more pull</text></g></svg>')
    return "".join(svg)


def diagram(trace):
    from IPython.display import SVG
    return SVG(_frame(trace.last, trace.baseline, trace.forces_n[-1], trace.offset_mm,
                      trace.forces_n[-1] < 0, bool(trace.unresolved)))


def live_demo():
    """Run at the fine step, stream selected frames, then allow inspection of every step."""
    import ipywidgets as w

    action = w.ToggleButtons(options=[("Push 1 N", 1.), ("Pull up to 20 N", -20.)])
    position = w.IntSlider(description="Point (mm)", min=-32, max=32, step=8, value=0,
                           continuous_update=False)
    button = w.Button(description="Run live", icon="play", button_style="success")
    board = w.HTML()
    scrub = w.IntSlider(description="Step", min=0, max=0, disabled=True,
                        layout=w.Layout(width="95%"), continuous_update=True)
    note = w.Label("Choose a load and press Run live.")
    world = Assembly(span(), timestep=REPLAY_STEP)
    start = world.step(round(.05/REPLAY_STEP))
    saved = world.checkpoint()
    trace = None
    recording = (0, False)

    def preview(*_):
        if button.disabled:
            return
        scrub.disabled = True
        board.value = _frame(start, start, 0., position.value, action.value < 0)
        note.value = "Choose a load and press Run live."

    def seek(*_):
        if trace is None or scrub.disabled:
            return
        i = scrub.value
        board.value = _frame(trace.samples[i], trace.baseline, trace.forces_n[i], *recording,
                             unknown=bool(trace.unresolved))

    def run(_):
        nonlocal trace, recording
        button.disabled = action.disabled = position.disabled = scrub.disabled = True
        recording = (position.value, action.value < 0)
        note.value = "Checking all four joints…"

        def update(assembly, sample, value, baseline):
            if (assembly.checks-saved.checks-1) % 24 == 0 or sample.overloaded:
                board.value = _frame(sample, baseline, value, *recording, unknown=bool(assembly.unresolved))
                sleep(.035)

        try:
            world.restore(saved)
            trace = ramp(world, 3, action.value, position.value, observe=update)
            scrub.max = scrub.value = len(trace.samples)-1
            scrub.disabled = False
            seek()
            note.value = (f"{len(world.engaged)} joints  ·  {len(world.welds)} welds still on  ·  "
                          f"{trace.unresolved} unknown steps. Drag Step to replay.")
        except Exception as exc:
            note.value = str(exc)
            raise
        finally:
            button.disabled = action.disabled = position.disabled = False

    position.observe(preview, names="value")
    action.observe(preview, names="value")
    button.on_click(run)
    scrub.observe(seek, names="value")
    preview()
    controls = w.HBox([action, position, button],
                      layout=w.Layout(flex_flow="row wrap", align_items="center"))
    return w.VBox([controls, board, scrub, note])
