"""A shared side view for the Phase 5 recording and live Jupyter controls."""

from io import BytesIO
from pathlib import Path

import mujoco as mj
from PIL import Image, ImageDraw

from .assembly import measure
from .load_demo import Comparison
from .theme import BLACK, BORDER, MUTED, PANEL, WHITE, font
from .views import frame

WIDTH, HEIGHT = 432, 246
GREEN, CORAL, BLUE = "#52e3b2", "#ff9476", "#78bcff"


def _dashboard(demo, renderer):
    """Draw both states at the same instant, including sub-frame force peaks."""
    m = demo.model
    cam = mj.MjvCamera()
    cam.lookat[:] = demo.old.body("support").xpos + [.012, 0, .009]
    cam.azimuth, cam.elevation, cam.distance = 90, -16, .061
    canvas = Image.new("RGB", (2 * WIDTH + 2, HEIGHT + 223), PANEL)
    draw = ImageDraw.Draw(canvas)

    def text(x, y, label, size=14, color=WHITE, right=False, bold=False):
        draw.text((x, y), label, font=font(size, bold), fill=color, anchor="rm" if right else "lm")

    if demo.action == "pull":
        title = "Suction pull   /   5 mm lift"
    else:
        title = f"{demo.action.capitalize()}   /   {demo.arm_mm:g} mm past edge"
        if demo.action == "press":
            title += f"   /   {demo.depth_mm:.2f} mm travel"
    text(16, 22, title, 16, bold=True)
    text(canvas.width-16, 22, f"{demo.stage}     {demo.new.time-demo.start:.3f} s", 14, MUTED, True)
    draw.rectangle((0, 44, canvas.width, 88), fill=BLACK)
    draw.line((WIDTH, 44, WIDTH, canvas.height), fill=BORDER, width=2)
    maximum = max(1.2, *demo.peaks)
    dt = m.opt.timestep
    span = max(2.5, len(demo.history) * dt)
    for i, (name, data) in enumerate((("Old   /   Permanent weld", demo.old),
                                      ("Phase 5   /   BrickSim", demo.new))):
        x = i * (WIDTH + 2)
        a, b = x + 16, x + WIDTH - 16
        on = data.eq_active[demo.weld.snap]
        text(a, 66, name, 16, bold=True)
        text(b, 66, "WELD ON" if on else "RELEASED", 14, GREEN if on else CORAL, True, True)
        canvas.paste(frame(renderer, data, cam), (x, 88))
        pose = measure(data, "bottom", "target")
        y = HEIGHT + 112
        reading = ("Pull" if demo.action == "pull" else "Press") + f"   {demo.forces[i]:.3f} N"
        text(a, y, reading, 15, BLUE, bold=True)
        motion = f"Lift   {pose.height_mm:.2f} mm" if demo.action == "pull" else f"Tilt   {pose.angle_deg:.2f}°"
        text(b, y, motion, 15, WHITE, True)
        baseline = y + 61
        draw.line((a, baseline, b, baseline), fill=BORDER)
        path = [(a + j * dt / span * (b-a), baseline - 43 * max(0, f[i]) / maximum)
                for j, f in enumerate(demo.history)]
        draw.line(path, fill=BLUE, width=2)
        failure = demo.weld.failure if i else None
        if failure:
            px = a + (failure.time - demo.start + dt) / span * (b-a)
            draw.line((px, baseline-45, px, baseline+3), fill=CORAL, width=2)
            text(a, y+88, f"Released at {demo.release_n:.3f} N", 14, CORAL, bold=True)
            text(b, y+88, f"Relaxation   {failure.solution.relaxation:.6f}", 13, WHITE, True)
        else:
            text(a, y+88, f"Peak   {demo.peaks[i]:.3f} N", 14)
            if not i:
                text(b, y+88, "No release rule", 13, MUTED, True)
            elif demo.weld.last:
                result = demo.weld.last.solution
                label = f"Relaxation   {result.relaxation:.6f}" if result else "Unresolved"
                text(b, y+88, label, 13, WHITE, True)
    return canvas


def stream(demo, show):
    """Advance the physics and send each new image directly to the consumer."""
    with mj.Renderer(demo.model, height=HEIGHT, width=WIDTH) as renderer:
        demo.run(lambda current: show(_dashboard(current, renderer)))


def record(demo, path):
    frames, durations = [], []

    def capture(image):
        frames.append(image)
        just_released = demo.weld.failure and demo.new.time - demo.weld.failure.time < .003
        durations.append(650 if just_released else 70)

    stream(demo, capture)
    durations[0], durations[-1] = 900, 2200
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(path, format="GIF", save_all=True, append_images=frames[1:],
                   duration=durations, loop=0)


def live_demo():
    """Run new paired trials in the notebook kernel, without opening a viewer."""
    import ipywidgets as w

    action = w.ToggleButtons(options=[("Press", "press"), ("Fast tap", "tap"), ("Pull", "pull")])
    arm = w.IntSlider(description="Edge (mm)", min=5, max=22, value=20)
    depth = w.FloatSlider(description="Travel (mm)", min=.05, max=.35, step=.05,
                          value=.20, readout_format=".2f")
    button = w.Button(description="Run live", icon="play", button_style="primary")
    picture = w.Image(format="png", layout=w.Layout(max_width="100%"))
    status = w.Label(value="Ready. Each run starts with a fresh placement.")

    def controls(change=None):
        arm.disabled = action.value == "pull"
        depth.disabled = action.value != "press"

    def show(image):
        buffer = BytesIO()
        image.save(buffer, format="PNG")
        picture.value = buffer.getvalue()

    def run(_):
        button.disabled = True
        status.value = "Placing the brick…"
        try:
            demo = Comparison(action.value, arm.value, depth.value)
            status.value = "Simulating both welds…"
            stream(demo, show)
            status.value = (f"{demo.weld.checks} physics steps checked   ·   "
                            f"{demo.weld.unresolved} unresolved")
        except Exception as exc:
            status.value = str(exc)
            raise
        finally:
            button.disabled = False

    action.observe(controls, names="value")
    button.on_click(run)
    wrap = w.Layout(flex_flow="row wrap", grid_gap="10px")
    return w.VBox([w.HBox([action, button], layout=wrap), w.HBox([arm, depth], layout=wrap),
                   status, picture], layout=w.Layout(width="100%", max_width="866px"))
