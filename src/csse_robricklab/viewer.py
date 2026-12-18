"""Desktop MuJoCo replay with camera controls and contact inspection."""

import time

import glfw
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from .contacts import contacts, summary
from .inspection import PRESETS, Layers, annotate, camera, marker, options, payload_marker, style_scene
from .theme import BLACK, BORDER, BUTTON, MUTED, PANEL, WHITE, font

LAYERS = (("P", "Points", "points"), ("F", "Forces", "forces"),
          ("N", "Point IDs", "numbers"), ("T", "X-ray", "transparent"),
          ("C", "Collision shapes", "collisions"))
SPEEDS = (1, .25, .5, 2)


class Player:
    """Playback and camera state independent of the window and display rate."""

    def __init__(self, replay):
        self.replay = replay
        self.layers = Layers()
        self.paused = True
        self.speed = 1
        self.clock = replay.data.time
        self.selected = None
        self.picked = ""
        self.mechanics = True
        self.view("Arm")

    def view(self, name):
        self.preset = name
        self.cam = camera(self.replay.data, name)
        if name == "Side" and self.replay.result.stability:
            # Look across the lever arm with room for both bricks.
            self.cam.azimuth, self.cam.elevation, self.cam.distance = 100, -15, .068
        self.follow = name in ("Brick", "Side", "Top")
        self.picked = ""

    def zoom(self, amount):
        self.cam.distance = np.clip(self.cam.distance * .85 ** amount, .014, 4)

    def seek(self, frame):
        self.replay.seek(frame)
        self.paused = True
        self.clock = self.replay.data.time
        self.selected = None

    def toggle_play(self):
        if self.paused and self.replay.index == len(self.replay.times) - 1:
            self.seek(0)
        self.paused = not self.paused
        self.selected = None

    def advance(self, elapsed):
        if not self.paused:
            self.clock += elapsed * self.speed
            self.replay.at_time(self.clock)
            self.paused = self.clock >= self.replay.times[-1]

    def action(self, key):
        r = self.replay
        if key == "SPACE":
            self.toggle_play()
        elif key == "HOME":
            self.seek(0)
        elif key in ("LEFT", "RIGHT"):
            delta = -1 if key == "LEFT" else 1
            self.seek(max(0, min(len(r.times) - 1, r.index + delta)))
        elif key == "S":
            self.speed = SPEEDS[(SPEEDS.index(self.speed) + 1) % len(SPEEDS)]
        elif key in ("+", "-"):
            self.zoom(1 if key == "+" else -1)
        elif key == "TAB" and r.data.ncon:
            self.paused = True
            if r.stability:
                self.mechanics = False
            self.selected = 0 if self.selected is None else (self.selected + 1) % r.data.ncon
        elif key == "M" and r.stability:
            self.mechanics = not self.mechanics
        elif key in ("1", "2", "3", "4", "5"):
            self.view(PRESETS[int(key) - 1])
        elif key in r.stages:
            self.seek(key)
        else:
            for shortcut, _, attr in LAYERS:
                if shortcut == key:
                    setattr(self.layers, attr, not getattr(self.layers, attr))


class Inspector:
    """Compose the same projected contact overlays as the notebook."""

    def __init__(self, replay):
        self.player = Player(replay)
        self.scene = mj.MjvScene(replay.model, maxgeom=1000)
        self.buttons = {}
        self.drag = None
        self.dirty = True

    def render(self, context, width, height):
        p = self.player
        r = p.replay
        m, d = r.model, r.data
        self.scale = min(width / 1050, height / 730)
        # Keep text on the native pixel grid at ordinary desktop sizes.
        if 1 <= self.scale < 1.15:
            self.scale = 1
        self.width = round(width / self.scale)
        self.height = round(height / self.scale)
        self.split = self.width - 345
        self.top, self.bottom = 60, self.height - 142
        w = round(self.scale * self.split)
        h = round(self.scale * (self.bottom - self.top))
        rect = mj.MjrRect(0, 0, w, h)
        if p.follow:
            p.cam.lookat[:] = d.body("piece").xpos
            if p.preset == "Side" and r.result.stability:
                p.cam.lookat[0] -= .012
        self.opt = options(p.layers)
        mj.mjv_updateScene(m, d, self.opt, None, p.cam, mj.mjtCatBit.mjCAT_ALL, self.scene)
        style_scene(self.scene, m, p.layers)
        mj.mjr_render(rect, self.scene, context)
        rgb = np.empty((h, w, 3), dtype=np.uint8)
        mj.mjr_readPixels(rgb, None, rect, context)
        image = Image.fromarray(rgb[::-1]).resize((self.split, self.bottom - self.top))
        rows = contacts(m, d)
        self.hits = annotate(image, self.scene, rows, p.layers, p.selected)
        if p.mechanics:
            payload_marker(image, self.scene, d, r.stability)
        canvas = Image.new("RGB", (self.width, self.height), BLACK)
        canvas.paste(image, (0, self.top))
        self.draw = ImageDraw.Draw(canvas)
        self.buttons.clear()
        self.controls()
        self.panel(rows)
        return canvas.resize((width, height))

    def text(self, x, y, label, size=14, color=WHITE, anchor="lt", bold=False):
        self.draw.text((x, y), label, fill=color, font=font(size, bold), anchor=anchor)

    def button(self, x, y, w, label, action, active=False):
        bounds = (x, y, x + w, y + 32)
        self.buttons[action] = bounds
        self.draw.rounded_rectangle(bounds, radius=5, fill=WHITE if active else BUTTON,
                                    outline=WHITE if active else BORDER)
        self.text(x + w / 2, y + 16, label, 13, BLACK if active else WHITE, "mm", bold=active)

    def controls(self):
        p = self.player
        r = p.replay
        self.text(16, 20, "CSSE RoBrickLab", 16, bold=True)
        for i, name in enumerate(PRESETS):
            self.button(178 + 82*i, 14, 76, f"{i+1}  {name}", str(i+1), name == p.preset)
        self.button(self.split-101, 14, 40, "-", "-")
        self.button(self.split-55, 14, 40, "+", "+")
        x, y = 16, self.bottom + 14
        self.button(x, y, 108, "Play   Space" if p.paused else "Pause   Space", "SPACE", True)
        self.button(x+115, y, 66, "Reset", "HOME")
        self.button(x+188, y, 64, "<  Step", "LEFT")
        self.button(x+259, y, 64, "Step  >", "RIGHT")
        self.button(x+330, y, 75, f"{p.speed:g}x   S", "S")
        self.text(x+422, y+9, f"{r.data.time:.2f} / {r.times[-1]:.2f} s", 13)
        self.text(self.split-16, y+9, r.stage.upper(), 14, WHITE, "rt")
        self.bar = (x, y+51, self.split-16)
        progress = x + (self.split-32) * r.data.time / r.times[-1]
        self.draw.line((x,y+51,self.split-16,y+51), fill=BORDER, width=3)
        self.draw.line((x,y+51,progress,y+51), fill=WHITE, width=3)
        self.draw.ellipse((progress-6,y+45,progress+6,y+57), fill=WHITE)
        step = (self.split-26) / len(r.stages)
        for i, stage in enumerate(r.stages):
            self.button(x+i*step, y+67, step-6, stage.capitalize(), stage, stage == r.stage)
        self.text(x, y+110, "Drag to orbit    /    Right-drag to pan    /    Scroll to zoom    /    Click to inspect    /    Esc to close", 12, MUTED)

    def panel(self, rows):
        p = self.player
        r = p.replay
        m, d = r.model, r.data
        x = self.split + 17
        self.draw.rectangle((self.split, 0, self.width, self.height), fill=PANEL)
        self.draw.line((self.split, 0, self.split, self.height), fill=BORDER)
        for y in (201, 378, 576):
            self.draw.line((x, y, x+310, y), fill=BORDER)

        self.text(x, 21, "View layers", 18, bold=True)
        for i, (key, name, attr) in enumerate(LAYERS):
            self.button(x+159*(i%2), 54+39*(i//2), 152, f"{key}   {name}", key, getattr(p.layers, attr))
        if r.stability:
            self.button(x+159, 132, 152, "M   BrickSim", "M", p.mechanics)
        self.text(x, 175, "White buttons indicate active layers.", 13, MUTED)
        if r.stability and p.mechanics:
            self.mechanics_panel(x, r.stability)
        else:
            self.contact_panel(x, rows)

        self.text(x, 596, "Assembly", 18, bold=True)
        if m.nu == 8:
            forces = d.actuator_force[6:8]
            self.text(x, 630, "Jaw motors", 13, MUTED)
            self.text(x+310, 630, f"L {forces[0]:+.3f}   R {forces[1]:+.3f} N", 13, WHITE, "rt")
        else:
            self.text(x, 630, "Pad weld", 13, MUTED)
            self.text(x+310, 630, "ON" if d.eq_active[m.equality("grip").id] else "OFF", 13, WHITE, "rt")
        snap = bool(d.eq_active[m.equality("snap").id])
        self.text(x, 658, "Snap weld", 13, MUTED)
        self.text(x+310, 658, "ON" if snap else "OFF", 13, WHITE, "rt", bold=snap)
        if r.index == len(r.times) - 1:
            self.text(x, 689, r.result.outcome.capitalize(), 16, bold=True)

    def mechanics_panel(self, x, s):
        self.text(x, 218, "Static prediction", 18, bold=True)
        self.text(x+310, 222, "Load applied" if s.applied else "Prediction only", 13, MUTED, "rt")
        color = {"stable": "#52e3b2", "overloaded": "#ff9476", "unknown": MUTED}[s.verdict]
        self.text(x, 251, s.verdict.upper(), 16, color, bold=True)
        self.text(x+310, 253, "2×4 pair  /  column 3", 13, WHITE, "rt")
        self.text(x, 282, "2 engaged studs   /   6 clutch contacts", 14)
        self.text(x, 315, "Extra mass", 14, MUTED)
        self.text(x+310, 315, f"{s.mass_g:g} g at {s.arm_mm:g} mm", 14, WHITE, "rt")
        self.text(x, 344, "Edge torque", 14, MUTED)
        self.text(x+310, 344, f"{s.moment_nmm:.3f} N·mm", 14, WHITE, "rt")
        result = s.solution
        if result is None:
            self.text(x, 399, "Solver unresolved", 16, bold=True)
            self.text(x, 431, "No payload applied. Snap unchanged.", 14)
            return
        for offset, label, anchor in ((0, "AXIAL PULL", "lt"), (201, "STUD 1", "rt"), (310, "STUD 2", "rt")):
            self.text(x+offset, 397, label, 11, MUTED, anchor, bold=True)
        for i, (name, first, second) in enumerate(s.pulls):
            y = 422 + 23*i
            self.text(x, y, name, 13)
            self.text(x+201, y, f"{first:.4f} N", 13, WHITE, "rt")
            self.text(x+310, y, f"{second:.4f} N", 13, WHITE, "rt")
        self.text(x, 500, "Peak utilization", 13, MUTED)
        self.text(x+310, 500, f"{result.utilization:.3%}", 13, WHITE, "rt")
        self.text(x, 524, "Relaxation", 13, MUTED)
        self.text(x+310, 524, f"{result.relaxation:.8f}", 13, WHITE, "rt", bold=True)
        self.text(x, 548, "Solver", 13, MUTED)
        self.text(x+310, 548, "Converged and certified", 13, WHITE, "rt")

    def contact_panel(self, x, rows):
        p = self.player
        self.text(x, 219, "Contacts", 18, bold=True)
        self.text(x+310, 222, f"{len(rows)} points", 14, MUTED, "rt")
        self.text(x, 251, "SHAPES  /  FACE", 11, MUTED, bold=True)
        self.text(x+310, 251, "NORMAL LOAD", 11, MUTED, "rt", bold=True)
        for i, ((a, b, face), (_, load)) in enumerate(summary(rows).items()):
            y = 273 + 24*i
            if i == 4:
                self.text(x, y-3, "More contacts via Tab", 12, MUTED)
                break
            marker(self.draw, x+6, y+6, face, PANEL)
            self.text(x+21, y, f"{a} / {b}   {face}", 13)
            self.text(x+310, y, f"{load:.4f} N", 13, WHITE, "rt")
        self.button(x, 395, 310, "Inspect next point    Tab", "TAB")
        if p.selected is not None and p.selected < len(rows):
            c = rows[p.selected]
            self.text(x, 444, f"#{c.index}   {c.bodies[0]}  >  {c.bodies[1]}   {c.face}", 14, bold=True)
            self.text(x+310, 444, f"{c.magnitude_n:.4f} N", 14, WHITE, "rt", bold=True)
            self.text(x, 472, f"Normal {c.normal_n:.4f} N    Shear {c.tangent_n:.4f} N", 13)
            self.text(x, 496, "XYZ (N)   " + "   ".join(f"{v:+.4f}" for v in c.force_xyz), 13)
            self.text(x, 520, f"Signed distance   {c.distance_mm:+.4f} mm", 13)
        else:
            self.text(x, 445, "Click a point for its force and distance.", 14)
            self.text(x, 474, "Arrows show force on the second body.", 13, MUTED)
            self.text(x, 499, "Points remain visible through surfaces.", 13, MUTED)
        self.text(x, 549, p.picked or "Click a shape to identify its body.", 13, MUTED)

    def scrub(self, x):
        a, _, b = self.bar
        p = self.player
        p.replay.at_time(np.clip((x-a)/(b-a), 0, 1) * p.replay.times[-1])
        p.seek(p.replay.index)

    def press(self, x, y, right=False):
        for key, (x1, y1, x2, y2) in self.buttons.items():
            if x1 <= x <= x2 and y1 <= y <= y2:
                self.player.action(key)
                return
        if abs(y-self.bar[1]) <= 10 and x < self.split:
            self.scrub(x)
            self.drag = ("seek", x, y)
        elif 0 <= x < self.split and self.top <= y < self.bottom:
            self.drag = ("pan" if right else "click", x, y)

    def motion(self, x, y):
        if not self.drag:
            return
        mode, ox, oy = self.drag
        if mode == "seek":
            self.scrub(x)
            return
        if mode == "click" and abs(x-ox) + abs(y-oy) < 3:
            return
        p = self.player
        pan = mode == "pan"
        if pan:
            p.follow = False
        action = mj.mjtMouse.mjMOUSE_MOVE_V if pan else mj.mjtMouse.mjMOUSE_ROTATE_V
        h = self.bottom - self.top
        mj.mjv_moveCamera(p.replay.model, action, (x-ox)/h, (y-oy)/h, self.scene, p.cam)
        self.drag = ("pan" if pan else "orbit", x, y)

    def release(self):
        drag, self.drag = self.drag, None
        if not drag or drag[0] != "click":
            return
        _, x, y = drag
        y -= self.top
        p = self.player
        p.paused = True
        p.selected = None
        p.picked = ""
        if self.hits and (p.layers.points or p.layers.numbers):
            distances = {i: np.linalg.norm(point - (x,y)) for i, point in self.hits.items()}
            if min(distances.values()) <= 12:
                p.selected = min(distances, key=distances.get)
                if p.replay.stability:
                    p.mechanics = False
                return
        model, data = p.replay.model, p.replay.data
        h = self.bottom - self.top
        geom, flex, skin = [np.empty(1, dtype=np.int32) for _ in range(3)]
        body = mj.mjv_select(model, data, self.opt, self.split/h, x/self.split, 1-y/h,
                             self.scene, np.empty(3), geom, flex, skin)
        if body >= 0 and geom[0] >= 0:
            shape = model.geom(geom[0]).name or f"geom {geom[0]}"
            p.picked = f"Body   {model.body(body).name}    /    {shape}"


def watch(trial, strategy):
    """Run once and inspect the recording until the window closes."""
    from .replay import Replay

    if not glfw.init():
        raise RuntimeError("The desktop viewer requires a working OpenGL display.")
    try:
        replay = Replay(trial, strategy)
        ui = Inspector(replay)
        window = glfw.create_window(1240, 780, "CSSE RoBrickLab  |  Assembly inspector", None, None)
        if not window:
            raise RuntimeError("GLFW could not create the viewer window")
        glfw.set_window_size_limits(window, 900, 620, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        context = mj.MjrContext(replay.model, mj.mjtFontScale.mjFONTSCALE_100)
        try:
            run_window(ui, window, context)
        finally:
            context.free()
            glfw.destroy_window(window)
        return replay.result
    finally:
        glfw.terminate()


def run_window(ui, window, context):
    from OpenGL import GL

    def cursor():
        w, h = glfw.get_window_size(window)
        x, y = glfw.get_cursor_pos(window)
        return x * ui.width / max(w, 1), y * ui.height / max(h, 1)

    def mouse(window, button, action, mods):
        if action == glfw.PRESS:
            ui.press(*cursor(), right=button == glfw.MOUSE_BUTTON_RIGHT)
        elif action == glfw.RELEASE:
            ui.release()
        ui.dirty = True

    def motion(window, x, y):
        if ui.drag:
            ui.motion(*cursor())
            ui.dirty = True

    def scroll(window, dx, dy):
        ui.player.zoom(dy)
        ui.dirty = True

    def keyboard(window, key, scancode, action, mods):
        if action == glfw.RELEASE:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        keys = {glfw.KEY_SPACE: "SPACE", glfw.KEY_HOME: "HOME", glfw.KEY_LEFT: "LEFT",
                glfw.KEY_RIGHT: "RIGHT", glfw.KEY_TAB: "TAB", glfw.KEY_EQUAL: "+",
                glfw.KEY_KP_ADD: "+", glfw.KEY_KP_SUBTRACT: "-"}
        name = keys.get(key, chr(key) if 32 <= key <= 126 else "")
        if action == glfw.PRESS or name in ("LEFT", "RIGHT", "+", "-"):
            ui.player.action(name)
            ui.dirty = True

    glfw.set_key_callback(window, keyboard)
    glfw.set_mouse_button_callback(window, mouse)
    glfw.set_cursor_pos_callback(window, motion)
    glfw.set_scroll_callback(window, scroll)
    glfw.set_framebuffer_size_callback(window, lambda *_: setattr(ui, "dirty", True))
    glfw.set_window_refresh_callback(window, lambda *_: setattr(ui, "dirty", True))

    previous = time.monotonic()
    while not glfw.window_should_close(window):
        now = time.monotonic()
        if not ui.player.paused:
            ui.player.advance(now - previous)
            ui.dirty = True
        previous = now
        w, h = glfw.get_framebuffer_size(window)
        if ui.dirty and w and h:
            image = ui.render(context, w, h)
            pixels = np.ascontiguousarray(np.asarray(image)[::-1])
            # Composite the 2D dashboard over all depths of the 3D scene.
            GL.glDisable(GL.GL_DEPTH_TEST)
            mj.mjr_drawPixels(pixels.ravel(), None, mj.MjrRect(0, 0, w, h), context)
            ui.dirty = False
            glfw.swap_buffers(window)
        if ui.player.paused or not w or not h:
            glfw.wait_events_timeout(.1)
            previous = time.monotonic()
        else:
            glfw.poll_events()
