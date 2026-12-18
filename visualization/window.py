"""GLFW window for scrubbing a complete bridge build."""

import time

import glfw
import mujoco as mj
import numpy as np

from csse_robricklab.inspection import camera
from csse_robricklab.scene import BASE

SPEEDS = (1, 2, 4, .25, .5)
PHASE = {"start": "Approach", "pickup": "Lift", "lift": "Transfer",
         "transfer": "Lower", "release": "Retract", "return": "Return home",
         "finish": "Complete"}
BAR = 26


def preset(index, data):
    if index == 1:
        return camera(data, "Arm", .78)
    if index == 2:
        cam = camera(data, "Bench", .62)
        cam.elevation = -52
        cam.lookat[2] = .032
        return cam
    cam = mj.MjvCamera()
    cam.lookat[:] = BASE + [0, 0, .02]
    cam.distance, cam.azimuth, cam.elevation = .17, 68, -24
    return cam


class Window:
    def __init__(self, build):
        self.build = build
        self.cam = preset(2, build.clip.data)
        self.scene = mj.MjvScene(build.clip.model, maxgeom=1000)
        self.options = mj.MjvOption()
        self.paused = True
        self.speed = 1
        self.drag = None

    def key(self, window, key, scancode, action, mods):
        if action == glfw.RELEASE:
            return
        b = self.build
        if key in (glfw.KEY_LEFT, glfw.KEY_RIGHT):
            self.paused = True
            b.seek(b.time + (.1 if key == glfw.KEY_RIGHT else -.1))
        elif action == glfw.REPEAT:
            return
        elif key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_SPACE:
            if b.time == b.duration:
                b.seek(0)
            self.paused = not self.paused
        elif key in (glfw.KEY_HOME, glfw.KEY_END):
            self.paused = True
            b.seek(0 if key == glfw.KEY_HOME else b.duration)
        elif key in (glfw.KEY_DOWN, glfw.KEY_UP):
            self.paused = True
            b.jump(1 if key == glfw.KEY_UP else -1)
        elif key == glfw.KEY_S:
            self.speed = SPEEDS[(SPEEDS.index(self.speed) + 1) % len(SPEEDS)]
        elif glfw.KEY_1 <= key <= glfw.KEY_3:
            self.cam = preset(key - glfw.KEY_0, b.clip.data)

    def mouse(self, window, button, action, mods):
        if action == glfw.RELEASE:
            self.drag = None
            return
        x, y = glfw.get_cursor_pos(window)
        h = glfw.get_window_size(window)[1]
        pixels = glfw.get_framebuffer_size(window)[1]
        if (h-y) * pixels <= BAR * h:
            mode = "seek"
            self.paused = True
        else:
            mode = "pan" if button == glfw.MOUSE_BUTTON_RIGHT else "orbit"
        self.drag = mode, x, y
        self.motion(window, x, y)

    def motion(self, window, x, y):
        if self.drag is None:
            return
        mode, ox, oy = self.drag
        w, h = glfw.get_window_size(window)
        if not w or not h:
            return
        if mode == "seek":
            self.build.seek(x / w * self.build.duration)
        else:
            action = mj.mjtMouse.mjMOUSE_MOVE_V if mode == "pan" else mj.mjtMouse.mjMOUSE_ROTATE_V
            mj.mjv_moveCamera(self.build.clip.model, action, (x-ox)/h, (y-oy)/h,
                              self.scene, self.cam)
        self.drag = mode, x, y

    def scroll(self, window, dx, dy):
        self.cam.distance = np.clip(self.cam.distance * .85 ** dy, .04, 4)

    def draw(self, context, w, h):
        b = self.build
        r = b.clip
        view = mj.MjrRect(0, BAR, w, h-BAR)
        mj.mjv_updateScene(r.model, r.data, self.options, None, self.cam,
                           mj.mjtCatBit.mjCAT_ALL, self.scene)
        mj.mjr_render(view, self.scene, context)
        status = "Paused" if self.paused else "Playing"
        heading = f"Move {b.index+1}/{len(b.clips)}    {b.label}"
        line = f"{PHASE[r.stage]}    {status}   {self.speed:g}x    {b.time:.1f} / {b.duration:.1f} s"
        mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT,
                       view, heading + "\n" + line, "", context)
        help_text = ("Space Play/Pause    S Speed    Up/Down Move    Left/Right Step    Home/End    Esc Close\n"
                     "1 Arm    2 Bench    3 Bridge    Drag Orbit    Right drag Pan    Scroll Zoom")
        mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_BOTTOMLEFT,
                       view, help_text, "", context)
        mj.mjr_rectangle(mj.MjrRect(0, 0, w, BAR), .1, .14, .19, 1)
        progress = round(w * b.time / b.duration)
        mj.mjr_rectangle(mj.MjrRect(0, 0, progress, BAR), .03, .65, .56, 1)
        for start in b.starts[1:]:
            mj.mjr_rectangle(mj.MjrRect(round(w * start / b.duration), 0, 2, BAR), 1, 1, 1, 1)


def watch(build):
    if not glfw.init():
        raise SystemExit("A desktop display is required. For headless tests use ./lab bridge --check")
    try:
        window = glfw.create_window(1200, 800, "CSSE RoBrickLab | Bridge assembly", None, None)
        if not window:
            raise SystemExit("Cannot create the OpenGL window. Try ./lab bridge --check")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        ui = Window(build)
        glfw.set_key_callback(window, ui.key)
        glfw.set_mouse_button_callback(window, ui.mouse)
        glfw.set_cursor_pos_callback(window, ui.motion)
        glfw.set_scroll_callback(window, ui.scroll)
        # All scenes share meshes, textures and lighting. Only the brick geoms change.
        context = mj.MjrContext(build.clip.model, mj.mjtFontScale.mjFONTSCALE_150)
        try:
            last = time.monotonic()
            while not glfw.window_should_close(window):
                now = time.monotonic()
                if not ui.paused:
                    build.seek(build.time + (now-last) * ui.speed)
                    ui.paused = build.time == build.duration
                last = now
                w, h = glfw.get_framebuffer_size(window)
                if w and h > BAR:
                    ui.draw(context, w, h)
                    glfw.swap_buffers(window)
                if ui.paused or not w or h <= BAR:
                    glfw.wait_events_timeout(.2)
                    last = time.monotonic()
                else:
                    glfw.poll_events()
        finally:
            context.free()
    finally:
        glfw.terminate()
