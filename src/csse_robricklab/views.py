"""Optional rendering. Headless measurements need no OpenGL context."""

from pathlib import Path

import mujoco as mj
from PIL import Image, ImageDraw

from .gripper import opening, pad_forces
from .inspection import payload_marker
from .replay import Replay
from .theme import BLACK, MUTED, WHITE, font


def frame(renderer, data, camera):
    renderer.update_scene(data, camera=camera)
    return Image.fromarray(renderer.render())


def snapshot(experiment, camera="bench"):
    with mj.Renderer(experiment.model, height=315, width=560) as renderer:
        return frame(renderer, experiment.data, camera)


def record(experiment, strategy, path):
    """Render the same arm and workbench views for either tool."""
    replay = Replay(experiment, strategy)
    model, data = replay.model, replay.data
    jaws = model.nu == 8
    tool = "Parallel jaws" if jaws else "Suction pad"
    phases = {"start": "Approach", "pickup": "Lift", "grasp": "Lift",
              "lift": "Transfer", "transfer": "Lower", "press": "Release",
              "release": "Retract", "load": "Load", "finish": "Inspect"}
    frames = []
    title = font(15, bold=True)
    small = font(12, bold=True)

    with mj.Renderer(model, height=252, width=448) as renderer:
        def capture(final=False):
            stage = replay.result.outcome.capitalize() if final else phases[replay.stage]
            camera = "bench"
            if replay.stability:
                camera = "overhang"
            elif final and replay.result.placement is not None:
                camera = "stack"
            elif not final and data.site("tool").xpos[2] < .035:
                if replay.stage in ("start", "pickup", "grasp"):
                    camera = "pickup"
                elif replay.stage in ("transfer", "press", "release"):
                    camera = "stack"

            panel = Image.new("RGB", (832, 328), BLACK)
            draw = ImageDraw.Draw(panel)
            draw.text((16, 11), f"UR5e   /   {tool}   /   {stage}", fill=WHITE, font=title)
            if replay.stability:
                s = replay.stability
                mode = "Applied" if s.applied else "Test"
                label = f"{mode} {s.mass_g:g} g at {s.arm_mm:g} mm  /  {s.verdict}"
            else:
                label = {"bench": "Workbench", "pickup": "Pickup", "stack": "Placement"}[camera]
            draw.text((400, 11), label, fill=WHITE, font=small if replay.stability else title)
            draw.text((812, 11), f"{data.time:.1f} s", anchor="ra", fill=WHITE, font=title)
            panel.paste(frame(renderer, data, "arm").crop((32, 0, 416, 252)), (0, 40))
            detail = frame(renderer, data, camera)
            if replay.stability:
                payload_marker(detail, renderer.scene, data, replay.stability)
            panel.paste(detail, (384, 40))

            if jaws:
                grip = ("PAD CONTACT", min(pad_forces(model, data)) > 0)
                draw.text((812, 302), f"Gap   {opening(data):.1f} mm", anchor="ra",
                          font=small, fill=WHITE)
            else:
                grip = ("GRIP", data.eq_active[model.equality("grip").id])
            snap = ("SNAP", data.eq_active[model.equality("snap").id])
            for i, (name, on) in enumerate((grip, snap)):
                color = WHITE if on else MUTED
                x = 20 + i * 180
                draw.ellipse((x, 306, x + 7, 313), fill=WHITE if on else BLACK, outline=color)
                draw.text((x+14, 302), name + ("  ON" if on else "  OFF"),
                          font=small, fill=color)
            frames.append(panel)

        end = replay.times[replay.stages.get("load", -1)]
        for tick in range(0, round(end * 1000), 120):
            replay.at_time(tick / 1000)
            capture()
        if "load" in replay.stages:
            # The initial tip can finish within one ordinary 120 ms frame.
            for frame_id in range(replay.stages["load"], replay.stages["finish"], 5):
                replay.seek(frame_id)
                capture()
        replay.seek("finish")
        capture(final=True)

    Path(path).parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(path, save_all=True, append_images=frames[1:], loop=0,
                   duration=[120] * (len(frames) - 1) + [2000])
    return replay.result
