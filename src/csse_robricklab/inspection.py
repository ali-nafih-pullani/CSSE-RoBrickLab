"""Camera presets and contact overlays shared by notebook and desktop views."""

from dataclasses import dataclass
from functools import lru_cache

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from .contacts import contacts
from .theme import BLACK, WHITE, font


@dataclass
class Layers:
    points: bool = True
    forces: bool = True
    numbers: bool = False
    transparent: bool = False
    collisions: bool = False


PRESETS = ("Arm", "Bench", "Brick", "Side", "Top")


# Fixed across views and trials, even when only weak contacts are present.
FORCE_N = (0., .1, .2, .3)
FORCE_RGB = ((62, 184, 255), (56, 240, 178), (255, 222, 73), (255, 87, 67))


def force_color(magnitude_n):
    return tuple(round(np.interp(magnitude_n, FORCE_N, channel)) for channel in zip(*FORCE_RGB))


@lru_cache(maxsize=1)
def force_legend():
    legend = Image.new("RGB", (214, 63), BLACK)
    draw = ImageDraw.Draw(legend)
    draw.text((12, 8), "Force per contact (N)", font=font(12, bold=True), fill=WHITE)
    for x in range(181):
        draw.line((17+x, 28, 17+x, 35), fill=force_color(FORCE_N[-1] * x / 180))
    for i, value in enumerate(FORCE_N):
        label = f"{value:g}" + ("+" if value == FORCE_N[-1] else "")
        draw.text((17+60*i, 47), label, font=font(11), anchor="mm", fill=WHITE)
    return legend


def marker(draw, x, y, face, outline=BLACK, fill=WHITE):
    """Match contact points to their legend without relying on colour."""
    bounds = (x-5, y-5, x+5, y+5)
    if face == "-Z":
        draw.polygon([(x,y-7), (x+7,y), (x,y+7), (x-7,y)], fill=fill, outline=outline, width=2)
    elif face == "+Y":
        draw.rectangle(bounds, fill=fill, outline=outline, width=2)
    else:
        draw.ellipse(bounds, fill=fill, outline=outline, width=2)


def camera(data, view="Brick", zoom=1.):
    """Free cameras use the current piece centre for close inspection."""
    if zoom <= 0:
        raise ValueError("Zoom must be positive")
    piece = data.body("piece").xpos
    target, distance, azimuth, elevation = {
        "Arm": ([0, .24, .302], 1.28, -50, -19),
        "Bench": ([0, .48, .048], .224, -90, -28),
        "Brick": (piece, .056, -45, -28),
        "Side": (piece, .054, 0, -6),
        "Top": (piece, .055, 90, -89.9),
    }[view]
    cam = mj.MjvCamera()
    cam.lookat[:] = target
    cam.distance = distance / zoom
    cam.azimuth = azimuth
    cam.elevation = elevation
    return cam


def options(layers):
    opt = mj.MjvOption()
    opt.geomgroup[3] = layers.collisions  # Menagerie collision shapes
    opt.geomgroup[2] = not layers.collisions
    return opt


def style_scene(scene, model, layers):
    """Change only generated visual geoms. The physics model is untouched."""
    for geom in scene.geoms[:scene.ngeom]:
        if geom.objtype != mj.mjtObj.mjOBJ_GEOM:
            continue
        i = geom.objid
        if layers.collisions and not (model.geom_contype[i] or model.geom_conaffinity[i]):
            geom.rgba[3] = 0
        elif layers.transparent and model.geom_bodyid[i] != 0:
            geom.rgba[3] *= .32


def project(scene, size, point):
    """Project a world coordinate to a pixel in a perspective view."""
    cam = mj.mjv_averageCamera(*scene.camera)
    offset = point - cam.pos
    depth = offset @ cam.forward
    if depth <= cam.frustum_near:
        return None
    scale = size[1] / (depth * mj.mjv_frustumHeight(scene))
    right = np.cross(cam.forward, cam.up)
    return np.array([size[0] / 2 + scale * (offset @ right),
                     size[1] / 2 - scale * (offset @ cam.up)])


def payload_marker(image, scene, data, stability):
    """Mark the invisible point mass and the direction of gravity through it."""
    if not (stability and stability.applied and stability.mass_g):
        return
    mass = data.body("payload").xipos
    end = project(scene, image.size, mass)
    start = project(scene, image.size, mass + [0, 0, .014])
    if end is None or start is None or not (0 <= end[0] < image.width and 0 <= end[1] < image.height):
        return
    draw = ImageDraw.Draw(image)
    delta = end - start
    length = np.linalg.norm(delta)
    if length > 18:
        unit = delta / length
        side = 6 * np.array([-unit[1], unit[0]])
        base = end - 14 * unit
        line = [tuple(start), tuple(base)]
        draw.line(line, fill=BLACK, width=5)
        draw.line(line, fill=WHITE, width=3)
        draw.polygon([tuple(end), tuple(base + side), tuple(base - side)], fill=WHITE, outline=BLACK)
    else:
        x, y = end
        draw.ellipse((x-5, y-5, x+5, y+5), fill=WHITE, outline=BLACK)
    draw.text((start[0], start[1]-7), f"{stability.mass_g:g} g", font=font(13, bold=True),
              anchor="mb", fill=WHITE, stroke_width=2, stroke_fill=BLACK)


def annotate(image, scene, rows, layers, selected=None):
    """Draw through surfaces so both sides of the grasp remain visible."""
    draw = ImageDraw.Draw(image)
    hits = {}
    for c in rows:
        p = project(scene, image.size, c.point)
        if p is None or not (0 <= p[0] < image.width and 0 <= p[1] < image.height):
            continue
        hits[c.index] = p
        color = force_color(c.magnitude_n) if layers.forces else WHITE
        if layers.forces:
            # One newton spans 22 mm in world coordinates before projection.
            end = project(scene, image.size, c.point + .022 * c.force_xyz)
            if end is not None and np.linalg.norm(end - p) > 3:
                direction = (end - p) / np.linalg.norm(end - p)
                side = np.array([-direction[1], direction[0]])
                base = end - 9 * direction
                draw.line([tuple(p), tuple(end)], fill=BLACK, width=5)
                draw.line([tuple(p), tuple(end)], fill=color, width=3)
                draw.polygon([tuple(end), tuple(base + 5 * side), tuple(base - 5 * side)],
                             fill=color, outline=BLACK)
        x, y = p
        if layers.points:
            marker(draw, x, y, c.face, fill=color)
        if layers.numbers:
            draw.text((x+7, y-17), str(c.index), font=font(12, bold=True), fill="white",
                      stroke_width=2, stroke_fill=BLACK)
    if selected in hits:
        x, y = hits[selected]
        draw.ellipse((x-11, y-11, x+11, y+11), outline=BLACK, width=4)
        draw.ellipse((x-10, y-10, x+10, y+10), outline=WHITE, width=2)
    if layers.forces:
        image.paste(force_legend(), (12, 12))
    return hits


def inspect_frame(replay, view="Brick", zoom=1., layers=None, selected=None):
    """Render the paused sample from a preset camera, with optional contact IDs."""
    layers = layers or Layers()
    with mj.Renderer(replay.model, height=405, width=720) as renderer:
        renderer.update_scene(replay.data, camera(replay.data, view, zoom), options(layers))
        style_scene(renderer.scene, replay.model, layers)
        image = Image.fromarray(renderer.render())
        rows = contacts(replay.model, replay.data)
        annotate(image, renderer.scene, rows, layers, selected)
        payload_marker(image, renderer.scene, replay.data, replay.stability)
        return image
