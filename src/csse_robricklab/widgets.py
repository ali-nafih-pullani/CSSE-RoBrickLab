"""Small Jupyter controls for exploring recorded checkpoints."""

from html import escape
from io import BytesIO

import ipywidgets as w

from .contacts import contacts, summary
from .inspection import Layers, PRESETS, inspect_frame
from .theme import BLACK, BORDER, BUTTON, MUTED, PANEL, WHITE


# Scope the theme to this widget, independent of the surrounding notebook.
_STYLE = f"""
<style>
.csse_robricklab-inspector {{
    background: {BLACK}; color: {WHITE}; color-scheme: dark;
    border: 1px solid {BORDER}; border-radius: 8px; padding: 14px; gap: 8px;
}}
.csse_robricklab-inspector :is(label, .widget-readout, .widget-label) {{ color: {WHITE}; }}
.csse_robricklab-inspector :is(button, select) {{
    background: {BUTTON}; color: {WHITE}; border: 1px solid {BORDER};
    border-radius: 4px; box-shadow: none;
}}
.csse_robricklab-inspector button:hover {{ border-color: {WHITE}; }}
.csse_robricklab-inspector button:is(.mod-active, [aria-pressed=true]) {{
    background: {WHITE}; color: {BLACK}; font-weight: 600;
}}
.csse_robricklab-inspector :focus-visible {{ outline: 2px solid {MUTED}; }}
.csse_robricklab-inspector input {{ accent-color: {WHITE}; }}
.csse_robricklab-inspector .noUi-target {{ background: {BORDER}; border: 0; box-shadow: none; }}
.csse_robricklab-inspector :is(.noUi-connect, .noUi-handle) {{ background: {WHITE}; }}
.csse_robricklab-inspector pre {{
    margin: 0; padding: 12px; background: {PANEL}; color: {WHITE};
    border-top: 1px solid {BORDER}; font-size: 13px; line-height: 1.6;
}}
</style>
"""


def explorer(replay):
    """Step through the named stages without moving the caller's replay cursor."""
    stages = list(replay.stages)
    play = w.Play(max=len(stages)-1, interval=1500, repeat=False)
    stage = w.SelectionSlider(options=stages, description="Stage", continuous_update=False,
                              layout=w.Layout(width="65%"))
    w.link((play, "value"), (stage, "index"))
    view = w.ToggleButtons(options=PRESETS, value="Brick")
    zoom = w.FloatSlider(value=1, min=.5, max=2.5, step=.1, description="Zoom",
                         continuous_update=False, readout_format=".1f")
    point = w.Dropdown(options=["All"], description="Point ID")
    image = w.Image(format="png", layout=w.Layout(max_width="100%"))
    table = w.HTML()
    controls = {}
    for key, name in [("points", "Points"), ("forces", "Forces"), ("numbers", "IDs"),
                      ("transparent", "X-ray"), ("collisions", "Collision shapes")]:
        controls[key] = w.Checkbox(value=getattr(Layers(), key), description=name,
                                   indent=False, layout=w.Layout(width="auto"))
    updating = False

    def redraw(change=None):
        nonlocal updating
        if updating:
            return
        updating = True
        index = replay.index
        try:
            replay.seek(stage.value)
            rows = contacts(replay.model, replay.data)
            if change is None or change["owner"] is stage:
                point.options = ["All"] + [str(c.index) for c in rows]
                point.value = "All"
            selected = None if point.value == "All" else int(point.value)
            layers = Layers(**{key: box.value for key, box in controls.items()})
            picture = inspect_frame(replay, view.value, zoom.value, layers, selected)
            buffer = BytesIO()
            picture.save(buffer, format="PNG")
            image.value = buffer.getvalue()

            lines = [f"{replay.data.time:.2f} s   |   {len(rows)} contact points"]
            if replay.stability:
                lines.append(replay.stability.summary())
            for (a, b, face), (count, load) in summary(rows).items():
                lines.append(f"{a} / {b}  {face}   |   {count} points   |   {load:.4f} N normal")
            if selected is not None:
                c = rows[selected]
                xyz = "  ".join(f"{v:+.4f}" for v in c.force_xyz)
                lines.extend([f"#{selected}   {c.bodies[0]} → {c.bodies[1]}   |   {c.magnitude_n:.4f} N   |   {c.distance_mm:+.4f} mm",
                              f"Normal {c.normal_n:.4f} N   |   shear {c.tangent_n:.4f} N",
                              f"World XYZ on {c.bodies[1]} (N)   {xyz}"])
            table.value = _STYLE + "<pre>" + escape("\n".join(lines)) + "</pre>"
        finally:
            replay.seek(index)
            updating = False

    for control in (stage, view, zoom, point, *controls.values()):
        control.observe(redraw, names="value")
    redraw()
    wrap = w.Layout(flex_flow="row wrap", grid_gap="10px")
    panel = w.VBox([w.HBox([play, stage], layout=wrap), view,
                    w.HBox([zoom, point], layout=wrap),
                    w.HBox(list(controls.values()), layout=wrap), image, table],
                   layout=w.Layout(width="100%", max_width="750px"))
    return panel.add_class("csse_robricklab-inspector")
