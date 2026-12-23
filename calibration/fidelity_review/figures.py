"""Draw the report's static scientific figures from the saved measurements (Matplotlib)."""

import csv
import json
from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
import numpy as np

HERE = Path(__file__).resolve().parent
FIG = HERE / "figures"
FIG.mkdir(exist_ok=True)
ink, muted, blue, teal, amber, coral, white = (
    "#152c42", "#48647a", "#2961a6", "#087867", "#f7ba55", "#be432d", "#ffffff")
mpl.rcParams.update({"font.family": ["Lato", "DejaVu Sans"], "font.size": 13,
                     "text.color": ink, "axes.labelcolor": ink, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.spines.left": False, "axes.edgecolor": muted,
                     "xtick.color": muted, "ytick.color": muted, "ytick.major.size": 0})


def data(name):
    with (HERE / "results" / (name + ".csv")).open() as stream:
        return list(csv.DictReader(stream))


def page(title, subtitle, h=5.1):
    f = plt.figure(figsize=(11, h), facecolor=white)
    f.text(.045, 1-.27/h, title, size=21, weight="heavy", va="top")
    f.text(.045, 1-.69/h, subtitle, size=13, color=muted, va="top")
    return f


def finish(f, name):
    f.savefig(FIG/(name+".png"), dpi=160)
    plt.close(f)


def blank(f, x, y, w, h):
    a = f.add_axes((x, y, w, h))
    a.set_axis_off()
    return a


def box(a, x, y, w, h, color, studs=0):
    a.add_patch(Rectangle((x, y), w, h, facecolor=color, edgecolor=ink, linewidth=1.1))
    for k in range(studs):
        pitch = w/studs
        a.add_patch(Rectangle((x+(k+.24)*pitch, y+h), .52*pitch, .15*h,
                              facecolor=color, edgecolor=ink, linewidth=.9))


def beams():
    f = page("How connector placement changes the failure point",
             "Count the long beams at the first failure. The red 1 × 2 bricks join the seams.", 4.65)
    a = blank(f, .045, .12, .91, .635)
    a.set(xlim=(0, 100), ylim=(0, 30))
    failed = {(r["joiners"], int(r["side_patch"])): int(r["beams"]) for r in data("beams")
              if r["masses"] == "BrickSim" and r["status"] == "overload"}
    for x, label in [(54, "Current model"), (74, "Add side contact"), (93, "Real test")]:
        a.text(x, 28.5, label, ha="center", color=muted, weight="bold", fontsize=12)
    for y, place, real in [(19, "below", 5), (5, "above", 11)]:
        a.text(0, y+5, "Connectors " + place, weight="bold", fontsize=14)
        box(a, .4, y-2.2, 4.8, 2.2, blue)
        for k in range(3):
            box(a, .4+12.8*k, y, 12.8, 2.2, amber, 8)
        for k in (1, 2):
            box(a, .4+12.8*k-1.6, y+2.2 if place == "above" else y-2.2, 3.2, 2.2, coral)
        for x, v, color in [(54, failed[place, 0], blue), (74, failed[place, 1], teal), (93, real, ink)]:
            a.text(x, y+1.6, str(v), size=28, weight="heavy", va="center", ha="center", color=color)
    a.plot([0, 100], [13.2, 13.2], color="#ccdae1", lw=1)
    f.text(.045, .06, "Fixed at left on three studs. Only the first three beams are drawn. Real counts from Luo et al., Fig. 7.",
           fontsize=12, color=muted)
    finish(f, "beams")


def press():
    f = page("The same press can earn opposite decisions",
             "One 2 × 4 brick, centered. The dots show the load after the jaws stop moving.", 5.3)
    a = f.add_axes((.11, .16, .845, .59))
    rows = [r for r in data("jaws") if r["case"] == "default" or r["case"].startswith("press_")]
    points = sorted((float(r["press_mm"]), float(r["settled_N"])) for r in rows if float(r["press_mm"]) <= .55)
    a.axhspan(.2, .7, color="#ddf3e8")
    a.axhline(1., color=coral, ls="--", lw=2)
    a.grid(axis="y", alpha=.13)
    a.plot(*zip(*points), marker="o", markersize=8, color=blue, lw=2.3)
    a.set(xlim=(-.008, .574), ylim=(0, 1.49), xlabel="Extra downward travel requested (mm)",
          ylabel="Support load (N)", xticks=[0, .1, .2, .3, .4, .45, .55], yticks=[0, .2, .5, .7, 1., 1.3])
    a.text(.012, 1.055, "BrickSim minimum  1 N", color=coral, weight="bold")
    a.text(.345, .36, "Jaw window\n0.20 to 0.70 N", color=teal, weight="bold")
    for x, y, name, xy in [(.2, .46671, "Accepted   0.467 N", (.014, .745)),
                            (.45, 1.05324, "Rejected   1.053 N", (.225, 1.31))]:
        a.annotate(name, (x, y), xy, weight="bold", color=ink,
                   arrowprops=dict(arrowstyle="->", color=ink, shrinkB=6))
    f.text(.96, .035, "Force alone does not establish a connection.", ha="right", size=11, color=muted)
    finish(f, "press")


def sag():
    f = page("How far does the end of the staircase sink?",
             "The first brick is fixed. Each extra 2 × 4 moves two studs outward. Both lines are calculations.", 5.25)
    a = f.add_axes((.10, .145, .84, .615))
    rows = data("sag")
    x = [int(r["bricks"]) for r in rows]
    y = [float(r["solver_sag_mm"]) for r in rows]
    v = [float(r["weld_200ms_mm"]) for r in rows]
    a.grid(axis="y", alpha=.18)
    a.plot(x, y, "o-", color=blue, lw=2.5, markersize=5)
    a.plot(x, v, "--", color=coral, lw=2.5)
    a.set(xlim=(1.8, 21.5), ylim=(-1, 17), xticks=[2, 5, 10, 15, 18, 21], yticks=[0, 5, 10, 15],
          xlabel="Bricks including the fixed one", ylabel="End center drop (mm)")
    a.annotate(f"Strength model     {y[-1]:.2f} mm", (21, y[-1]), (8, 14), weight="bold", color=blue,
               arrowprops=dict(arrowstyle="->", color=blue))
    a.annotate("MuJoCo links     under 0.001 mm", (15, v[-1]), (2.5, 4.1), weight="bold", color=coral,
               arrowprops=dict(arrowstyle="->", color=coral))
    finish(f, "sag")


def rig():
    f = page("Where the test weight acts",
             "Side view of the two-stud overhang. Measure horizontally to the line of pull.", 5.05)
    a = blank(f, .02, .04, .96, .75)
    a.set(xlim=(-37, 39), ylim=(-17, 15), aspect="equal")
    box(a, -31.8, -9.6, 31.8, 9.6, blue, 4)
    box(a, -7.8, 0, 31.8, 9.6, amber, 4)
    a.text(-15.9, -4.8, "Fixed 2 × 4", color=white, fontsize=15, weight="bold", ha="center", va="center")
    a.text(8.1, 4.8, "Moving 2 × 4", fontsize=15, weight="bold", ha="center", va="center")
    a.plot([-34, 0], [-9.7]*2, color=ink, lw=3)
    for x in range(-33, 1, 2):
        a.plot([x-1, x], [-10.7, -9.8], color=muted, lw=1)
    a.plot([0, 0], [-14.6, 1], ls="--", color=ink)
    a.plot([20, 20], [0, -6.3], color=ink, lw=2)
    a.annotate("", (20, -12.7), (0, -12.7), arrowprops=dict(arrowstyle="<->", color=ink, lw=1.5))
    a.plot([20, 20], [-10.6, -14.6], ls="--", color=ink)
    a.text(10, -15.7, "20 mm from edge", ha="center", weight="bold")
    box(a, 16.3, -10.6, 7.4, 4.3, coral)
    a.text(20, -8.45, "80 g", ha="center", va="center", color=white, weight="heavy")
    a.text(25, -8.45, "Includes\nhanger", va="center", color=muted)
    a.scatter([8.1], [0], color=ink, zorder=5, s=35)
    a.text(8, -2.7, "Center", ha="center", color=muted, fontsize=12)
    a.text(8, -4.65, "+8.1 mm", ha="center", color=muted, fontsize=12)
    a.annotate("One column\ntwo studs", (-4, .25), (-22, 6), ha="center", weight="bold",
               arrowprops=dict(arrowstyle="->", color=ink, lw=1.3))
    a.text(-1.5, -14.8, "Edge", ha="right", color=ink, weight="bold")
    finish(f, "lever")


def shapes():
    designs = json.loads((HERE.parent / "collapse_comparison/drop_shapes.json").read_text())
    rows = data("drops_340")
    f = page("Which bricks stayed together?",
             "Colors show the groups after 400 ms. Bricks are drawn in their original positions.", 4.6)
    for idx, name in enumerate(("bench", "guitar", "bookshelf")):
        row = next(r for r in rows if r["shape"] == name)
        groups = [list(map(int, x.split())) for x in row["groups"].split("|")]
        cells = designs[name]["cells"]
        a = blank(f, .03+idx*.32, .22, .30, .52)
        a.set_aspect("equal")
        for i in sorted(range(len(cells)), key=lambda k: (cells[k][2], -cells[k][1], cells[k][0])):
            x, y, z, w, d = cells[i]
            c = blue if i in groups[0] else "#d96a27"
            def point(u, v, h):
                return np.array([u+.45*v, 1.2*h+.28*v])
            p, q, r, s = [point(x+u, y+v, z) for u, v in [(0,0), (w,0), (w,d), (0,d)]]
            t = np.array([0, 1.2])
            for vertices, shade in [([p,q,q+t,p+t], 1.), ([q,r,r+t,q+t], .75), ([p+t,q+t,r+t,s+t], 1.23)]:
                color = np.minimum(1, np.array(mpl.colors.to_rgb(c))*shade)
                a.add_patch(Polygon(vertices, facecolor=color, edgecolor=white, linewidth=.65))
        a.autoscale_view()
        middle = .18+idx*.32
        f.text(middle, .16, name.title(), ha="center", fontsize=16, weight="heavy")
        f.text(middle, .085, " + ".join(str(len(g)) for g in groups)+" bricks", ha="center", color=muted)
    finish(f, "drops")


def joining():
    f = page("What can the lower brick feel?",
             "Side view before a joint forms. The dashed line marks the top of the lower body.", 4.65)
    labels = [("Current MuJoCo", "Studs are only drawn", "Load begins at the body"),
              ("BrickSim contact", "A thin box covers the studs", "Load begins 1.7 mm earlier"),
              ("After attachment", "The layers sit flush", "Hide internal collisions")]
    for col, (title, first, second) in enumerate(labels):
        a = blank(f, .04+.32*col, .27, .285, .42)
        a.set(xlim=(-2,34), ylim=(-11,14), aspect="equal")
        box(a, 0, -9.6, 32, 9.6, blue, 4)
        if col == 1:
            a.add_patch(Rectangle((0,0), 32, 1.7, facecolor=teal, edgecolor=ink))
        box(a, 0, 1.7 if col < 2 else 0, 32, 9.6, amber, 4)
        a.plot([-1, 33], [0,0], lw=1.5, color=white, ls="--")
        if col == 0:
            a.text(16, -5.3, "0 N at this height", color=white, ha="center", weight="bold", fontsize=12)
        elif col == 1:
            a.text(16, -5.3, "Press here", color=white, ha="center", weight="bold", fontsize=12)
        else:
            a.text(16, -5.3, "Joint active", color=white, ha="center", weight="bold", fontsize=12)
        x = .1825+.32*col
        f.text(x, .705, title, size=15, ha="center", weight="bold")
        f.text(x, .18, first, size=12, ha="center")
        f.text(x, .105, second, size=12, ha="center", color=muted)
    finish(f, "joining")


if __name__ == "__main__":
    joining()
    beams()
    press()
    sag()
    rig()
    shapes()
