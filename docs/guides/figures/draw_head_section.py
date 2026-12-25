"""Section through the head, cut from the real face parts: what holds the screens and the depth sensor.

  python draw_head_section.py     (needs trimesh, shapely)
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from matplotlib.patches import PathPatch, Polygon  # noqa: E402
from matplotlib.path import Path  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
V7 = os.path.join(HERE, "../../../../../simulation/standalone/desktop/resources/domino/cad/v7")
FONT = "Arial"
YC = 62.35
PARTS = {"plate": "v7_face_plate_1__face_plate", "bezel": "v7_face_bezel_1__face_bezel",
         "cradle": "v7_tof_cradle_1__tof_cradle_20deg", "oled": "v7_ref_hardware_1__OLED_2_42in_SSD1309_R",
         "tof": "v7_ref_hardware_1__VL53L5CX_breakout"}
LOOK = {"plate": ("#e9e9e9", "///"), "bezel": ("#ffffff", "\\\\\\"), "cradle": ("#f6f6f6", "xxx"),
        "oled": ("#8a8a8a", ""), "tof": ("#8a8a8a", "")}


def load(name):
    m = trimesh.load(os.path.join(V7, PARTS[name] + ".stl"))
    if m.extents.max() < 3:
        m.apply_scale(1000)
    return m


def cut(ax, name, y):
    sec = load(name).section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
    if sec is None:
        return
    verts, codes = [], []
    for loop in sec.discrete:
        p = loop[:, [0, 2]]
        verts += list(p)
        codes += [Path.MOVETO] + [Path.LINETO] * (len(p) - 2) + [Path.CLOSEPOLY]
    fc, hatch = LOOK[name]
    plt.rcParams["hatch.linewidth"] = 0.35
    ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec="black", lw=0.8, hatch=hatch))


def screw(ax, head, axis, length, d, hd, hh):
    """Side view of a screw: head = centre of the bearing face, axis = direction of the shank."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    n = np.array([-a[1], a[0]])
    h = np.asarray(head, float)
    for p0, p1, r in ((h, h + a * length, d / 2), (h - a * hh, h, hd / 2)):
        ax.add_patch(Polygon([p0 + n * r, p1 + n * r, p1 - n * r, p0 - n * r], fc="#4a4a4a", ec="black", lw=0.6, zorder=6))


def note(ax, text, xy, at, ha="left"):
    ax.annotate(text, xy=xy, xytext=at, ha=ha, va="center", fontsize=7.6, family=FONT, zorder=9,
                arrowprops=dict(arrowstyle="-", lw=0.7, shrinkA=1, shrinkB=0), linespacing=1.15)
    ax.plot(*xy, "o", ms=2.2, color="black", zorder=9)


def main():
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 4.9), dpi=200)
    a, b = axs
    y = -14.6                                  # through the two bezel screws at the side of a screen
    for k in ("plate", "oled", "bezel"):
        cut(a, k, y)
    for k in ("plate", "cradle", "tof", "bezel"):
        cut(b, k, YC + 0.01)
    for ax in axs:
        for z in (-3.0, 46.5):
            screw(ax, (408.9, z), (-1, 0), 6.0, 2.4, 4.7, 1.4)
    t = np.radians(20)
    n, up = np.array([np.cos(t), -np.sin(t)]), np.array([np.sin(t), np.cos(t)])
    pc = np.array([412.0, 22.0])
    for s in (-1, 1):
        screw(b, pc - n * 0.2 + up * 10 * s, -n, 5.0, 1.9, 3.8, 1.3)
    note(a, "M2.5 x 6, 6 places\nbezel to face plate", (409.8, 46.5), (417, 52))
    note(a, "Bezel", (409.2, 40.5), (417, 40))
    note(a, "Screen glass\n0.6 mm clear of\nthe bezel", (407.6, 25), (417, 25))
    note(a, "Screen board, held at\nits top and bottom\nedges by the bezel", (405.1, 4.2), (417, 7))
    note(a, "Ledge behind\nthe board", (403.2, 1.0), (396, -13), "right")
    note(a, "Face plate", (401.2, 42), (396, 46), "right")
    note(a, "2.3 mm gap for\nflat solder joints", (403.2, 15), (396, 15), "right")
    note(b, "M2 x 5, 2 places\nsensor to cradle", (416.6, 31.2), (424, 37))
    note(b, "Depth sensor\nboard", (411.0, 22.8), (424, 22))
    note(b, "Cradle, no screws.\nThe bezel holds its rim", (404.5, 7.0), (424, 5))
    note(b, "Bezel", (409.6, 3.5), (424, -5))
    note(b, "Face plate", (401.2, 3), (396, 3), "right")
    note(b, "Wire hole", (405.0, 22), (396, 22), "right")
    for ax, title in ((a, "Section at a screen"), (b, "Section at the depth sensor")):
        ax.set_xlim(375, 446)
        ax.set_ylim(-20, 58)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.text(410, -18, title, ha="center", fontsize=8.4, family=FONT, weight="bold")
        ax.annotate("", xy=(418, 56.5), xytext=(409, 56.5), arrowprops=dict(arrowstyle="-|>", lw=0.8, color="black"))
        ax.text(419, 56.5, "Front", va="center", fontsize=7.2, family=FONT)
    fig.subplots_adjust(0, 0, 1, 1, 0.02)
    fig.savefig(os.path.join(HERE, "fig_head_section.png"), dpi=200, facecolor="white", bbox_inches="tight", pad_inches=0.05)
    print("wrote fig_head_section.png")


if __name__ == "__main__":
    main()
