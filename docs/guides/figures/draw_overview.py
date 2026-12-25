"""Overview figures at the end of each part of DQ-02: the finished assembly with every screw pulled out along its own axis.
Also the tube cutting drawing and the switch bracket.   python draw_overview.py [name,...]"""
import os, sys
import numpy as np, trimesh
import draw_exploded as E, labels, lineart as L, model
from draw_exploded import Fig, X, Y, Zv, J, jp, screw, washer, nut, csk_screw, button, small_screw, hmesh, _im, _cyl
HERE = os.path.dirname(os.path.abspath(__file__)); YC2 = 124.75


def page(fig, name, view, w_in, h_in, width_px=2000, pad=8.0, skip=()):
    old = labels.PAGE_W, labels.PAGE_H
    labels.PAGE_W, labels.PAGE_H = w_in, h_in
    try: fig.save(name, view, width_px=width_px, pad=pad, skip=skip)
    finally: labels.PAGE_W, labels.PAGE_H = old


def pull(f, p, d, faces, length, tag=None, n_washers=2, nuts=True, out=16.0, tail=12.0, make=screw, head_washer=True):
    """Screw, washers and nut on one axis; faces = where the parts start and end along d."""
    p, d = np.asarray(p, float), np.asarray(d, float); at = lambda s: p + d * s
    f0, f1 = faces; s = f0 - out
    if n_washers and head_washer: f.hw(washer(at(s - .5), d)); s -= 5
    h = f.hw(make(at(s - length), d, length), "dark")
    if tag: f.tags.append((h, tag))
    f.arrow(at(f0 - out + 1), at(f0 - .5)); e = f1
    if nuts:
        e = f1 + tail
        if n_washers > 1 or not head_washer: f.hw(washer(at(e), d)); e += 5
        f.hw(nut(at(e), d)); e += 4
    f.axis(at(s - length - 5), at(e + 2))


def leg_fig(f):
    for no in range(1, 19):
        if no not in (3, 4): f.items += E.leg(no)
    for q, a in (("L", E.LDIR), ("U", (0., 1.))): f.part(E.horn_on(q, a), "metal", key=("horn", q))
    P = lambda c, l, t, out=16, inner=False, w=2, tail=12: pull(f, jp(c), -Y if inner else Y, tuple(sorted(-v for v in J[c][1])) if inner else J[c][1], l, t, w, True, out, tail)
    P("P2", 20, "Push rod to drive arm\nM3 x 20, 1 washer, nyloc nut", 14, w=1)
    P("P3", 20, "Push rod to pivot\nM3 x 20, 1 washer, nyloc nut", 14, w=1)
    P("P5", 30, "Pivot to rod clamp\nM3 x 30, 2 washers, nyloc nut", 30, inner=True)
    P("C4", 18, "Rod clamp on upper leg (lower)\nM3 x 18, 2 washers, nyloc nut", 60, inner=True)
    P("C5", 18, "Knee clamp on upper leg (lower)\nM3 x 18, 2 washers, nyloc nut", 16)
    P("P4", 40, "Knee, upper leg (lower)\nM3 x 40, 2 washers, nyloc nut", 16)
    P("P6", 40, "Knee, upper leg (upper)\nM3 x 40, 2 washers, nyloc nut", 16)
    P("C1", 20, "Servo clamp on upper leg (upper)\nM3 x 20, 2 washers, nyloc nut", 20)
    P("C3", 18, "Knee clamp on upper leg (upper)\nM3 x 18, 2 washers, nyloc nut", 16)
    for k, (bx, bz) in enumerate(((-167.9, -103.3), (-147.9, -137.9))):
        pull(f, (bx, 0, bz), Y, (-44.2, -32.0), 18, "Knee bracket, 2 places\nM3 x 18, 2 washers, nyloc nut" if k else None)
    pull(f, jp("L"), Y, (-40.6, -30), 18, "Lower drive servo\nM3 x 18, no washer", 0, False, 48)
    pull(f, jp("U"), Y, (-40.6, -30), 18, "Upper drive servo\nM3 x 18, 1 washer", 1, False, 34)
    pull(f, E.U_HORN2, Y, (-40.6, -30), 18, "Drive arm to horn\nM3 x 18, 1 washer", 1, False, 34)
    pull(f, E.L_HORN2, Y, (-44.2, -30), 8, "Servo clamp to horn, M3 x 8 countersunk\nin through the open end of the tube socket", 0, False, 52, make=csk_screw)
    k = 0
    for z in (24.5, -24.5):
        for x in (-17.2, -7.2, 6.8, 16.8):
            pull(f, (x, 0, z), -Y, (-10.0, 13.0), 0.01, None, 1, False, 14, make=lambda h, d, l: nut(h - d * 9, d))   # nut side
            k += 1
    i0 = len(f.items)
    for z in (24.5, -24.5):
        for x in (-17.2, -7.2, 6.8, 16.8): f.hw(screw((x, -13.5, z), Y, 30.0), "dark")
    f.tags.append((f.items[i0:], "Drive servos, 8 places\nM3 x 30, 2 washers, nyloc nut"))
    i0 = len(f.items)
    for z in (24.5, -24.5):
        for yy in (-5.0, 5.0): pull(f, (0, yy, z), X, (-53.5, -40.5), 12, None, 1, False, 18)
    f.tags.append(([f.items[i0 + 2 * j + 1] for j in range(4)], "Hip servo, 4 places\nservo bag screw, 1 washer"))


def fig_all_leg_right():
    f = Fig(); leg_fig(f); page(f, "fig_all_leg_right", dict(elev=22, azim=-128), 6.9, 7.6, skip=(15, 17), pad=10)


def fig_all_leg_left():
    f = Fig(); leg_fig(f); M = np.eye(4); M[1, 1] = -1; M[1, 3] = YC2; f.transform(M)
    page(f, "fig_all_leg_left", dict(elev=22, azim=128), 6.9, 7.6, skip=(15, 17), pad=10)


def fig_all_head():
    f = Fig()
    for k in ("ep", "fp", "bz", "cr", "sR", "sL", "oR", "oL", "tof", "aR", "aL"):
        f.part(hmesh(k), "dark" if k in ("sR", "sL", "oR", "oL", "tof") else "print", key=(k, 0))
    for n in ("carrier", "jaw_right", "jaw_left", "keeper"): f.part(_im(n), key=(n, 0))
    def group(rows, t):
        i0 = len(f.items)
        for r in rows: pull(f, *r)
        f.tags.append(([i for i in f.items[i0:]], t))
    group([((0, y, z), X, (369.0, 379), 20, None, 0, False, 30, 0, csk_screw) for y, z in E.FACE_BOLTS], "Front end plate to face plate, 6 places\nM3 x 20 countersunk")
    bs = lambda h, d, l: small_screw(h, d, l)
    group([((0, y, z), -X, (-410.5, -400), 6, None, 0, False, 34, 0, bs) for y, z in E.BEZEL_SCREWS], "Bezel, 6 places\nM2.5 x 6 button head")
    group([((x, y, 0), Zv, (-5.5, 7), 10, None, 0, False, 24, 0) for x, y in ((382.1, 57.15), (382.1, 67.7), (397.4, 57.15), (397.4, 67.7))], "Motion sensor mount, 4 places\nM3 x 10")
    a = np.radians(20); n, t = np.array([np.cos(a), 0, -np.sin(a)]), np.array([np.sin(a), 0, np.cos(a)]); c = hmesh("tof").bounds.mean(0)
    group([(c + t * s, -n, (-3, 3), 5, None, 0, False, 62, 0, lambda h, d, l: small_screw(h, d, l, r=1.0, rh=1.9, hh=1.3)) for s in (10., -10.)], "Depth sensor, 2 places\nM2 x 5")
    i0 = len(f.items)
    for s, y0 in ((1, 20.7), (-1, 104.0)):
        for r in (0.0, 9.5, 13.0):
            q = np.array([E.SX - r * .7071, y0, E.PZ + r * .7071])
            pull(f, q, s * Y, (0, 5), 6, None, 0, False, 30, 0, lambda h, d, l: small_screw(h, d, l, r=.9, rh=1.7, hh=1.3))
    f.tags.append((f.items[i0:i0 + 3], "Antenna, each side\n1 horn centre screw and 2 arm screws\nfrom the servo bag"))
    i0 = len(f.items)
    for s, y0 in ((-1, E.E0), (1, 2 * E.YC - E.E0)):       # lower ear screws come from the middle of the head
        f.hw(small_screw(np.array([E.SX, y0 - s * 14, E.EAR_Z]), s * Y, 8.0, r=1.0, rh=2.0, hh=1.6), "dark")
        f.axis((E.SX, y0 - s * 17, E.EAR_Z), (E.SX, y0 + s * 4, E.EAR_Z))
    page(f, "fig_all_head", dict(elev=27, azim=-40), 6.9, 6.2, width_px=2200, pad=6)


def fig_all_head_rear():
    """Same head from behind: the ear screws of the antenna servos sit between the plates."""
    f = Fig()
    f.part(hmesh("fp"), key=("fp", 0))
    for k in ("sR", "sL"): f.part(hmesh(k), "dark", key=(k, 0))
    i0 = len(f.items)
    for s, y0 in ((-1, E.E0), (1, 2 * E.YC - E.E0)):
        d = s * Y
        f.hw(small_screw(np.array([E.SX, y0 - s * 18, E.EAR_Z]), d, 8.0, r=1.0, rh=2.0, hh=1.6), "dark")
        f.axis((E.SX, y0 - s * 22, E.EAR_Z), (E.SX, y0 + s * 5, E.EAR_Z)); f.arrow((E.SX, y0 - s * 9, E.EAR_Z), (E.SX, y0 - s * 1, E.EAR_Z))
    f.tags.append((f.items[i0:], "Antenna servos, 2 places\near screw from the servo bag"))
    page(f, "fig_all_head_rear", dict(elev=24, azim=-150), 5.2, 2.6)


def fig_all_body():
    f = Fig()
    f.body(lambda s: ("L0_1" in s or "end_plate" in s or "clamp_template" in s or "twist_plate" in s or "bat_4s_holder_1" in s) and "LIPO" not in s, "new")
    f.part(_im("switch_bracket"), key=("sb", 0)); f.part(hmesh("sd"), key=("sd", 0))
    def many(rows, t, first=True):
        i0 = len(f.items)
        for r in rows: pull(f, *r)
        g = f.items[i0:]; f.tags.append(([i for i in g if len(i.mesh.vertices) > 0], t))
    top = [(-90.5, 13.1), (-90.5, 111.6), (389.5, 13.1), (389.5, 111.6)]
    many([((x, y, 0), -Zv, (-50.6, -35.4), 20, None, 1, True, 22, 12, screw, False) for x, y in top[:2]], "Switch bracket and rear top clamps, 2 places\nM3 x 20, 1 washer under the nut, nyloc nut")
    many([((x, y, 0), -Zv, (-47.6, -35.4), 18, None, 2, True, 22) for x, y in top[2:]], "Front top clamps, 2 places\nM3 x 18, 2 washers, nyloc nut")
    many([((x, y, 0), -Zv, (-55.1, -35.4), 30, None, 2, True, 22) for x in (54, 244.5) for y in (13.1, 111.6)], "Top plate, 4 places\nM3 x 30, 2 washers, nyloc nut")
    many([((149.25 + sx * 68.7, 62.375 + sy * 41.8, 0), -Zv, (-55.1, -43.0), 18, None, 1, True, 22, 6) for sx in (-1, 1) for sy in (-1, 1)], "PCB, 4 places\nM3 x 18, 1 washer, 3 mm spacer, nylon nut")
    many([((x, y, 0), Zv, (-3.6, 8.6), 18, None, 2, True, 26) for x in (-90.5, 389.5) for y in (26.9, 97.8)], "Front and rear bottom clamps, 4 places\nM3 x 18, 2 washers, nyloc nut")
    many([((x, y, 0), Zv, (-11.1, 8.6), 30, None, 2, True, 26) for x in (54, 244.5) for y in (26.9, 97.8)], "Lower plate, 4 places\nM3 x 30, 2 washers, nyloc nut")
    many([((0, y, z), X, (x, x + 10), 18, None, 1, False, 14) for x in (-80.5, 254.5) for y in (0., YC2) for z in (10.5, 34.5)], "Hip servo side of each leg, 2 per leg\nM3 x 18, 1 washer")
    many([((0, y, 10.5), -X, (-x, -x + 10), 14, None, 0, False, 14) for x in (44.0, 379.0) for y in (0., YC2)], "Other end of each leg, 1 per leg\nM3 x 14, no washer")
    page(f, "fig_all_body", dict(elev=33, azim=-33), 6.9, 7.0, width_px=2400, pad=8)


def fig_x_switch():
    f = Fig(); up = np.array([-62.0, 0, 0])              # it only goes in from behind: the switch body passes through the window
    f.body(lambda s: "end_plate1_1" in s or "L0_1" in s, "old")
    for it in f.items: it.mesh = it.mesh.slice_plane([-40, 0, 0], [-1, 0, 0], cap=False)
    cl = [e["file"] for e in model.body_manifest() if "clamp_template" in e["file"] and e["bbox_mm"][0] < -90]
    for n in cl: f.part(model.body_mesh(n), "print", "old", key=("body", n))
    m = _im("switch_bracket"); m.apply_translation(up); f.part(m, key=("sb", 0), tag="Switch bracket")
    q = np.array([-98.0, 36.7, 23.25]) + up
    sw = trimesh.util.concatenate([_cyl(11.0, -2.5, 0, X, q + X * -30), _cyl(9.4, 0, 24, X, q + X * -30)])
    f.part(sw, "metal", key=("sw", 0), tag="Power switch"); f.hw(E._ring(9.5, 12.5, 0, 3, X, q + X * 11, sections=6))
    f.axis(q + X * -40, q + X * 30)
    for y in (13.1, 111.6): pull(f, (-90.5, y, 0), -Zv, (-50.6, -35.4), 20, "M3 x 20, 2 places\nno washer under the head" if y < 50 else None, 1, True, 22, 10, screw, False)
    for y in (13.1, 111.6): f.arrow(np.array([-90.5, y, 49.1]) + up * .72, np.array([-90.5, y, 49.1]) + up * .3)
    f.tags.append((f.items[-2], "Washer and nyloc nut"))
    page(f, "fig_x_switch", dict(elev=30, azim=-112), 6.5, 4.6, width_px=1700, pad=12)


def fig_tubes():
    """Cutting drawing of the nine 500 mm tubes, to one scale."""
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle as R
    fig, ax = plt.subplots(figsize=(6.9, 5.0), dpi=220); T = dict(family=L.FONT, va="center")
    H, y = 14, 0; K = 1.0
    def dim(x0, x1, yy, t):
        ax.annotate("", xy=(x0, yy), xytext=(x1, yy), arrowprops=dict(arrowstyle="<|-|>", lw=.6, color="black", mutation_scale=6, shrinkA=0, shrinkB=0))
        ax.text((x0 + x1) / 2, yy, t, fontsize=7.6, ha="center", bbox=dict(fc="white", ec="none", pad=1.2), **T)
    def row(y, no, pieces):
        ax.text(-14, y + H / 2, f"Tube {no}", fontsize=8, ha="right", **T); x = 0
        for n, t in pieces:
            ax.add_patch(R((x, y), n, H, fc="0.80", ec="black", lw=.9)); ax.text(x + n / 2, y + H / 2 - 1, t, fontsize=7.6, ha="center", **T); x += n + K
        if 500 - x > 5:
            ax.add_patch(R((x, y), 500 - x, H, fc="white", ec="black", lw=.7, hatch="////", alpha=.55)); ax.add_patch(R((x, y), 500 - x, H, fc="none", ec="black", lw=.7))
        return x
    y = 0
    dim(0, 500, 23, "500 mm")
    for i in range(4): row(y, i + 1, [(500, "Body rail, 500 mm, not cut")]); y -= 20
    y -= 24
    for x0 in (0, 151, 302): dim(x0, x0 + 150, y + 23, "150 mm")
    dim(453, 500, y + 23, "47")
    A, B = "Upper leg (upper)", "Upper leg (lower)"
    use = [[A, A, A], [A, B, B], [B, B, "Spare"]]
    for i in range(3): row(y, i + 5, [(150, t) for t in use[i]]); y -= 20
    y -= 24
    for x0 in (0, 201): dim(x0, x0 + 200, y + 23, "200 mm")
    dim(402, 500, y + 23, "98 mm")
    for i in range(2): row(y, i + 8, [(200, "Lower leg"), (200, "Lower leg")]); y -= 20
    ax.add_patch(R((0, y - 4), 22, 9, fc="white", ec="black", lw=.7, hatch="////", alpha=.6)); ax.text(28, y + .5, "Offcut. Lengths allow 1 mm for each saw cut.", fontsize=7.6, ha="left", **T)
    ax.set_xlim(-66, 506); ax.set_ylim(y - 8, 33); ax.set_aspect("equal"); ax.set_axis_off()
    fig.savefig(os.path.join(HERE, "fig_tubes.png"), facecolor="white"); plt.close(fig); L.trim(os.path.join(HERE, "fig_tubes.png")); print("wrote fig_tubes")


if __name__ == "__main__":
    model.setup(os.path.abspath(os.path.join(HERE, "..", "..", "..")))
    F = {k: v for k, v in globals().items() if k.startswith("fig_")}
    for n in (sys.argv[1].split(",") if len(sys.argv) > 1 else F): F[n]()
