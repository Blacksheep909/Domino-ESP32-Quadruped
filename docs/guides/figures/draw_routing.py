"""Where the cables run: the robot from below, drawn from the CAD, with the cables on top.   (venv) python draw_routing.py"""
import base64, io, os, sys
import numpy as np, draw_exploded as E, lineart as L, model
from draw_exploded import Fig, _im, hmesh, leg
from svgkit import Svg, COL
HERE = os.path.dirname(os.path.abspath(__file__)); W = 1000
model.setup(os.path.abspath(os.path.join(HERE, "../../..")))


def base():
    f = Fig()
    f.body(lambda s: not any(q in s for q in ("lower", "LIPO", "L0_1", "MPU6050", "audio_saddle", "servo_plugs")), "new")
    for file, mat, m in model.body_parts(lambda s: "L0_1" in s): f.part(m, mat, "old", key=("rail", file))
    f.part(_im("switch_bracket"), key=("sb", 0)); f.part(hmesh("sd"), key=("sd", 0), style="old")
    for w in ("FL", "FR", "BL", "BR"): f.items += leg_of(w)
    return f


def leg_of(w): return [L.Item(i.mesh, i.material, "old", key=(w, i.key)) for i in __import__("render_cad").leg_items(w, new=(1, 2, 18))]


def base_png():
    d = L.Drawing(base().items, elev=-90, azim=-90, width_px=2000)
    from PIL import Image
    im = d.image(); im = im if isinstance(im, Image.Image) else Image.fromarray((np.clip(im, 0, 1) * 255).astype("uint8"))
    im = im.convert("P", palette=Image.ADAPTIVE, colors=32); a, b = d.to_px([0, 0, 0]), d.to_px([100, 100, 0])
    im.save(CACHE); open(CACHE + ".txt", "w").write(f"{im.size[1]} {a[0]} {a[1]} {(b[0] - a[0]) / 100}")


CACHE = os.path.join(HERE, "mesh/routing_base.png")


def routing():
    from scene import Scene, art
    h, ax, ay, k = map(float, open(CACHE + ".txt").read().split()); oy = 46; h /= 2; k /= 2
    s = Scene("routing", 1000, round(h + oy + 150), "Where the cables run in the robot, from below"); s.o.insert(0, "")
    s.add(f'<image x="0" y="{oy}" width="1000" height="{h}" href="data:image/png;base64,{base64.b64encode(open(CACHE, "rb").read()).decode()}"/>')
    # the PCB: hole centres 80.55..217.95 and 20.6..104.2 in the robot are the board holes 
    HOLES = [(7 + u, 85 - v) for u, v in ((4.176, 3.085), (4.049, 86.651), (141.463, 3.085), (141.717, 86.778))]
    x0 = min(q[0] for q in HOLES); y1 = max(q[1] for q in HOLES)
    X, Y = (ax / 2 + 80.55 * k, ay / 2 + 20.6 * k + oy); reg = (6, -7, 153, 86)
    s.board(X - (x0 - reg[0]) * k, Y - (reg[3] - y1) * k, k, reg, names=False, plugs=False)
    P = lambda x, y: (x, y + oy); R = lambda pts: [P(*q) for q in pts]
    for y in (153, 251): s.rect(335, y + oy, 296, 14, "#fff", "#aaa", .8, extra='fill-opacity="0.55"')
    s.rect(ax / 2 + 66 * k, ay / 2 + 26 * k + oy, 42 * k, 17 * k, "none", "#111", 1.6, dash="6 4"); s.rect(570, 146 + oy, 55, 126, "none", "#111", 1.6, dash="6 4")
    s.rect(112, 166 + oy, 164, 84, "#666", "#111", 1.6, rx=4, extra='fill-opacity="0.35"'); s.text(194, 214 + oy, "Battery", 18, "middle", "bold", halo=True)
    def cab(pts, c, w):
        q = R(pts); s.line(q, "#fff", w + 3.5); s.line(q, c, w)
    srv = "#8d6e63"
    cab([(794, 120), (794, 146), (652, 146), (652, 312), (512, 312), (512, 283)], srv, 5.5)
    cab([(210, 120), (210, 146), (322, 146), (322, 312), (452, 312), (452, 283)], srv, 5.5)
    cab([(794, 298), (794, 276), (642, 276), (642, 302), (500, 302), (500, 283)], srv, 5.5)
    cab([(210, 298), (210, 276), (332, 276), (332, 302), (466, 302), (466, 283)], srv, 5.5)
    sx, sy = s.at["SWITCH.C"]; xy = s.uv(3, 43.2)
    cab([(62, 172), (100, 172), (100, 138), (sx, 138), (sx, sy - oy - 2)], COL["bat"], 5); cab([(276, xy[1] - oy), (xy[0] - 4, xy[1] - oy)], COL["bat"], 9)
    cab([(604, 180), (900, 180)], COL["sig"], 5.5); cab([(604, 238), (900, 238)], COL["sig"], 5.5)
    def braid(pts):
        q = R(pts); s.line(q, "#fff", 14); s.line(q, "#222", 11); s.line(q, "#fff", 7, "1.6 6.4"); s.line(q, "#aaa", 3, "1.6 6.4")
    for p in ([(794, 122), (794, 146), (652, 146), (652, 184)], [(210, 122), (210, 146), (322, 146), (322, 184)], [(794, 296), (794, 276), (642, 276), (642, 300)], [(210, 296), (210, 276), (332, 276), (332, 300)], [(640, 180), (872, 180)], [(640, 238), (872, 238)], [(84, 172), (100, 172), (100, 138), (sx - 40, 138)]): braid(p)
    for x, y in ((322, 232), (652, 158), (560, 312), (400, 312), (300, 138), (690, 180), (690, 238), (838, 180), (838, 238)): q = P(x, y); s.circle(*q, 8, "#fff", "#111", 1.8); s.circle(*q, 2.4, "#111", "#111")
    for x, y, t, a in ((250, 34, "Back right leg", "middle"), (815, 34, "Front right leg", "middle"), (250, h + oy + 2, "Back left leg", "middle"), (815, h + oy + 2, "Front left leg", "middle"), (484, 96, "PCB, parts facing you", "middle"), (26, 200, "Switch", "start"), (966, 120, "Face", "middle")): s.text(x, y, t, 17, a, "bold", halo=True)
    s.leader(ax / 2 + 70 * k, ay / 2 + 26 * k + oy, 392, oy - 14, "Fuse F2", "middle", 16); s.leader(598, 272 + oy, 590, h + oy - 24, "Speaker", "middle", 16)
    y = h + oy + 44
    for i, (c, w, t) in enumerate(((COL["bat"], 9, "Battery lead and switch wires: rear and right side"), (srv, 5.5, "Servo leads: round the ends of the PCB"), (COL["sig"], 5.5, "Head wires: through the two windows of the front plate"))):
        s.line([(24, y + i * 28), (76, y + i * 28)], c, w); s.text(88, y + 5 + i * 28, t, 16)
    s.circle(560, y + 28, 8, "#fff", "#111", 1.8); s.circle(560, y + 28, 2.4, "#111", "#111"); s.text(578, y + 33, "Cable tie", 16)
    s.rect(546, y - 8, 28, 16, "none", "#111", 1.6, dash="6 4"); s.text(584, y + 5, "Lies between you and the PCB", 16)
    s.line([(536, y + 56), (584, y + 56)], "#222", 11); s.line([(536, y + 56), (584, y + 56)], "#fff", 7, "1.6 6.4"); s.line([(536, y + 56), (584, y + 56)], "#aaa", 3, "1.6 6.4"); s.text(596, y + 61, "Braided sleeve", 16)
    s.h = round(y + 74); s.flush(); s.save()


if __name__ == "__main__":
    if not os.path.exists(CACHE) or "base" in sys.argv: base_png()
    routing()
