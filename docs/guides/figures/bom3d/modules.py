"""Bought parts that have no usable open photo. Sizes and pin positions are those of the wiring drawings (figures/parts.py)."""
from kit import *
from kit import _mesh
from hardware import screw, nut, _thread
HERE = os.path.dirname(os.path.abspath(__file__))
BLUE, REDB, DARK, GREEN, PURPLE = "#12408f", "#a81f1c", "#15171a", "#1c6b3a", "#4a2a78"


class Board:
    """A circuit board; u to the right and v down from the top left corner, like the wiring drawings."""
    def __init__(s, w, h, col, holes=(), t=1.6, r=1.0, image=None):
        s.w, s.h, s.t = w, h, t; m = mat(col, .32, coat=.25)
        plate([rrect(0, -h, w, h, r)] + [circle(u, -v, q) for u, v, q in holes], 0, t, m)
        for u, v, q in holes: tube(u, -v, -.02, q + .55, q, t + .04, SOLDER(), .01)
    def chip(s, u, v, w, h, n=4, label="", hh=1.5, side="v"):
        z = s.t; box(u, -v - h, z + .12, w, h, hh, BLK(), .12); cyl(u + .55, -v - h + .55, z + hh + .1, .22, .04, mat("#555555"), .01)
        a, b = (w, h) if side == "v" else (h, w)
        for i in range(n):
            q = a * (i + .5) / n; g = a / n * .5
            for e in (0, 1):
                x, y = (u + q, -v + .35 if e else -v - h - .35) if side == "v" else (u - .35 if e else u + w + .35, -v - q)
                box(x - (g if side == "v" else .9) / 2, y - (.9 if side == "v" else g) / 2, z, g if side == "v" else .9, .9 if side == "v" else g, .3, SOLDER(), .04)
        if label: text(label, u + w / 2, -v - h / 2, z + hh + .13, min(h * .4, w * 1.5 / len(label)), mat("#bdbdbd", .6))
    def smd(s, u, v, w, h, col="#1a1a1a", label=""):
        z = s.t; e = .22 * max(w, h); box(u, -v - h, z, w, h, .55, SOLDER(), .05)
        if w >= h: box(u + e, -v - h - .01, z, w - 2 * e, h + .02, .6, mat(col, .5), .03)
        else: box(u - .01, -v - h + e, z, w + .02, h - 2 * e, .6, mat(col, .5), .03)
        if label: text(label, u + w / 2, -v - h / 2, z + .61, h * .62, SILK())
    def ecap(s, u, v, r, h, base=True, col="#d5d8db", top="#d5d8db"):
        z = s.t
        if base: box(u - r - .2, -v - r - .2, z, 2 * r + .4, 2 * r + .4, 1.2, BLK(), .5)
        lathe([(0, 0), (r - .3, 0), (r, .3), (r, 1.6), (r - .25, 1.9), (r, 2.2), (r, h - .4), (r - .4, h), (0, h)], mat(col, .3, .9 if col == "#d5d8db" else 0, coat=.3), 64, u, -v, z + .3)
        cyl(u, -v, z + h + .26, r - .5, .08, mat(top, .3, .9), .02)
    def term(s, u, v, n, pitch=5.08, col="#2f74c0", dep=7.6, face="up", hh=10):
        """Screw terminals, n places along u (face up or down) or along v (face left)."""
        m = mat(col, .4); z = s.t; L = n * pitch
        with (at(u, -v - (dep if face == "up" else 0), 0) if face == "up" else at(u, -v, 0, rz=-90)):
            box(0, 0, z, L, dep, hh * .62, m, .25); o = box(0, dep * .12, z + hh * .55, L, dep * .76, hh * .45, m, .3)
            for i in range(n):
                x = (i + .5) * pitch; cyl(x, dep / 2, z + hh * .93, pitch * .36, .85, STEEL(), .1); box(x - pitch * .34, dep / 2 - .28, z + hh * .93 + .82, pitch * .68, .56, .06, mat("#333333"), 0)
                f = dep + .01 if face == "up" else -.03; box(x - pitch * .33, dep - .02 if face == "up" else -.04, z + 1.0, pitch * .66, .06, hh * .42, mat("#222222", .6), 0)
    def pot(s, u, v, w=9.6, h=4.6, side="r"):
        box(u, -v - h, s.t, w, h, 10, mat("#1f62c4", .35), .3); x = u + 1.6 if side == "l" else u + w - 1.6; cyl(x, -v - h / 2, s.t + 9.9, 1.15, 1.0, BRASS(), .1); box(x - .9, -v - h / 2 - .16, s.t + 10.88, 1.8, .32, .05, BLK(), 0)
    def pad(s, u, v, r=.95, hole=.5, sq=False):
        g = GOLD(); z = s.t
        if sq: plate([[(u - r, -v - r), (u + r, -v - r), (u + r, -v + r), (u - r, -v + r)], circle(u, -v, hole)], z, .06, g)
        else: tube(u, -v, z, r, hole, .06, g, .01)
        cyl(u, -v, z + .005, hole, .03, mat("#0a0a0a", .9), .005, 24)
    def pins(s, u, v, n, dirn="u", up=True, col="#1b1b1c", h=8.6, below=False):
        for i in range(n):
            x, y = (u + i * 2.54, -v) if dirn == "u" else (u, -v - i * 2.54); z = s.t if not below else -2.54
            box(x - 1.27, y - 1.27, z, 2.54, 2.54, 2.54, mat(col, .5), .25); box(x - .32, y - .32, z if up and not below else -9, .64, .64, h if not below else 11.4, GOLD(), .12)
    def say(s, t, u, v, size, rz=0, align="CENTER"): text(t, u, -v, s.t + .01, size, SILK(), rz, align)


def ds(body, sticker, big, small):
    """40 x 20 mm digital servo standing on its long side, 25T shaft."""
    dark = mat("#1c1c1e", .42); mid = mat(body, .35, .55 if body != "#1c1c1e" else 0)
    with at(rx=0):
        box(0, 0, 0, 40, 20, 8.5, dark, .9); box(0, 0, 8.6, 40, 20, 18.4, mid, .5); box(0, 0, 27.1, 40, 20, 9.4, dark, .9)
        plate([rrect(-7.2, .6, 54.4, 18.8, 1.2)] + [circle(x, y, 2.2) for x in (-4.0, 44.0) for y in (5.0, 15.0)], 27.6, 2.6, dark, .2)
        for x in (3, 37):
            for y in (3, 17): cyl(x, y, 36.4, 1.6, .9, STEEL(), .1); cut_ = cyl(x, y, 37.25, .7, .08, BLK(), .01)
        cyl(10.2, 10, 36.4, 6.2, 1.4, dark, .3)
        g = GOLD(); pr = [c for i in range(50) for c in [((2.95 if i % 2 else 2.65) * math.cos(math.pi * i / 25) + 10.2, (2.95 if i % 2 else 2.65) * math.sin(math.pi * i / 25) + 10)]]; plate([pr, circle(10.2, 10, 1.3)], 37.6, 4.2, g)
        with at(0, 0, 0, rx=90):
            box(3.5, 9.6, 0, 33, 16.4, .12, mat(sticker, .35, coat=.3), .05); text(big, 20, 19.6, .13, 6.4, WHITE()); text(small, 20, 13.2, .13, 3.0, WHITE())
        for i, c in enumerate(("#6b3f1d", "#c0241c", "#e58a1f")):
            y = 8.6 + i * 1.4; wire([(39.5, y, 4), (44, y, 4), (50, y - 2, 1.2), (56, y - 12, .7), (48, y - 22, .7), (30, y - 24, .7), (16, y - 24, .7)], .68, mat(c, .45))
        box(3, -17.6, 0, 14, 7.6, 2.6, BLK(), .3)


def pcb():
    im = os.path.join(HERE, "..", "..", "..", "..", "hardware", "pcb", "domino-quadruped-pcb-v1.2b", "previews", "top.png"); i = bpy.data.images.load(im); w = 145.0; h = 91.0; box(0, 0, 0, w, h, 1.5, mat("#101214", .3, coat=.3), .1)
    bm = bmesh.new(); uv = bm.loops.layers.uv.new(); f = bm.faces.new([bm.verts.new(p) for p in ((0, 0, 1.53), (w, 0, 1.53), (w, h, 1.53), (0, h, 1.53))])
    a, b, c, d = PCB_CROP
    for l, q in zip(f.loops, ((a, b), (c, b), (c, d), (a, d))): l[uv].uv = q
    me = bpy.data.meshes.new("p"); bm.to_mesh(me); bm.free(); add(me, mat("#ffffff", .32, coat=.3, image=im), 0)
PCB_CROP = (10 / 882, 1 - 550 / 561, 867 / 882, 1 - 12 / 561)            # the board without the grey margin


def esp32():
    b = Board(54.4, 28.2, DARK, t=1.6)                                     # USB at the left
    box(-1.0, -17.9, 1.6, 5.8, 7.6, 2.6, STEEL(), .3); box(-1.05, -17.0, 2.2, .1, 5.8, 1.4, BLK(), 0)
    for v in (3.8, 21): box(2.0, -v - 3.4, 1.6, 3.4, 3.4, 1.6, STEEL(), .2); cyl(3.7, -v - 1.7, 3.1, .95, .9, BLK(), .1)
    b.chip(11.0, 11.4, 5, 5, 6, "CP2102N"); b.chip(9.2, 5.2, 3.6, 4.6, 3); [b.smd(18 + i * 2.2, 6.5, .9, 1.7, c) for i, c in enumerate(("#1a1a1a", "#b99a6b", "#1a1a1a", "#b99a6b"))]; [b.smd(18 + i * 2.2, 19.0, .9, 1.7, c) for i, c in enumerate(("#b99a6b", "#1a1a1a", "#b99a6b"))]
    box(28.4, -23.1, 1.6, 25.5, 18, .8, mat("#0d0f12", .4), .05); box(29.4, -21.9, 2.4, 17.6, 15.6, 2.5, mat("#c5c8cb", .33, 1), .35)
    text("ESP32-WROOM-32E", 38.2, -11.4, 4.91, 1.75, mat("#5a5d60", .6)); text("ESPRESSIF", 38.2, -14.6, 4.91, 1.5, mat("#5a5d60", .6))
    g = GOLD(); y0 = -21.5
    for i in range(6): box(48.6, y0 + i * 2.6, 2.4, 4.2 if i < 5 else 4.6, .55, .05, g, 0)
    for i in range(5): box(48.6 if i % 2 else 52.3, y0 + i * 2.6, 2.4, .55, 3.1, .05, g, 0)
    for v, names in ((1.4, "5V CMD SD3 SD2 13 GND 12 14 27 26 25 33 32 35 34 VN VP EN 3V3"), (26.8, "CLK SD0 SD1 15 2 0 4 16 17 5 18 19 GND 21 RX TX 22 23 GND")):
        for i, n in enumerate(names.split()):
            u = 4.34 + i * 2.54; box(u - .32, -v - .32, -8.5, .64, .64, 10.9, g, .1); b.pad(u, v, .85, .4)
            box(u - 1.27, -v - 1.27, -2.55, 2.54, 2.54, 2.5, BLK(), .2)
            if u < 27.5: b.say(n, u, v + (2.0 if v < 5 else -2.0), .95)


def pca9685():
    b = Board(62.5, 25.4, BLUE, [(u, v, 1.3) for u in (3.2, 59.3) for v in (3.2, 22.2)])
    b.chip(14.6, 5.4, 7.0, 3.4, 9, "PCA9685"); b.term(25.8, -1.6, 2, 5.0, "#2f74c0"); b.ecap(44, 6.0, 4.0, 11, False, "#22262e")
    for c in range(16):
        u = 9.0 + c * 2.54 + (c // 4) * 2.2
        for v, k in ((15.6, "#e8c32e"), (18.15, "#c0241c"), (20.7, "#1b1b1c")): b.pins(u, v, 1, col=k)
        b.say(str(c), u, 13.3, 1.5)
    for u in (1.7, 60.8): b.pins(u, 6.4, 6, "v")
    for i in range(4): b.smd(11 + i * 3.4, 10.8, 2.2, 1.0, label="221")


def szbk07():
    b = Board(60, 45.6, "#1a1d1c", [(u, v, 1.6) for u in (2.9, 57.1) for v in (3.0, 42.6)]); al = mat("#d3d6d9", .35, 1)
    for v0, s in ((2.0, 1), (43.6, -1)):                                      # finned heat sinks along both long sides
        y = -v0; prof = [(9, 0), (51, 0)]; 
        with at(0, y if s > 0 else y, 1.6):
            box(9, -3 if s > 0 else 0, 0, 42, 3, 24, al, .2)
            for i in range(11): box(9 + i * 4.05, 0 if s > 0 else -7.0 + 0, 0, 1.5, 7.0, 24, al, .15) if s > 0 else box(9 + i * 4.05, -7.0, 0, 1.5, 7.0, 24, al, .15)
    cu = mat("#c9793f", .28, 1)
    with at(29.5, -22.8, 9.5, rx=90, rz=90):
        n = 17; pts = []
        lathe([(4.2, -3.2), (8.4, -3.2), (8.4, 3.2), (4.2, 3.2)], mat("#2b2d2a", .6), closed=True)
        for i in range(n * 16 + 1): a = 2 * math.pi * i / (n * 16) * .93; q = 2 * math.pi * i / 16; pts.append(((6.3 + 3.1 * math.cos(q)) * math.cos(a), (6.3 + 3.1 * math.cos(q)) * math.sin(a), 4.2 * math.sin(q)))
        wire(pts, .62, cu, 3, "POLY")
    for u, v, r in ((20.5, 14.2, 3.2), (19.3, 21.6, 3.2), (20.8, 30.2, 3.2), (41.2, 16.4, 4.4), (40.4, 28.4, 4.4)): b.ecap(u, v, r, 13 if r < 4 else 17, False, "#1f5f47")
    for u in (3.4, 8.6): 
        with at(u + 4.7, -5.6, 0, rz=-90): Board.pot(b, 0, 0, 9.4, 4.6, "r")
    for u in (2.0, 49.0): b.term(u, 17.5 if u < 9 else 14.5, 2, 7.6, "#1c1c1e", 9.0, "left", 9)
    cyl(50.5, -35, 1.6, 1.4, 3.4, mat("#d22a20", .25, coat=.5), .8)


def nylon_set():
    w = mat("#efece4", .4)
    for i in range(4):
        with at(i * 8.5, 0): o = plate([hexa(0, 0, 5.5), circle(0, 0, 1.4)], 0, 8, w, .15)
        nut("nylon", False, i * 8.5, -9.5, 10)
        with at(i * 8.5 + 1.0, -16, 2.85, rz=-90): screw("button", 3, 18, STEEL())


def vsensor():
    b = Board(30.8, 13.4, REDB, [(17.5, 2.2, 1.1), (17.5, 11.2, 1.1)]); b.term(.4, 1.6, 2, 5.08, "#2f9e58", 7.6, "left"); b.smd(12.0, 3.0, 3.2, 1.6, label="303"); b.smd(12.0, 8.6, 3.2, 1.6, label="752")
    b.pins(28.2, 4.16, 3, "v"); [b.say(t, 25.4, 4.16 + i * 2.54, 1.5) for i, t in enumerate(("S", "+", "-"))]; b.say("DC 0-25 V", 20.4, 6.8, 1.15, 90)


def acs712():
    b = Board(31, 13, BLUE, [(14.6, 1.6, 1.0), (14.6, 11.4, 1.0)]); b.term(.4, 1.4, 2, 5.08, "#2f9e58", 7.4, "left"); b.chip(12.4, 4.4, 4.9, 4.0, 4, "ACS712 30A"); b.smd(19.4, 3.0, 2.2, 1.2, "#b99a6b"); b.smd(19.4, 8.8, 2.2, 1.2, "#b99a6b"); b.smd(22.6, 5.6, .9, 1.8)
    b.pins(28.4, 3.96, 3, "v"); [b.say(t, 25.4, 3.96 + i * 2.54, 1.15) for i, t in enumerate(("VCC", "OUT", "GND"))]


def main_switch():
    s = mat("#c9ccd0", .22, 1)
    with at(0, 0, 11.4, ry=90, rz=0):                                          # button to the camera
        lathe([(0, -2.2), (6.6, -2.2), (6.9, -1.9), (6.9, 0), (0, 0)], s); tube(0, 0, -1.7, 8.6, 6.95, 1.0, mat("#5aa2ff", .3, emit=1.4), .1); lathe([(8.65, -1.2), (9.0, -2.0), (10.4, -2.0), (11.2, -1.0), (11.2, .6), (8.65, .6)], s, closed=True)
        _r = [(0, .6), (9.1, .6)]; z = .9
        while z < 21: _r += [(9.5, z), (9.5, z + .2), (8.95, z + .7)]; z += 1.0
        lathe(_r + [(9.0, 21.6), (0, 21.6)], s, smooth=20); o = plate([hexa(0, 0, 23.5), circle(0, 0, 9.2)], 9, 3.2, s, .2)
        cyl(0, 0, 21.6, 8.6, 7, BLK(), .3)
        for x, y, w in ((2.75, -5, 2.8), (2.75, 0, 2.8), (2.75, 5, 2.8), (-6.2, 0, 2.0), (6.7, 0, 2.0)): box(x - .3, y - w / 2, 28.4, .6, w, 7, BRASS(), .1)


def capacitor():
    with at(0, 0, 6.5, ry=90):
        m = mat("#23283a", .35, coat=.4); lathe([(0, 0), (6.0, 0), (6.5, .5), (6.5, 1.8), (6.15, 2.3), (6.5, 2.8), (6.5, 24.4), (6.0, 25), (5.4, 25), (0, 24.9)], m, 96); cyl(0, 0, 24.86, 5.3, .16, mat("#d5d8db", .3, 1), .05); cyl(0, 0, -.3, 5.5, .5, BLK(), .1)
        for s, L in ((-2.5, 17), (2.5, 21)): cyl(0, s, -L, .4, L, STEEL(), .05)
    with at(0, 0, 6.5): around("1500 uF", 6.5, 3.2, mat("#e9ecf2", .5), "x", 38, 14.2); around("16 V  105 C", 6.5, 2.2, mat("#e9ecf2", .5), "x", 10, 14.2)


def relay():
    b = Board(26.3, 33.2, "#14171a", [(2.4, 30.6, 1.3), (23.9, 30.6, 1.3)]); b.term(5.4, .6, 3, 5.08, "#2f74c0")
    box(4.0, -28.2, 1.6, 18.6, 15.0, 15.4, mat("#1f78cf", .35, coat=.2), .5)
    for t, v, z in (("RELAY", 17.6, 3.0), ("5VDC", 21.4, 2.2), ("10A 250VAC", 24.6, 1.8)): text(t, 13.3, -v, 17.02, z, mat("#dbe9f7", .6))
    b.pins(10.6, 31.4, 3); [b.say(t, 10.6 + i * 2.54, 29.3, 1.1) for i, t in enumerate(("S", "+", "-"))]; b.smd(3.6, 28.4, 1.8, 1.0)


def xt60pw():
    y = mat("#e8b61e", .38); g = GOLD()
    plate([[(0, 1.6), (1.6, 0), (15.4 - 1.6, 0), (15.4, 1.6), (15.4, 8.2), (0, 8.2)]], 0, .01, y)
    with at(0, 0, 0, rx=90):
        o = plate([[(0, 0), (15.6, 0), (15.6, 5.6), (13.2, 8.1), (2.4, 8.1), (0, 5.6)]], 0, 12, y, .3); c = plate([[(1.1, 1.1), (14.5, 1.1), (14.5, 5.2), (12.8, 7.0), (2.8, 7.0), (1.1, 5.2)]], 1.6, 14, y); cut(o, c)
        for x in (4.2, 11.4): cyl(x, 4.05, 1.0, 1.75, 9.6, g, .5)
        box(-1.2, 0, -5, 18, 8.1, 5, y, .5)
        for x in (4.2, 11.4): cyl(x, 4.05, -8, 1.2, 3.2, g, .2); box(x - .9, -4.6, -8.6, 1.8, 9.2, 1.4, g, .2)


def xt60_pair():
    y = mat("#e8b61e", .38); g = GOLD()
    for dx, male in ((0, True), (30, False)):
        with at(dx, 0, 0):
            box(0, 0, 0, 15.8, 16, 8.1, y, 1.2)
            with at(0, 0, 0, rx=90):
                if male:
                    for x in (4.3, 11.5): cyl(x, 4.05, 0, 1.75, 7.5, g, .4)
                else:
                    for x in (4.3, 11.5): cyl(x, 4.05, -.05, 2.3, .15, mat("#17181a", .8), 0)
            for x, c in ((4.3, "#c0241c"), (11.5, "#1b1b1c")): wire([(x, 15, 4), (x, 24, 4), (x + 1, 34, 3), (x + 2, 44, 2)], 1.9, mat(c, .4))


def receiver():
    b = Board(18.5, 11.5, DARK, t=1.0, r=.6); box(2.6, -11.0, 1.0, 5.8, 5.8, 1.1, mat("#c5c8cb", .3, 1), .2); box(11.4, -10.6, 1.0, 4.4, 5.2, .9, mat("#f1efe8", .35), .15); cyl(13.6, -8.0, 1.9, .8, .12, GOLD(), .02); b.chip(9.0, 7.6, 1.6, 1.6, 2, hh=.6)
    for i, n in enumerate(("TX", "RX", "5V", "GND")): b.pad(3.4 + i * 3.4, 1.6, .9, .45); b.say(n, 3.4 + i * 3.4, 3.35, 1.15)
    box(16.6, -6.0, 1.0, 1.2, 2.0, .8, mat("#f3f3f3", .3), .1)


def _plug_a(x, y):
    with at(x, y, 0): box(0, -7.6, 0, 30, 15.2, 7.6, BLK(), 1.6); o = box(-18.6, -6, 1.6, 19, 12, 4.5, STEEL(), .25); box(-18.62, -5.3, 3.9, 12, 10.6, 1.6, mat("#0c0c0c", .8), 0); box(-18.64, -5.3, 1.95, 10, 10.6, 1.9, WHITE(), .05); [box(-15, s, 6.08, 2.4, 2.2, .05, mat("#17181a", .8), 0) for s in (-4, 1.8)]


def usb_cable():
    _plug_a(0, 0)
    with at(3, -30, 0): box(0, -5.4, .4, 21, 10.8, 6.6, BLK(), 1.4); box(-5.6, -3.4, 2.5, 6, 6.8, 1.9, STEEL(), .3); box(-5.63, -2.7, 2.95, .1, 5.4, 1.0, mat("#0c0c0c", .8), 0)
    m = mat("#1d1d1f", .5); wire([(29, 0, 3.6), (40, 0, 3.2), (52, 1, 2.2), (72, 0, 2), (80, -14, 2), (72, -29, 2), (50, -31, 2.2), (34, -30, 3.2), (23, -30, 3.6)], 1.9, m)
    for x, y in ((30, 0), (24, -30)):
        with at(x, y, 3.7, ry=90): [cyl(0, 0, i * 1.9, 2.9 - i * .15, 1.2, BLK(), .3) for i in range(5)]


def _lead(y, r, col, L=62, strip=7, x=0):
    cyl_ = None
    with at(x, y, r, ry=90): cyl(0, 0, 0, r, L, mat(col, .4, coat=.2), .1); [cyl(r * .42 * math.cos(a), r * .42 * math.sin(a), L - 1, r * .3, strip, mat("#c98a4a", .3, 1), .05) for a in [i * math.pi / 3 for i in range(6)]]; cyl(0, 0, L - 1, r * .3, strip, mat("#c98a4a", .3, 1), .05)


def pins_wire():
    for i in range(12):
        x = i * 2.54
        with at(x, 0, 0): box(0, 0, 4, 2.5, 2.54, 2.54, BLK(), .3) if 0 else None
        with at(x, 0, 1.27, rx=90): box(0, -1.27, 0, 2.54, 2.54, 2.54, BLK(), .3); box(.95, -.32, -6.0, .64, .64, 11.6, GOLD(), .12)
        with at(x + 34, 4, 0): box(0, -8.5, 0, 2.54, 8.5, 2.54, BLK(), .2); box(.75, -8.53, .75, 1.04, .1, 1.04, mat("#d9b45a", .4, 1), 0); box(.95, 0, .95, .64, 3.2, .64, GOLD(), .1)
    for j, c in enumerate(("#c0241c", "#e2b400", "#2e7d32")):
        y = -14 - j * 4; wire([(12, y, 1.3), (22, y, 1.3), (34, y - 1.5, .7), (46, y + 1.5, .7), (54, y, 1.3), (62, y, 1.3)], .7, mat(c, .45)); [box(x, y - 1.27, 0, 14, 2.54, 2.54, BLK(), .2) for x in (-1, 60)]
    _lead(-31, 1.75, "#c0241c", 64); _lead(-37, .65, "#1b1b1c", 64)


def oled():
    b = Board(72, 43.5, "#0f1a2c", [(u, v, 1.4) for u in (2.6, 69.4) for v in (2.6, 40.9)]); box(5.7, -39.2, 1.6, 60.5, 34.6, 2.0, mat("#0a0b0d", .08, coat=.8), .15); box(8, -35, 3.61, 55.9, 28.4, .02, mat("#050607", .06, coat=1), 0)
    box(5.7, -39.2, 1.6, 60.5, 3.2, 2.02, mat("#1d1f22", .3), 0); plate([rrect(29, -28.5, 14, 16, 4)], 3.64, .02, mat("#ffffff", .4, emit=1.2))
    for i, n in enumerate(("GND", "VCC", "SCL", "SDA")): b.pad(32.2 + i * 2.54, 1.7, .8, .42); 


def battery():
    m = mat("#1a1a1c", .42, coat=.15); box(0, 0, 0, 74, 34, 30, m, 2.4)
    with at(0, 0, 0, rx=90): box(4, 4, 0, 66, 22, .06, mat("#26272b", .35, coat=.3), 0); text("4S LiPo", 37, 18.5, .08, 8, WHITE()); text("1500 mAh  14.8 V", 37, 9, .08, 5, mat("#e0a021", .5))
    text("4S LiPo  1500 mAh", 37, 17, 30.02, 6, WHITE())
    for y, c in ((20, "#c0241c"), (14, "#1b1b1c")): wire([(73, y, 22), (80, y, 23), (90, y - 3, 16), (94, y - 14, 5), (92, y - 26, 4), (86, y - 33, 4)], 1.9, mat(c, .4))
    with at(76, -21, 0, rz=0):
        box(0, -8, 0, 15.8, 16, 8.1, mat("#e8b61e", .38), 1.2); [cyl_r(4.3 + i * 7.2, -8, 4) for i in (0, 1)]
    wire([(73, 28, 24), (80, 28, 22), (88, 30, 10), (96, 26, 2), (104, 20, 1.5)], 1.2, mat("#e9e9e9", .5)); box(103, 14, 0, 7, 12, 5, WHITE(), .4)


def cyl_r(x, y, z):
    with at(x, y, z, rx=90): cyl(0, 0, -.2, 2.1, .6, mat("#5b4a1c", .5, 1), .1)


def max98357a():
    b = Board(19.4, 17.8, BLUE, [(2.2, 4.6, 1.1), (17.2, 4.6, 1.1)]); b.term(4.6, -1.2, 2, 5.0, "#2f74c0", 6.6); b.chip(8.0, 7.6, 3.2, 3.2, 4, "98357A", hh=.8); b.smd(12.8, 8.0, .9, 1.7, "#b99a6b"); b.smd(5.4, 8.0, .9, 1.7, "#b99a6b"); b.smd(14.6, 8.0, .9, 1.7)
    for i, n in enumerate(("LRC", "BCLK", "DIN", "GAIN", "SD", "GND", "VIN")): b.pad(2.08 + i * 2.54, 16.2, .85, .48); b.say(n, 2.08 + i * 2.54, 13.6, .95, 90)


def speaker():
    k = mat("#232325", .45); plate([rrect(0, 0, 31, 28, 3)] + [circle(x, y, 1.3) for x in (2.6, 28.4) for y in (14,)], 0, 3.2, k, .3); lathe([(0, 3.2), (13.2, 3.2), (13.2, 5.6), (12.4, 6.0), (11.4, 5.2), (10.6, 5.7), (9.6, 5.6), (7.6, 4.2), (5.6, 3.6), (5.6, 4.0), (4.6, 5.0), (0, 5.8)], mat("#3a3a3d", .55), 96, 15.5, 14, 0, 60)
    tube(15.5, 14, 3.2, 13.6, 12.6, 3.0, k, .2)
    for i, c in enumerate(("#c0241c", "#1b1b1c")): wire([(30, 8 - i * 2, 1.6), (36, 7 - i * 2, 1), (42, 0 - i * 1.5, .7), (36, -9 - i * 1.4, .7), (22, -10 - i * 1.4, .7), (12, -9 - i * 1.25, 1.2), (7, -9 - i * 1.25, 1.2)], .55, mat(c, .45))
    box(3, -11.6, 0, 5.0, 4.4, 3.2, WHITE(), .25); box(2.0, -11.0, .7, 1.1, 3.2, 1.8, WHITE(), .1)


def vl53l5cx():
    b = Board(26, 13, PURPLE, [(3.0, 6.5, 1.1), (23.0, 6.5, 1.1)]); box(9.8, -11.6, 1.6, 6.4, 3.0, 1.5, mat("#17181a", .3), .12); cyl(11.3, -10.1, 3.1, .75, .04, mat("#3c1d22", .1, coat=1), .01); cyl(14.5, -10.1, 3.1, .55, .04, mat("#22283c", .1, coat=1), .01)
    for i, n in enumerate(("VIN", "GND", "SCL", "SDA", "INT", "LPn")): b.pad(6.25 + i * 2.7, 1.6, .85, .48); b.say(n, 6.25 + i * 2.7, 3.5, 1.05)
    b.smd(7.0, 5.4, 1.7, .9, "#b99a6b"); b.smd(17.4, 5.4, 1.7, .9)


def fuse_holder():
    k = mat("#1f1f21", .5); box(0, -5.5, 0, 26, 11, 9, k, 1.6); box(-3, -4, 1.4, 4, 8, 6.2, k, 1); box(25, -4, 1.4, 4, 8, 6.2, k, 1)
    o = mat("#c8762a", .3, trans=.25, coat=.4); box(5.2, -2.7, 8.6, 15.6, 5.4, 6.6, o, .6); box(4, -2.2, 13.6, 18, 4.4, 2.6, o, .5); text("5", 13, 0, 16.22, 3.6, WHITE())
    for s in (-1, 1): x = 13 + s * 15.5; wire([(x, 0, 4.4), (x + s * 8, 0, 4), (x + s * 18, s * 2, 1.4), (x + s * 34, 0, 1.3)], 1.25, mat("#c0241c", .42))


def wire_18_22():
    _lead(0, 1.2, "#c0241c", 60); _lead(-6, 1.2, "#1b1b1c", 60); _lead(-12, .8, "#c0241c", 60); _lead(-17, .8, "#1b1b1c", 60)


def heat_shrink():
    k = mat("#1f1f21", .45)
    for y, r, L in ((0, 6.0, 46), (-12, 3.2, 46), (-19, 2.1, 46), (-25, 1.2, 46)):
        with at(0, y, r, ry=90): tube(0, 0, 0, r, r * .88, L, k, .05)


def braided_sleeve():
    """8 mm braided sleeve, 32 flat bundles over and under each other, with three wires through it."""
    k = mat("#26272b", .38, coat=.3); R, L, N, turns, n = 4.2, 54, 16, 1.6, 150
    path = lambda t: (t * L, 5.5 * math.sin(t * math.pi * 1.15), R + .7)
    for d in (1, -1):
        for i in range(N):
            for off in (-.33, 0, .33):
                pts = []
                for j in range(n + 1):
                    t = j / n; a = d * (2 * math.pi * turns * t) + 2 * math.pi * i / N; r = R + d * .17 * math.cos(N * 2 * math.pi * turns * t) + (.02 if not off else 0)
                    x, y, z = path(t); e = .001; q = path(t + e); h = math.atan2(q[1] - y, q[0] - x); b = a + off / R
                    pts.append((x - math.sin(h) * r * math.cos(b), y + math.cos(h) * r * math.cos(b), z + r * math.sin(b)))
                wire(pts, .17, k)
    for i, c in enumerate(("#c0241c", "#e2b400", "#f1f1f1")):
        y = (i - 1) * 2.1; h = math.cos(math.pi * 1.15); ye = path(1)[1]
        wire([(-15, y * 1.5, 1.0), (-7, y * 1.1, 2.6), (0, y, R + .7), (12, path(.22)[1] + y, R + .7), (27, path(.5)[1] + y, R + .7), (42, path(.78)[1] + y, R + .7), (54, ye + y, R + .7), (61, ye - 3.2 + y * 1.1, 2.6), (69, ye - 6.4 + y * 1.5, 1.0)], .9, mat(c, .45))


def servo_extension():
    """150 mm servo extension lead, drawn shorter: socket at one end, pins in a shroud at the other."""
    k = BLK(); box(-14, -3.9, 0, 14, 7.8, 2.7, k, .3); [box(-14.05, -3.0 + i * 2.54, .85, .1, .95, .95, mat("#d9b45a", .4, 1), 0) for i in range(3)]
    o = box(58, -4.6, 0, 16, 9.2, 4.2, k, .4); cut(o, box(64, -3.9, .7, 12, 7.8, 2.8, k, 0)); [box(63, -2.86 + i * 2.54, 1.75, 10, .64, .64, GOLD(), .1) for i in range(3)]
    for i, c in enumerate(("#5a3218", "#c0241c", "#e07b1a")):
        y = (i - 1) * 1.55; wire([(-1, (i - 1) * 2.3, 1.4), (6, y, 1.0), (18, y + 5, .85), (30, y, .85), (42, y - 5, .85), (52, y, 1.2), (59, (i - 1) * 2.3, 2.0)], .8, mat(c, .45))


def threadlocker():
    r = mat("#b3201c", .35, coat=.25); lathe([(0, 0), (9.4, 0), (10.5, 1.1), (10.5, 34), (9.4, 37.5), (5.2, 40), (5.2, 42), (0, 42)], r, 96); lathe([(0, 42), (5.0, 42), (5.0, 46), (3.6, 47), (1.3, 63), (1.0, 64), (0, 64)], mat("#f1f1ef", .4), 64)
    o = lathe([(10.55, 7), (10.6, 7), (10.6, 30), (10.55, 30)], mat("#f4f4f2", .45), 96, closed=True)
    for t, z, s in (("242", 21, 7.2), ("THREADLOCKER", 13, 2.0)): around(t, 10.62, s, mat("#1d3f8f", .5), "z", AZ, z)


def strap():
    m = mat("#2a2a2d", .95, noise=.8); n = 60; pts = []
    for i in range(n + 1): a = math.radians(-60 + 380 * i / n); r = 19 + 2.2 * i / n; pts.append((r * math.cos(a), r * math.sin(a) * .82))
    e = pts[-1]; q = pts[-2]; d = (e[0] - q[0], e[1] - q[1]); k = math.hypot(*d); pts += [(e[0] + d[0] / k * t, e[1] + d[1] / k * t) for t in (4, 8, 13, 18)]
    bm = bmesh.new(); W_ = 20; rows = []
    for i, p in enumerate(pts):
        a = pts[max(i - 1, 0)]; b = pts[min(i + 1, len(pts) - 1)]; t = (b[0] - a[0], b[1] - a[1]); L = math.hypot(*t); nx, ny = -t[1] / L * .8, t[0] / L * .8; rows.append([bm.verts.new((p[0] + s * nx, p[1] + s * ny, z)) for s, z in ((-1, 0), (1, 0), (1, W_), (-1, W_))])
    for a, b in zip(rows, rows[1:]): [bm.faces.new((a[i], a[(i + 1) % 4], b[(i + 1) % 4], b[i])) for i in range(4)]
    bm.faces.new(rows[0]); bm.faces.new(rows[-1]); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); add(_mesh(bm), m, 40)


def cable_ties():
    k = mat("#1f1f21", .42)
    for i in range(5):
        with at(0, -i * 7.5, 0, rz=(-3, 2, -1, 3, -2)[i]):
            box(0, -1.25, .2, 88, 2.5, 1.1, k, .2); box(-4.6, -2.3, 0, 4.8, 4.6, 3.6, k, .5); box(-3.4, -1.3, 3.55, 2.4, 2.6, .1, mat("#080808", .9), 0); plate([[(88, -1.25), (98, -.6), (98, .6), (88, 1.25)]], .3, .8, k)
            for j in range(48): box(6 + j * 1.5, -.95, 1.28, .5, 1.9, .16, k, .04)


MODULES = {
    "ds3240": (lambda: ds("#b3123f", "#b3123f", "40 Kg", "DS3240  DIGITAL SERVO"), 34), "ds3230": (lambda: ds("#1c1c1e", "#c2281f", "DS3230", "30 Kg  DIGITAL SERVO"), 34),
    "pcb": (pcb, 48), "esp32": (esp32, 42), "pca9685": (pca9685, 42), "szbk07": (szbk07, 48), "nylon_set": (nylon_set, 48), "vsensor": (vsensor, 40), "acs712": (acs712, 40), "main_switch": (main_switch, 28), "capacitor": (capacitor, 32), "relay": (relay, 42),
    "xt60pw": (xt60pw, 34), "xt60_pair": (xt60_pair, 40), "receiver": (receiver, 44), "usb_cable": (usb_cable, 44), "pins_wire": (pins_wire, 44), "oled": (oled, 46), "battery": (battery, 34), "max98357a": (max98357a, 44), "speaker": (speaker, 44), "vl53l5cx": (vl53l5cx, 44), 
    "fuse_holder": (fuse_holder, 36), "threadlocker": (threadlocker, 18), "strap": (strap, 34), "cable_ties": (cable_ties, 44),
    "wire_18_22": (wire_18_22, 42), "heat_shrink": (heat_shrink, 42), "braided_sleeve": (braided_sleeve, 40), "servo_extension": (servo_extension, 44)}
