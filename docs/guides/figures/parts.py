"""Drawings of the real modules, to scale, seen from their parts side. Every function returns the place of its pins.

art(svg, name, x, y, k, rot) draws a part with its top left corner at x, y; k = drawing units per mm; rot = quarter turns clockwise.
"""
import math
from svgkit import *

BLUEPCB, GREENPCB, DARKPCB, PURPLE, REDPCB = "#cfdcf0", "#d3e6d3", "#dcdcdc", "#e2d8ec", "#f0d5d2"
POT, BRASS, METAL, BLACK, CAN = "#2d6cd2", "#e3c25a", "#cfcfcf", "#3a3a3a", "#ececec"


class Part:
    def __init__(s, svg, w, h, x, y, k, rot=0): s.g, s.w, s.h, s.x, s.y, s.k, s.rot, s.pins = svg, w, h, x, y, k, rot % 4, {}
    def at(s, u, v):
        u, v = [(u, v), (s.h - v, u), (s.w - u, s.h - v), (v, s.w - u)][s.rot]
        return s.x + u * s.k, s.y + v * s.k
    def r(s, u, v, w, h, fill="#fff", sw=1.1, rx=0, stroke="#111"):
        a, b = s.at(u, v), s.at(u + w, v + h)
        s.g.rect(min(a[0], b[0]), min(a[1], b[1]), abs(a[0] - b[0]), abs(a[1] - b[1]), fill, stroke, sw, rx=round(rx * s.k, 1))
    def c(s, u, v, r, fill="#fff", sw=1.1, stroke="#111"): s.g.circle(*s.at(u, v), round(r * s.k, 2), fill, stroke, sw)
    def l(s, pts, sw=1.0, stroke="#111", fill="none"): s.g.line([s.at(*p) for p in pts], stroke, sw, fill=fill)
    def t(s, u, v, t, mm=1.8, fill="#222", weight="normal", turn=0, anchor="middle"):
        x, y = s.at(u, v); a = (turn + (90 if s.rot % 2 else 0)) % 180; z = mm * s.k
        if z < 7: return
        a = a or None
        s.g.text(x - (z * .35 if a else 0) * (-1 if a else 1) * 0, y + (z * .35), t, round(z, 1), anchor, weight, fill, rot=a)
    # --- small things
    def hole(s, u, v, r=1.5): s.c(u, v, r, "#fff", .9, "#555")
    def chip(s, u, v, w, h, n=0, side="h"):
        for i in range(n):
            if side == "h": x = u + (i + .5) * w / n; s.r(x - w / n * .22, v - .7, w / n * .44, h + 1.4, METAL, .5)
            else: y = v + (i + .5) * h / n; s.r(u - .7, y - h / n * .22, w + 1.4, h / n * .44, METAL, .5)
        s.r(u, v, w, h, BLACK, .9); s.c(u + min(w, h) * .2, v + min(w, h) * .2, min(w, h) * .07, "#999", .4)
    def pot(s, u, v, w=9.5, h=4.8, screw="r"):
        """Blue multi-turn trimmer with its brass screw."""
        s.r(u, v, w, h, POT, 1.3, .3)
        cx = u + (w - 1.6 if screw == "r" else 1.6); s.c(cx, v + h / 2, 1.15, BRASS, .9); s.l([(cx - .8, v + h / 2), (cx + .8, v + h / 2)], 1.1)
        s.pins["_screw"] = s.at(cx, v + h / 2)
    def ecap(s, u, v, r): s.c(u, v, r, CAN, 1.1); a = [(u + r * math.cos(x), v + r * math.sin(x)) for x in [math.radians(110 + 14 * i) for i in range(11)]]; s.l(a + [a[0]], .6, fill="#333"); s.c(u, v, r * .62, CAN, .5, "#999")
    def toroid(s, u, v, r):
        s.c(u, v, r, "#4a4f57", 1.1)
        for i in range(20):
            a = i * math.pi / 10; s.l([(u + r * .45 * math.cos(a), v + r * .45 * math.sin(a)), (u + r * 1.05 * math.cos(a + .1), v + r * 1.05 * math.sin(a + .1))], max(1.4, r * s.k * .13), "#b9783d")
        s.c(u, v, r * .42, "#fff", 1.0)
    def sink(s, u, v, w, h, n=7):
        s.r(u, v, w, h, "#555b63", 1.1)
        for i in range(1, n): y = v + i * h / n; s.l([(u, y), (u + w, y)], .8, "#a9aeb5")
    def terminal(s, u, v, n, pitch, names, kinds, side, col="#7fb98a", d=None, vertical=True):
        """Screw terminal block; names run down (vertical) or across."""
        d = d or 7.5; L = n * pitch
        s.r(u, v, *((d, L) if vertical else (L, d)), col, 1.2)
        for i, (n_, k) in enumerate(zip(names, kinds)):
            p = (u + d / 2, v + (i + .5) * pitch) if vertical else (u + (i + .5) * pitch, v + d / 2)
            s.c(*p, min(pitch, d) * .32, METAL, .9); s.l([(p[0] - .9, p[1] - .5), (p[0] + .9, p[1] + .5)], 1.0)
            if n_: s.pins[n_] = s.at(*p)
    def pin(s, name, u, v, kind="sig", r=.8, label=None, side=None, mm=1.7):
        x, y = s.at(u, v); s.pins[name] = (x, y)
        s.c(u, v, r, COL.get(kind, "#fff") if kind != "nc" else "#fff", .9); s.c(u, v, r * .38, "#fff", .5)
        if label:
            q = {"r": (1.5, 0, "start"), "l": (-1.5, 0, "end"), "u": (0, -1.9, "middle"), "d": (0, 1.9, "middle")}[side]
            z = max(mm * s.k, 7)
            X, Y = s.at(u + q[0], v + q[1]); an = q[2]
            if s.rot == 2 and an != "middle": an = {"start": "end", "end": "start"}[an]
            if s.rot % 2:
                s.g.text(X + z * .35, Y, label, round(z, 1), an, "bold", "#222", rot=90 if s.rot == 1 else -90)
            else: s.g.text(X, Y + z * .35, label, round(z, 1), an, "bold", "#222")


def lm2596(p):
    p.r(0, 0, p.w, p.h, BLUEPCB, 1.5, .4)                                              # 43.2 x 20.8, input end left
    p.hole(6.5, 17.9, 1.5); p.hole(36.7, 2.9, 1.5)
    p.ecap(9.0, 9.0, 4.1); p.ecap(35.0, 12.2, 4.1)
    p.r(14.6, 9.6, 10, 8.8, METAL, .9); p.r(15.1, 6.8, 9, 6.2, BLACK, .9)
    for i in range(5): p.r(15.9 + i * 1.7, 4.4, .8, 2.4, METAL, .5)
    p.r(25.8, 8.2, 5.0, 10.6, "#666", 1.0, .8); p.t(28.3, 13.4, "330", 2.0, "#fff")
    p.pot(21.6, 1.0, 9.6, 4.6, "l")
    for n, u, v, k in (("IN+", 1.8, 1.8, "v65"), ("IN-", 1.8, 19.0, "gnd"), ("OUT+", 41.4, 1.8, "v5"), ("OUT-", 41.4, 19.0, "gnd")): p.pin(n, u, v, k, 1.0)


def szbk07(p):
    p.r(0, 0, p.w, p.h, "#d5dbd5", 1.6, .5)                                            # 60 x 45.6, input left, output right
    for u in (2.9, 57.1):
        for v in (3.0, 42.6): p.hole(u, v, 1.6)
    p.sink(13.2, 3.0, 13.6, 24, 9); p.sink(44.2, 20.0, 10.2, 22.6, 9)
    p.toroid(35.4, 14.2, 7.4)
    p.ecap(18.6, 35.0, 5.0); p.ecap(29.6, 35.0, 5.0); p.ecap(38.6, 27.2, 3.4)
    p.pot(32.8, 38.6, 9.8, 4.8, "r")
    p.chip(46.6, 5.0, 5.0, 4.0, 4)


def esp32(p):
    p.r(0, 0, p.w, p.h, DARKPCB, 1.5, .5)                                              # 28.2 x 54.4, USB at the top
    p.r(10.3, -1.0, 7.6, 5.8, METAL, 1.1, .4); p.r(3.8, 2.0, 3.4, 3.4, METAL, .8); p.c(5.5, 3.7, 1.0, BLACK, .6); p.r(21, 2.0, 3.4, 3.4, METAL, .8); p.c(22.7, 3.7, 1.0, BLACK, .6)
    p.chip(11.2, 11.0, 5.0, 5.0, 6); p.chip(5.0, 9.2, 4.6, 3.6, 3)
    p.r(5.1, 28.4, 18, 25.5, "#f2f2f2", 1.2); p.r(6.3, 29.4, 15.6, 17.6, METAL, 1.1, .4); p.t(14.1, 38.4, "ESP32", 2.6, weight="bold")
    p.l([(7, 52.6), (7, 48.6), (9.4, 48.6), (9.4, 52.0), (11.8, 52.0), (11.8, 48.6), (14.2, 48.6), (14.2, 52.0), (16.6, 52.0), (16.6, 48.6), (21, 48.6), (21, 52.6)], 1.6, "#8a6a2f")


def pca9685(p):
    p.r(0, 0, p.w, p.h, BLUEPCB, 1.5, .8)                                              # 62.5 x 25.4, servo plugs at the bottom
    for u in (3.2, 59.3):
        for v in (3.2, 22.2): p.hole(u, v, 1.3)
    p.chip(14.6, 5.4, 7.0, 3.4, 9)
    p.terminal(26.2, -1.6, 2, 5.0, ("V+ terminal", "GND terminal"), ("v65", "gnd"), "u", "#79a7dd", 7.6, False)
    p.t(28.7, 7.4, "V+", 1.7, weight="bold"); p.t(33.7, 7.4, "GND", 1.7, weight="bold")
    for c in range(16):
        u = chx(c)
        for v, kd, n in ((15.6, "sig", "PWM"), (18.15, "v65", "V+"), (20.7, "gnd", "GND")):
            p.r(u - 1.1, v - 1.1, 2.2, 2.2, {"sig": "#f0d264", "v65": "#d9584f", "gnd": BLACK}[kd], .7); p.c(u, v, .42, METAL, .4); p.pins[f"{c}.{n}"] = p.at(u, v)
        p.t(u, 13.5, str(c), 1.6)


def chx(c): return 9.0 + c * 2.54 + (c // 4) * 2.2


def acs712(p):
    p.r(0, 0, p.w, p.h, BLUEPCB, 1.4, .4)                                              # 31 x 13
    p.terminal(.6, 1.4, 2, 5.08, ("IN+", "IN-"), ("bat", "bat"), "l", "#8fc79a", 7.4)
    p.chip(12.4, 4.4, 4.9, 4.0, 4); p.r(20.2, 3.0, 2.6, 1.4, "#c9b48c", .6); p.r(20.2, 8.6, 2.6, 1.4, "#c9b48c", .6); p.t(14.8, 11.0, "ACS712 30A", 1.5)
    p.r(26.2, 2.6, 2.6, 7.8, BLACK, .9)


def vsensor(p):
    p.r(0, 0, p.w, p.h, REDPCB, 1.4, .4)                                               # 30.8 x 10.4
    p.terminal(.8, .2, 2, 5.0, ("GND in", "VIN"), ("gnd", "bat"), "l", "#8fc79a", 7.6)
    p.r(13, 2.6, 3.4, 1.8, BLACK, .7); p.t(14.7, 3.5, "303", 1.2, "#fff"); p.r(13, 6.4, 3.4, 1.8, BLACK, .7); p.t(14.7, 7.3, "752", 1.2, "#fff")


def relay(p):
    p.r(0, 0, p.w, p.h, REDPCB, 1.4, .4)                                               # 26.3 x 33.2, contacts at the top
    for u in (2.4, 23.9): p.hole(u, 30.6, 1.3)
    p.terminal(5.4, .6, 3, 5.08, ("NC", "COM", "NO"), ("nc", "v65", "v65"), "u", "#79a7dd", 7.6, False)
    p.r(5.0, 9.2, 15.6, 15.6, "#3b74c4", 1.2, .4); p.t(12.8, 14.6, "RELAY", 2.4, "#fff", "bold"); p.t(12.8, 18.4, "5 V", 2.2, "#fff")


def xt60(p):
    p.r(0, 3.6, 5, 8.2, "#f2cf54", 1.2, .6); p.r(4.6, 0, p.w - 4.6, p.h, "#f2cf54", 1.4, 1.0); p.t(9.0, 7.7, "XT60", 2.2, turn=90)


def capacitor(p):
    """1500 uF, lying down, legs to the left."""
    p.l([(-5.5, p.h / 2 - 2.1), (0, p.h / 2 - 2.1)], 2.2, "#888"); p.l([(-5.5, p.h / 2 + 2.1), (0, p.h / 2 + 2.1)], 2.2, "#888")
    p.r(0, 0, p.w, p.h, "#4a5160", 1.3, 1.2); p.r(0, p.h * .68, p.w, p.h * .2, "#f4f4f4", .5)
    for i in range(4): p.t(4 + i * 5.4, p.h * .78, "-", 3.0, "#111", "bold")
    p.t(p.w * .56, p.h * .22, "1500 uF", 2.7, "#fff", "bold"); p.t(p.w * .56, p.h * .48, "16 V", 2.4, "#fff")
    p.pins["+"] = p.at(-5.5, p.h / 2 - 2.1); p.pins["-"] = p.at(-5.5, p.h / 2 + 2.1)


def capstand(p):
    """1500 uF, standing, seen from above. The pale side is minus."""
    p.c(6.25, 6.25, 6.25, "#4a5160", 1.4); a = [(6.25 + 6.25 * math.cos(math.radians(d)), 6.25 + 6.25 * math.sin(math.radians(d))) for d in range(-42, 43, 6)]
    p.l(a + [a[0]], .8, fill="#f4f4f4"); p.c(6.25, 6.25, 4.3, "#c9ccd2", .9); p.t(5.6, 5.0, "1500", 2.0, weight="bold"); p.t(5.6, 7.5, "uF", 2.0, weight="bold"); p.t(11.6, 6.25, "-", 3.2, weight="bold")


def resistor(p):
    bands = p.arg; p.l([(-6, 1.3), (p.w + 6, 1.3)], 1.8, "#888"); p.r(0, 0, p.w, p.h, "#a9cfe6", 1.1, 1.0)
    for i, b in enumerate(bands): p.r(1.0 + i * 1.05, .06, .55, p.h - .12, b, .1, stroke="none")
    p.pins["1"] = p.at(-6, 1.3); p.pins["2"] = p.at(p.w + 6, 1.3)


def ceramic(p):
    p.l([(1.2, 3), (1.2, 9)], 1.8, "#888"); p.l([(3.8, 3), (3.8, 9)], 1.8, "#888"); p.c(2.5, 2.3, 2.6, "#d9a55b", 1.1); p.t(2.5, 2.3, "104", 1.6); p.pins["1"] = p.at(1.2, 9); p.pins["2"] = p.at(3.8, 9)


def battery(p):
    p.r(0, 0, p.w, p.h, "#4b4b4b", 1.5, 1.6); p.r(p.w * .12, p.h * .2, p.w * .76, p.h * .6, "#e9e9e9", .8, .8)
    p.t(p.w / 2, p.h * .38, "4S LiPo", 5.0, weight="bold"); p.t(p.w / 2, p.h * .62, "14.8 V  1500 mAh", 3.2)


def xtplug(p):
    """Battery side plug, contacts to the right."""
    p.r(0, 0, p.w, p.h, "#f2cf54", 1.3, 1.0); p.t(p.w / 2, p.h / 2, "XT60", 2.6, turn=90); p.pins["+"] = p.at(0, 4.2); p.pins["-"] = p.at(0, 11.4)


def switchback(p):
    """19 mm panel switch from behind: five terminals."""
    c = p.w / 2; p.c(c, c, c, METAL, 1.4); a = [(c + (c - .9) * math.cos(math.radians(60 * i)), c + (c - .9) * math.sin(math.radians(60 * i))) for i in range(6)]; p.l(a + [a[0]], .8, "#777"); p.c(c, c, 9.2, "#e9e9e9", 1.1)
    for n, u, v, k in (("NC", 2.75, -5, "nc"), ("NO", 2.75, 0, "bat"), ("C", 2.75, 5, "bat"), ("LED+", 6.5, 0, "sig"), ("LED-", -6.5, 0, "gnd")):
        w, h = 1.0, 3.0
        p.r(c + u - w / 2, c + v - h / 2, w, h, COL[k] if k != "nc" else "#fff", 1.0); p.pins[n] = p.at(c + u, c + v)


def switchfront(p):
    c = p.w / 2; p.c(c, c, c, METAL, 1.4); p.c(c, c, c * .78, "#e6e6e6", 1.0); p.c(c, c, c * .6, "#7fb2ea", 1.0); p.c(c, c, c * .48, METAL, 1.0)


def s13(p):
    p.r(0, 0, p.w, p.h, GREENPCB, 1.5, .4)                                             # 22.9 x 22.9
    p.hole(2.3, 20.6, 1.1); p.hole(20.6, 2.3, 1.1)
    p.r(7.4, 8.2, 8.0, 8.0, "#666", 1.1, .8); p.t(11.4, 12.2, "1R5", 2.4, "#fff"); p.chip(9.8, 2.0, 3.6, 3.0, 4)
    for u in (4.6, 8.6, 12.6): p.r(u, 18.2, 2.6, 1.8, "#c9b48c", .6)
    for n, v, kd in (("VIN", 3.6, "v65"), ("GND in", 7.6, "gnd")): p.pin(n, 2.0, v, kd, 1.0)
    for n, v, kd in (("VOUT", 15.0, "acc"), ("GND", 19.0, "gnd")): p.pin(n, 20.9, v, kd, 1.0)
    p.t(5.4, 3.6, "VIN", 1.7, weight="bold"); p.t(5.0, 7.6, "GND", 1.5, weight="bold")
    p.t(17.4, 13.0, "VOUT", 1.5, weight="bold"); p.t(17.6, 19.0, "GND", 1.5, weight="bold")


def fuse(p):
    p.r(0, 0, p.w, p.h, BLACK, 1.3, 1.6); p.r(p.w * .28, 1.2, p.w * .44, p.h - 2.4, "#d9a06a", 1.0, .5); p.t(p.w / 2, p.h / 2, p.arg, 3.4, weight="bold")
    p.pins["in"] = p.at(0, p.h / 2); p.pins["out"] = p.at(p.w, p.h / 2)


def lever(p):
    """5-way lever connector. Wires enter at the bottom."""
    p.r(0, 0, p.w, p.h, "#eeeeee", 1.3, .8)
    for i in range(5): u = 1.9 + i * 5.2; p.r(u, 1.4, 4.2, p.h * .62, "#f08a24", 1.0, .5); p.r(u + .7, p.h - 4.6, 2.8, 3.0, "#fff", .8); p.pins[str(i + 1)] = p.at(u + 2.1, p.h)


def amp(p):
    p.r(0, 0, p.w, p.h, BLUEPCB, 1.4, .5)                                              # 19.4 x 17.8, pins at the bottom, speaker at the top
    p.terminal(4.4, -1.2, 2, 5.0, ("OUT+", "OUT-"), ("audio", "audio"), "u", "#79a7dd", 6.6, False); p.chip(8.0, 7.4, 3.2, 3.2, 4)
    p.t(6.9, 6.3, "+", 2.2, weight="bold"); p.t(11.9, 6.3, "-", 2.2, weight="bold")
    for i, (n, kd) in enumerate((("LRC", "audio"), ("BCLK", "audio"), ("DIN", "audio"), ("GAIN", "nc"), ("SD", "nc"), ("GND", "gnd"), ("VIN", "acc"))):
        u = 2.08 + i * 2.54; p.pin(n, u, 16.2, kd, .8); X, Y = p.at(u, 14.6)
        if 1.5 * p.k > 6.5 and p.arg != "bare": p.g.text(X + 1.5 * p.k * .35, Y, n, round(1.5 * p.k, 1), "start", "bold", "#222", rot=-90)


def speaker(p):
    p.r(0, 0, p.w, p.h, "#d9d9d9", 1.4, 1.5); a = min(p.w, p.h); p.c(p.w / 2, p.h / 2, a * .42, "#8a8a8a", 1.1); p.c(p.w / 2, p.h / 2, a * .32, "#b5b5b5", .8); p.c(p.w / 2, p.h / 2, a * .15, "#6f6f6f", .8)
    p.pin("+", p.w - 1.8, p.h * .34, "audio", .9); p.pin("-", p.w - 1.8, p.h * .66, "audio", .9)


def mg90(p):
    p.r(-4.6, 6.0, p.w + 9.2, 2.4, "#6fa3dc", 1.1); p.r(0, 0, p.w, p.h, "#8dbbe8", 1.3, .4); p.r(1.5, -3.6, 11.5, 3.6, "#8dbbe8", 1.1, .5); p.r(5.2, -6.4, 4.2, 2.8, "#f1f1f1", 1.0)
    p.t(p.w / 2, p.h * .62, "MG90S", 3.4, weight="bold")
    p.pins["lead"] = p.at(p.w, p.h - 2.6)


def servo(p):
    p.r(-6, 9, p.w + 12, 2.6, "#5a5a5a", 1.0); p.r(0, 0, p.w, p.h, "#4d4d4d", 1.3, .6); p.r(5, -4.4, 8, 4.4, METAL, 1.0, .4); p.r(2.6, p.h * .42, p.w - 5.2, p.h * .42, "#f3f3f3", .8)
    p.t(p.w / 2, p.h * .63, p.arg or "servo", 6.2, weight="bold"); p.pins["lead"] = p.at(p.w / 2, p.h)


def gy521(p):
    p.r(0, 0, p.w, p.h, BLUEPCB, 1.4, .5)                                              # 21 x 16, pins on the left edge in the head
    for u in (3.2, 17.8): p.hole(u, 2.6 + .3, 1.5)
    p.chip(8.6, 4.4, 4.0, 4.0, 5)
    for i, (n, kd) in enumerate((("VCC", "v33"), ("GND", "gnd"), ("SCL", "sig"), ("SDA", "sig"), ("XDA", "nc"), ("XCL", "nc"), ("AD0", "nc"), ("INT", "nc"))):
        u = 1.6 + i * 2.54; p.pin(n, u, 14.4, kd, .8); X, Y = p.at(u, 12.9)
        if 1.4 * p.k > 6.5 and p.rot == 0: p.g.text(X + 1.4 * p.k * .35, Y, n, round(1.4 * p.k, 1), "start", "bold", "#222", rot=-90)


def oled(p):
    p.r(0, 0, p.w, p.h, "#d5d9e0", 1.4, .6)                                            # 72 x 43.5, front
    p.r(5.7, 4.6, 60.5, 34.6, "#2a2a2a", 1.1); p.r(8, 6.6, 55.9, 28.4, "#111", .8)
    c = (p.w / 2, 20.6); p.r(c[0] - 7, c[1] - 8, 14, 16, "#f4f4f4", 0, 4.0, "none")
    for u in (2.6, p.w - 2.6):
        for v in (2.6, p.h - 2.6): p.hole(u, v, 1.4)
    for i, (n, kd) in enumerate((("GND", "gnd"), ("VCC", "v33"), ("SCL", "sig"), ("SDA", "sig"))): p.pin(n, p.w / 2 - 3.81 + i * 2.54, 41.6 if p.arg == "b" else 2.0, kd, .85)


def tof(p):
    p.r(0, 0, p.w, p.h, PURPLE, 1.4, .5)                                               # 13 x 26
    for v in (3.0, 23.0): p.hole(p.w / 2, v, 1.1)
    p.r(6.2, 9.8, 6.0, 3.4, "#2f2f2f", 1.0); p.r(6.8, 10.5, 1.8, 2.0, "#8a4a4a", .6); p.r(9.6, 10.5, 1.8, 2.0, "#444c5a", .6)
    for i, (n, kd) in enumerate((("VIN", "v33"), ("GND", "gnd"), ("SCL", "sig"), ("SDA", "sig"), ("INT", "sig"), ("LPn", "sig"))): p.pin(n, 1.5, 5.6 + i * 2.7, kd, .8)


def receiver(p):
    p.r(0, 0, p.w, p.h, DARKPCB, 1.4, .4)                                              # 11.5 x 18.5, pads on the left
    p.r(4.2, 2.6, 6, 6, METAL, 1.0, .3); p.r(4.6, 11.6, 5.2, 4.2, "#f0f0f0", .9); p.c(7.2, 13.7, 1.1, BRASS, .7)
    for i, (n, kd) in enumerate((("TX", "sig"), ("RX", "sig"), ("5V", "v5"), ("GND", "gnd"))): p.pin(n, 1.6, 3.4 + i * 3.4, kd, .9)


def meter(p):
    """Multimeter. arg = the reading."""
    p.r(0, 0, p.w, p.h, "#f0c419", 1.6, 5); p.r(3, 3, p.w - 6, p.h - 6, "#4a4a4a", 1.1, 3.6); p.r(8, 9, p.w - 16, 21, "#dfe8d8", 1.2, 1)
    p.t(p.w / 2 - 3, 19.8, p.arg, 14, "#111", "bold"); p.t(p.w - 13, 25.5, "V", 6, "#111", "bold")
    c = (p.w / 2, 53); p.c(*c, 14, "#2e2e2e", 1.2, "#ddd"); p.r(c[0] - 2, c[1] - 13, 4, 26, "#777", .8, 1.5); p.l([(c[0], c[1] - 12), (c[0], c[1] - 5)], 2.4, "#fff")
    p.t(c[0], 35.2, "DC volts", 5.2, "#fff")
    p.c(p.w * .36, p.h - 13, 3.6, "#111", 1.1, "#ddd"); p.c(p.w * .7, p.h - 13, 3.6, "#b3261e", 1.1, "#ddd"); p.t(p.w * .36, p.h - 21, "COM", 4.4, "#fff"); p.t(p.w * .7, p.h - 21, "V", 4.4, "#fff")
    p.pins["-"] = p.at(p.w * .36, p.h - 13); p.pins["+"] = p.at(p.w * .7, p.h - 13)


def bench(p):
    p.r(0, 0, p.w, p.h, "#e4e4e4", 1.6, 2); p.t(p.w / 2, 7, "Bench supply", 5, weight="bold")
    v, a = p.arg.split("|")
    for i, (x, u) in enumerate(((v, "V"), (a, "A"))): p.r(6, 13 + i * 17, 38, 13.5, "#1d1d1d", 1.0, .8); p.t(22, 19.8 + i * 17, x, 10, "#ff6a5a", "bold"); p.t(39, 21 + i * 17, u, 6, "#fff"); p.c(p.w - 13, 19.8 + i * 17, 5.4, "#8a8a8a", 1.0); p.l([(p.w - 13, 19.8 + i * 17), (p.w - 13, 15 + i * 17)], 1.6, "#fff")
    p.c(p.w * .32, p.h - 8, 3.8, "#111", 1.2); p.c(p.w * .68, p.h - 8, 3.8, "#b3261e", 1.2); p.pins["-"] = p.at(p.w * .32, p.h - 8); p.pins["+"] = p.at(p.w * .68, p.h - 8)


SIZE = {"capstand": (12.5, 12.5), "lm2596": (43.2, 20.8), "szbk07": (60, 45.6), "esp32": (28.2, 54.4), "pca9685": (62.5, 25.4), "acs712": (31, 13), "vsensor": (30.8, 10.4), "relay": (26.3, 33.2), "xt60": (18, 15.4), "capacitor": (25, 13), "resistor": (6.4, 2.6),
        "ceramic": (5, 9), "battery": (74, 34), "xtplug": (16, 15.6), "switchback": (22, 22), "switchfront": (22, 22), "s13": (22.9, 22.9), "fuse": (26, 11), "lever": (29, 18.5), "amp": (19.4, 17.8), "speaker": (31, 28),
        "mg90": (22.8, 22), "servo": (40, 38), "gy521": (21, 16), "oled": (72, 43.5), "tof": (13, 26), "receiver": (11.5, 18.5), "meter": (62, 100), "bench": (70, 64)}


def art(svg, name, x, y, k, rot=0, arg="", dim=1.0):
    w, h = SIZE[name]; p = Part(svg, w, h, x, y, k, rot); p.arg = arg
    svg.add(f'<g class="part" data-part="{name}"' + (f' opacity="{dim}"' if dim < 1 else "") + ">"); globals()[name](p); svg.add("</g>")
    p.box = (x, y, x + (h if rot % 2 else w) * k, y + (w if rot % 2 else h) * k); return p


def probe(s, x, y, kind, frm, bend=None):
    """Meter probe with its tip at x, y and its lead back to the meter."""
    c = "#b3261e" if kind == "+" else "#111"; d = 1 if frm[0] >= x else -1
    s.line([(x, y), (x + d * 16, y - 16)], "#777", 2.4); s.line([(x + d * 16, y - 16), (x + d * 58, y - 58)], c, 9); s.line([(x + d * 58, y - 58), (x + d * 66, y - 66)], c, 4)
    a = (x + d * 66, y - 66); s.path(f"M{a[0]:.1f},{a[1]:.1f} C{a[0] + d * 40:.1f},{a[1] - 40:.1f} {frm[0]:.1f},{frm[1] + 90:.1f} {frm[0]:.1f},{frm[1]:.1f}", c, 3)


if __name__ == "__main__":
    s = Svg("zz_parts", 1000, 900, "parts"); x = y = 14; rowh = 0
    for n, (w, h) in SIZE.items():
        k = 1.2 if n in ("meter", "bench") else 2.0 if n in ("oled", "battery") else 4
        if x + w * k + 50 > 1000: x = 14; y += rowh + 40; rowh = 0
        art(s, n, x + 24, y + 26, k, arg={"resistor": ["#1559a8", "#888", "#111", "#7a4a20", "#7a4a20"], "meter": "6.50", "bench": "15.0|0.50"}.get(n, "")); s.text(x + 24, y + 14, n, 11); x += w * k + 50; rowh = max(rowh, h * k + 26)
    s.h = int(y + rowh + 30); s.save()
