"""Screws, nuts, tubes and small parts, from their dimensions in the parts list."""
from kit import *


def _thread(d, z0, z1, m, p=None):
    p = p or {3: .5, 2.5: .45, 2: .4}[d]; ro, ri = d / 2, d / 2 - .6 * p; pr = [(0, z0), (ri, z0)]; z = z0 + p / 2
    while z < z1 - p * .7: pr += [(ro, z), (ro, z + p * .15), (ri, z + p * .55)]; z += p
    lathe(pr + [(ri, z1), (0, z1)], m, 48, smooth=20)


def screw(head, d, L, m=None):
    """Lying on its side, head to the camera."""
    m = m or BLACKSTEEL()
    with at(rx=0, ry=90, rz=0):                                    # +z of the screw points along +x: tip away, head near
        if head == "csk":
            _thread(d, 1.7, L, m); o = lathe([(0, 0), (3.0, 0), (3.0, .15), (1.5, 1.75), (0, 1.75)], m); k = 2.0; z = 0; dep = 1.1
        else:
            dk, hh, k = {("socket", 3): (5.5, 3.0, 2.5), ("button", 3): (5.7, 1.65, 2.0), ("button", 2.5): (4.7, 1.5, 1.5), ("pan", 2): (4.0, 1.6, 0)}[(head, d)]
            _thread(d, 0, L, m); z = -hh; dep = hh * .55; r = dk / 2
            if head == "socket": o = lathe([(0, -hh), (r - .35, -hh), (r, -hh + .35), (r, 0), (0, 0)], m)
            else: o = lathe([(0, -hh)] + [(r * math.sin(a), -hh * (math.cos(a) * .8 + .2)) for a in [math.radians(x) for x in range(12, 91, 13)]] + [(r, 0), (0, 0)], m, smooth=60)
        if k: cut(o, plate([hexa(0, 0, k, .3)], z - 1, 1 + dep, m))
        else:
            for w, h in ((2.0, .45), (.45, 2.0)): cut(o, box(-w / 2, -h / 2, z - 1, w, h, 1.9, m, 0))


def nut(col="steel", nyloc=True, x=0, y=0, rz=0, flip=False):
    m = STEEL() if col == "steel" else mat("#efece4", .4)
    with at(x, y, 0, rz=rz):
        h = 2.6 if nyloc else 2.4
        o = plate([hexa(0, 0, 5.5), circle(0, 0, 1.35)], 0, h, m, .12)
        if nyloc: lathe([(1.35, 2.5), (2.6, 2.5), (2.6, 3.6), (2.35, 3.95), (2.0, 3.95), (2.0, 3.7), (1.35, 3.7)], m, closed=True); tube(0, 0, 3.0, 2.05, 1.25, .75, mat("#3f6fc0", .45), .05)
        for i in range(4): tube(0, 0, .2 + i * .5, 1.5, 1.27, .3, m, .1)


def washer(x=0, y=0, z=0): tube(x, y, z, 4.0, 1.75, .5, STEEL(), .08)


def carbon(L, ro=4.0, ri=3.0, y=0):
    m = mat("#17181a", .32, coat=.5, noise=.06)
    with at(0, y, ro, ry=90): tube(0, 0, 0, ro, ri, L, m, .12)


def bearing():
    s = STEEL()
    def one():
        tube(0, 0, 0, 3.0, 2.55, 2.5, s, .15); tube(0, 0, 0, 1.95, 1.5, 2.5, s, .12); tube(0, 0, .18, 2.56, 1.94, 2.14, mat("#a9adb2", .35, 1), .03)
    one()
    with at(6.4, 1.5, 3.0, rx=90, rz=-25): one()


def spacer():
    a = mat("#d6d9dc", .32, 1)
    tube(0, 0, 0, 2.8, 1.55, 3, a, .15)
    with at(6.6, 1.0, 0): tube(0, 0, 0, 2.8, 1.55, 3, a, .15)


def bushing():
    tube(0, 0, 0, 2.8, 1.55, 5, BRASS(), .15)
    with at(6.6, 1.0, 0): tube(0, 0, 0, 2.8, 1.55, 5, BRASS(), .15)


BAND = {"BR": "#5a3216", "BK": "#101010", "RD": "#c0241c", "GN": "#2e7d32", "BU": "#1f4fae", "GY": "#8a8a8a", "YE": "#e6c200", "VT": "#6d3a9c"}


def resistor(bands, y=0, x=0):
    """1 % metal film, 1/4 W: 6.3 x 2.4 mm, five bands."""
    b = mat("#8fc0dc", .35, coat=.3); prof = lambda z: 1.2 if z < 1.3 or z > 5.0 else 1.05
    with at(x, y, 1.2, ry=90):
        pr = [(0, 0), (.7, .02), (1.1, .25), (1.2, .7), (1.2, 1.2), (1.03, 1.6), (1.03, 4.7), (1.2, 5.1), (1.2, 5.6), (1.1, 6.05), (.7, 6.28), (0, 6.3)]; lathe(pr, b, smooth=60)
        for i, c in enumerate(bands):
            z = (.75, 1.9, 2.75, 3.6, 5.15)[i]; r = 1.215 if i in (0, 4) else 1.045; tube(0, 0, z, r, r - .2, .42, mat(BAND[c], .4), .01)
        for z0, z1 in ((-13, .2), (6.1, 19.3)): cyl(0, 0, z0, .28, z1 - z0, STEEL(), .02)


def ceramic(x, y):
    """Lying on the floor, legs to the left."""
    with at(x, y, 1.0, rz=90):
        lathe([(0, -1), (1.4, -.95), (2.3, -.5), (2.5, 0), (2.3, .5), (1.4, .95), (0, 1)], mat("#cf8a3a", .35, coat=.4), smooth=60)
        with at(0, 0, 0, rz=-180): text("104", 0, 0, 1.0, 1.5, BLK())
        for s in (-1.25, 1.25): wire([(s * .8, 1.6, 0), (s, 3, -.4), (s, 5, -.75), (s, 14, -.75)], .25, STEEL())
