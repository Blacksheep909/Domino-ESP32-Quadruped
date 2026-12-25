"""Small SVG writer for the DQ-03 figures. Plain SVG out: every figure can be opened and edited in Inkscape or Illustrator.

Pads and wires carry data-pad / data-from / data-to / data-kind attributes. verify_figures.py reads those back.
"""
import json, os, re
from html import escape

HERE = os.path.dirname(os.path.abspath(__file__))
NL = json.load(open(os.path.join(HERE, "../evidence/netlist.json")))
SHAPES = json.load(open(os.path.join(HERE, "../evidence/pad_shapes.json")))
PADS = NL["pads"]
NETOF = {p: i for i, v in enumerate(NL["nets"]) for p in v}

COL = {"bat": "#b3261e", "v65": "#d86a00", "v5": "#a87900", "v33": "#2e7d32", "gnd": "#111111", "sig": "#1559a8", "nc": "#8a8a8a", "acc": "#c2185b", "audio": "#6a3d9a"}
WID = {"bat": 7, "v65": 7, "v5": 4, "v33": 4, "gnd": 4, "sig": 2.6, "nc": 2, "acc": 4, "audio": 2.6}


NAMES = NL["names"]
KINDS = {"BAT_IN": ("bat", "battery plus"), "BAT_SWITCHED": ("bat", "battery plus, after the switch"), "BAT_SENSED": ("bat", "battery plus, after the sensor"), "BAT_NEG": ("gnd", "battery minus"), "GND": ("gnd", "ground"),
         "6V5": ("v65", "6.5 V"), "6V5_SERVO": ("v65", "6.5 V, after the relay"), "5V": ("v5", "5 V"), "5V_ACC": ("acc", "accessory 5 V"), "3V3": ("v33", "3.3 V")}


def net(pad):
    """(kind, text) for a pad, from the netlist of the KiCad board."""
    if pad not in NETOF: return "nc", "not connected"
    n = NAMES[NETOF[pad]]
    if n in KINDS: return KINDS[n]
    return ("audio" if n.startswith("AMP_") else "sig"), n.replace("_", " ")


class Svg:
    def __init__(self, name, w, h, title):
        self.name, self.w, self.h, self.o = name, w, h, []
        self.title = title

    def add(self, s): self.o.append(s)

    def rect(self, x, y, w, h, fill="none", stroke="#111", sw=1.6, rx=0, dash=None, extra=""):
        self.add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"'
                 + (f' stroke-dasharray="{dash}"' if dash else "") + f' {extra}/>')

    def circle(self, x, y, r, fill="none", stroke="#111", sw=1.6, extra=""):
        self.add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" {extra}/>')

    def line(self, pts, stroke="#111", sw=1.6, dash=None, fill="none", extra=""):
        self.add('<path d="M' + " L".join(f"{x:.1f},{y:.1f}" for x, y in pts) + f'" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" stroke-linejoin="round" stroke-linecap="round"'
                 + (f' stroke-dasharray="{dash}"' if dash else "") + f' {extra}/>')

    def path(self, d, stroke="#111", sw=1.6, fill="none", dash=None):
        self.add(f'<path d="{d}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" stroke-linecap="round" stroke-linejoin="round"' + (f' stroke-dasharray="{dash}"' if dash else "") + '/>')

    def text(self, x, y, t, size=17, anchor="start", weight="normal", fill="#111", rot=None, extra="", halo=False):
        lines = t.split("\n")
        tr = f' transform="rotate({rot} {x:.1f} {y:.1f})"' if rot else ""
        h = ' paint-order="stroke" stroke="#fff" stroke-width="5" stroke-linejoin="round"' if halo else ""
        for i, l in enumerate(lines):
            self.add(f'<text x="{x:.1f}" y="{y + i * size * 1.2:.1f}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" fill="{fill}"{tr}{h} {extra}>{escape(l)}</text>')

    def arrow(self, x0, y0, x1, y1, stroke="#111", sw=2):
        import math
        a = math.atan2(y1 - y0, x1 - x0); L = 11
        self.line([(x0, y0), (x1 - 6 * math.cos(a), y1 - 6 * math.sin(a))], stroke, sw)
        p = [(x1, y1)] + [(x1 - L * math.cos(a + s), y1 - L * math.sin(a + s)) for s in (.42, -.42)]
        self.line(p + [p[0]], stroke, 1, fill=stroke)

    def wire(self, pts, kind, a, b, unresolved=False, label=None, lx=None, ly=None):
        sw = WID[kind]
        self.line(pts, "#fff", sw + 5)
        self.line(pts, COL[kind], sw, "11 9" if unresolved else None,
                  extra=f'class="wire" data-from="{escape(a)}" data-to="{escape(b)}" data-kind="{kind}" data-state="{"open" if unresolved else "ok"}"')
        if label: self.text(lx, ly, label, 15, "middle", halo=True, fill=COL[kind])

    def pad(self, name, x, y, s, pin1=False, r=None):
        """Draw a board pad at x, y. s = units per mm (or a fixed radius r for enlarged header drawings)."""
        kind, txt = net(name)
        sh = SHAPES[name]
        w, h = (sh["w"] * s, sh["h"] * s) if r is None else (2 * r, 2 * r)
        fill = "#fff" if kind == "nc" else COL[kind]
        self.add(f'<g class="pad" data-pad="{escape(name)}" data-net="{escape(txt)}" data-x="{x:.1f}" data-y="{y:.1f}">')
        if sh["square"]: self.rect(x - w / 2, y - h / 2, w, h, fill, "#111", 1.4)
        else: self.rect(x - w / 2, y - h / 2, w, h, fill, "#111", 1.4, rx=min(w, h) / 2)
        hr = max(2.2, min(w, h) * .24)
        self.circle(x, y, round(hr, 1), "#fff", "#111", 1)
        if kind == "nc":
            k = min(w, h) / 2 * .72
            self.line([(x - k, y - k), (x + k, y + k)], "#8a8a8a", 2); self.line([(x - k, y + k), (x + k, y - k)], "#8a8a8a", 2)
        self.add("</g>")
        if pin1: self.pin1(x, y, w, h, pin1)

    def pin1(self, x, y, w, h, side):
        """Small black flag with a 1, on the given side of the pad."""
        g = 5
        if side == "l": p = (x - w / 2 - g - 9, y)
        elif side == "r": p = (x + w / 2 + g + 9, y)
        elif side == "t": p = (x, y - h / 2 - g - 9)
        else: p = (x, y + h / 2 + g + 9)
        self.circle(p[0], p[1], 9, "#111", "#111", 1)
        self.text(p[0], p[1] + 5, "1", 14, "middle", "bold", "#fff")

    def module(self, x, y, w, h, title, sub="", dash=False, fill="#f4f4f2", ty=24):
        self.rect(x, y, w, h, fill, "#111", 2, rx=5, dash="9 6" if dash else None)
        self.text(x + w / 2, y + ty, title, 18, "middle", "bold")
        if sub: self.text(x + w / 2, y + ty + 21, sub, 15, "middle", fill="#333")

    def pin(self, mod, name, x, y, side="r", kind="sig", shown=None, r=8):
        """A pin of a bought module. Position on the drawing is not its position on the module."""
        self.add(f'<g class="modpin" data-pin="{escape(mod + "." + name)}">')
        self.circle(x, y, r, COL[kind] if kind != "nc" else "#fff", "#111", 1.4); self.circle(x, y, 2.6, "#fff", "#111", 1)
        self.add("</g>")
        dx, dy, an = {"r": (-15, 6, "end"), "l": (15, 6, "start"), "b": (0, -16, "middle"), "t": (0, 27, "middle")}[side]
        self.text(x + dx, y + dy, shown or name, 16, an, "bold")

    def save(self):
        out = os.path.join(HERE, self.name + ".svg")
        body = "\n".join(self.o)
        open(out, "w", encoding="utf8", newline="\n").write(
            f'<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.w} {self.h}" width="{self.w}" height="{self.h}" '
            f'font-family="Arial, Helvetica, sans-serif">\n<title>{escape(self.title)}</title>\n<rect width="{self.w}" height="{self.h}" fill="#fff"/>\n{body}\n</svg>\n')
        return out
