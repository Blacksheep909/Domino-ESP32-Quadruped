"""FRTR.lab wordmark on one line, redrawn from the stacked logo ("FRTR.lab Logo.jpg") with one stroke width, for FDM and silkscreen.
wordmark(cap, stroke, gap) gives shapely polygons in mm: x to the right, y up, baseline at y 0, centred in x."""
import math
from shapely import affinity
from shapely.geometry import LineString, box
from shapely.ops import unary_union


def _arc(cx, cy, rx, ry, a0, a1, n=8):
    return [(cx + rx * math.cos(math.radians(a0 + (a1 - a0) * i / n)), cy + ry * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]


def _line(p, s, cap="flat"):
    return LineString(p).buffer(s / 2, quad_segs=4, cap_style=cap, join_style="round" if cap == "round" else "mitre")


def wordmark(cap, stroke, gap, xheight=.78):
    c, s, h = cap, stroke, stroke / 2
    F = unary_union([box(0, 0, s, c), box(0, c - s, .62 * c, c), box(0, .47 * c - h, .57 * c, .47 * c + h)])
    yb, w, wl = .45 * c, .74 * c, .70 * c                           # R: height of the middle bar, bowl width, leg
    rt = (c - h - yb) / 2; xr = w - h - rt; q = .16 * c
    bowl = _line([(h, c - h), (xr, c - h)] + _arc(xr, yb + rt, rt, rt, 90, -90, 10)[1:] + [(h, yb)], s)
    leg = _line([(h, yb), (wl - h - q, yb)] + _arc(wl - h - q, yb - q, q, q, 90, 0, 5)[1:] + [(wl - h, 0)], s)
    R = unary_union([box(0, 0, s, c), bowl, leg])
    T = unary_union([box(0, c - s, .76 * c, c), box(.38 * c - h, 0, .38 * c + h, c)])
    x = xheight * c; e = .20 * c
    dot = box(0, 0, s * 1.1, s * 1.1)
    l = _line([(h, c - h), (h, h + e * .6)] + _arc(h + e * .6, h + e * .6, e * .6, e * .6, 180, 270, 4)[1:] + [(h + e, h)], s, "round")
    wa, m = .70 * c, x / 2                                          # a
    a = unary_union([_line([(h, x - h - .10 * c), (h + .10 * c, x - h), (wa - h - e, x - h)] + _arc(wa - h - e, x - h - e, e, e, 90, 0, 5)[1:] + [(wa - h, h)], s, "round"),
                     _line([(wa - h, m), (h + e * .6, m)] + _arc(h + e * .6, m - e * .6, e * .6, e * .6, 90, 180, 4)[1:] + _arc(h + e * .6, h + e * .6, e * .6, e * .6, 180, 270, 4) + [(wa - h, h)], s, "round")])
    wb = .74 * c                                                    # b
    b = unary_union([_line([(h, c - h), (h, h)], s, "round"),
                     _line([(h, x - h), (wb - h - e, x - h)] + _arc(wb - h - e, x - h - e, e, e, 90, 0, 5)[1:] + _arc(wb - h - e, h + e, e, e, 0, -90, 5) + [(h, h)], s, "round")])
    out, at = [], 0
    for g in (F, R, T, R, dot, l, a, b):
        k = g.bounds; out.append(affinity.translate(g, at - k[0], 0)); at += k[2] - k[0] + gap
    w = at - gap
    return [affinity.translate(g, -w / 2, 0).simplify(.004) for g in out], w
