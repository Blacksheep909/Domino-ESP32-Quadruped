"""Puts the FRTR.lab wordmark on six printed parts. Nothing else changes.

python brand_robot.py <unbranded cad folder> <output cad folder>

Run after build_robot.py and close_meshes.py. Reads the v9 robot, both single legs and the print files; writes the same file names.
 - face bezel, front, under the eye on the viewer's right: cut 0.6 mm deep
 - top plate, on the front cross rail (not on the X arms): cut 0.6 mm deep, reads from the front
 - switch bracket (16 and 19 mm), rear top flange: cut 0.6 mm deep, reads from the rear
 - servo hub right and left, outer column: raised 0.5 mm, so the loaded column loses no material. Reads bottom to top on both sides.
"""
import os, sys
from build123d import *
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from wordmark import wordmark
from build_robot import switch_bracket, group, named, YC, WHITE

CUT, RAISE = .6, .5
# label: (offset of the text centre-baseline from the bounding box minimum, reading direction, normal, cap height, stroke, letter gap, raised)
MARK = {
    "face_bezel": ((4.6, 111.0 + 25.625, 1.3), (0, 1, 0), (1, 0, 0), 4.8, .8, .8, False),
    "top_plate": ((208.25, YC - 6.0, 7.5), (0, 1, 0), (0, 0, 1), 5.5, .85, .85, False),
    "switch_bracket": ((6.5, YC - 6.2, 41.6), (0, -1, 0), (0, 0, 1), 6.5, .95, .95, False),
    "servo_hub_right": ((82.35, 0.0, 28.1), (0, 0, 1), (0, -1, 0), 4.6, .8, .75, True),
    "servo_hub_left": ((77.75, 20.975, 28.1), (0, 0, 1), (0, 1, 0), 4.6, .8, .75, True)}


def brand(s, key):
    (ox, oy, oz), d, n, cap, st, gap, up = MARK[key]
    b = s.bounding_box(); p = [b.min.X + ox, b.min.Y + oy, b.min.Z + oz]
    # snap the text plane to the real flat face
    i = [abs(v) for v in n].index(1); ax = "XYZ"[i]
    f = [q for q in s.faces() if q.geom_type == GeomType.PLANE and q.area > 400 and (q.normal_at(q.center()) - Vector(*n)).length < 1e-3]
    f = min(f, key=lambda q: abs(getattr(q.center(), ax) - p[i])); at = getattr(f.center(), ax); assert abs(at - p[i]) < .2, (key, at, p[i])
    p[i] = at; plane = Plane(origin=p, x_dir=d, z_dir=n); tools = []
    for g in wordmark(cap, st, gap)[0]:
        sk = make_face(Polyline(*[(x, y) for x, y in g.exterior.coords[:-1]], close=True))
        for r in g.interiors: sk -= make_face(Polyline(*[(x, y) for x, y in r.coords[:-1]], close=True))
        lo, hi = (-.3, RAISE) if up else (-CUT, .3)
        tools.append(extrude(plane * Pos(0, 0, lo) * sk, dir=Vector(*n), amount=hi - lo))
    r = Solid(s.wrapped)
    r = r.fuse(*[t.solid() for t in tools]) if up else r.cut(*[t.solid() for t in tools])
    r = r.solids(); assert len(r) == 1 and r[0].is_valid, key
    return r[0], tools


def key_of(label, s, side=None):
    return f"servo_hub_{side}" if label == "servo_hub" else label


def rebuild(src, dst, turn=0):
    """turn: the single-leg files lie 90 degrees about x from the robot pose."""
    a = import_step(src); done = []
    def walk(c, side):
        side = "left" if "left" in c.label else "right" if "right" in c.label else side
        if not c.children:
            s = c.solids()[0]; k = key_of(c.label, s, side)
            if k in MARK: s = brand(s.rotate(Axis.X, turn), k)[0].rotate(Axis.X, -turn); done.append(k)
            return named(s, c.label, c.color)
        return group(c.label, [walk(k, side) for k in c.children])
    r = walk(a, None); export_step(r, dst); print(os.path.basename(dst), "branded:", ", ".join(done)); return a


def print_file(old, new, path, flat=None):
    """Same print pose as the unbranded file: the pose is worked out from the unbranded part."""
    pl = [q for q in old.faces() if q.geom_type == GeomType.PLANE]
    d = Vector(*flat) if flat else (lambda q: q.normal_at(q.center()))(max(pl, key=lambda q: q.area))
    P = Plane(origin=(0, 0, 0), z_dir=d * -1); bb = P.to_local_coords(Solid(old.wrapped)).bounding_box()
    export_stl(Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * P.to_local_coords(Solid(new.wrapped)), path, tolerance=.02, angular_tolerance=.15)


def main(src, out):
    st, pr = "/step/latest/", out + "/print/"; os.makedirs(out + st, exist_ok=True); os.makedirs(pr, exist_ok=True)
    a = rebuild(src + st + "Domino_v9_full_robot.step", out + st + "Domino_v9_full_robot.step")
    for s in ("right", "left"): rebuild(src + st + f"Domino_v9_leg_{s}.step", out + st + f"Domino_v9_leg_{s}.step", 90)
    part = {}
    def walk(c, g):
        for k in c.children:
            if k.children: walk(k, k.label)
            elif k.label != "servo_hub" or g.startswith("leg_back"): part.setdefault(key_of(k.label, None, g.split("_")[-1]), k.solids()[0])
    walk(a, "")
    part["switch_bracket_16mm"] = switch_bracket(16.0); part["switch_bracket_19mm"] = part.pop("switch_bracket")
    for n in ("face_bezel", "top_plate", "switch_bracket_16mm", "switch_bracket_19mm", "servo_hub_right", "servo_hub_left"):
        print_file(part[n], brand(part[n], "switch_bracket" if n.startswith("switch") else n)[0], pr + n + ".stl", (-1, 0, 0) if n.startswith("switch") else None); print(n + ".stl")


if __name__ == "__main__":
    main(*sys.argv[1:3])
