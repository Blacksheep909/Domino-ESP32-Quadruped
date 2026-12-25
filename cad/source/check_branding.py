"""Checks the branded files against the unbranded ones.   python check_branding.py solids|marks|clear|prints <unbranded cad> <branded cad>"""
import os, sys, hashlib
MODE, OLD, NEW = sys.argv[1:4]; fails = 0
def say(ok, t):
    global fails; fails += not ok; print(("PASS " if ok else "FAIL ") + t, flush=True)
ST = "/step/latest/"; YC = 62.375
if MODE != "prints":
    from build123d import *
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from brand_robot import MARK, CUT, RAISE, key_of
    def load(f):
        o = []
        def w(c, g):
            for k in c.children:
                if k.children: w(k, k.label)
                else: o.append((g, k.label, k.solids()[0], k.color, k.bounding_box()))
        a = import_step(f); w(a, a.label); return o
    vec = lambda b: [*b.min, *b.max]
    vol = lambda x: sum(s.volume for s in x.solids()) if x else 0.0

def letters(s, key):
    """The letter solids as they stand on or in the part, and their total face area."""
    from wordmark import wordmark
    import brand_robot as br
    T = br.brand(s, key)[1]; return T, sum(g.area for g in wordmark(*MARK[key][3:6])[0])

def mesh(s, tol=.02):
    import trimesh, numpy as np
    v, f = s.tessellate(tol, .15); m = trimesh.Trimesh(np.array([[*p] for p in v]), np.array(f), process=False); m.merge_vertices(digits_vertex=5); return m

def solids():
    """Every face of every part is matched by type, area and centre. Only the branded face may change; every new face must lie in the lettering."""
    sig = lambda f: (str(f.geom_type), round(f.area, 3), *[round(v, 2) for v in f.center()])
    def match(A, B):                                                    # faces of B with no partner in A
        from collections import defaultdict
        D = defaultdict(list)
        for f in A: D[str(f.geom_type)].append((f.area, f.center()))
        out = []
        for f in B:
            c, L = f.center(), D[str(f.geom_type)]
            k = next((i for i, (ar, ce) in enumerate(L) if abs(ar - f.area) < 2e-3 + 1e-4 * ar and (ce - c).length < 5e-3), None)
            if k is None: out.append(f)
            else: L.pop(k)
        return out
    for f in ("Domino_v9_full_robot.step", "Domino_v9_leg_right.step", "Domino_v9_leg_left.step"):
        A, B = load(OLD + ST + f), load(NEW + ST + f); say([(a[0], a[1]) for a in A] == [(b[0], b[1]) for b in B], f"{f}: same {len(A)} parts, names and order")
        say(all(str(a[3]) == str(b[3]) for a, b in zip(A, B)), f"{f}: same colours"); same = 0; turn = 0 if "full" in f else 90
        for a, b in zip(A, B):
            d = max(abs(p - q) for p, q in zip(vec(a[4]), vec(b[4]))); dv = b[2].volume - a[2].volume
            fa, fb = a[2].faces(), b[2].faces()
            if a[1] in ("face_bezel", "top_plate", "switch_bracket", "servo_hub"):
                k = key_of(a[1], None, a[0].split("_")[-1]); up = MARK[k][6]; from_, to = a[2].rotate(Axis.X, turn), b[2].rotate(Axis.X, turn)
                T = [t for t in letters(from_, k)[0]]; want = letters(from_, k)[1] * (RAISE if up else -CUT)
                lost, new = match(fb, fa), match(fa, fb); box = Compound(children=[Solid(t.wrapped) for t in T]).bounding_box()
                inside = all(all(getattr(q.bounding_box().min, x) > getattr(box.min, x) - .01 and getattr(q.bounding_box().max, x) < getattr(box.max, x) + .01 for x in "XYZ") for q in match(from_.faces(), to.faces()) if q.area < 400)
                say(b[2].is_valid and len(b[2].solids()) == 1 and len(lost) == 1 and inside and abs(dv - want) < .02 and abs(d - (RAISE if up else 0)) < 1e-3,
                    f"{f}: {a[0]} {a[1]}: 1 of {len(fa)} faces changed ({len(lost)}), all new faces inside the lettering, volume {dv:+.2f} mm3, letters alone {want:+.2f}, part {a[2].volume:.0f}, outline change {d:.3f} mm")
            else:
                ok = d < 1e-3 and abs(dv) < 1e-2 and len(fa) == len(fb) and not match(fa, fb); same += ok
                if not ok: say(False, f"{f}: {a[0]} {a[1]} changed: outline {d}, volume {dv}")
        say(True, f"{f}: {same} other parts unchanged, face by face")

def marks():
    """Land around the letters, wall behind the cut, and the letters themselves."""
    from shapely.geometry import Polygon; from shapely.ops import unary_union
    from wordmark import wordmark
    A = load(OLD + ST + "Domino_v9_full_robot.step")
    for key, (off, d, n, cap, st, gap, up) in MARK.items():
        s = [(a[2], a[4]) for a in A if key_of(a[1], None, a[0].split("_")[-1]) == key][0]; b = s[1]; s = s[0]
        o = Vector(b.min.X + off[0], b.min.Y + off[1], b.min.Z + off[2]); D, N = Vector(*d), Vector(*n); U = N.cross(D)
        f = min((q for q in s.faces() if q.geom_type == GeomType.PLANE and q.area > 400 and (q.normal_at(q.center()) - N).length < 1e-3), key=lambda q: abs((q.center() - o).dot(N)))
        w2 = lambda w: Polygon([((p - o).dot(D), (p - o).dot(U)) for p in (w.position_at(i / 600) for i in range(600))])
        land = w2(f.outer_wire()).buffer(0); holes = [w2(w).buffer(0) for w in f.inner_wires()]
        G, w = wordmark(cap, st, gap); T = unary_union(G); free = land.difference(unary_union(holes)) if holes else land
        m = T.distance(free.boundary); say(free.contains(T) and m >= .8, f"{key}: text {w:.1f} x {cap} mm lies on the flat face, {m:.2f} mm from its nearest edge or hole")
        thin = min(G[i].distance(G[i + 1]) for i in range(len(G) - 1)); say(thin >= .7, f"{key}: stroke {st} mm, letters {thin:.2f} mm apart")
        c = min(g.interiors and min(Polygon(r).buffer(-.2).area for r in g.interiors) or 1 for g in G); say(c > 0, f"{key}: counters of R, a and b stay open for a 0.4 mm line")
        opened = T.buffer(-.34).buffer(.34); say(T.difference(opened.buffer(.12)).area < .05, f"{key}: no stroke narrower than 0.68 mm")
        base = o + N * ((f.center() - o).dot(N)); m3 = mesh(s)
        q = [base + D * p[0] + U * p[1] - N * .01 for g in G for p in [*g.exterior.coords[:-1], g.representative_point().coords[0]]]
        hit, ray, _ = m3.ray.intersects_location([[*v] for v in q], [[*(N * -1)]] * len(q), multiple_hits=False)
        assert len(set(ray)) == len(q), key                             # every ray must find the back wall
        t = min((Vector(*h) - q[r]).length for h, r in zip(hit, ray))
        say(t > 2.2, f"{key}: material behind the face at the letters {t:.1f} mm" + ("" if up else f", {t - CUT:.1f} mm left under the cut"))

def clear():
    """Raised letters on the servo hubs against every other part, hip swung. Mesh to mesh, 0.02 mm mesh tolerance."""
    import fcl, numpy as np
    def bvh(s, tol=.05):
        m = mesh(s, tol); b = fcl.BVHModel(); b.beginModel(len(m.faces), len(m.vertices)); b.addSubModel(m.vertices, m.faces); b.endModel(); return b
    def dist(a, b, t): return max(fcl.distance(fcl.CollisionObject(a, t), fcl.CollisionObject(b), fcl.DistanceRequest(), fcl.DistanceResult()), 0)
    A = load(OLD + ST + "Domino_v9_full_robot.step"); M = {}
    for i, a in enumerate(A):
        if a[1] != "servo_hub": continue
        T = letters(a[2], "servo_hub_" + a[0].split("_")[-1])[0]; y0 = 0 if "right" in a[0] else 2 * YC; L = bvh(Compound(children=[Solid(t.wrapped) for t in T]).solids().sort_by(Axis.Z)[0] if 0 else T[0].fuse(*T[1:])); H = bvh(a[2]); lo, hi = a[4].min.X, a[4].max.X
        near = [j for j, q in enumerate(A) if j != i and q[4].min.X < hi + 6 and q[4].max.X > hi - 25]
        for j in near:
            if j not in M: M[j] = bvh(A[j][2])
        own = [j for j in near if A[j][0] == a[0]]; fix = [j for j in near if not A[j][0].startswith("leg_")]; other = [j for j in near if A[j][0].startswith("leg_") and A[j][0] != a[0]]
        m = min((dist(L, M[j], fcl.Transform()), A[j][1]) for j in own); say(m[0] > 1.5, f"{a[0]} letters to its own leg: {m[0]:.2f} mm, {m[1]}")
        for deg in (-30, -20, -10, 0, 10, 20, 30):
            r = np.radians(deg); R = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]]); c = np.array([0, y0, 10.5]); t = fcl.Transform(R, c - R @ c)
            m = min((dist(L, M[j], t), A[j][1]) for j in fix); h = min((dist(H, M[j], t), A[j][1]) for j in fix)
            say(m[0] > 1.5 and m[0] >= h[0], f"{a[0]} letters to body, hip {deg:+d} deg: {m[0]:.2f} mm, {m[1]} (hub itself {h[0]:.2f} mm, {h[1]})")

def prints():
    import trimesh, numpy as np
    sha = lambda p: hashlib.sha256(open(p, "rb").read()).hexdigest(); ch = []
    fo, fn = [sorted(f for f in os.listdir(p + "/print") if f.endswith(".stl")) for p in (OLD, NEW)]; say(fo == fn, f"same {len(fo)} print files")
    for f in fo:
        if sha(f"{OLD}/print/{f}") == sha(f"{NEW}/print/{f}"): continue
        ch.append(f); a, b = trimesh.load(f"{OLD}/print/{f}"), trimesh.load(f"{NEW}/print/{f}")
        say(b.is_watertight and b.is_winding_consistent and b.body_count == a.body_count and b.volume > 0, f"{f}: closed mesh, {b.body_count} body, consistent normals")
        d = b.bounds - a.bounds; say(np.abs(d).max() < .51 if "hub" in f else np.abs(d).max() < .005, f"{f}: size {b.extents.round(2)} was {a.extents.round(2)}, volume {b.volume - a.volume:+.1f} mm3, sits on the bed at z {b.bounds[0][2]:.3f}")
    say(ch == ["face_bezel.stl", "servo_hub_left.stl", "servo_hub_right.stl", "switch_bracket_16mm.stl", "switch_bracket_19mm.stl", "top_plate.stl"], f"changed print files: {len(ch)}; the other {len(fo) - len(ch)} are byte-identical")
{"solids": solids, "marks": marks, "clear": clear, "prints": prints}[MODE]()
print("failed:", fails); sys.exit(bool(fails))
