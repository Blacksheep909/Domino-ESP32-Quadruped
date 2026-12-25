"""Checks the print files against the robot STEP.   python check_prints.py match|letters <cad folder> [name,name,...]
 match    each STL is the same shape as its part in the STEP file and not its mirror image
 letters  the FRTR.lab mark on each branded STL reads the right way round, seen from outside the part"""
import os, sys, itertools, numpy as np, trimesh
MODE, CAD = sys.argv[1:3]; ONLY = sys.argv[3].split(",") if len(sys.argv) > 3 else None; fails = 0
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
BRANDED = {"face_bezel": (4.8, .8, .8, False), "top_plate": (5.5, .85, .85, False), "switch_bracket_16mm": (6.5, .95, .95, False), "switch_bracket_19mm": (6.5, .95, .95, False),
           "servo_hub_right": (4.6, .8, .75, True), "servo_hub_left": (4.6, .8, .75, True)}


def say(ok, t):
    global fails
    fails += not ok; print(("PASS " if ok else "FAIL ") + t, flush=True)


def files():
    for f in sorted(os.listdir(CAD + "/print")):
        if f.endswith(".stl") and (not ONLY or f[:-4] in ONLY): yield f[:-4], trimesh.load(CAD + "/print/" + f)


def step_parts():
    from build123d import import_step
    from build_robot import YC, switch_bracket
    P = {}
    def walk(c, g=""):
        for k in c.children:
            if k.children: walk(k, k.label); continue
            n = k.label; right = k.bounding_box().center().Y < YC
            if n in ("rod_end_clamp", "antenna") or (g.startswith("leg_back") and n != "foot"): n += "_right" if right else "_left"
            elif g.startswith("leg_") and n != "foot": continue
            P.setdefault("switch_bracket_19mm" if n == "switch_bracket" else n, k.solids()[0])
    walk(import_step(CAD + "/step/latest/Domino_v9_full_robot.step")); return P


def fit(a, b):
    """Largest distance between the two surfaces after the best turn. Only true turns are tried, never a mirror image."""
    def frame(m):
        w, v = np.linalg.eigh(m.moment_inertia)
        if np.linalg.det(v) < 0: v[:, 0] *= -1
        return m.center_mass, v
    ca, va = frame(a); cb, vb = frame(b); poses = []
    pick = lambda m, n: (lambda q: q[:: max(1, len(q) // n)])(np.vstack([m.triangles_center, m.vertices]))
    near = lambda m, p: trimesh.proximity.closest_point(m, p)[1].max()
    for s in ((1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1)):
        T = np.eye(4); T[:3, :3] = vb @ np.diag(s) @ va.T; T[:3, 3] = cb - T[:3, :3] @ ca
        poses.append((near(b, trimesh.transform_points(pick(a, 400), T)), len(poses), T))
    T = min(poses)[2]                                                   # the best of the four, then looked at closely both ways
    return max(near(b, trimesh.transform_points(pick(a, 6000), T)), near(a, trimesh.transform_points(pick(b, 6000), np.linalg.inv(T))))


def match():
    P = step_parts()
    for n, m in files():
        if n == "switch_bracket_16mm": continue                         # not drawn in the robot
        if n not in P: say(False, n + ": no such part in the STEP file"); continue
        v, f = P[n].tessellate(.02, .15); s = trimesh.Trimesh(np.array([[*p] for p in v]), np.array(f)); s.merge_vertices(digits_vertex=4)
        d = fit(m, s); w = s.copy(); w.apply_scale([-1, 1, 1]); w.fix_normals(); e = fit(m, w)
        lim, lv = (.6, .01) if (own := n.startswith(("pivot", "knee_bracket"))) else (.02, .0005)   # these four come from another export, see close_meshes.py
        vol = P[n].volume if own else s.volume
        say(d < lim and d <= e + .02 and abs(m.volume / vol - 1) < lv, f"{n}: within {d:.3f} mm of the STEP part" + (f", its mirror image is {e:.2f} mm off" if e > lim else ", mirror image fits as well") + f", volume {m.volume:.0f} / {vol:.0f} mm3")


def letters():
    from shapely import affinity
    from shapely.geometry import Polygon, box
    from shapely.ops import unary_union
    from wordmark import wordmark
    for n, m in files():
        if n not in BRANDED: continue
        *size, up = BRANDED[n]; G, _ = wordmark(*size); W = unary_union(G); F = G[0]; best = {1: 0, -1: 0}
        for i, sg in itertools.product(range(3), (1, -1)):              # look at the part from its six sides
            N = np.zeros(3); N[i] = sg; X = np.zeros(3); X[(i + 1) % 3] = 1; Y = np.cross(N, X)
            z = m.triangles_center @ N; flat = m.face_normals @ N > .9999
            for lev in {round(v, 2) for v in z[flat]}:
                if m.area_faces[flat & (abs(z - lev) < .02)].sum() < 15: continue
                T = np.eye(4); T[:3, :3] = np.array([X, Y, N]); T[2, 3] = -(lev - .25)   # 0.25 mm below a flat level: inside a cut, or inside raised letters
                q = m.copy(); q.apply_transform(T); c = q.section(plane_origin=[0, 0, 0], plane_normal=[0, 0, 1])
                if c is None: continue
                L = [Polygon(l[:, :2]).buffer(0) for l in c.discrete if len(l) > 3]; mat = Polygon()
                for g in L: mat = mat.symmetric_difference(g)
                for g in L:
                    if abs(g.area - Polygon(F.exterior).area) > .4: continue         # an F to start from
                    for r, h in itertools.product((0, 90, 180, 270), (1, -1)):
                        t = lambda k: affinity.rotate(affinity.scale(k, h, 1, origin=(0, 0)), r, origin=(0, 0)); f0 = t(F); w0 = t(W)
                        mv = (g.centroid.x - f0.centroid.x, g.centroid.y - f0.centroid.y); w1 = affinity.translate(w0, *mv); win = box(*w1.bounds)
                        got = mat.intersection(win) if up else win.difference(mat); best[h] = max(best[h], got.intersection(w1).area / got.union(w1).area)
        say(best[1] > .95 > best[-1] + .1, f"{n}: lettering matches FRTR.lab {best[1]:.1%}, mirrored {best[-1]:.1%}")


{"match": match, "letters": letters}[MODE](); print("failed:", fails); sys.exit(bool(fails))
