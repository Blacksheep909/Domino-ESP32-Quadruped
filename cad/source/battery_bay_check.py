"""Battery bay check: holder and battery against both legs of that end and every fixed part, mesh to mesh.
python battery_bay_check.py <mesh folder from swing_parts.py> <front|back> <holder shift mm> <battery centre x> [length,width,height of the pack]
All 13 hip angles from -35 to +35 degrees. The parts that turn with the thigh and the knee are tested as a full disc,
so every thigh and knee position is covered. Wires in the model are drawn from assumed sizes."""
import glob, os, sys, numpy as np, trimesh, fcl
D, end, sh, bx = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
size = [float(v) for v in (sys.argv[5] if len(sys.argv) > 5 else "76,37,37").split(",")]
HUB = ("servo_hub", "servo", "servo_horn", "servo_clamp")
def bvh(m):
    b = fcl.BVHModel(); b.beginModel(len(m.faces), len(m.vertices)); b.addSubModel(m.vertices, m.faces); b.endModel(); return b
def gap(a, ta, b): return max(0, fcl.distance(fcl.CollisionObject(a, ta), fcl.CollisionObject(b), fcl.DistanceRequest(), fcl.DistanceResult()))
P = [(os.path.basename(f).split("__")[0], os.path.basename(f).split("__")[1], trimesh.load(f)) for f in glob.glob(D + "/*.stl")]
H = [m for g, n, m in P if n == "battery_holder" and (m.bounds[0][0] < 100) == (end == "back")][0].copy(); H.apply_translation((sh, 0, 0))
top = H.bounds[1][2]; B = trimesh.creation.box(size); B.apply_translation((bx, 62.375, top + size[2] / 2))
print(f"{end}: holder x {H.bounds[0][0]:.1f} to {H.bounds[1][0]:.1f}, battery x {B.bounds[0][0]:.1f} to {B.bounds[1][0]:.1f}, pack {size}")
fail = 0
for nm, T in (("holder", H), ("battery", B)):
    t = bvh(T); best = {}
    for g, n, m in P:
        if g.startswith("leg") or n in ("battery_holder", "ref_battery") or (nm == "holder" and n == "body_rail_500"): continue
        if m.bounds[0][0] > T.bounds[1][0] + 25 or m.bounds[1][0] < T.bounds[0][0] - 25: continue
        d = gap(bvh(m), fcl.Transform(), t); best[n] = min(d, best.get(n, 99))
    for n, d in sorted(best.items(), key=lambda k: k[1])[:4]: fail += d < .95; print(f"  {'ok  ' if d >= .95 else 'FAIL'} {nm} to {n}: {d:.2f}")
    for side, y0 in (("right", 0.0), ("left", 124.75)):
        leg = [(n, m) for g, n, m in P if g == f"leg_{end}_{side}"]; hub = [(n, bvh(m)) for n, m in leg if n in HUB and m.bounds[1][0] > T.bounds[0][0] - 10 and m.bounds[0][0] < T.bounds[1][0] + 10]
        mov = [m for n, m in leg if n not in HUB]; lo = min(m.bounds[0][1] for m in mov); hi = max(m.bounds[1][1] for m in mov)
        sv = [m for n, m in leg if n == "servo"]; cx = np.mean([m.bounds.mean(0) for m in sv], 0)
        disc = trimesh.creation.box((600, hi - lo, 600)); disc.apply_translation((cx[0], (lo + hi) / 2, cx[2])); disc = bvh(disc)
        row = []
        for a in (0, 10, 20, 25, 30, 32, 35):
            g = [99, 99]
            for d in {a, -a}:
                r = np.radians(d); R = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]]); c = np.array([0, y0, 10.5]); X = fcl.Transform(R, c - R @ c)
                g[0] = min([g[0]] + [gap(q, X, t) for n, q in hub]); g[1] = min(g[1], gap(disc, X, t))
            row.append((a, round(g[0], 2), round(g[1], 1))); fail += min(g) < .95
        print(f"  {nm} to {side} leg, (hip deg, servo and hub gap, thigh and knee sweep gap):", row)
print("failed:", fail); sys.exit(bool(fail))
