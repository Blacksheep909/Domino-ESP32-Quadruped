"""Checks on the re-opened robot STEP.   python audit_robot.py holes|clash_body|clash_leg|swing|swing_back|swing_front|prints <cad folder>
CAD geometry only. It does not replace a test print or a test fit."""
import itertools, math, os, sys
MODE, CAD = sys.argv[1], sys.argv[2]
if MODE != "prints": from build123d import *
YC = 62.375; fails = 0


def say(ok, text):
    global fails
    fails += not ok
    print(("PASS " if ok else "FAIL ") + text)


def load():
    a = import_step(CAD + "/step/latest/Domino_v9_full_robot.step")
    def walk(c, g=""):
        if not c.children: return [(g, c.label)] * len(c.solids())
        return [x for k in c.children for x in walk(k, c.label if not c.label.startswith("Domino") else "")]
    n, s = walk(a), a.solids(); assert len(n) == len(s)
    return [(g, l, x, x.bounding_box()) for (g, l), x in zip(n, s)]


def hole_at(s, axis, a, b, at):
    """Diameter of the round hole through solid s at the plane `at` on the line (a, b) along axis; None if there is material, 99 if open."""
    i = "xyz".index(axis); p = lambda u, v: [(at, u, v), (u, at, v), (u, v, at)][i]
    if s.is_inside(p(a, b), 1e-4): return None
    r = [None] * 8
    for k in range(8):
        lo, hi = 0.0, 8.0; c, q = math.cos(k * math.pi / 4), math.sin(k * math.pi / 4)
        step = .4; d = step
        while d < 8 and not s.is_inside(p(a + d * c, b + d * q), 1e-4): d += step
        if d >= 8: continue
        lo, hi = d - step, d
        for _ in range(9):
            m = (lo + hi) / 2
            if s.is_inside(p(a + m * c, b + m * q), 1e-4): hi = m
            else: lo = m
        r[k] = hi
    v = [r[k] + r[k + 4] for k in range(4) if r[k] and r[k + 4]]
    return 99 if len(v) < 2 else min(v)


def holes(P):
    find = lambda name, x0=None: [p for p in P if p[1] == name and (x0 is None or abs(p[3].min.X - x0) < .6)]
    plates = [("rear", "end_plate_servo_side", -80.5), ("middle-rear", "end_plate_pivot_side", 34.0), ("middle-front", "end_plate_servo_side", 254.5), ("front", "front_end_plate", 369.0)]
    for nm, lab, x in plates:
        s = find(lab, x); say(len(s) == 1, f"{nm} plate is one part, {lab}"); s = s[0][2]
        for y, z in ((6.0, 41.5), (118.75, 41.5), (34.0, 2.5), (90.75, 2.5)):
            d = hole_at(s, "x", y, z, x + 5); say(d is not None and abs(d - 8.5) < .05, f"{nm} plate, rail hole at y {y} z {z}: {d and round(d, 2)} mm, wants 8.5")
        want = 3.4 if nm in ("rear", "middle-front") else 3.0
        for y in (0.0, 2 * YC):
            for z in (10.5, 34.5):
                d = hole_at(s, "x", y, z, x + 5); say(d is not None and abs(d - want) < .05, f"{nm} plate, leg screw hole at y {y:.1f} z {z}: {d and round(d, 2)} mm, wants {want}")
    top, low = find("top_plate")[0][2], find("lower_plate")[0][2]
    for y, rail in ((13.1, 6.0), (111.65, 118.75)):
        for x in (54.0, 244.5):
            say((d := hole_at(top, "z", x, y, 51)) and abs(d - 3.8) < .1, f"top plate corner hole {x}, {y}: {d and round(d, 2)} mm")
    for y in (26.9, 97.85):
        for x in (54.0, 244.5):
            say((d := hole_at(low, "z", x, y, -7)) and abs(d - 3.8) < .1, f"lower plate corner hole {x}, {y}: {d and round(d, 2)} mm")
    for sx in (-1, 1):
        for sy in (-1, 1):
            for px, py, t in ((67.5, 40, "old pattern"), (68.7, 41.8, "PCB pattern")):
                d = hole_at(top, "z", 149.25 + sx * px, YC + sy * py, 51); say(bool(d) and d >= 3.1, f"top plate PCB slot, {t}, {sx * px:+.1f} {sy * py:+.1f}: {d and round(d, 2)} mm clear")
    # clamps: every one has a rail through it and an open screw hole
    cl = [p for p in P if p[1] == "rod_end_clamp"]; say(len(cl) == 16, f"{len(cl)} rod-end clamps")
    for g, l, s, b in cl:
        top_ = b.min.Z > 30; right = b.center().Y < YC
        ry, rz = ((6.0, 41.5) if right else (118.75, 41.5)) if top_ else ((34.0, 2.5) if right else (90.75, 2.5))
        sy = {(True, True): 13.1, (True, False): 111.65, (False, True): 26.9, (False, False): 97.85}[(top_, right)]
        xm = b.center().X; ok1 = not s.is_inside((xm, ry, rz)); d = hole_at(s, "z", xm, sy, b.max.Z - 2)
        say(ok1 and d and abs(d - 3.8) < .1, f"clamp at x {b.min.X:.0f}, {'top' if top_ else 'bottom'} {'right' if right else 'left'}: rail bore open, screw hole {d and round(d, 2)} mm")
    fp, ep = find("face_plate")[0][2], find("front_end_plate")[0][2]
    for y, z in ((-11.6, 6), (-11.6, 28), (48.4, 3.5), (76.35, 3.5), (136.35, 6), (136.35, 28)):
        a, b = hole_at(ep, "x", y, z, 376), hole_at(fp, "x", y, z, 385); say(a and b and abs(a - 3.4) < .1 and abs(b - 2.5) < .1, f"face joint at y {y} z {z}: {a and round(a, 2)} into {b and round(b, 2)} mm")
    bz = find("face_bezel")[0][2]
    for y in (-15, YC, 139.75):
        for z in (-3, 46.5):
            a, b = hole_at(bz, "x", y, z, 407), hole_at(fp, "x", y, z, 403.5); say(a and b and 2.5 < a < 3.3 and abs(b - 2.1) < .1, f"bezel screw at y {y} z {z}: {a and round(a, 2)} into {b and round(b, 2)} mm")
    sb = find("switch_bracket")[0][2]
    for y in (13.1, 111.65):
        d = hole_at(sb, "z", -90.5, y, 49); say(d and abs(d - 3.4) < .1, f"switch bracket screw hole over the rear top clamp, y {y}: {d and round(d, 2)} mm")
    # legs: screws through, looked at in the back-right leg (robot axes, screws along y unless noted)
    L = {}
    for g, l, s, b in P:
        if g == "leg_back_right": L.setdefault(l, []).append((s, b))
    say("spring_clamp" not in L and all("spring" not in p[1] for p in P), "no spring clamp in the robot")
    say(sum(len(v) for v in L.values()) >= 20, "leg parts: " + ", ".join(f"{k} {len(v)}" for k, v in sorted(L.items())))


# overlaps that are known and accepted: largest volume in mm3, reason
EXPECTED = {("motion_mount_jaw_right", "screw_M3x10"): (14, "screw thread in the plastic"), ("motion_mount_jaw_left", "screw_M3x10"): (14, "screw thread in the plastic"),
            ("upper_leg_tube", "knee_clamp"): (58, "end of the drawn tube against the clamp, also in v8"), ("carbon_rod", "knee_clamp"): (58, "end of the drawn tube against the clamp, also in v8"),
            ("ref_electronics_13", "ref_electronics_14"): (8300, "simplified electronics blocks, not printed"), ("ref_gyro_wires_4", "ref_cable_tie_on_centre_post"): (8, "wires inside their cable tie, not printed")}


def clash(P, legs):
    done = 0; hits = []
    if legs: Q = [p for p in P if p[0] == "leg_back_right"]; R = Q + [p for p in P if not p[0].startswith("leg_") and p[3].min.X < 60]
    else: Q = R = [p for p in P if not p[0].startswith("leg_")]
    for i, a in enumerate(R):
        for b in R[i + 1:]:
            if legs and not (a[0].startswith("leg") or b[0].startswith("leg")): continue
            A, B = a[3], b[3]
            if any(getattr(A.max, k) - .02 < getattr(B.min, k) or getattr(B.max, k) - .02 < getattr(A.min, k) for k in "XYZ"): continue
            done += 1
            try: v = a[2].intersect(b[2]); v = sum(x.volume for x in v.solids()) if v else 0
            except Exception as e: v = -1
            if abs(v) > .5: hits.append((round(v, 1), a[1], b[1], round(max(A.min.X, B.min.X)), round(max(A.min.Y, B.min.Y)), round(max(A.min.Z, B.min.Z))))
    print(done, "touching pairs looked at")
    for h in sorted(hits, reverse=True):
        k = next((k for k in EXPECTED if {h[1], h[2]} == set(k)), None)
        ok = k is not None and 0 <= h[0] <= EXPECTED[k][0]
        say(ok, "overlap %.1f mm3  %s / %s  near x%d y%d z%d" % h + (": " + EXPECTED[k][1] if ok else ": NOT EXPECTED"))


def swing(P, ends=("back", "front")):
    """All four legs swung in and out about their hip axis against the battery bay parts, the rear ones also against the switch."""
    sw = Plane(origin=(-98, 36.7, 23.25), z_dir=(1, 0, 0)) * Cylinder(9.5, 44, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for end in ends:
        near = [p for p in P if p[1] in ("switch_bracket", "battery_holder", "ref_battery") and (p[3].min.X < 110) == (end == "back")]
        if end == "back": near.append(("", "switch body, 19 mm, 40 mm deep", sw, None))
        for side, y0 in (("right", 0.0), ("left", 2 * YC)):
            leg = [p for p in P if p[0] == f"leg_{end}_{side}" and p[1] in ("servo", "servo_hub")]
            lo, hi = min(q[3].min.X for q in near if q[3]) - 10, max(q[3].max.X for q in near if q[3]) + 10
            leg = [p for p in leg if p[3].max.X > lo and p[3].min.X < hi]        # the others are more than 10 mm away along the robot
            for deg in (-35, -30, 0, 30, 35):
                m = 99; who = ""
                for _, l, s, b in leg:
                    r = s.rotate(Axis((0, y0, 10.5), (1, 0, 0)), deg)
                    for q in near:
                        d = r.distance_to(q[2])
                        if d < m: m, who = d, f"{l} to {q[1]}"
                say(m > .95, f"{end} {side} hip at {deg:+d} deg: nearest {m:.2f} mm, {who}")
        hold = [p for p in P if p[1] == "battery_holder" and (p[3].min.X < 110) == (end == "back")][0]; pack = [p for p in P if p[1] == "ref_battery" and (p[3].min.X < 110) == (end == "back")][0]
        for part in (hold, pack):
            for q in P:
                if q[0].startswith("leg") or q[1] in ("battery_holder", "ref_battery", "body_rail_500"): continue
                if q[3].min.X > part[3].max.X + 6 or q[3].max.X < part[3].min.X - 6: continue
                d = part[2].distance_to(q[2])
                if d < 6: say(d > .95, f"{end} {part[1]} to {q[1]}: {d:.2f} mm")
    if "back" not in ends: return
    ep = [p for p in P if p[1] == "end_plate_servo_side" and p[3].min.X < 0][0][2]
    say(sw.distance_to(ep) > 1, f"switch body to rear end plate window {sw.distance_to(ep):.1f} mm")
    bat = [p for p in P if p[1] in ("ref_battery", "battery_holder") and p[3].min.X < 0]
    say(min(sw.distance_to(p[2]) for p in bat) > 1, "switch body to battery and holder %.1f mm" % min(sw.distance_to(p[2]) for p in bat))


def prints():
    import trimesh
    for f in sorted(os.listdir(CAD + "/print")):
        if f.endswith(".stl"):
            m = trimesh.load(CAD + "/print/" + f); e = m.extents
            say(m.is_watertight and m.volume > 0 and abs(m.bounds[0][2]) < .01, f"{f}: closed mesh, {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} mm, bodies {m.body_count}")


if MODE == "prints": prints()
else:
    P = load()
    {"holes": lambda: holes(P), "clash_body": lambda: clash(P, False), "clash_leg": lambda: clash(P, True), "swing": lambda: swing(P), "swing_back": lambda: swing(P, ("back",)), "swing_front": lambda: swing(P, ("front",))}[MODE]()
print("failed:", fails); sys.exit(bool(fails))
