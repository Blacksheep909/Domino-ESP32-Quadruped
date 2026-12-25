"""Shows that the checks can fail: puts known faults in a copy of the CAD and expects each check to report them.
python negative_controls.py <cad folder> <new empty folder>"""
import os, shutil, subprocess, sys
import trimesh
from build123d import *
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
CAD, BAD = sys.argv[1:3]; YC = 62.375
os.makedirs(BAD + "/step/latest")
for s in ("right", "left"): shutil.copy(CAD + f"/step/latest/Domino_v9_leg_{s}.step", BAD + "/step/latest")
shutil.copytree(CAD + "/print", BAD + "/print")


def box(x0, x1, y0, y1, z0, z1): return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def spoil(g, k):
    s, b = k.solids()[0], k.bounding_box()
    if k.label == "end_plate_servo_side" and b.min.X < 0:       # one rail hole filled
        s = s.fuse(box(-80, -72, 30, 38, -1.5, 6.5)).solids()[0]
    elif k.label == "lower_plate":                              # one corner hole filled
        s = s.fuse(box(50, 58, 23, 31, -9, -5)).solids()[0]
    elif k.label == "battery_holder" and b.min.X < 0: s = Pos(-4.5, 0, 0) * s   # back in the v8 place: too close to the hip servos
    elif k.label == "switch_bracket": s = Pos(0, 0, -1.5) * s   # 1.5 mm too low: into the clamps
    elif k.label == "ref_battery" and b.min.X < 0: s = Pos(-3.6, 0, 0) * s   # 3.6 mm to the rear: too close to the switch
    elif k.label == "push_rod" and g == "leg_back_right": s = Pos(0, 2, 0) * s   # 2 mm inwards: into the drive arm
    elif k.label == "top_plate": s = (s - Pos(149.25, YC, 51) * Cylinder(1, 20)).solids()[0]   # one extra hole
    else: return k
    s = Solid(s.wrapped); s.label, s.color = k.label, k.color; print("spoiled", g, k.label); return s


a = import_step(CAD + "/step/latest/Domino_v9_full_robot.step")
export_step(Compound(label=a.label, children=[Compound(label=g.label, children=[spoil(g.label, k) for k in g.children]) for g in a.children]), BAD + "/step/latest/Domino_v9_full_robot.step")
P = BAD + "/print/"
m = trimesh.load(P + "foot.stl"); m.update_faces([i != 100 for i in range(len(m.faces))]); m.export(P + "foot.stl")            # one triangle missing
m = trimesh.load(P + "sensor_cradle.stl"); m.invert(); m.export(P + "sensor_cradle.stl")                                        # inside out
for n in ("servo_hub_right", "face_bezel"):                                                                                     # mirror image
    m = trimesh.load(P + n + ".stl"); m.apply_scale([-1, 1, 1]); m.fix_normals(); m.export(P + n + ".stl")

ONLY = "servo_hub_right,face_bezel,top_plate"
RUN = {"holes": ["audit_robot.py", "holes", BAD], "clash_body": ["audit_robot.py", "clash_body", BAD], "clash_leg": ["audit_robot.py", "clash_leg", BAD], "swing": ["audit_robot.py", "swing", BAD],
       "prints": ["audit_robot.py", "prints", BAD], "match": ["check_prints.py", "match", BAD, ONLY], "letters": ["check_prints.py", "letters", BAD, ONLY], "solids": ["check_branding.py", "solids", CAD, BAD]}
WANT = {"holes": ["rear plate, rail hole at y 34.0", "lower plate corner hole 54.0, 26.9"], "clash_body": ["switch_bracket"], "clash_leg": ["push_rod"], "swing": ["switch body to battery", "back right hip at"],
        "prints": ["foot.stl", "sensor_cradle.stl"], "match": ["servo_hub_right", "face_bezel", "top_plate"], "letters": ["servo_hub_right", "face_bezel"], "solids": ["lower_plate changed"]}
from concurrent.futures import ThreadPoolExecutor
run = lambda c: subprocess.run([sys.executable, os.path.join(HERE, c[0])] + c[1:], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
with ThreadPoolExecutor(3) as T: J = dict(zip(RUN, T.map(run, RUN.values())))
bad = 0
for k, j in J.items():
    out = j.stdout; F = [l for l in out.splitlines() if l.startswith("FAIL")]
    for w in WANT[k]:
        hit = [l for l in F if w in l]; ok = bool(hit) and j.returncode == 1; bad += not ok
        print(("CAUGHT " if ok else "MISSED ") + f"{k}: {w}" + (f"  ({hit[0][5:150]})" if hit else "  " + f"exit code {j.returncode} " + out[-300:]))
print("missed:", bad); sys.exit(bool(bad))
