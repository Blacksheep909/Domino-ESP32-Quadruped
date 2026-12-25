"""Build the current robot STEP files and print files.

python build_robot.py <cad folder> <output cad folder>

Reads step/archive/body-v8-leg-v10 and source/head_motion_mount.step from the cad folder. Writes the unbranded v9 files.
Then run close_meshes.py on the new print folder, and brand_robot.py.

Changes against v8, nothing else:
 - head motion sensor mount added; the old motion sensor block on the PCB removed
 - end plates get the fourth 8.5 mm rail hole; the two plates that carry hip servo horns get 3.4 mm screw holes
 - top plate: the four PCB holes become short slots that reach the real hole pattern of the PCB (137.4 x 83.6 mm)
 - spring clamps removed
 - carbon tubes drawn as 8 x 6 mm tubes, hip servo horns turned to the assembled position
 - new: power switch bracket (16 mm and 19 mm hole)
 - both battery holders 4.5 mm forward on the rails, clear of the hip servos; the holder itself is unchanged
 - the battery block is a 76 x 37 x 37 mm envelope (listed packs are 73.5 to 76 mm long), v8 drew it 62 mm long
"""
import math, os, sys
from build123d import *

SRC, OUT = sys.argv[1], sys.argv[2]
V8 = SRC + "/step/archive/body-v8-leg-v10/"
YC = 62.375
HOLDER_SHIFT = 4.5                                # mm forward from the v8 place: 1.0 mm to the end plate in front of it
BATTERY_X = {"rear": -12.0, "front": 308.5}       # middle of the pack along the robot
PACK = (76.0, 37.0, 37.0)                         # envelope of the listed 4S 1500 mAh packs
WHITE, BLACK, METAL, GREY, RED = Color(.93, .93, .9), Color(.12, .12, .13), Color(.7, .72, .74), Color(.5, .5, .5), Color(.55, .1, .12)


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cyl(p, d, r, length):
    """Cylinder from p along the unit vector d."""
    return Plane(origin=p, z_dir=d) * Cylinder(r, length, align=(Align.CENTER, Align.CENTER, Align.MIN))


def switch_bracket(hole):
    """Bolts on top of the two rear top clamps. The switch faces the rear, its body goes through the right window of the end plate."""
    ys, zs, x0 = 36.7, 23.25, -98.0
    b = box(-100.5, -81.0, 6.2, 118.5, 47.6, 50.6)                      # flange over both clamps
    b += box(x0, x0 + 3, 20.0, 104.7, 38.0, 47.6)                       # stiffener between the clamps
    b += box(x0, x0 + 3, 20.7, 52.7, 9.0, 47.6)                         # panel
    for y in (20.7, 50.7):
        b += box(x0, -80.7, y, y + 2, 9.0, 47.6)                        # webs that rest on the end plate
    b -= cyl((x0 - 1, ys, zs), (1, 0, 0), hole / 2 + .1, 5)
    for y in (13.1, 111.65):
        b -= cyl((-90.5, y, 47), (0, 0, 1), 1.7, 5)
    return b.solids()[0]


def tube(s):
    f = max((q for q in s.faces() if q.geom_type == GeomType.CYLINDER), key=lambda q: q.area)
    ax = f.geom_adaptor().Cylinder().Axis(); d, p = ax.Direction(), ax.Location()
    d, p = Vector(d.X(), d.Y(), d.Z()), Vector(p.X(), p.Y(), p.Z())
    ts = [(v.center() - p).dot(d) for v in s.vertices()]
    lo, hi = min(ts), max(ts)
    n = round(hi - lo)
    q = p + d * ((lo + hi - n) / 2)
    return (cyl(q, d, 4.0, n) - cyl(q, d, 3.0, n)).solids()[0]


NAMES = [  # start of the old name, new name, colour
    ("twist_plate_lower", "lower_plate", WHITE), ("twist_plate_v1", "top_plate", WHITE), ("LIPO", "ref_battery", BLACK), ("SOLID", "battery_holder", WHITE),
    ("body_v1_clamp", "rod_end_clamp", WHITE), ("end_plate1", "end_plate", WHITE), ("v7_end_plate_face_mount", "front_end_plate", WHITE), ("v7_face_plate", "face_plate", WHITE),
    ("v7_face_bezel", "face_bezel", WHITE), ("v7_tof_cradle", "sensor_cradle", WHITE), ("v7_antennas", "antenna", BLACK), ("v7_audio_saddle", "speaker_saddle", WHITE),
    ("IMU_carrier", "motion_mount_carrier", WHITE), ("IMU_keeper", "motion_mount_keeper", WHITE), ("IMU_jaw_right", "motion_mount_jaw_right", WHITE), ("IMU_jaw_left", "motion_mount_jaw_left", WHITE),
    ("M3x10", "screw_M3x10", METAL), ("ASSUMED_GY", "ref_motion_sensor_board", RED), ("ASSUMED_comp", "ref_motion_sensor_parts", GREY), ("REF_", "ref_", GREY), ("ref_", "ref_electronics_", GREY)]
LEG = [("servo_arm", "servo_horn", METAL), ("servo_hub", "servo_hub", WHITE), ("servo3_arm", "drive_arm", WHITE), ("servo", "servo", RED), ("L2-servo_clamp", "servo_clamp", WHITE), ("L2_clamp", "knee_clamp", WHITE), ("L2", "upper_leg_tube", BLACK),
       ("rod_clamp", "rod_clamp", WHITE), ("rod", "carbon_rod", BLACK), ("L3", "lower_leg_tube", BLACK), ("pivot", "pivot", WHITE), ("push_rod", "push_rod", WHITE), ("Generative", "knee_bracket", WHITE),
       ("foot", "foot", BLACK), ("MR63ZZ", "bearing", METAL)]


def leaves(c, path=()):
    if not c.children:
        return [path + (c.label,)] * len(c.solids())
    return [x for k in c.children for x in leaves(k, path + (c.label,))]


def load(f):
    a = import_step(f); n, s = leaves(a), a.solids()
    assert len(n) == len(s), (len(n), len(s))
    return list(zip(n, s))


def input_parts():
    """The v8 robot with its reference parts numbered (ref_01, ...), plus the head motion sensor mount."""
    out, i = [], 0
    for path, s in load(V8 + "Domino_v8_full_robot.step"):
        if path[-1] == "v7_ref_hardware":
            i += 1
            if i == 15: continue                                        # old motion sensor block on the PCB
            path = path[:-1] + ("ref_%02d" % i,)
        out.append((path, s))
    return out + load(SRC + "/source/head_motion_mount.step")


def named(s, label, colour):
    s = Solid(s.wrapped); s.label, s.color = label, colour
    return s


def leg_part(path, s):
    """New name and shape of one leg part, or None for a part the robot does not use."""
    own = path[-1]
    if own.startswith("spring_clamp"):
        return None
    if own == "SOLID":
        own = "servo"
    for a, b, c in LEG:
        if own.startswith(a):
            return named(tube(s) if "tube" in b or b == "carbon_rod" else s, b, c)
    raise SystemExit("unknown leg part " + own)


def group(label, parts):
    return Compound(label=label, children=parts)


def main():
    full = input_parts()
    body, head, refs, legs, spring = [], [], [], {}, None
    for path, s in full:
        own, b = path[-1], s.bounding_box()
        if any(p.startswith("leg_v10") for p in path):
            side = "left" if b.center().Y > YC else "right"; end = "front" if b.center().X > 200 else "back"
            if own.startswith("spring_clamp"):
                continue
            k = leg_part(path, s)
            if k.label == "servo_horn" and abs(b.size.X - 6) < .1:      # hip horn: arm up, as fitted
                yy = 0.0 if side == "right" else 2 * YC
                k = named(s.rotate(Axis((0, yy, 10.5), (1, 0, 0)), 90 if side == "right" else -90), "servo_horn", METAL)
            legs.setdefault(f"leg_{end}_{side}", []).append(k); continue
        if own == "L0":
            body.append(named(tube(s), "body_rail_500", BLACK)); continue
        if own.startswith("twist_plate_v1") and b.min.Z < 47:           # flat PCB marker
            refs.append(named(box(149.25 - 72.5, 149.25 + 72.5, YC - 45.5, YC + 45.5, 43.0, 44.6), "ref_PCB", Color(.1, .4, .25))); continue
        for a, n, c in NAMES:
            if own.startswith(a):
                n = own.replace(a, n) if a in ("REF_", "ref_") else n; break
        else:
            raise SystemExit("unknown part " + own)
        if n == "battery_holder":
            s = s.moved(Location((HOLDER_SHIFT, 0, 0)))
        if n == "ref_battery":
            x = BATTERY_X["front" if b.min.X > 200 else "rear"]
            s = box(x - PACK[0] / 2, x + PACK[0] / 2, YC - PACK[1] / 2, YC + PACK[1] / 2, b.min.Z, b.min.Z + PACK[2])
        if n == "end_plate":
            s = s - cyl((b.min.X - 1, 34.0, 2.5), (1, 0, 0), 4.25, 12)
            if abs(b.min.X - 34.0) > 1:                                 # rear and middle-front plate: hip servo side
                for y in (0.0, 2 * YC):
                    for z in (10.5, 34.5):
                        s = s - cyl((b.min.X - 1, y, z), (1, 0, 0), 1.7, 12)
                n = "end_plate_servo_side"
            else:
                n = "end_plate_pivot_side"
            s = s.solids()[0]
        if n == "top_plate":
            for sx in (-1, 1):
                for sy in (-1, 1):
                    p, q = (67.5 * sx, 40 * sy), (68.7 * sx, 41.8 * sy)
                    for i in range(13):                                 # slot: hull of the old and the new hole
                        f = i / 12
                        s = s - cyl((149.25 + p[0] + f * (q[0] - p[0]), YC + p[1] + f * (q[1] - p[1]), 47), (0, 0, 1), 1.6, 9)
            s = s.solids()[0]
        if own[:4] == "ref_" and own[4:] in ("08", "09", "10", "11", "12", "13", "14", "16"):
            s = s.moved(Location((0, 0, -1.6)))                         # parts hang from the parts side of the PCB
        k = named(s, n, c)
        (refs if n.startswith("ref_") else head if b.min.X > 290 and "clamp" not in n else body).append(k)
    b19, b16 = switch_bracket(19.0), switch_bracket(16.0)
    body += [named(b19, "switch_bracket", WHITE)]
    st = OUT + "/step/latest/"; os.makedirs(st, exist_ok=True)
    robot = [group("body", body), group("head", head)] + [group(k, v) for k, v in legs.items()] + [group("reference_parts", refs)]
    export_step(group("Domino_robot", robot), st + "Domino_v9_full_robot.step")
    # single legs keep the pose and place of the previous leg files
    for side, old in (("right", "Domino_v8_leg_right_FR_BR.step"), ("left", "Domino_v8_leg_left_FL_BL.step")):
        export_step(group("leg_" + side, [k for k in (leg_part(p, s) for p, s in load(V8 + old)) if k]), st + f"Domino_v9_leg_{side}.step")
    # print files, flat side down
    pr = OUT + "/print/"; os.makedirs(pr, exist_ok=True); done = {}
    everything = body + head + [k for v in ("leg_back_right", "leg_back_left") for k in legs[v]]
    hand = {"rod_end_clamp", "antenna"}
    skip = ("ref_", "body_rail", "servo_horn", "bearing", "screw_", "upper_leg_tube", "carbon_rod", "lower_leg_tube")
    for k in everything:
        if k.label.startswith(skip) or k.label == "servo": continue
        n = k.label; right = k.bounding_box().center().Y < YC
        if n in hand or (k in legs["leg_back_right"] + legs["leg_back_left"] and n != "foot"): n += "_right" if right else "_left"
        if n == "foot" and not right: continue
        done.setdefault(n, k)
    done["switch_bracket_19mm"] = done.pop("switch_bracket"); done["switch_bracket_16mm"] = b16
    flat = {"switch_bracket_19mm": (-1, 0, 0), "switch_bracket_16mm": (-1, 0, 0)}
    for n, k in done.items():
        pl = [q for q in k.faces() if q.geom_type == GeomType.PLANE]
        d = Vector(*flat[n]) if n in flat else (lambda q: q.normal_at(q.center()))(max(pl, key=lambda q: q.area))
        q = Plane(origin=(0, 0, 0), z_dir=d * -1).to_local_coords(Solid(k.wrapped)); bb = q.bounding_box()
        q = Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * q
        export_stl(q, pr + n + ".stl", tolerance=.02, angular_tolerance=.15)
    print(len(done), "print files:", ", ".join(sorted(done)))


if __name__ == "__main__":
    main()
