"""blender -b --factory-startup -P render.py -- OUTDIR [names]"""
import sys, os, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import kit; from kit import *
from hardware import *
try: from modules import MODULES
except ImportError as e: print("no modules:", e); MODULES = {}
P3 = os.path.join(HERE, "..", "..", "..", "..", "cad", "print")


def parts(files, pose=(0, 0, 0), gap=8, m=None, cols=None, crease=35):
    """Printed parts side by side, as they lie on the print bed or turned by pose."""
    n = 0
    for f in files:
        p = f if os.path.isabs(f) else os.path.join(P3, f + ".stl")
        with at(rx=pose[0], ry=pose[1], rz=pose[2]): o = stl(p, m or PRINT(), crease)
        def box_():
            bpy.context.view_layer.update(); c = [o.matrix_world @ v.co for v in o.data.vertices]; return [min(q[i] for q in c) for i in range(3)], [max(q[i] for q in c) for i in range(3)]
        import numpy as np
        bpy.context.view_layer.update(); q = np.array([(o.matrix_world @ v.co)[:2] for v in o.data.vertices])
        def size(a): c, s = math.cos(a), math.sin(a); return np.ptp(q @ (c, -s)), np.ptp(q @ (s, c))
        area = lambda d: size(math.radians(d))[0] * size(math.radians(d))[1] * (1 if d % 90 else .97)
        k = min(range(90), key=area); u, v = size(math.radians(k))      # turn it square to its smallest box
        if v > u: k += 90                                                          # long side the same way on every picture
        o.matrix_world = Matrix.Rotation(math.radians(k), 4, "Z") @ o.matrix_world; lo, hi = box_()
        dx, dy = hi[0] - lo[0], hi[1] - lo[1]; rows = dx > 1.25 * dy and len(files) == 2
        o.matrix_world = Matrix.Translation((-(lo[0] + hi[0]) / 2 if rows else n - lo[0], -n - hi[1] if rows else -(lo[1] + hi[1]) / 2, -lo[2])) @ o.matrix_world; n += (dy if rows else dx) + gap


LR = lambda n: [n + "_left", n + "_right"]
TPU = lambda: mat("#2a2a2c", .6, layers=.2)
J = {  # name: (builder, camera elevation)
    "servo_hub": (lambda: parts(LR("servo_hub")), 38), "servo_clamp": (lambda: parts(LR("servo_clamp")), 38), "knee_clamp": (lambda: parts(["knee_clamp_left"]), 38),
    "rod_clamp": (lambda: parts(LR("rod_clamp")), 38), "pivot": (lambda: parts(LR("pivot")), 48), "drive_arm": (lambda: parts(LR("drive_arm")), 48), "push_rod": (lambda: parts(LR("push_rod")), 48),
    "knee_bracket": (lambda: parts(["knee_bracket_left"], crease=60), 40), "foot": (lambda: parts(["foot"], m=TPU(), crease=60), 25),
    "end_plate_servo_side": (lambda: parts(["end_plate_servo_side"]), 48), "end_plate_pivot_side": (lambda: parts(["end_plate_pivot_side"]), 48), "front_end_plate": (lambda: parts(["front_end_plate"]), 48),
    "rod_end_clamp": (lambda: parts(["rod_end_clamp_left"]), 38), "battery_holder": (lambda: parts(["battery_holder"]), 44), "top_plate": (lambda: parts(["top_plate"]), 48), "lower_plate": (lambda: parts(["lower_plate"]), 48),
    "face_plate": (lambda: parts(["face_plate"]), 48), "bezel": (lambda: parts(["face_bezel"]), 48), "sensor_cradle": (lambda: parts(["sensor_cradle"]), 42), "speaker_saddle": (lambda: parts(["speaker_saddle"]), 42),
    "switch_bracket": (lambda: parts(["switch_bracket_19mm"]), 42), "motion_mount": (lambda: parts(["motion_mount_carrier", "motion_mount_keeper", "motion_mount_jaw_left", "motion_mount_jaw_right"], gap=5), 40),
    "antenna": (lambda: parts(LR("antenna"), m=TPU(), pose=(0, 0, 0)), 48), "servo_horn": (lambda: parts([os.path.join(HERE, "..", "mesh", "servo_horn.stl")], m=mat("#b9bdc2", .33, 1)), 42),
    "tube_photo": (lambda: [carbon(500, y=0), carbon(500, y=14), carbon(500, y=28)], 36), "tube_500": (lambda: carbon(500), 36), "tube_150a": (lambda: carbon(150), 36), "tube_150b": (lambda: carbon(150), 36), "tube_200": (lambda: carbon(200), 36),
    "m3x8_csk": (lambda: screw("csk", 3, 8), 30), "m3x14": (lambda: screw("socket", 3, 14), 30), "m3x10": (lambda: screw("socket", 3, 10), 30), "m3x18": (lambda: screw("socket", 3, 18), 30), "m3x20": (lambda: screw("socket", 3, 20), 30),
    "m3x20_csk": (lambda: screw("csk", 3, 20), 30), "m3x30": (lambda: screw("socket", 3, 30), 30), "m3x40": (lambda: screw("socket", 3, 40), 30), "m25x6": (lambda: screw("button", 2.5, 6), 30), "m2x5": (lambda: screw("pan", 2, 5, STEEL()), 30),
    "nyloc": (lambda: nut(rz=12), 36), "nylon_nut": (lambda: nut("nylon", False, rz=12), 36), "washer": (lambda: washer(), 36), "spacer": (spacer, 36), "bushing": (bushing, 36), "bearing": (bearing, 36),
    "r10k": (lambda: resistor(("BR", "BK", "BK", "RD", "BR")), 36), "r47k": (lambda: resistor(("YE", "VT", "BK", "RD", "BR")), 36),
    "r1k": (lambda: resistor(("BR", "BK", "BK", "BR", "BR")), 36), "r2k": (lambda: resistor(("RD", "BK", "BK", "BR", "BR")), 36),
    "signal_parts": (lambda: [resistor(("BU", "GY", "BK", "BR", "BR"), 5, -4), resistor(("GN", "BR", "BK", "BR", "BR"), -3, -4), ceramic(12, -10)], 40),
    **MODULES}


if __name__ == "__main__":
    a = sys.argv[sys.argv.index("--") + 1:]; out = a[0]; os.makedirs(out, exist_ok=True)
    for n in a[1:] or J:
        t = time.time(); kit.reset(); kit.CUR[:] = [Matrix()]; b = J[n]; b[0](); kit.shoot(os.path.join(out, n + ".png"), b[1], *(b[2:] or ()))
        print("RENDERED", n, round(time.time() - t, 1), flush=True)
