"""Load Domino geometry for the figures, from the repository.

Leg parts: simulation/isaac_lab/assets/cad_export/parts (one STL per Fusion part).
They are saved in a different pose from the robot's stand pose, so each part
is moved onto Studio's measured pins with the same code the simulation uses
(simulation/isaac_lab/tools/build_urdf.py: POSE, V9, planar_transform).
Only the right leg (Fusion legA, back-right) is posed; the other legs are
copies of it (+335 mm for the front legs) or mirror images of it in the body
centre plane for the left legs, so all four legs are drawn in the same pose.

Body parts: simulation/urdf/generated/.../meshes/v7 (manifest.json), in the
same assembly frame (mm).
"""

import functools
import json
import os
import sys

import numpy as np
import trimesh

REPO = None
MESHES = "simulation/urdf/generated/Domino_URDF_Parts_Combined_Final_description/meshes"
FRONT_SHIFT_MM = 335.0
CENTRE_Y_MM = 62.375  # body centre plane (build_urdf ORIGIN y)

# DQ-01 leg item numbers: (part-name prefix in legA, item, name, material)
LEG_ROLES = [
    ("servo_hub_v2_v10", 1, "Servo hub", "print"),
    ("servo:3", 2, "Hip servo", "dark"),
    ("servo:", 18, "Drive servo", "dark"),
    ("servo_arm", 3, "Servo horn", "metal"),
    ("clamp_template", 4, "Hip clamp", "print"),
    ("L2-servo_clamp_v10", 5, "L2 servo clamp", "print"),
    ("L2:", 6, "L2 tube", "carbon"),
    ("L2_clamp_v2_v10:1", 7, "L2 clamp", "print"),
    ("L2_clamp_v2 (1)_v10", 7, "L2 clamp", "print"),
    ("rod_clamp_v10", 9, "Rod clamp", "print"),
    ("rod:", 10, "Upper leg (lower)", "carbon"),
    ("pivot_v10", 11, "Pivot", "print"),
    ("MR63ZZ", 12, "MR63ZZ bearing", "metal"),
    ("servo3_arm_v10", 13, "Servo 3 arm", "print"),
    ("push_rod_v10", 14, "Push rod", "print"),
    ("L3", 15, "L3 tube", "carbon"),
    ("Generative_Bracket", 16, "Knee bracket", "print"),
    ("foot", 17, "Foot", "dark"),
]


# body parts whose current shape is newer than the simulation meshes: file name part -> mesh/ file (cad/source/figure_meshes.py)
NEW_BODY = {"end_plate1_1": "end_plate_rear", "end_plate1_2": "end_plate_middle_rear", "end_plate1_4": "end_plate_middle_front",
            "twist_plate_v1_1__Body3": "top_plate", "twist_plate_v1_1__Body4": "pcb"}


# electronics of the older board in the simulation meshes; the V1.2B parts are in mesh/pcb_parts.stl
OLD_BOARD = ("SZBK07_buck", "XT60PW", "logic_regulator", "ESP32_DevKitC", "relay_KY", "PCA9685_module", "servo_plugs", "hardware_1__MPU6050", "voltage_current_headers")
SHIFT = {"bat_4s_holder": 4.5}      # v9: the holders sit further forward than in the simulation meshes (mm)
PACK = {"holder_1_LIPO": -12.0, "holder_2_LIPO": 308.5}      # middle of the 76 x 37 x 37 mm battery


def setup(repo):
    global REPO
    REPO = repo


def p(*parts):
    return os.path.join(REPO, *parts)


def role(name):
    for prefix, no, label, mat in LEG_ROLES:
        if name.startswith(prefix):
            return no, label, mat
    return None


def to_mesh(tris, max_faces=60000):
    m = trimesh.Trimesh(vertices=tris.reshape(-1, 3), faces=np.arange(len(tris) * 3).reshape(-1, 3), process=True)
    m.merge_vertices()
    if len(m.faces) > max_faces:
        try:
            m = m.simplify_quadric_decimation(face_count=max_faces)
        except Exception:
            pass
    return m


@functools.lru_cache(maxsize=None)
def _builder():
    sys.path.insert(0, p("simulation", "isaac_lab", "tools"))
    import build_urdf  # noqa: E402

    return build_urdf


@functools.lru_cache(maxsize=None)
def right_leg_parts():
    """[(name, item, label, material, mesh)] for the back-right leg, stand pose, assembly frame mm."""
    B = _builder()
    parts = B.load_parts()
    sp = B.studio_points("BR")
    out = []
    for group, (va, vb, sa, sb, _f) in list(B.POSE.items()) + [("base", (None, None, None, None, None))]:
        _, _, plist, pnames = parts[("legA", group)]
        for (t, _m), name in zip(plist, pnames):
            if va is not None:
                t = B.planar_transform(t, np.array(B.V9[va]), np.array(B.V9[vb]), sp[sa][[0, 2]], sp[sb][[0, 2]])
            r = role(name)
            if r is None:
                continue
            if name.startswith("MR63ZZ") and any(o[0] == name for o in out):
                pass
            out.append((name, r[0], r[1], r[2], to_mesh(t)))
    return out


def leg_parts(leg):
    """Same as right_leg_parts, moved/mirrored to FL, FR, BL or BR."""
    out = []
    for name, no, label, mat, m in right_leg_parts():
        m = m.copy()
        if leg[0] == "F":
            m.apply_translation((FRONT_SHIFT_MM, 0, 0))
        if leg[1] == "L":
            M = np.eye(4)
            M[1, 1] = -1
            M[1, 3] = 2 * CENTRE_Y_MM
            m.apply_transform(M)  # trimesh fixes the winding of a reflection
        out.append((name, no, label, mat, m))
    return out


@functools.lru_cache(maxsize=None)
def body_manifest():
    return json.load(open(p(MESHES, "v7", "manifest.json")))["parts"]


def body_material(entry):
    a = entry.get("appearance", "")
    if "Carbon" in a:
        return "carbon"
    if "Black" in a or "LIPO" in entry["file"]:
        return "dark"
    return "print"


@functools.lru_cache(maxsize=None)
def body_mesh(file, max_faces=60000):
    pack = next((x for k, x in PACK.items() if k in file), None)
    if pack is not None:
        m = trimesh.creation.box((76.0, 37.0, 37.0)); m.apply_translation((pack, 62.375, 8.6 + 18.5)); return m
    if file == "pcb_parts": return trimesh.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mesh/pcb_parts.stl"), force="mesh")
    new = next((v for k, v in NEW_BODY.items() if k in file), None)
    m = trimesh.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mesh", new + ".stl") if new else p(MESHES, "v7", file + ".stl"), force="mesh")
    if len(m.faces) > max_faces:
        try:
            m = m.simplify_quadric_decimation(face_count=max_faces)
        except Exception:
            pass
    dx = next((v for k, v in SHIFT.items() if k in file), 0)
    if dx: m.apply_translation((dx, 0, 0))
    return m


def body_parts(include=lambda f: True):
    """[(file, material, mesh)] from meshes/v7 (no leg meshes; legs come from leg_parts)."""
    out = []
    for e in body_manifest():
        f = e["file"]
        if "ref_hardware" in f and any(k in f for k in OLD_BOARD):
            continue
        if include(f):
            out.append((f, body_material(e), body_mesh(f)))
    if include("v7_ref_hardware_1__V12B_board_parts"):
        out.append(("v7_ref_hardware_1__V12B_board_parts", "dark", body_mesh("pcb_parts")))
    return out
