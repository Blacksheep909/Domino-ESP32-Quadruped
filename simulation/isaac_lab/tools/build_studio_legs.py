"""Build Quadruped Studio's leg meshes from the Fusion leg export.

Studio draws each leg as seven rigid links, authored in its stand pose and in
the assembly frame (mm). This puts the CAD parts (exported in the assembly pose)
onto Studio's measured pins with the same transforms build_urdf.py uses for
Isaac, so Studio and Isaac show the same robot.

1. In Fusion open body_v8 and run tools/fusion_export_parts.py with
   QUALITY = "NormalQuality" and OUT set to a scratch folder.
2. python tools/build_studio_legs.py <that folder>

Writes simulation/urdf/generated/.../meshes/v10/<right|left>_<link>.stl.
"""

from __future__ import annotations

import json
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_urdf as b  # noqa: E402

OUT = os.path.join(os.path.dirname(b.ROOT), "urdf", "generated", "Domino_URDF_Parts_Combined_Final_description", "meshes", "v10")
# build_urdf group -> Studio link (domino-config.js)
LINKS = {"hip": "ground", "thigh": "lower_driver", "crank": "coupler", "rod": "lower_diagonal",
         "shank": "lower_closure", "arm": "upper_driver", "pushrod": "upper_closure"}

# Servo horns: the right leg's horns share one name in Fusion, so the export keeps only
# one of them. The left leg's are all there, and the right ones are their reflection.
HORNS = {"thigh": "legB__hip__servo_armMirror_1_0.stl", "arm": "legB__hip__servo_armMirror_1_1_0.stl"}
WIDTH_MM = 2 * 62.375


def horn(parts, group, side):
    tris = b.read_stl(os.path.join(parts, HORNS[group]))
    if side == "right":
        tris = tris[:, ::-1].copy()  # keep the faces pointing outwards
        tris[..., 1] = WIDTH_MM - tris[..., 1]
    return tris


def write(path, tris):
    tris = tris.astype(np.float32)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    length = np.linalg.norm(normal, axis=1, keepdims=True)
    tris, normal = tris[length[:, 0] > 0], (normal / np.where(length > 0, length, 1))[length[:, 0] > 0]
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"], rec["v"] = normal, tris.reshape(-1, 9)
    with open(path, "wb") as f:
        f.write(b"Domino leg_v10, Studio stand pose, mm".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def main(parts):
    os.makedirs(OUT, exist_ok=True)
    manifest = json.load(open(os.path.join(parts, "manifest.json")))["parts"]
    for label, side, leg in (("legA", "right", "BR"), ("legB", "left", "BL")):
        pins = b.studio_points(leg)
        for group, link in LINKS.items():
            files = sorted({e["file"] for e in manifest if e["label"] == label and b.group_of(e["part"]) == group})
            # the generative bracket is 45k triangles at full quality: use the sim's light copy
            tris = np.concatenate([b.read_stl(os.path.join(b.PARTS if "Generative" in f else parts, f)) for f in files])
            if group in HORNS:
                tris = np.concatenate([tris, horn(parts, group, side)])
            a, c, a2, c2, _ = b.POSE[group]
            if a:
                to = [(pins[k][0], pins[k][2]) for k in (a2, c2)]
                tris = b.planar_transform(tris, b.V9[a], b.V9[c], *to)
            write(os.path.join(OUT, f"{side}_{link}.stl"), tris)
            print(side, link, len(tris), "triangles", [f.split("__")[-1] for f in files])


if __name__ == "__main__":
    main(sys.argv[1])
