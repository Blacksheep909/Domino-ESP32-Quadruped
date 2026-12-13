"""Refresh the robot USD in place after a CAD change that moves no joints.

Run tools/build_urdf.py first. This copies the new visual meshes, masses,
inertias and collision boxes from domino.urdf into the USD that the sim loads
(assets/domino/usd/domino.usd). Joints, loop pins, materials and colours are
not touched, and the script stops if a joint or loop pin in the URDF no longer
matches the USD: in that case rebuild with tools/make_usd.py.

Newer Isaac Sim importers write a different folder layout (usd/domino/domino.usda)
that assets.py does not load, so prefer this for geometry-only updates.

    python tools/refresh_usd.py [--check]      (any Python with numpy and usd-core)

--check changes nothing and reports whether the USD matches the URDF.
"""

from __future__ import annotations

import json
import os
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, Vt

ASSET = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets", "domino")
USD = os.path.join(ASSET, "usd", "domino.usd")
BASE = os.path.join(ASSET, "usd", "configuration", "domino_base.usd")
PHYSICS = os.path.join(ASSET, "usd", "configuration", "domino_physics.usd")


def vec(text):
    return np.array([float(v) for v in text.split()])


def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3).copy(), np.repeat(rec["n"], 3, axis=0)


def tensor(el):
    i = {k: float(el.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
    return np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])


def rotation(q):
    w, (x, y, z) = q.GetReal(), q.GetImaginary()
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quaternion(r):
    m = Gf.Matrix3d(*r.T.ravel().tolist())  # Gf is row-vector, so transpose
    q = m.ExtractRotation().GetQuat()
    return Gf.Quatf(q.GetReal(), Gf.Vec3f(q.GetImaginary()))


def check_joints(robot, stage):
    """The kinematics must be identical, otherwise this shortcut is not valid."""
    for j in robot.findall("joint"):
        if j.get("type") == "fixed":
            continue
        prim = stage.GetPrimAtPath(f"/domino/joints/{j.get('name')}")
        if not prim:
            raise SystemExit(f"joint {j.get('name')} is not in the USD: run make_usd.py")
        joint = UsdPhysics.RevoluteJoint(prim)
        want = [vec(j.find("origin").get("xyz")),
                np.degrees([float(j.find("limit").get(k)) for k in ("lower", "upper")])]
        have = [np.array(joint.GetLocalPos0Attr().Get()),
                np.array([joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()])]
        if np.abs(want[0] - have[0]).max() > 1e-5 or np.abs(want[1] - have[1]).max() > 0.01:
            raise SystemExit(f"joint {j.get('name')} moved: run make_usd.py instead")
    for pin in json.load(open(os.path.join(ASSET, "loops.json")))["loops"]:
        joint = UsdPhysics.SphericalJoint(stage.GetPrimAtPath(f"/domino/loop_pins/{pin['name']}"))
        for attr, key in ((joint.GetLocalPos0Attr(), "local0"), (joint.GetLocalPos1Attr(), "local1")):
            if np.abs(np.array(attr.Get()) - np.array(pin[key])).max() > 1e-5:
                raise SystemExit(f"loop pin {pin['name']} moved: run make_usd.py instead")


def main(check):
    robot = ET.parse(os.path.join(ASSET, "domino.urdf")).getroot()
    check_joints(robot, Usd.Stage.Open(USD))
    base, physics = Usd.Stage.Open(BASE), Usd.Stage.Open(PHYSICS)
    stale = []

    for link in robot.findall("link"):
        name = link.get("name")
        for visual in link.findall("visual"):
            source = visual.find("geometry/mesh")
            if source is None:
                continue  # the foot is a plain sphere
            stl = source.get("filename")
            points, normals = read_stl(os.path.join(ASSET, stl))
            key = os.path.splitext(os.path.basename(stl))[0]
            prim = base.GetPrimAtPath(f"/meshes/{key}/node_STL_BINARY_/mesh")
            if not prim:
                raise SystemExit(f"mesh {key} is not in the USD: run make_usd.py")
            mesh = UsdGeom.Mesh(prim)
            old = np.array(mesh.GetPointsAttr().Get())
            if old.shape == points.shape and np.abs(old - points).max() < 1e-6:
                continue
            stale.append(f"mesh {key}")
            if not check:
                mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
                mesh.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(normals))
                mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(points) // 3, 3, np.int32)))
                mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(np.arange(len(points), dtype=np.int32)))
                mesh.GetExtentAttr().Set(Vt.Vec3fArray.FromNumpy(np.stack([points.min(0), points.max(0)])))

        for n, collision in enumerate(link.findall("collision")):
            box = collision.find("geometry/box")
            if box is None:
                continue
            prim = base.GetPrimAtPath(f"/colliders/{name}/mesh_{n}")
            size, at = vec(box.get("size")), vec(collision.find("origin").get("xyz"))
            scale, move = prim.GetAttribute("xformOp:scale"), prim.GetAttribute("xformOp:translate")
            if max(np.abs(np.array(scale.Get()) - size).max(), np.abs(np.array(move.Get()) - at).max()) < 1e-6:
                continue
            stale.append(f"collider {name}/{n}")
            if not check:
                scale.Set(Gf.Vec3d(*size.tolist()))
                move.Set(Gf.Vec3d(*at.tolist()))
                cube = UsdGeom.Cube(prim.GetChild("box"))
                cube.GetExtentAttr().Set([Gf.Vec3f(*(-size / 2).tolist()), Gf.Vec3f(*(size / 2).tolist())])

        inertial = link.find("inertial")
        if inertial is None:
            continue
        api = UsdPhysics.MassAPI(physics.GetPrimAtPath(f"/domino/{name}"))
        mass, com, want = float(inertial.find("mass").get("value")), vec(inertial.find("origin").get("xyz")), tensor(inertial.find("inertia"))
        r = rotation(api.GetPrincipalAxesAttr().Get())
        have = r @ np.diag(np.array(api.GetDiagonalInertiaAttr().Get())) @ r.T
        if (abs(api.GetMassAttr().Get() - mass) < 1e-7 and np.abs(np.array(api.GetCenterOfMassAttr().Get()) - com).max() < 1e-6
                and np.abs(have - want).max() < 1e-3 * np.abs(want).max()):
            continue
        stale.append(f"mass {name}")
        if not check:
            values, axes = np.linalg.eigh(want)
            if np.linalg.det(axes) < 0:
                axes[:, 0] *= -1
            api.GetMassAttr().Set(mass)
            api.GetCenterOfMassAttr().Set(Gf.Vec3f(*com.tolist()))
            api.GetDiagonalInertiaAttr().Set(Gf.Vec3f(*values.tolist()))
            api.GetPrincipalAxesAttr().Set(quaternion(axes))

    if check:
        print("USD matches the URDF" if not stale else f"USD is stale ({len(stale)}): " + ", ".join(stale))
        return 1 if stale else 0
    base.GetRootLayer().Save()
    physics.GetRootLayer().Save()
    print(f"updated {len(stale)} items" if stale else "already up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main("--check" in sys.argv[1:]))
