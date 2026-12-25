"""Exploded assembly figures for DQ-02: where every fastener goes.

Parts come from the leg_v10 and body_v8 CAD (posed right leg, BR; outboard is -Y).
The CAD has no fasteners, so screws, washers, nylocs, spacers and the hip horn
are modelled here from their nominal sizes and placed on the hole axes measured
from the CAD. Each piece of hardware is pulled out along its own insertion axis,
with an arrow towards its hole and a balloon holding its DQ-01 / DQ-02 ID.
The horn (3) is only modelled at the hip; the same mesh is placed on the two drive shafts.
Its second hole is 24 mm from the shaft, which matches the second hole in the servo 3 arm,
the L2 servo clamp and the end plates.

  python draw_exploded.py [--only fig_x_hub,...]
"""
from __future__ import annotations

import argparse
import os

import numpy as np
import trimesh

import labels
import lineart as L
import model

HERE = os.path.dirname(os.path.abspath(__file__))
Y = np.array([0.0, 1.0, 0.0])
X = np.array([1.0, 0.0, 0.0])
Zv = np.array([0.0, 0.0, 1.0])


def out(name):
    return os.path.join(HERE, name + ".png")


# ------------------------------------------------------------------ hardware meshes
def _frame(axis, centre):
    """Transform taking +Z to `axis` and the origin to `centre`."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    T = trimesh.geometry.align_vectors([0, 0, 1], a)
    T[:3, 3] = centre
    return T


def _cyl(r, z0, z1, axis, origin, sections=24):
    m = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sections)
    m.apply_translation([0, 0, (z0 + z1) / 2])
    m.apply_transform(_frame(axis, origin))
    return m


def _ring(r0, r1, z0, z1, axis, origin, sections=28):
    m = trimesh.creation.annulus(r_min=r0, r_max=r1, height=z1 - z0, sections=sections)
    m.apply_translation([0, 0, (z0 + z1) / 2])
    m.apply_transform(_frame(axis, origin))
    return m


def screw(head_face, d, length):
    """Socket-head M3: head behind head_face, shank along d."""
    return trimesh.util.concatenate([_cyl(2.75, -3.0, 0.0, d, head_face), _cyl(1.5, 0.0, length, d, head_face)])


def washer(face, d):
    return _ring(1.7, 4.0, 0.0, 0.5, d, face)


def nut(face, d):
    return trimesh.util.concatenate([_ring(1.5, 3.17, 0.0, 4.0, d, face, sections=6)])


def spacer(face, d, length=3.0):
    return _ring(1.6, 2.8, 0.0, length, d, face)


def bearing(face, d):
    return _ring(1.5, 3.0, 0.0, 2.5, d, face)


class Fig:
    """Collects items, labels and lines for one exploded figure."""

    def __init__(self):
        self.items, self.tags, self.lines = [], [], []

    def part(self, mesh, material="print", style="new", key=None, tag=None, crease=None):
        it = L.Item(mesh, material, style, key=key, crease=crease)
        self.items.append(it)
        if tag:
            self.tags.append((it, tag))
        return it

    def hw(self, mesh, material="metal", tag=None):
        return self.part(mesh, material, key=("hw", 0), tag=tag)

    def leg(self, no, style="new", which=None, offset=(0, 0, 0), tag=None, near=None):
        its = leg(no, style, which, offset)
        self.items += its
        if tag:
            self.tags.append(((its[0], near) if near is not None else its[0], tag))
        return its

    def ghost(self, *nos):
        for no in nos:
            self.items += leg(no, "old")

    def body(self, include, style="old", offset=(0, 0, 0), tag=None):
        out_ = []
        for file, mat, m in model.body_parts(include):
            mm = m.copy()
            mm.apply_translation(offset)
            out_.append(self.part(mm, mat, style, key=("body" if style == "old" else "part", file)))
        if tag:
            self.tags.append((out_[0], tag))
        return out_

    def arrow(self, a, b):
        self.lines.append((np.asarray(a, float), np.asarray(b, float), "arrow"))

    def axis(self, a, b):
        self.lines.append((np.asarray(a, float), np.asarray(b, float), "axis"))

    def stack(self, p, d, faces, length, washers=(True, True), has_nut=True, gap=9.0, tail=None,
              material="dark", label=None, names=False, head=None):
        """One screw on axis d through p, with its washers and nut pulled out along the axis.

        faces: where the stack of parts starts and ends along d. names: also label the washer and the nut.
        """
        p = np.asarray(p, float)
        d = np.asarray(d, float) / np.linalg.norm(d)
        f0, f1 = faces
        at = lambda s: p + d * s  # noqa: E731
        tail = gap if tail is None else tail
        s = f0 - gap
        if washers[0]:
            self.hw(washer(at(s - 0.5), d), tag="Washer" if names else None)
            s -= gap * 0.7
        hf = s - length
        self.hw(screw(at(hf), d, length), material, tag=label)
        self.arrow(at(f0 - gap + 0.3), at(f0 - 0.5))
        e = f1 + 3.0
        if has_nut:
            e = f1 + tail
            self.arrow(at(e), at(f1 + 0.5))
            if washers[1]:
                self.hw(washer(at(e), d))
                e += gap * 0.6
            self.hw(nut(at(e), d), tag="Nyloc nut" if names else None)
            e += 4.0
        self.axis(at(hf - 5.0), at(e + 2.0))

    def transform(self, T):
        """Move the whole figure (a bench subassembly) with 4x4 transform T."""
        tp = lambda q: (T @ np.append(np.asarray(q, float), 1.0))[:3]  # noqa: E731
        for it in self.items:
            it.mesh = it.mesh.copy()
            it.mesh.apply_transform(T)
        self.tags = [((t[0], tp(t[1])) if isinstance(t, tuple) else t if isinstance(t, (L.Item, list)) else tp(t), s)
                     for t, s in self.tags]
        self.lines = [(tp(a), tp(b), k) for a, b, k in self.lines]

    def save(self, name, view, width_px=1700, skip=(), pad=7.0):
        """Crop to the parts being fitted; parts already fitted run off the frame."""
        R = L.view_matrix(view["elev"], view["azim"])
        pts = [it.mesh.vertices for it in self.items if it.style == "new" and it.key[0] not in skip]
        pts += [np.array([a, b]) for a, b, k in self.lines]
        sp = np.concatenate(pts) @ R.T
        side = np.array([pad, pad, 0.0])
        dr = L.Drawing(self.items, width_px=width_px, margin=0.0, extent=(sp.min(0) - side, sp.max(0) + side), **view)
        labels.save(dr, out(name), self.tags, self.lines)
        print("wrote", name)


# ------------------------------------------------------------------ CAD helpers
PARTS = None
SP = None


def parts():
    global PARTS, SP
    if PARTS is None:
        PARTS = model.right_leg_parts()
        SP = model._builder().studio_points("BR")
    return PARTS


def leg(no, style="new", which=None, offset=(0, 0, 0)):
    """Leg part(s) by item number as Items; which = name filter."""
    out_ = []
    for name, n, label, mat, m in parts():
        if n == no and (which is None or which(name)):
            mm = m.copy()
            mm.apply_translation(offset)
            # the knee bracket is an organic shape: only its real edges
            out_.append(L.Item(mm, mat, style, key=(n, name), crease=70 if no == 16 else None))
    return out_


def centre_of(items):
    v = np.concatenate([it.mesh.vertices for it in items])
    return (v.min(0) + v.max(0)) / 2


ROD_L2 = lambda n: "(1)" in n  # noqa: E731  the rod's knee clamp
UPPER_L2 = lambda n: "(1)" not in n  # noqa: E731

# joint axis points (x, z) and the outer/inner faces of the part stack along y (measured, BR leg)
J = {
    "P2": ((12.0, 50.5), (-45.8, -30.8)), "P3": ((-12.0, 29.5), (-45.8, -30.8)),
    "P5": ((-32.0, 24.1), (-48.1, -28.1)), "P6": ((-124.4, -124.2), (-54.1, -22.1)),
    "P4": ((-144.4, -89.6), (-54.1, -22.1)), "L": ((-12.0, -10.5), (-40.6, -30.0)),
    "U": ((12.0, 10.5), (-40.6, -30.0)),
    "C1": ((-18.2, -26.9), (-44.2, -30.0)),
    "C3": ((-109.5, -119.4), (-44.2, -32.0)), "C4": ((-48.3, 17.7), (-44.2, -32.0)),
    "C5": ((-139.7, -74.8), (-44.2, -32.0)),
}


def jp(code):
    (x, z), _ = J[code]
    return np.array([x, 0.0, z])


def horn_on(code, arm):
    """The hip horn mesh placed on drive shaft U or L; arm = (x, z) direction of its second hole."""
    m = leg(3)[0].mesh.copy()
    m.apply_translation([70.5, 0.0, -10.5])            # outer face at x=0, shaft on the x axis, arm along +y
    a = np.array([arm[0], 0.0, arm[1]]) / np.hypot(*arm)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = Y, a, np.cross(Y, a)
    T[:3, 3] = jp(code) + Y * -30.0
    m.apply_transform(T)
    return m


L_HORN2 = np.array([-28.9, 0.0, -27.55])               # second horn hole under the servo clamp
U_HORN2 = np.array([12.0, 0.0, 34.5])                  # second horn hole behind the servo 3 arm
LDIR = (-16.9, -17.1)


def button(head_face, d, length):
    return trimesh.util.concatenate([_cyl(2.85, -1.6, 0.0, d, head_face), _cyl(1.5, 0.0, length, d, head_face)])


def small_screw(head_face, d, length, r=1.25, rh=2.2, hh=1.8):
    return trimesh.util.concatenate([_cyl(rh, -hh, 0.0, d, head_face), _cyl(r, 0.0, length, d, head_face)])


def _hex_key(tip, d, af, long, short):
    """Hex key: long arm ends at tip and points along d, short arm hangs down."""
    r, e = af / 3 ** .5, tip - d * long
    return trimesh.util.concatenate([trimesh.creation.cylinder(r, segment=[e, tip], sections=6), trimesh.creation.cylinder(r, segment=[e, e - Zv * short], sections=6)])


def csk_screw(head_face, d, length):
    """M3 countersunk: cone head ending at head_face + 1.7 along d."""
    a = np.asarray(d, float) / np.linalg.norm(d)
    cone = trimesh.creation.cone(radius=3.0, height=3.4, sections=24)   # tip along +z
    cone = cone.slice_plane([0, 0, 1.7], [0, 0, -1], cap=False)
    cone.apply_transform(_frame(a, head_face))
    return trimesh.util.concatenate([cone, _cyl(1.5, 1.7, length, a, head_face)])


def turn_level(f, a, b, flip=True):
    """Turn a bench subassembly about Y so the line a-b lies level."""
    d = b - a
    ang = np.arctan2(d[2], d[0])
    f.transform(trimesh.transformations.rotation_matrix((np.pi if flip else 0) + ang, [0, 1, 0], point=a))


# ------------------------------------------------------------------ leg figures
VIEW_OUT = dict(elev=22, azim=-118)   # from outboard, behind, above


def fig_x_hub():
    """Step 1: hip servo into the end of the hub."""
    f = Fig()
    f.leg(1, tag="Servo hub", near=(20, 0, 31))
    f.leg(2, offset=(-40, 0, 0), tag="Hip servo\nshaft near the numbered side")
    k = 0
    for z in (24.5, -24.5):
        for yy in (-5.0, 5.0):
            f.stack((0.0, yy, z), X, (-53.5 - 40.0, -40.5), 12.0, washers=(True, False), has_nut=False,
                    label="Servo bag screw + washer\n4 places, no nut" if k == 0 else None)
            k += 1
    f.tags.append((f.items[2], "Washer"))
    f.save("fig_x_hub", dict(elev=32, azim=-140), width_px=1600)


def fig_x_hub_drives():
    """Step 2: two drive servos into the side of the hub."""
    f = Fig()
    f.ghost(2)
    f.leg(1, tag="Servo hub", near=(-30, 0, 31))
    sv = f.leg(18, offset=(0, -42.0, 0))
    sv = sorted(sv, key=lambda it: centre_of([it])[0])
    f.tags += [(sv[0], "Lower drive servo, at number 2\nshaft low, cable at the bottom"), (sv[1], "Upper drive servo, at number 3\nshaft high, cable at the top")]
    n0 = len(f.items)
    for z in (24.5, -24.5):
        for x in (-17.2, -7.2, 6.8, 16.8):
            f.stack((x, 0.0, z), Y, (-13.0 - 42.0, 10.0), 30.0, gap=8.0, tail=10.0)
    f.tags += [(f.items[n0 + 16], "Washer"), (f.items[n0 + 17], "M3 x 30, 8 places"), (f.items[n0 + 3], "Nyloc nut")]
    f.save("fig_x_hub_drives", dict(elev=34, azim=-128), width_px=1700)


def fig_x_pivot_rod():
    """Step 3: pivot, bearing, spacers, rod clamp, rod, the rod's knee clamp."""
    f = Fig()
    u = jp("P4") - jp("P5")
    u /= np.linalg.norm(u)
    off = u * 42.0                                   # rod and clamps pulled off the pivot, along the rod
    f.leg(11, tag="Pivot", near=jp("P3") * 0.5 + jp("L") * 0.5 + Y * -40.6)
    f.leg(10, offset=off, tag="Upper leg (lower)")
    f.leg(9, offset=off, tag="Rod clamp")
    f.leg(7, which=ROD_L2, offset=off, tag="Knee clamp")
    f.hw(bearing(jp("L") + Y * (-40.6 - 16.0), Y), tag="MR63ZZ bearing")
    f.arrow(jp("L") + Y * (-40.6 - 13.0), jp("L") + Y * (-40.6 - 0.5))
    for c in ("P3", "P5"):
        f.hw(spacer(jp(c) + Y * (-40.6 - 16.0), Y), tag="3 mm spacer, 2 places" if c == "P3" else None)
        f.arrow(jp(c) + Y * (-40.6 - 13.0), jp(c) + Y * (-40.6 - 0.5))
    f.arrow(jp("P5") + off * 0.62 + Y * -38.1, jp("P5") + off * 0.2 + Y * -38.1)
    f.stack(jp("P5") + off, -Y, (28.1, 48.1), 30.0, gap=12.0, tail=26.0,
            label="Pivot-to-rod-clamp pin\nM3 x 30")
    f.stack(jp("C4") + off, -Y, (32.0, 44.2), 18.0, gap=12.0, label="Rod-clamp pinch screw\nM3 x 18")
    f.stack(jp("C5") + off, Y, (-44.2, -32.0), 18.0, tail=22.0, names=True,
            label="Knee-clamp pinch screw\nM3 x 18")
    turn_level(f, jp("P5"), jp("P4"))
    f.save("fig_x_pivot_rod", dict(elev=34, azim=-104), width_px=1900)


def fig_x_servo_clamp():
    """Step 4a: servo clamp onto the lower horn; the countersunk screw 24 mm from the shaft, in through the open end of the tube socket."""
    f = Fig()
    f.ghost(1, 2, 18)
    f.part(horn_on("L", LDIR), "metal", key=("horn", "L"), tag="Servo horn")
    f.leg(5, offset=Y * -45.0, tag="Servo clamp")
    pl, q = jp("L"), L_HORN2
    f.axis(pl + Y * -96.0, pl + Y * -22.0)
    f.arrow(pl + Y * -66.0, pl + Y * -31.0)
    u = (q - pl) / np.linalg.norm(q - pl)                 # along the tube socket, away from the shaft
    s = q + Y * (-45.0 - 38.1)                             # screw axis at the middle of the socket
    f.hw(csk_screw(s + u * 34.0 - Y * 4.0, Y, 8.0), "dark", tag="M3 x 8 countersunk\nthrough the end of the socket")
    f.arrow(s + u * 30.0, s + u * 14.0)
    f.axis(q + Y * -103.0, q + Y * -22.0)
    f.hw(_hex_key(q + Y * -92.0, Y, 2.0, 46.0, 14.0), "metal", tag="2 mm hex key\nthrough the outer wall")
    f.save("fig_x_servo_clamp", VIEW_OUT, width_px=1500)


def fig_x_thigh():
    """Step 4b: upper leg tube and its three clamps."""
    f = Fig()
    f.leg(6, tag="Upper leg (upper)", near=(-85, -38, -87))
    f.leg(5, tag="Servo clamp", near=jp("L") + Y * -36)
    f.leg(7, which=UPPER_L2, tag="Knee clamp")
    f.stack(jp("C1"), Y, J["C1"][1], 20.0, tail=24.0, names=True, label="Servo-clamp pinch screw\nM3 x 20")
    f.stack(jp("C3"), Y, J["C3"][1], 18.0, tail=24.0, label="Knee-clamp pinch screw\nM3 x 18")
    turn_level(f, jp("L"), jp("P6"))
    f.save("fig_x_thigh", dict(elev=42, azim=-104), width_px=1900)


def fig_x_pivot_on():
    """Step 5: pivot and rod onto the lower drive shaft."""
    f = Fig()
    f.ghost(1, 2, 18, 5, 6)
    f.items += leg(7, "old", which=UPPER_L2)
    off = np.array([0, -34.0, 0])
    f.leg(11, offset=off, tag="Pivot", near=jp("P3") * .5 + jp("L") * .5 + Y * -74)
    f.leg(12, offset=off, tag="Bearing, already in the pivot")
    f.leg(9, offset=off)
    f.leg(10, offset=off, tag="Upper leg (lower),\nfrom step 3")
    f.leg(7, which=ROD_L2, offset=off)
    pl = jp("L")
    f.arrow(pl + Y * (-40.6 - 30.0), pl + Y * (-40.6 - 2.0))
    f.hw(screw(pl + Y * (-40.6 - 34.0 - 32.0), Y, 18.0), "dark", tag="M3 x 18, no washer")
    f.axis(pl + Y * (-40.6 - 72.0), pl + Y * -24.0)
    f.save("fig_x_pivot_on", VIEW_OUT, width_px=1500, skip=(10, 7))


def fig_x_arm():
    """Step 6a: servo 3 arm onto the upper horn."""
    f = Fig()
    f.ghost(1, 2, 18)
    f.part(horn_on("U", (0.0, 1.0)), "metal", key=("horn", "U"), tag="Servo horn\narm straight up")
    off = Y * -32.0
    f.leg(13, offset=off, tag="Drive arm", near=(12, -72, 22))
    for q, t in ((jp("U"), "M3 x 18 + washer\ninto the servo shaft"),
                 (U_HORN2, "M3 x 18 + washer\ninto the horn's second hole")):
        s0 = -40.6 - 32.0
        f.hw(washer(q + Y * (s0 - 10.0), Y))
        f.hw(screw(q + Y * (s0 - 36.0), Y, 18.0), "dark", tag=t)
        f.arrow(q + Y * (s0 - 9.0), q + Y * (s0 - 0.5))
        f.arrow(q + Y * (-30.0 - 20.0), q + Y * -31.0)
        f.axis(q + Y * (s0 - 42.0), q + Y * -24.0)
    p = np.array([12.0, 0, 50.5])
    f.hw(spacer(p + Y * (-40.6 - 32.0 - 18.0), Y), tag="3 mm spacer")
    f.arrow(p + Y * (-40.6 - 32.0 - 14.5), p + Y * (-40.6 - 32.5))
    f.axis(p + Y * (-40.6 - 32.0 - 22.0), p + Y * (-30.0 - 30.0))
    f.save("fig_x_arm", dict(elev=20, azim=-128), width_px=1500)


def fig_x_drive():
    """Step 6b: push rod between the arm and the pivot."""
    f = Fig()
    f.ghost(1, 2, 18, 5, 6, 9, 10, 11, 12, 13)
    f.items += leg(7, "old")
    f.leg(14, tag="Push rod", near=(-2, -45, 44))
    f.stack(jp("P2"), Y, J["P2"][1], 20.0, washers=(True, False), gap=13.0, tail=20.0, names=True, label="Arm-to-push-rod pin\nM3 x 20")
    f.stack(jp("P3"), Y, J["P3"][1], 20.0, washers=(True, False), gap=13.0, tail=20.0, label="Pivot-to-push-rod pin\nM3 x 20")
    f.save("fig_x_drive", dict(elev=30, azim=-122), width_px=1500, pad=12)


def l3_axis():
    v0 = np.concatenate([it.mesh.vertices for it in leg(15)])
    c0 = v0.mean(0)
    u = np.linalg.svd(v0 - c0)[2][0]
    u = u if u[2] < 0 else -u                          # towards the foot
    return c0, u, ((v0 - c0) @ u).min()


def fig_x_shank():
    """Step 7a, on the bench: lower leg tube into the knee bracket, two pinch screws, foot."""
    f = Fig()
    c0, u, t0 = l3_axis()
    top = c0 + u * t0
    f.leg(16, tag="Knee bracket")
    f.leg(15, offset=u * 85.0, tag="Lower leg")
    f.leg(17, offset=u * 125.0, tag="Foot")
    f.axis(top - u * 6.0, top + u * 345.0)
    f.arrow(top + u * 83.0, top + u * 68.0)
    f.arrow(top + u * 322.0, top + u * 290.0)
    for k, (bx, bz) in enumerate(((-167.9, -103.3), (-147.9, -137.9))):
        f.stack((bx, 0.0, bz), Y, (-44.2, -32.0), 18.0, gap=11.0, tail=40.0, names=k == 0,
                label="Bracket pinch screw\nM3 x 18, 2 places" if k == 0 else None)
    turn_level(f, top, top + u * 100, flip=False)
    f.save("fig_x_shank", dict(elev=48, azim=-84), width_px=2000)


def fig_x_knee():
    """Step 7b: knee bracket onto the two knee clamps."""
    f = Fig()
    f.ghost(6, 10)
    c0, u, _ = l3_axis()
    off = u * 125.0
    f.leg(7, which=ROD_L2, tag="Knee clamp of\nupper leg (lower)")
    f.leg(7, which=UPPER_L2, tag="Knee clamp of\nupper leg (upper)")
    f.leg(16, offset=off, tag="Knee bracket")
    f.leg(15, offset=off)
    for k, c in enumerate(("P4", "P6")):
        p = jp(c)
        f.hw(spacer(p + Y * (-48.1 - 13.0), Y), tag="3 mm spacer\none in each end of both clamps" if k else None)
        f.arrow(p + Y * (-48.1 - 9.5), p + Y * (-48.1 - 0.5))
        if k:
            f.arrow(p + off * 0.64 + Y * -38.1, p + off * 0.44 + Y * -38.1)
    f.stack(jp("P4") + off, Y, J["P4"][1], 40.0, gap=12.0, tail=24.0, names=True, label="Knee pin, upper leg (lower)\nM3 x 40")
    f.stack(jp("P6") + off, Y, J["P6"][1], 40.0, gap=12.0, tail=24.0, label="Knee pin, upper leg (upper)\nM3 x 40")
    f.save("fig_x_knee", dict(elev=26, azim=-124), width_px=1700, skip=(15,))


# ------------------------------------------------------------------ head
YC = 62.35
HEAD = {"ep": "v7_end_plate_face_mount_1__end_plate_v7", "fp": "v7_face_plate_1__face_plate",
        "bz": "v7_face_bezel_1__face_bezel", "cr": "v7_tof_cradle_1__tof_cradle_20deg",
        "aR": "v7_antennas_1__antenna_R", "aL": "v7_antennas_1__antenna_L",
        "sR": "v7_ref_hardware_1__MG90S_R", "sL": "v7_ref_hardware_1__MG90S_L",
        "oR": "v7_ref_hardware_1__OLED_2_42in_SSD1309_R", "oL": "v7_ref_hardware_1__OLED_2_42in_SSD1309_L",
        "tof": "v7_ref_hardware_1__VL53L5CX_breakout", "sd": "v7_audio_saddle_1__speaker_amp_saddle",
        "spk": "v7_ref_hardware_1__Speaker_2831_4ohm_3W", "amp": "v7_ref_hardware_1__MAX98357A_breakout"}
SX, PZ = 389.75, 42.9                       # MG90S: mid-gap x, shaft height (body_v7_generate PARAMS)
EAR_Z = 23.7                                # lower ear screw hole
E0 = 38.1                                   # outboard face of the right servo web
FACE_BOLTS = [(-11.6, 6.0), (-11.6, 28.0), (2 * YC + 11.6, 6.0), (2 * YC + 11.6, 28.0), (YC - 14.0, 3.5),
              (YC + 14.0, 3.5)]
BEZEL_SCREWS = [(yy, zz) for zz in (-3.0, 46.5) for yy in (YC - 88.0 + 10.65, YC, YC + 88.0 - 10.65)]


def hmesh(key, off=(0, 0, 0)):
    m = model.body_mesh(HEAD[key], max_faces=60000).copy()
    m.apply_translation(off)
    return m


def fig_x_head_mount():
    """On the bench: bare face plate onto the front end plate, 6 M3 countersunk screws from behind."""
    f = Fig()
    f.part(hmesh("ep"), key=("ep", 0), tag="Front end plate")
    off = np.array([55.0, 0, 0])
    f.part(hmesh("fp", off), key=("fp", 1), tag="Face plate, empty")
    for k, (yy, zz) in enumerate(FACE_BOLTS):
        hf = np.array([369.0 - 34.0, yy, zz])
        f.hw(csk_screw(hf, X, 20.0), "dark", tag="M3 x 20 countersunk\n6 places" if k == 2 else None)
        f.axis(hf - X * 3.0, np.array([381.0 + 55.0, yy, zz]))
        f.arrow(hf + X * 22.0, np.array([368.5, yy, zz]))
    f.save("fig_x_head_mount", dict(elev=24, azim=-140))


def fig_x_mg90s():
    """Antenna servos into the slots on the back of the face plate."""
    f = Fig()
    f.part(hmesh("fp"), key=("fp", 0), tag="Face plate, from behind")
    up = np.array([0, 0, 40.0])
    for k, side in (("sR", 1), ("sL", -1)):
        f.part(hmesh(k, up), "dark", key=(k, 0), tag="Antenna servo, shaft outwards" if side == 1 else None)
        ys = E0 if side == 1 else 2 * YC - E0
        f.arrow((SX, ys + side * 4, 60.0), (SX, ys + side * 4, 47.0))
        h = np.array([SX, ys - side * 22.0, EAR_Z])
        f.hw(small_screw(h, side * Y, 8.0, r=1.0, rh=2.0, hh=1.6), "metal",
             tag="Ear screw, after the servo is in" if side == 1 else None)
        f.axis(h - side * Y * 4.0, h + side * Y * 24.0)
        f.arrow(h + side * Y * 9.0, h + side * Y * 18.0)
    f.save("fig_x_mg90s", dict(elev=26, azim=-150))


def fig_x_eyes():
    """Screens, depth sensor and bezel onto the front of the face plate."""
    f = Fig()
    f.part(hmesh("fp"), key=("fp", 0), tag="Face plate")
    fx = np.array([62.0, 0, 0])
    f.part(hmesh("oR", fx), "dark", key=("oR", 0), tag="Screen, 2 places")
    f.part(hmesh("oL", fx), "dark", key=("oL", 0))
    f.part(hmesh("cr", fx), key=("cr", 0), tag="Sensor cradle with the depth sensor")
    f.part(hmesh("tof", fx), "dark", key=("tof", 0))
    for yy in (YC - 50.0, YC, YC + 50.0):
        f.arrow((403.0 + 50.0, yy, 22.0), (403.0 + 16.0, yy, 22.0))
    bx = np.array([185.0, 0, 0])
    f.part(hmesh("bz", bx), key=("bz", 0), tag="Bezel")
    for k, (yy, zz) in enumerate(BEZEL_SCREWS):
        hf = np.array([410.5 + 185.0 + 24.0, yy, zz])
        f.hw(small_screw(hf, -X, 6.0), "dark", tag="M2.5 x 6 button head\n6 places" if k == 0 else None)
        f.arrow(hf - X * 10.0, hf - X * 22.0)
    f.save("fig_x_eyes", dict(elev=30, azim=-62), width_px=2000)


def fig_x_tof():
    """Depth sensor onto its cradle."""
    f = Fig()
    f.part(hmesh("cr"), key=("cr", 0), tag="Sensor cradle")
    a = np.radians(20)
    n, t = np.array([np.cos(a), 0, -np.sin(a)]), np.array([np.sin(a), 0, np.cos(a)])
    f.part(hmesh("tof", n * 22.0), "dark", key=("tof", 0), tag="Depth sensor\nsensor facing out")
    c = hmesh("tof").bounds.mean(0)
    f.arrow(c + n * 18.0, c + n * 5.0)
    for k, s in enumerate((10.0, -10.0)):
        h = c + t * s + n * 40.0
        f.hw(small_screw(h, -n, 5.0, r=1.0, rh=1.9, hh=1.3), "metal", tag="M2 x 5, 2 places" if k == 0 else None)
        f.axis(h + n * 3.0, h - n * 40.0)
    f.save("fig_x_tof", dict(elev=18, azim=-38), width_px=1100, pad=4)


def fig_x_antenna():
    """Horn, antenna and screws onto the right antenna servo; the antenna stands upright at centre."""
    f = Fig()
    f.part(hmesh("fp"), style="old", key=("body", "fp"))
    f.part(hmesh("sR"), "dark", key=("sR", 0), tag="Antenna servo, at centre")
    T = trimesh.transformations.rotation_matrix(np.pi / 4, [0, 1, 0], point=[SX, 0, PZ])
    an = hmesh("aR")
    an.apply_transform(T)
    an.apply_translation([0, -34.0, 0])
    y_srv = model.body_mesh(HEAD["sR"]).bounds[0][1]
    hy = y_srv - 12.0
    horn = trimesh.util.concatenate([_cyl(3.4, 0.0, 3.2, Y, np.array([SX, hy - 3.2, PZ])),
                                     trimesh.creation.box(extents=[3.6, 1.6, 15.0], transform=trimesh.transformations.
                                                          translation_matrix([SX, hy - 2.4, PZ + 7.5]))])
    f.hw(horn, "metal", tag="MG90S single-arm horn\ngoes into the antenna's pocket")
    f.part(an, key=("an", 0), tag="Antenna")
    y0 = an.bounds[0][1]
    for k, (r_, t) in enumerate(((0.0, "Horn centre screw, last"), (9.5, None), (13.0, "Arm screw, 2 places"))):
        h = np.array([SX, y0 - 16.0, PZ + r_])
        f.hw(small_screw(h, Y, 6.0, r=0.9, rh=1.7, hh=1.3), "dark", tag=t)
        f.axis(h - Y * 4.0, np.array([SX, y_srv + 2.0 if not k else hy, PZ + r_]))
    f.save("fig_x_antenna", dict(elev=16, azim=-138), width_px=1500, pad=9)


# ------------------------------------------------------------------ body figures
def fig_x_rails():
    """Order of the parts on the four rails. Parts strung out along rails drawn longer than they are."""
    f = Fig()
    man = [e["file"] for e in model.body_manifest()]
    cl = lambda a, b: [n for n in man if "clamp_template" in n and a < model.body_mesh(n).bounds[0][0] < b]  # noqa: E731
    pick = lambda t: [n for n in man if t in n and "LIPO" not in n]  # noqa: E731
    G = [(cl(-120, -60), "4 rear clamps"), (pick("end_plate1_1"), "Rear end plate"),
         (pick("bat_4s_holder_1"), "Battery holder"), (pick("end_plate1_2"), "Middle-rear end plate"),
         (cl(30, 70) , "8 middle clamps"), (cl(200, 260), None),
         (pick("end_plate1_4"), "Middle-front end plate"),
         (pick("end_plate_face_mount"), "Front end plate")]
    x = 0.0
    for k, (files, t) in enumerate(G):
        ms = [model.body_mesh(n) for n in files]
        lo, hi = min(m.bounds[0][0] for m in ms), max(m.bounds[1][0] for m in ms)
        its = [f.part(m.copy().apply_translation([x - lo, 0, 0]), key=("r", n)) for n, m in zip(files, ms)]
        if t:
            its.sort(key=lambda it: -it.mesh.bounds[1][2] * 10 - it.mesh.bounds[1][1])
            f.tags.append((its[0], t))
        if k == 7:
            f.part(hmesh("fp", (x - lo, 0, 0)), key=("r", "fp"), tag="Face plate")
            for j, n in enumerate(cl(370, 400)):
                f.part(model.body_mesh(n).copy().apply_translation([x - lo, 0, 0]), key=("r", n))
            it = max((i for i in f.items[-4:]), key=lambda i: i.mesh.bounds[1][2] * 10 - i.mesh.bounds[0][1])
            f.tags.append((it, "4 front clamps, in the gap"))
        x += (hi - lo) + 48.0
    for file, mat, m in model.body_parts(lambda s_: "L0_1" in s_):
        mm = m.copy()
        lo, hi = mm.bounds[0][0], mm.bounds[1][0]
        mm.apply_translation([-lo, 0, 0])
        mm.apply_scale([(x - 48.0 + 40.0) / (hi - lo), 1, 1])
        mm.apply_translation([-20.0, 0, 0])
        f.part(mm, mat, "old", key=("body", file))
    f.save("fig_x_rails", dict(elev=32, azim=-62), width_px=2100)


def fig_x_body():
    """Hip horn to the rear end plate (2 screws), far-end bolt and bushing (back-right leg)."""
    f = Fig()
    f.body(lambda s: "end_plate1_1" in s or "end_plate1_2" in s)
    f.ghost(1, 2, 18)
    hip = np.array([0.0, 0.0, 10.5])
    horn = leg(3)[0].mesh.copy()                       # turn the arm straight up: its hole meets the upper plate hole
    horn.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0], point=[0, 0, 10.5]))
    f.part(horn, "metal", key=("horn", "hip"), tag="Servo horn, arm straight up")
    for dz, t in ((0.0, "M3 x 18 + washer\ninto the servo shaft"), (24.0, "M3 x 18 + washer\ninto the horn")):
        q = hip + Zv * dz
        f.hw(screw(q + X * (-80.5 - 38.0), X, 18.0), "dark", tag=t)
        f.hw(washer(q + X * (-80.5 - 13.0), X))
        f.arrow(q + X * (-80.5 - 11.5), q + X * -81.0)
        f.axis(q + X * -124.0, q + X * -81.0)
    f.hw(_ring(1.6, 2.75, 0.0, 5.0, X, hip + X * 62.0), tag="Tube bushing\ninto the hub")
    f.hw(screw(hip + X * 98.0, -X, 14.0), "dark", tag="M3 x 14\nthreads into the plate")
    f.axis(hip + X * 106.0, hip + X * 45.0)
    f.arrow(hip + X * 60.5, hip + X * 46.5)
    f.save("fig_x_body", dict(elev=30, azim=-125), width_px=1900, pad=14)


def fig_x_saddle():
    """Speaker saddle onto the bottom rails, speaker and amplifier into the saddle."""
    f = Fig()
    lift = np.array([0, 0, 34.0])
    for file, mat, m in model.body_parts(lambda s: "L0_1" in s):
        if m.bounds[0][2] < 20:
            f.part(m.slice_plane([140, 0, 0], [1, 0, 0], cap=False).slice_plane([262, 0, 0], [-1, 0, 0], cap=False),
                   mat, "new", key=("rail", file), tag="Bottom rails" if m.bounds[0][1] < 60 else None)
    sd = f.part(hmesh("sd", lift), key=("sd", 0), tag="Speaker saddle, clips downwards")
    f.part(hmesh("spk", (0, 0, -52.0)), "dark", key=("spk", 0), tag="Speaker, cone down")
    sb = hmesh("spk", (0, 0, -52.0)).bounds
    f.arrow((sb.mean(0)[0], YC, sb[1][2] + 1.0), (sb.mean(0)[0], YC, sb[1][2] + 18.0))
    f.part(hmesh("amp", lift + [0, 0, 26.0]), "dark", key=("amp", 0), tag="Amplifier, onto the shelf")
    c = hmesh("amp").bounds.mean(0)
    f.arrow(c + lift + [0, 0, 24.0], c + lift + [0, 0, 6.0])
    for yy in (34.0,):
        f.arrow((182.0, yy, 34.0 - 5.0), (182.0, yy, 8.0))
    f.save("fig_x_saddle", dict(elev=24, azim=-50), width_px=1400)


def fig_x_pcb():
    """PCB under the top X plate: 4 x M3 x 18, spacer, nylon nut."""
    f = Fig()
    f.body(lambda s_: "twist_plate_v1_1__Body3" in s_, "new", tag="Top plate")
    dn = np.array([0, 0, -46.0])
    f.body(lambda s_: "twist_plate_v1_1__Body4" in s_, "new", dn, tag="PCB, parts facing down")
    f.items[-1].material = "print"
    f.body(lambda s_: "ref_hardware" in s_ and not any(k in s_ for k in (
        "MG90S", "OLED", "VL53", "Speaker", "MAX98", "servo_plugs")), "new", dn)
    n0 = None
    for xx, yy in ((217.95, 20.6), (80.55, 20.6), (80.55, 104.2), (217.95, 104.2)):
        q = np.array([xx, yy, 0.0])
        a = f.hw(screw(q + Zv * 96.0, -Zv, 18.0), "dark")
        b = f.hw(spacer(q + Zv * 28.0, -Zv))
        c = f.hw(nut(q + Zv * -38.0, -Zv))
        n0 = (a, b, c) if xx < 100 and yy < 50 else n0
        w = f.hw(washer(q + Zv * 72.0, -Zv))
        n0 = n0 + (w,) if n0 and len(n0) == 3 and xx < 100 and yy < 50 else n0
        f.axis(q + Zv * 101.0, q + Zv * -44.0)
        f.arrow(q + Zv * 69.0, q + Zv * 56.0)
    f.tags += [(n0[0], "M3 x 18, 4 places"), (n0[3], "Washer"), (n0[1], "3 mm spacer"), (n0[2], "Nylon nut")]
    f.save("fig_x_pcb", dict(elev=24, azim=-58))


def plate_fig(name, top):
    """Top or lower plate onto the four middle clamps: M3 x 30, washers, nylocs."""
    f = Fig()
    sgn = 1.0 if top else -1.0
    for file, mat, m in model.body_parts(lambda s: "L0_1" in s):      # only the two rails the plate sits on
        if (m.bounds.mean(0)[2] > 25) == top:
            f.part(m, mat, "old", key=("body", file))
    cl = [e["file"] for e in model.body_manifest() if "clamp_template" in e["file"] and 40 < e["bbox_mm"][0] < 260
          and (e["bbox_mm"][2] > 30) == top]
    for k, n in enumerate(cl):
        f.part(model.body_mesh(n), key=("cl", n), tag="Middle clamp" if k == 0 else None)
    lift = 46.0 * sgn
    f.body(lambda s: ("twist_plate_v1_1__Body3" if top else "twist_plate_lower") in s, "new", (0, 0, lift),
           tag="Top plate" if top else "Lower plate")
    got = None
    ys = (13.1, 111.6) if top else (26.9, 97.8)
    for xx in (244.5, 54.0):
        for yy in ys:
            i0 = len(f.items)
            if top:
                f.stack((xx, yy, 0.0), -Zv, (-(55.1 + lift), -35.4), 30.0, gap=13.0, tail=13.0, material="metal")
            else:
                f.stack((xx, yy, 0.0), Zv, (-11.1 + lift, 8.6), 30.0, gap=13.0, tail=13.0, material="metal")
            if xx < 100 and yy < 50:
                got = f.items[i0:]
    f.tags += [(got[0], "Washer"), (got[1], "M3 x 30, 4 places"), (got[3], "Nyloc nut")]
    f.save(name, dict(elev=26, azim=-58), width_px=1800)


def fig_x_top():
    plate_fig("fig_x_top", True)


def fig_x_lower():
    plate_fig("fig_x_lower", False)


def fig_x_bay():
    """Electronics bay from below (robot turned over): plain plan with the names in the blocks."""
    import matplotlib.pyplot as plt
    names = {"SZBK07": "Buck converter\n(SZBK07)", "XT60PW": "XT60\ninlet", "logic_regulator": "5 V\nreg.",
             "ESP32_DevKitC": "ESP32", "relay_KY-019": "Relay", "PCA9685_module": "PCA9685", "MPU6050": "IMU\nsocket",
             "voltage_current_headers": "Voltage\nsensor,\nheaders", "servo_plugs": "Servo plugs"}
    fig, ax = plt.subplots(figsize=(6.5, 4.0), dpi=220)
    bb = {}
    for e in model.body_manifest():
        for k in names:
            if k in e["file"]:
                bb[k] = e["bbox_mm"]
    R = plt.Rectangle
    for y in (6.0, 118.7, 34.0, 90.7):
        ax.add_patch(R((44, -y - 4), 211, 8, fc="white", ec="0.65", lw=0.7))
    ax.add_patch(R((74.2, -107.4), 150, 90, fc="white", ec="black", lw=1.1))
    for k, (x0, y0, _, x1, y1, _) in sorted(bb.items(), key=lambda t: t[0] == "servo_plugs"):
        ax.add_patch(R((x0, -y1), x1 - x0, y1 - y0, fc="0.9" if k != "servo_plugs" else "0.75", ec="black", lw=0.9))
        yy = (y0 + y1) / 2 if k != "PCA9685_module" else (y0 + bb["servo_plugs"][1]) / 2
        ax.text((x0 + x1) / 2, -yy, names[k], ha="center", va="center", fontsize=7.4, family=L.FONT, linespacing=1.1)
    for x, y in ((81.75, 22.4), (216.7, 22.4), (81.75, 102.4), (216.7, 102.4)):
        ax.add_patch(plt.Circle((x, -y), 1.7, fc="white", ec="black", lw=0.8))
    ax.annotate("", xy=(272, -62.4), xytext=(259, -62.4), arrowprops=dict(arrowstyle="-|>", lw=1.0, color="black"))
    ax.text(274, -62.4, "Front", va="center", fontsize=7.6, family=L.FONT)
    ax.text(42, -62.4, "Rear", va="center", ha="right", fontsize=7.6, family=L.FONT)
    ax.text(149.5, 4.5, "Robot's right side", ha="center", va="bottom", fontsize=7.6, family=L.FONT)
    ax.text(149.5, -129, "Robot's left side", ha="center", va="top", fontsize=7.6, family=L.FONT)
    ax.set_xlim(28, 290)
    ax.set_ylim(-138, 14)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.savefig(out("fig_x_bay"), facecolor="white")
    plt.close(fig)
    L.trim(out("fig_x_bay"))
    print("wrote fig_x_bay")


def fig_x_battery():
    """Battery in the rear holder, strap round both."""
    f = Fig()
    f.body(lambda s: "L0_1" in s or "end_plate1_1" in s or "end_plate1_2" in s or "clamp_template" in s)
    f.body(lambda s: "bat_4s_holder_1" in s and "LIPO" not in s, "new", tag="Battery holder")
    f.body(lambda s: "bat_4s_holder_1" in s and "LIPO" in s, "new", (0, 0, 45.0), tag="Battery")
    b = f.items[-1].mesh.bounds
    f.arrow((b.mean(0)[0], b[0][1] - 1, b[0][2] + 4), (b.mean(0)[0], b[0][1] - 1, b[0][2] - 22))
    f.save("fig_x_battery", dict(elev=34, azim=-62), width_px=1500, pad=22)



def clamp_fig(name, x, view, plates, tags):
    """Pinch screws of four end clamps: heads on top for the top rails, underneath for the bottom rails."""
    f = Fig()
    f.body(lambda s: "L0_1" in s, "old")
    for it in f.items:
        it.mesh = it.mesh.slice_plane([x - 26, 0, 0], [1, 0, 0], cap=False).slice_plane([x + 34, 0, 0], [-1, 0, 0], cap=False)
    for k in plates:
        if k in HEAD:
            f.part(hmesh(k), key=("body", k), style="old")
        else:
            f.body(lambda s: k in s, "old")
    cl = [e["file"] for e in model.body_manifest() if "clamp_template" in e["file"] and abs(e["bbox_mm"][0] - (x - 10)) < 1]
    assert len(cl) == 4
    its = [f.part(model.body_mesh(n), key=("cl", n)) for n in cl]
    f.tags.append((its, tags[0]))
    for y, top in ((13.1, 1), (111.6, 1), (26.9, 0), (97.8, 0)):
        if top and x < 0:                              # these two wait for the switch bracket
            continue
        i0 = len(f.items)
        if top:
            f.stack((x, y, 0.0), -Zv, (-47.6, -35.4), 18.0, gap=8.0, tail=8.0)
        else:
            f.stack((x, y, 0.0), Zv, (-3.6, 8.6), 18.0, gap=8.0, tail=8.0)
        g = f.items[i0:]
        if y == tags[1]:
            f.tags += [(g[1], "M3 x 18, 2 places\nhead on top" if top else "M3 x 18, 2 places\nhead underneath"), (g[0], "Washer"), (g[3], "Nyloc nut")]
        if y == tags[2]:
            f.tags.append((g[1], "M3 x 18, 2 places\nhead underneath"))
    f.save(name, view, width_px=1600, pad=16)


def fig_x_rear_clamps():
    clamp_fig("fig_x_rear_clamps", -90.5, dict(elev=20, azim=-150), ("end_plate1_1",), ("Rear clamp, 4 places", 26.9, None))


def fig_x_front_clamps():
    clamp_fig("fig_x_front_clamps", 389.5, dict(elev=20, azim=-40), ("ep",), ("Front clamp, 4 places", 13.1, 26.9))


def fig_leg_plan():
    """All four legs from above: which way each hip servo points."""
    f = Fig()
    f.body(lambda s: "L0_1" in s or "end_plate" in s or "clamp_template" in s, "new")
    f.part(hmesh("fp"), key=("part", "fp"))
    hips = {}
    for lg in ("BR", "BL", "FR", "FL"):
        for name, no, label, mat, m in model.leg_parts(lg):
            if no in (3, 4):                          # horns are added below; item 4 is the old spring clamp, not on the robot
                continue
            it = f.part(m, mat, key=(lg, no, name))
            if no == 2:
                hips[lg] = it
    import render_cad
    for lg in ("BR", "BL", "FR", "FL"):
        f.items += render_cad.leg_horns(lg)
    for lg, t in (("BL", "Back left"), ("FL", "Front left"), ("BR", "Back right"), ("FR", "Front right")):
        f.tags.append((hips[lg], t + " leg\nhip servo"))
    y = YC
    f.arrow((425.0, y, 60.0), (475.0, y, 60.0))
    f.tags.append((np.array([462.0, y, 60.0]), "Front"))
    f.save("fig_leg_plan", dict(elev=89.9, azim=-90), width_px=1700, pad=4)


def _im(n, off=(0, 0, 0)):
    m = trimesh.load(os.path.join(HERE, "mesh", n + ".stl"), force="mesh")
    m.apply_translation(off)
    return m


def fig_x_gyro():
    """Gyro mount, from below and behind the face plate. The front end plate is not drawn."""
    f = Fig()
    f.part(hmesh("fp").slice_plane([0, 24.0, 0], [0, 1, 0], cap=False).slice_plane([0, 101.0, 0], [0, -1, 0], cap=False), key=("body", "fp"), style="old")
    d = lambda z: (0, 0, -z)  # noqa: E731
    f.part(_im("jaw_right", d(18)), key=("jr", 0), tag="Right jaw")
    f.part(_im("jaw_left", d(18)), key=("jl", 0), tag="Left jaw")
    f.part(_im("carrier", d(37)), key=("ca", 0), tag="Carrier")
    b = f.part(_im("gyro_board", d(66)), "metal", key=("gb", 0), tag="Motion sensor board")
    f.part(_im("gyro_parts", d(66)), "dark", key=("gp", 0), tag="Chip side")
    f.part(_im("keeper", d(79)), key=("ke", 0), tag="Keeper")
    for k, (x, y) in enumerate(((382.1, 57.15), (382.1, 67.7), (397.4, 57.15), (397.4, 67.7))):
        f.hw(screw((x, y, -98.0), Zv, 10.0), "dark", tag="M3 x 10, 4 places" if k == 1 else None)
        f.axis((x, y, -103.0), (x, y, -14.0))
    f.save("fig_x_gyro", dict(elev=-16, azim=128), width_px=1100, pad=22)


def fig_x_front_leg():
    """Front-right leg: horn screws from the middle bay, far-end bolt through the eye opening."""
    f = Fig()
    f.body(lambda s: "end_plate1_4" in s)
    f.part(hmesh("ep"), key=("body", "ep"), style="old")
    f.part(hmesh("fp"), key=("body", "fp"), style="old")
    for no in (1, 2, 18):
        for it in leg(no, "old", offset=(335.0, 0, 0)):
            f.items.append(it)
    hip = np.array([335.0, 0.0, 10.5])
    for dz in (0.0, 24.0):
        q = hip + Zv * dz
        f.hw(screw(q + X * (-80.5 - 38.0), X, 18.0), "dark", tag="M3 x 18 + washer, 2 places\nfrom the middle bay" if dz else None)
        f.hw(washer(q + X * (-80.5 - 13.0), X))
        f.arrow(q + X * (-80.5 - 11.5), q + X * -81.0)
        f.axis(q + X * -124.0, q + X * -81.0)
    e = np.array([0.0, 0.0, 10.5])
    f.hw(screw(e + X * 436.0, -X, 14.0), "dark", tag="M3 x 14\nthrough the eye opening")
    f.axis(e + X * 446.0, e + X * 380.0)
    f.arrow(e + X * 420.0, e + X * 381.0)
    f.save("fig_x_front_leg", dict(elev=24, azim=-52), width_px=1700, pad=14)


def tube(pts, r):
    """A lead drawn as a round tube along a smooth curve."""
    from scipy.interpolate import splev, splprep
    p = np.array(pts, float)
    tck, _ = splprep(p.T, s=0, k=min(3, len(p) - 1))
    c = np.array(splev(np.linspace(0, 1, 46), tck)).T
    return trimesh.util.concatenate([trimesh.creation.cylinder(radius=r, segment=[a, b], sections=12) for a, b in zip(c[:-1], c[1:])]
                                    + [trimesh.creation.icosphere(subdivisions=1, radius=r).apply_translation(q) for q in c])


def fig_head_wires():
    """Leads of the head, from behind, going back through the two windows of the front end plate."""
    f = Fig()
    f.part(hmesh("ep"), key=("p", "ep"), tag="Front end plate")
    f.part(hmesh("fp"), key=("p", "fp"))
    for n, m in (("carrier", "print"), ("jaw_right", "print"), ("jaw_left", "print"), ("gyro_board", "metal")):
        f.part(_im(n), m, key=("g", n))
    for k in ("sR", "sL"):
        f.part(hmesh(k), "dark", key=(k, 0))
    L_ = {
        "Motion sensor, 4 wires\ntied to the centre post": ([(383, 60.0, 8), (383, 59.6, 17), (375, 58.2, 21), (362, 57.0, 20), (338, 54, 14)], 1.3),
        "Right screen": ([(399, 4, 30), (390, 14, 24), (375, 30, 20), (355, 32, 14), (336, 32, 8)], 1.7),
        "Right antenna servo": ([(388, 40, 30), (384, 43, 27), (374, 44, 24), (356, 45, 18), (336, 45, 10)], 1.5),
        "Left screen": ([(399, 120, 30), (390, 111, 24), (375, 95, 20), (355, 93, 14), (336, 93, 8)], 1.7),
        "Left antenna servo": ([(388, 85, 30), (384, 82, 27), (374, 81, 24), (356, 80, 18), (336, 80, 10)], 1.5),
        "Depth sensor, 6 wires": ([(402, 66, 26), (392, 69, 28), (376, 70.5, 24), (358, 69, 17), (337, 68, 9)], 1.6)}
    for t, (pts, r) in L_.items():
        f.part(tube(pts, r), "dark", key=("w", t), tag=t, crease=80)
    f.save("fig_head_wires", dict(elev=30, azim=-168), width_px=1800, pad=6)


# ------------------------------------------------------------------ overview figures
def side_view(name, pts, crop_foot):
    f = Fig()
    for no in range(1, 19):
        if no not in (3, 4):
            f.items += leg(no)
    f.tags = [(np.array([x, -80.0, z]), t) for (x, z), t in pts]
    f.save(name, dict(elev=0, azim=-90), width_px=1300, skip=(15, 17) if crop_foot else ())


def fig_fastener_map():
    """Right leg from the outside, with every leg screw."""
    side_view("fig_fastener_map", [
        ((12, 10.5), "Upper drive shaft"), ((12, 34.5), "Drive arm to horn"),
        ((-12, -10.5), "Lower drive shaft"), ((-28.9, -27.5), "Servo clamp to horn, under the tube"),
        ((12, 50.5), "Arm-to-push-rod pin"), ((-12, 29.5), "Pivot-to-push-rod pin"),
        ((-32, 24.1), "Pivot-to-rod-clamp pin"), ((-124.4, -124.2), "Knee pin, upper leg (upper)"),
        ((-144.4, -89.6), "Knee pin, upper leg (lower)"), ((-18.2, -26.9), "Servo-clamp pinch"),
        ((-109.5, -119.4), "Knee-clamp pinch, upper leg (upper)"),
        ((-48.3, 17.7), "Rod-clamp pinch"), ((-139.7, -74.8), "Knee-clamp pinch, upper leg (lower)"),
        ((-167.9, -103.3), "Bracket pinch, upper"), ((-147.9, -137.9), "Bracket pinch, lower"),
        ((17, -24.5), "Drive servo ear screws")], True)


def fig_linkage():
    """Right leg from the outside, stand pose, with the joints named."""
    side_view("fig_linkage", [
        ((12, 10.5), "Upper drive shaft"), ((-12, -10.5), "Lower drive shaft"),
        ((12, 50.5), "Arm-to-push-rod pin"), ((-12, 29.5), "Pivot-to-push-rod pin"),
        ((-32, 24.1), "Pivot-to-rod-clamp pin"), ((-144.4, -89.6), "Knee pin, upper leg (lower)"),
        ((-124.4, -124.2), "Knee pin, upper leg (upper)"), ((-66, -262), "Foot")], False)


FIGS = {k: v for k, v in globals().items() if k.startswith("fig_")}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.path.abspath(os.path.join(HERE, "..", "..", "..")))
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    model.setup(a.repo)
    only = set(filter(None, a.only.split(",")))
    for name, fn in FIGS.items():
        if not only or name in only:
            try:
                fn()
            except (labels.HiddenPart, RuntimeError) as e:
                print("FAILED", name, e)


if __name__ == "__main__":
    main()
