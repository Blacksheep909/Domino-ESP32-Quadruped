"""CAD figures for the Domino build guides, drawn as line art.

Run with the repository checkout that holds the meshes:

    python render_cad.py --repo <checkout> [--only fig_a,fig_b]

Geometry: see model.py. In step figures, parts fitted in that step are drawn
in black; parts fitted earlier are drawn in grey lines.
"""

import argparse
import os

import numpy as np

import lineart as L
import model

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = HERE

LEG_VIEW = dict(elev=14, azim=-122)    # right leg seen from outside and behind
BODY_VIEW = dict(elev=24, azim=-58)    # robot from front right, above


def out(name):
    return os.path.join(OUT, name)


def is_hw(f):
    return "ref_hardware" in f


def body_frame(f):
    return f.startswith("body_frame_v6") and "LIPO" not in f and "twist_plate" not in f and "bat_4s" not in f


def body_items(pred, style="new", crease=None):
    return [L.Item(m, mat, style, key=f, crease=crease) for f, mat, m in model.body_parts(pred)]


def leg_items(leg, new=(), old=(), skip=()):
    """Leg parts by DQ-01 item number. new/old: item numbers drawn black / grey."""
    items = []
    for name, no, label, mat, m in model.leg_parts(leg):
        if no in skip:
            continue
        if no in new:
            style = "new"
        elif no in old:
            style = "old"
        else:
            continue
        items.append(L.Item(m, mat, style, key=(no, name), crease=70 if no in (16, 17) else None))
    return items


def anchor_of(items, no, where="centre"):
    ms = [it.mesh for it in items if isinstance(it.key, tuple) and it.key[0] == no]
    v = np.concatenate([m.vertices for m in ms])
    c = v.mean(0)
    if where == "top":
        return v[np.argmax(v[:, 2])]
    if where == "bottom":
        return v[np.argmin(v[:, 2])]
    near = v[np.argmin(np.linalg.norm(v - c, axis=1))]
    # a carbon tube has vertices only at its ends: point along the tube, off its middle (a clamp often sits there)
    return c + 0.35 * (near - c) if np.linalg.norm(near - c) > 10.0 else near


def body_anchor(sub, where="centre", offset=(0, 0, 0)):
    f, _, m = next(x for x in model.body_parts(lambda f: sub in f))
    v = m.vertices
    if where == "top":
        p = v[v[:, 2] > v[:, 2].max() - 1.0].mean(0)
    elif where == "bottom":
        p = v[v[:, 2] < v[:, 2].min() + 1.0].mean(0)
    else:
        p = v[np.argmin(np.linalg.norm(v - m.centroid, axis=1))]
    return p + np.array(offset, float)


def all_legs():
    items = []
    for leg in ("FL", "FR", "BL", "BR"):
        items += leg_items(leg, new=range(1, 19))
    return items


def full_robot(pred=None):
    pred = pred or (lambda f: not is_hw(f) and "hip_mounts" not in f)
    return body_items(pred) + all_legs()


def extent_of(items, view):
    d = L.Drawing(items, **view)
    pts = d.p.reshape(-1, 3)
    return pts.min(0), pts.max(0)


# ----------------------------------------------------------------- figures

def leg_horns(leg):
    """The three servo horns of a leg: hip horn with its arm straight up, and the two drive horns."""
    import draw_exploded as E
    hip = E.leg(3)[0].mesh.copy()
    hip.apply_transform(E.trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0], point=[0, 0, 10.5]))
    out_ = []
    for k, m in enumerate((hip, E.horn_on("L", E.LDIR), E.horn_on("U", (0.0, 1.0)))):
        if leg[0] == "F":
            m.apply_translation((model.FRONT_SHIFT_MM, 0, 0))
        if leg[1] == "L":
            M = np.eye(4); M[1, 1] = -1; M[1, 3] = 2 * model.CENTRE_Y_MM
            m.apply_transform(M)
        out_.append(L.Item(m, "metal", "new", key=("horn", leg, k)))
    return out_


def fig_robot():
    """The complete robot: one battery, in the rear holder; screens, switch and mounts fitted."""
    import draw_exploded as E
    show = ("OLED", "MG90S", "VL53L5CX", "Speaker_2831", "MAX98357A")
    items = body_items(lambda f: "hip_mounts" not in f and "holder_2_LIPO" not in f and (not is_hw(f) or any(k in f for k in show)))
    for lg in ("FL", "FR", "BL", "BR"):
        items += leg_items(lg, new=range(1, 19), skip=(3, 4)) + leg_horns(lg)      # item 4 is the old spring clamp
    for n in ("switch_bracket", "carrier", "jaw_right", "jaw_left", "keeper"):
        items.append(L.Item(E._im(n), "print", "new", key=(n, 0)))
    q = np.array([-98.0, 36.7, 23.25])
    X = np.array([1.0, 0, 0])
    items.append(L.Item(E.trimesh.util.concatenate([E._cyl(11.0, -2.5, 0, X, q), E._cyl(9.4, 0, 24, X, q)]), "metal", "new", key=("switch", 0)))
    L.save(L.Drawing(items, elev=20, azim=-52, width_px=1700), out("fig_robot_iso.png"))
    L.save(L.Drawing(items, elev=0, azim=-90, width_px=1700), out("fig_robot_side.png"))


def fig_frame():
    rails = body_items(lambda f: "L0_1" in f)
    plates = body_items(lambda f: "end_plate1" in f)
    clamps = body_items(lambda f: "clamp_template" in f)
    front = body_items(lambda f: "end_plate_face_mount" in f)
    items = rails + plates + clamps + front
    co = [(body_anchor("L0_1__Body4", offset=(-120, 0, 0)), "B1"), (body_anchor("end_plate1_2", "top"), "B3"),
          (body_anchor("clamp_template_9"), "B4"), (body_anchor("end_plate_face_mount", "top"), "F1")]
    L.save(L.Drawing(items, width_px=1600, **BODY_VIEW), out("fig_frame.png"), callouts=co)


def fig_frame_plates():
    old = body_items(lambda f: body_frame(f) or "end_plate_face_mount" in f, style="old")
    new = body_items(lambda f: "twist_plate_lower" in f or "bat_4s_holder" in f)
    co = [(body_anchor("twist_plate_lower", "bottom"), "B6"), (body_anchor("bat_4s_holder_2__Body1"), "B5"),
          (body_anchor("bat_4s_holder_1__Body1"), "B5"), (body_anchor("bat_4s_holder_1_LIPO", "top"), "B8")]
    L.save(L.Drawing(old + new, width_px=1600, elev=-28, azim=-58), out("fig_frame_plates.png"), callouts=co)


LEG_STEPS = [
    # (figure, new items, earlier items, callouts), in the order of the DQ-02 steps
    ("fig_leg_s1_hub", (1, 2, 18), (), (1, 2, 18)),
    ("fig_leg_s2_pivot_rod", (9, 10, 11, 12), (), (9, 10, 11, 12, 7)),
    ("fig_leg_s3_thigh", (5, 6, 7), (1, 2, 18), (5, 6, 7)),
    ("fig_leg_s4_pivot_on", (9, 10, 11, 12), (1, 2, 18, 5, 6, 7), (11, 12)),
    ("fig_leg_s5_drive", (13, 14), (1, 2, 18, 5, 6, 7, 9, 10, 11, 12), (13, 14)),
    ("fig_leg_s6_lower", (15, 16, 17), (1, 2, 18, 5, 6, 7, 9, 10, 11, 12, 13, 14), (15, 16, 17)),
]


def fig_leg_steps():
    full = leg_items("BR", new=range(1, 19), skip=(3, 4))
    ext = extent_of(full, LEG_VIEW)
    for name, new, old, co in LEG_STEPS:
        items = leg_items("BR", new=tuple(new) + (7,), old=old, skip=(3, 4))
        # item 7 has two parts: the upper-leg L2 clamp (with 5, 6, 8) and the rod's L2 clamp (with 9, 10)
        for it in items:
            if it.key[0] == 7 and "(1)" not in it.key[1]:
                it.style = "new" if 7 in new else "old" if 7 in old else None
        # the second L2 clamp goes with the rod
        for it in items:
            if it.key[0] == 7 and "(1)" in it.key[1]:
                it.style = "new" if 9 in new else "old" if 9 in old or 10 in old else None
        items = [it for it in items if it.style]
        callouts = []
        for no in co:
            ms = [it for it in items if it.key[0] == no and it.style == "new"]
            if ms:
                callouts.append((anchor_of(ms, no), no))
        L.save(L.Drawing(items, width_px=1150, extent=ext, **LEG_VIEW), out(name + ".png"), callouts=callouts)


def fig_leg_assembled():
    items = leg_items("BR", new=range(1, 19), skip=(3, 4)) + leg_horns("BR")[1:]
    L.save(L.Drawing(items, width_px=1150, elev=0, azim=-90), out("fig_leg_assembled.png"))


def fig_leg_on_body():
    body = body_items(lambda f: body_frame(f) or "end_plate_face_mount" in f or "twist_plate_lower" in f
                      or "bat_4s_holder" in f, style="old")
    others = []
    for leg in ("FL", "BL", "BR"):
        others += [L.Item(it.mesh, it.material, "old", key=it.key) for it in leg_items(leg, new=range(1, 19))]
    fr = leg_items("FR", new=range(1, 19))
    co = [(anchor_of(fr, 4, "top"), 4), (anchor_of(fr, 1), 1)]
    L.save(L.Drawing(body + others + fr, width_px=1700, **BODY_VIEW), out("fig_leg_on_body.png"), callouts=co)


def fig_electronics_bay():
    ghost = body_items(lambda f: "L0_1" in f or "twist_plate_lower" in f or "end_plate1_1" in f
                       or "end_plate1_4" in f, style="old")
    names = [("SZBK07", "Buck converter (SZBK07)"), ("XT60PW", "XT60 inlet"), ("logic_regulator", "Logic regulator"),
             ("ESP32_DevKitC", "ESP32"), ("relay_KY-019", "Relay"), ("PCA9685_module", "PCA9685"),
             ("MPU6050", "MPU6050"), ("voltage_current_headers", "Sense headers"), ("servo_plugs", "Servo plugs")]
    hw = body_items(lambda f: any(n in f for n, _ in names))
    labels = [(body_anchor(n, "top"), t) for n, t in names]
    L.save(L.Drawing(ghost + hw, width_px=1700, elev=90, azim=-90, margin=0.02), out("fig_electronics_bay.png"),
           labels=labels, shade=False)


def fig_face():
    items = body_items(lambda f: f.startswith("v7_") and "audio_saddle" not in f and "ref_hardware" not in f) + \
        body_items(lambda f: "MG90S" in f or "OLED" in f or "VL53" in f)
    co = [(body_anchor("end_plate_face_mount", "top"), "F1"), (body_anchor("face_plate", "top"), "F2"),
          (body_anchor("face_bezel", "bottom"), "F3"), (body_anchor("tof_cradle"), "F4"),
          (body_anchor("antenna_R", "top"), "F5"), (body_anchor("MG90S_R", "top"), "F6"),
          (body_anchor("OLED_2_42in_SSD1309_L"), "F7"), (body_anchor("VL53L5CX"), "F8")]
    L.save(L.Drawing(items, width_px=1500, elev=18, azim=-32), out("fig_face.png"), callouts=co)


def fig_audio():
    ghost = body_items(lambda f: "L0_1__Body1" in f or "L0_1__Body2" in f or "twist_plate_lower" in f, style="old")
    new = body_items(lambda f: "audio_saddle" in f or "Speaker" in f or "MAX98357" in f)
    co = [(body_anchor("audio_saddle"), "A1"), (body_anchor("Speaker", "bottom"), "A2"),
          (body_anchor("MAX98357A", "bottom"), "A3")]
    # crop to the saddle region
    d = L.Drawing(ghost + new, width_px=1500, elev=-35, azim=-60)
    sel = L.Drawing(new, elev=-35, azim=-60)
    lo, hi = sel.p.reshape(-1, 3).min(0), sel.p.reshape(-1, 3).max(0)
    span = hi - lo
    d = L.Drawing(ghost + new, width_px=1500, elev=-35, azim=-60,
                  extent=(lo - span * np.array([1.2, 0.5, 0]), hi + span * np.array([1.2, 0.5, 0])))
    L.save(d, out("fig_audio.png"), callouts=co)


def fig_top_plate():
    old = body_items(lambda f: body_frame(f) or "end_plate_face_mount" in f or "twist_plate_lower" in f, style="old")
    new = body_items(lambda f: "twist_plate_v1" in f)
    co = [(body_anchor("twist_plate_v1_1__Body3", "top"), "B7")]
    L.save(L.Drawing(old + new, width_px=1600, **BODY_VIEW), out("fig_top_plate.png"), callouts=co)


def fig_parts_sheet():
    """Printed leg parts, one view each, with item numbers, for the print list."""
    import matplotlib.pyplot as plt

    wanted = [(1, "Servo hub"), (5, "Servo clamp"), (7, "Knee clamp"), (9, "Rod clamp"), (11, "Pivot"), (13, "Drive arm"), (14, "Push rod"),
              (16, "Knee bracket"), (17, "Foot (TPE)")]
    parts = model.right_leg_parts()
    tiles = []
    for no, title in wanted:
        name, _, _, mat, m = next(x for x in parts if x[1] == no)
        m = m.copy()
        m.apply_translation(-m.bounds.mean(0))
        f = out(f"_tile_{no}.png")
        L.save(L.Drawing([L.Item(m, mat, crease=70 if no in (16, 17) else None)], width_px=520, elev=25, azim=-55), f)
        tiles.append((no, title, f))
    cols, rows = 4, 3
    fig, axes = plt.subplots(rows, cols, figsize=(7.2, 5.6), dpi=200)
    for ax in axes.flat:
        ax.set_axis_off()
    for ax, (no, title, f) in zip(axes.flat, tiles):
        img = plt.imread(f)
        ax.imshow(img)
        ax.set_title(title, fontsize=7.5, family=L.FONT, loc="left")
        os.remove(f)
    fig.subplots_adjust(0.01, 0.01, 0.99, 0.96, 0.08, 0.22)
    fig.savefig(out("fig_parts_sheet.png"), dpi=200, facecolor="white")
    plt.close(fig)
    L.trim(out("fig_parts_sheet.png"))


PIN_LABELS = [
    ("upper_drive", "U"),
    ("lower_drive", "L"),
    ("upper_closure_driver", "P2"),
    ("upper_closure_coupler", "P3"),
    ("lower_coupler", "P5"),
    ("lower_closure_driver", "P4"),
    ("lower_closure_diagonal", "P6"),
    ("foot_tip", "Foot"),
]


def fig_linkage():
    """Right leg (BR) seen from the right, stand pose, with the pin centres."""
    B = model._builder()
    sp = B.studio_points("BR")
    items = leg_items("BR", new=range(1, 19), skip=(3, 4))
    labels = [(sp[k] + np.array([0, -80.0, 0]), text) for k, text in PIN_LABELS]
    L.save(L.Drawing(items, width_px=1300, elev=0, azim=-90, margin=0.35), out("fig_linkage.png"), labels=labels)


def fig_leg_install():
    """Back-right leg module dropped between the rear and middle-rear end plates."""
    frame = body_items(lambda f: ("L0_1" in f or "end_plate1" in f or "clamp_template" in f), style="old")
    leg = leg_items("BR", new=range(1, 19), skip=(3, 4)) + leg_horns("BR")
    B = model._builder()
    hip = B.studio_points("BR")["hip_origin"]
    far = np.array([34.0, hip[1], hip[2]])
    labels = [(np.array([-70.5, hip[1], hip[2]]), "Hip servo end: two screws into the horn"),
              (far + np.array([4.0, 0, 0]), "Far end: bolt and bushing")]
    sel = L.Drawing(leg + body_items(lambda f: "end_plate1_1" in f or "end_plate1_2" in f), elev=58, azim=-62)
    lo, hi = sel.p.reshape(-1, 3).min(0), sel.p.reshape(-1, 3).max(0)
    pad = (hi - lo) * np.array([0.12, 0.08, 0])
    import labels as lab
    lab.save(L.Drawing(frame + leg, width_px=1600, elev=58, azim=-62, extent=(lo - pad, hi + pad)),
           out("fig_leg_install.png"), tags=labels)


def fig_fastener_map():
    """Right leg (BR) from the outside, with every leg fastener position (codes used in DQ-02)."""
    items = leg_items("BR", new=range(1, 19), skip=(3, 4))
    y = -80.0
    pts = [((12, 10.5), "U  upper drive shaft"), ((-12, -10.5), "L  lower drive shaft"),
           ((12, 50.5), "P2  arm to push rod pin"), ((-12, 29.5), "P3  pivot to push rod pin"),
           ((-32, 24.1), "P5  pivot to rod clamp pin"),
           ((-124.7, -123.9), "P6  upper-leg knee pin"), ((-144.7, -89.3), "P4  rod knee pin"),
           ((-18.2, -26.9), "C1  servo clamp pinch screw"),
           ((-109.5, -119.4), "C3  upper-leg knee clamp pinch"), ((-48.3, 17.7), "C4  rod clamp pinch screw"),
           ((-139.7, -74.8), "C5  rod knee clamp pinch"), ((17, -24.5), "E  drive servo ear screws")]
    labels = [(np.array([x, y, z]), t) for (x, z), t in pts]
    # the foot and the lower end of L3 carry no fasteners: crop them off so the labels stay readable
    sel = L.Drawing([it for it in items if it.key[0] not in (15, 17)], elev=0, azim=-90)
    lo, hi = sel.p.reshape(-1, 3).min(0), sel.p.reshape(-1, 3).max(0)
    pad = (hi - lo) * np.array([0.45, 0.08, 0])
    L.save(L.Drawing(items, width_px=1600, elev=0, azim=-90, extent=(lo - pad, hi + pad)),
           out("fig_fastener_map.png"), labels=labels)


FIGS = {
    "fig_leg_install": fig_leg_install,
    "fig_robot": fig_robot, "fig_frame": fig_frame, "fig_frame_plates": fig_frame_plates,
    "fig_leg_steps": fig_leg_steps, "fig_leg_assembled": fig_leg_assembled, "fig_leg_on_body": fig_leg_on_body,
    "fig_electronics_bay": fig_electronics_bay, "fig_face": fig_face, "fig_audio": fig_audio,
    "fig_top_plate": fig_top_plate, "fig_parts_sheet": fig_parts_sheet,
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=os.path.abspath(os.path.join(HERE, "..", "..", "..")))
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    model.setup(a.repo)
    only = set(filter(None, a.only.split(",")))
    for name, fn in FIGS.items():
        if not only or name in only:
            fn()
            print("wrote", name)


if __name__ == "__main__":
    main()
