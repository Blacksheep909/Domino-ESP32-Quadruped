"""One photo studio for every render in the parts list: same camera, light, margins and white floor. Runs inside Blender. Units: mm."""
import math, os
import bpy, bmesh
from mathutils import Matrix, Vector

W, H = 600, 440                       # 30 x 22 mm on the page at 510 dpi
MARGIN = .90                          # the part fills this share of the box
AZ, EL = -122.0, 36.0                 # camera direction for every part; EL may be raised for flat plates
CUR = [Matrix()]
MATS = {}


def lin(h):
    h = h.lstrip("#"); c = [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return [x / 12.92 if x < .04045 else ((x + .055) / 1.055) ** 2.4 for x in c] + [1]


def mat(col, rough=.45, metal=0.0, layers=0.0, trans=0.0, coat=0.0, image=None, emit=0.0, noise=0.0):
    k = (col, rough, metal, layers, trans, coat, image, emit, noise)
    if k in MATS: return MATS[k]
    m = bpy.data.materials.new("m%d" % len(MATS)); m.use_nodes = True; nt = m.node_tree; b = nt.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = lin(col); b.inputs["Roughness"].default_value = rough; b.inputs["Metallic"].default_value = metal
    if trans: b.inputs["Transmission Weight"].default_value = trans
    if coat: b.inputs["Coat Weight"].default_value = coat; b.inputs["Coat Roughness"].default_value = .08
    if emit: b.inputs["Emission Color"].default_value = lin(col); b.inputs["Emission Strength"].default_value = emit
    if layers or noise:                                          # printed layers / rough surface
        tc = nt.nodes.new("ShaderNodeTexCoord"); mp = nt.nodes.new("ShaderNodeMapping"); nz = nt.nodes.new("ShaderNodeTexNoise"); bp = nt.nodes.new("ShaderNodeBump")
        mp.inputs["Scale"].default_value = (.02, .02, 2.2) if layers else (3, 3, 3); nz.inputs["Scale"].default_value = 1.0; nz.inputs["Detail"].default_value = 1.0
        bp.inputs["Strength"].default_value = layers or noise; bp.inputs["Distance"].default_value = .25
        nt.links.new(tc.outputs["Object"], mp.inputs[0]); nt.links.new(mp.outputs[0], nz.inputs["Vector"]); nt.links.new(nz.outputs[0], bp.inputs["Height"]); nt.links.new(bp.outputs[0], b.inputs["Normal"])
    if image:
        t = nt.nodes.new("ShaderNodeTexImage"); t.image = bpy.data.images.load(image); nt.links.new(t.outputs[0], b.inputs["Base Color"])
    MATS[k] = m; return m


STEEL = lambda: mat("#c9ccd0", .25, 1)
BLACKSTEEL = lambda: mat("#2b2b2d", .38, .85)
BRASS = lambda: mat("#d9b45a", .25, 1)
GOLD = lambda: mat("#e6c46a", .28, 1)
SOLDER = lambda: mat("#c4c6c8", .3, 1)
BLK = lambda: mat("#1b1b1c", .5)
WHITE = lambda: mat("#f2f2ee", .5)
SILK = lambda: mat("#f4f4f4", .7)
RED = lambda: mat("#c0211b", .4)
PRINT = lambda: mat("#c9cbc8", .55, layers=.25)


class at:
    """with at(x, y, z, rx, ry, rz): everything inside is moved there (rotations in degrees, applied first)."""
    def __init__(s, x=0, y=0, z=0, rx=0, ry=0, rz=0, k=1):
        R = lambda a, ax: Matrix.Rotation(math.radians(a), 4, ax)
        s.m = Matrix.Translation((x, y, z)) @ R(rz, "Z") @ R(ry, "Y") @ R(rx, "X") @ Matrix.Scale(k, 4)
    def __enter__(s): CUR.append(CUR[-1] @ s.m)
    def __exit__(s, *a): CUR.pop()


def add(data, m, smooth=30, bev=0, seg=2):
    o = bpy.data.objects.new("o", data); bpy.context.scene.collection.objects.link(o); o.matrix_world = CUR[-1].copy()
    if m: data.materials.append(m)
    if isinstance(data, bpy.types.Mesh) and smooth:
        for p in data.polygons: p.use_smooth = True
        data.set_sharp_from_angle(angle=math.radians(smooth))
    if bev:
        b = o.modifiers.new("b", "BEVEL"); b.width = bev; b.segments = seg; b.limit_method = "ANGLE"; b.angle_limit = math.radians(40); b.harden_normals = False
    return o


def _mesh(bm):
    me = bpy.data.meshes.new("m"); bm.to_mesh(me); bm.free(); return me


def box(x, y, z, dx, dy, dz, m, bev=.15):
    """Corner x, y, z and size."""
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1)
    bmesh.ops.transform(bm, matrix=Matrix.Translation((x + dx / 2, y + dy / 2, z + dz / 2)) @ Matrix.Diagonal((dx, dy, dz, 1)), verts=bm.verts)
    return add(_mesh(bm), m, 0, min(bev, .45 * min(dx, dy, dz)))


def lathe(prof, m, seg=72, x=0, y=0, z=0, smooth=30, closed=False):
    """Turn a profile [(r, z)...] about the Z axis. closed: the profile is a ring (last point joins the first)."""
    bm = bmesh.new(); rings = []
    for r, h in prof:
        if r < 1e-6: rings.append([bm.verts.new((x, y, z + h))])
        else: rings.append([bm.verts.new((x + r * math.cos(2 * math.pi * i / seg), y + r * math.sin(2 * math.pi * i / seg), z + h)) for i in range(seg)])
    pairs = list(zip(rings, rings[1:])) + ([(rings[-1], rings[0])] if closed else [])
    for a, b in pairs:
        for i in range(seg):
            j = (i + 1) % seg
            if len(a) == 1 and len(b) == 1: continue
            f = [a[0], b[j], b[i]] if len(a) == 1 else [a[i], a[j], b[0]] if len(b) == 1 else [a[i], a[j], b[j], b[i]]
            bm.faces.new(f)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); return add(_mesh(bm), m, smooth)


def cyl(x, y, z, r, h, m, bev=.1, seg=64):
    b = min(bev, r * .4, h * .4); return lathe([(0, 0), (r - b, 0), (r, b), (r, h - b), (r - b, h), (0, h)], m, seg, x, y, z, 50)


def tube(x, y, z, ro, ri, h, m, bev=.1, seg=72):
    b = min(bev, (ro - ri) * .3, h * .3); return lathe([(ri + b, 0), (ro - b, 0), (ro, b), (ro, h - b), (ro - b, h), (ri + b, h), (ri, h - b), (ri, b)], m, seg, x, y, z, 50, True)


def circle(x, y, r, n=40): return [(x + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
def hexa(x, y, af, a0=0): return [(x + af / math.sqrt(3) * math.cos(a0 + i * math.pi / 3), y + af / math.sqrt(3) * math.sin(a0 + i * math.pi / 3)) for i in range(6)]
def rrect(x, y, w, h, r, n=8):
    p = []
    for cx, cy, a in ((x + w - r, y + r, -90), (x + w - r, y + h - r, 0), (x + r, y + h - r, 90), (x + r, y + r, 180)):
        p += [(cx + r * math.cos(math.radians(a + 90 * i / n)), cy + r * math.sin(math.radians(a + 90 * i / n))) for i in range(n + 1)]
    return p


def plate(loops, z, t, m, bev=0):
    """Flat part: first loop is the outline, the others are holes."""
    cu = bpy.data.curves.new("c", "CURVE"); cu.dimensions = "2D"; cu.fill_mode = "BOTH"; cu.extrude = t / 2 - bev; cu.bevel_depth = bev; cu.bevel_resolution = 2; cu.offset = -bev
    for lp in loops:
        s = cu.splines.new("POLY"); s.points.add(len(lp) - 1); s.use_cyclic_u = True
        for p, q in zip(s.points, lp): p.co = (q[0], q[1], 0, 1)
    with at(0, 0, z + t / 2): return add(cu, m)


def wire(pts, r, m, res=12, kind="NURBS"):
    cu = bpy.data.curves.new("w", "CURVE"); cu.dimensions = "3D"; cu.bevel_depth = r; cu.bevel_resolution = 6; cu.use_fill_caps = True
    s = cu.splines.new(kind); s.points.add(len(pts) - 1); s.resolution_u = res
    for p, q in zip(s.points, pts): p.co = (*q, 1)
    if kind == "NURBS": s.use_endpoint_u = True; s.order_u = min(4, len(pts))
    return add(cu, m)


def text(s, x, y, z, size, m, rz=0, align="CENTER", bold=True, t=.015):
    cu = bpy.data.curves.new("t", "FONT"); cu.body = s; cu.size = size; cu.align_x = align; cu.align_y = "CENTER"; cu.extrude = t
    f = "C:/Windows/Fonts/%s" % ("arialbd.ttf" if bold else "arial.ttf")
    if os.path.exists(f): cu.font = bpy.data.fonts.load(f, check_existing=True)
    with at(x, y, z, rz=rz): return add(cu, m)


def as_mesh(o):
    dg = bpy.context.evaluated_depsgraph_get(); me = bpy.data.meshes.new_from_object(o.evaluated_get(dg)); n = bpy.data.objects.new("mesh", me); bpy.context.scene.collection.objects.link(n); n.matrix_world = o.matrix_world.copy(); bpy.data.objects.remove(o)
    bm = bmesh.new(); bm.from_mesh(me); bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.to_mesh(me); bm.free(); return n


def around(s, R, size, m, axis="z", turn=0.0, along=0.0):
    """Text wrapped on a cylinder of radius R about Z (reading round it) or X (reading along it); turn in degrees."""
    with at(): o = as_mesh(text(s, 0, 0, 0, size, m, t=.02))
    for v in o.data.vertices:
        x, y, z = v.co; q = R + .03 + z
        if axis == "z": a = math.radians(turn) + x / R; v.co = (q * math.cos(a), q * math.sin(a), along + y)
        else: a = math.radians(turn) + y / R; v.co = (along + x, -q * math.cos(a), q * math.sin(a))
    return o


def cut(o, c):
    """Subtract c from o. Returns the new object."""
    bpy.context.view_layer.update(); o, c = [as_mesh(k) if k.type == "CURVE" else k for k in (o, c)]
    b = o.modifiers.new("cut", "BOOLEAN"); b.operation = "DIFFERENCE"; b.object = c; b.solver = "EXACT"
    dg = bpy.context.evaluated_depsgraph_get(); me = bpy.data.meshes.new_from_object(o.evaluated_get(dg)); o.modifiers.clear(); o.data = me      # fixed now, with sharp edges at the cut
    for p in me.polygons: p.use_smooth = True
    me.set_sharp_from_angle(angle=math.radians(25)); bpy.data.objects.remove(c); return o


def stl(path, m, crease=35):
    before = set(bpy.data.objects); bpy.ops.wm.stl_import(filepath=path); o = (set(bpy.data.objects) - before).pop()
    bm = bmesh.new(); bm.from_mesh(o.data); bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=.001); bm.to_mesh(o.data); bm.free()
    for p in o.data.polygons: p.use_smooth = True
    o.data.set_sharp_from_angle(angle=math.radians(crease)); o.data.materials.clear(); o.data.materials.append(m); o.matrix_world = CUR[-1].copy(); return o


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True); MATS.clear(); s = bpy.context.scene
    s.render.engine = "CYCLES"; p = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA"):
        try: p.compute_device_type = kind; p.get_devices(); break
        except Exception: continue
    for d in p.devices: d.use = d.type != "CPU"
    c = s.cycles; c.device = "GPU"; c.samples = 160; c.use_denoising = True; c.denoiser = "OPENIMAGEDENOISE"; c.max_bounces = 8
    s.render.film_transparent = True; s.render.resolution_x, s.render.resolution_y = W, H; s.view_settings.view_transform = "Standard"; s.render.image_settings.file_format = "PNG"; s.render.image_settings.color_mode = "RGBA"


def shoot(path, el=EL, az=AZ, exposure=0.0):
    """Scale everything to one size, stand it on the floor, frame it and render."""
    s = bpy.context.scene; dg = bpy.context.evaluated_depsgraph_get(); P = []
    for o in s.objects:
        if o.get("cutter"): continue
        e = o.evaluated_get(dg); me = e.to_mesh()
        if me: P += [e.matrix_world @ v.co for v in me.vertices]
        e.to_mesh_clear()
    lo = Vector([min(p[i] for p in P) for i in range(3)]); hi = Vector([max(p[i] for p in P) for i in range(3)])
    a, e = math.radians(az), math.radians(el); d = Vector((math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), math.sin(e)))
    r = Vector((-math.sin(a), math.cos(a), 0)); u = d.cross(r)
    ur = [p.dot(r) for p in P]; uu = [p.dot(u) for p in P]; k = max((max(ur) - min(ur)) / W, (max(uu) - min(uu)) / H) / MARGIN   # mm per pixel
    S = 10 / (k * W)                                             # the picture is always 10 units wide
    root = bpy.data.objects.new("root", None); s.collection.objects.link(root)
    for o in list(s.objects):
        if o is not root and not o.parent: o.parent = root
    root.scale = (S,) * 3; bpy.context.view_layer.update()
    t = (r * (max(ur) + min(ur)) / 2 + u * (max(uu) + min(uu)) / 2) * S; dc = (lo + hi) / 2 * S; t += d * dc.dot(d)
    cam = bpy.data.cameras.new("c"); cam.type = "ORTHO"; cam.ortho_scale = 10; cam.clip_end = 500; co = bpy.data.objects.new("c", cam); s.collection.objects.link(co); s.camera = co
    co.matrix_world = Matrix.Translation(t + d * 60) @ Matrix((r, u, d)).transposed().to_4x4()
    def lamp(v, size, power, col=(1, 1, 1)):
        l = bpy.data.lights.new("l", "AREA"); l.size = size; l.energy = power; l.color = col; o = bpy.data.objects.new("l", l); s.collection.objects.link(o)
        v = r * v[0] + Vector((0, 0, 1)) * v[2] + Vector((d.x, d.y, 0)).normalized() * v[1]; o.location = t + v; o.rotation_euler = (-v).to_track_quat("-Z", "Y").to_euler()
    lamp((-9, 3, 16), 9, 1500); lamp((12, 8, 9), 12, 420)
    w = bpy.data.worlds.new("w"); s.world = w; w.use_nodes = True; nt = w.node_tree; bg = nt.nodes["Background"]
    tc = nt.nodes.new("ShaderNodeTexCoord"); sp = nt.nodes.new("ShaderNodeSeparateXYZ"); rp = nt.nodes.new("ShaderNodeValToRGB")
    nt.links.new(tc.outputs["Generated"], sp.inputs[0]); nt.links.new(sp.outputs[2], rp.inputs[0]); nt.links.new(rp.outputs[0], bg.inputs[0])
    e0 = rp.color_ramp.elements; e0[0].position = 0; e0[0].color = (.22, .22, .22, 1); e0[1].position = .75; e0[1].color = (1, 1, 1, 1); bg.inputs[1].default_value = .75
    bpy.ops.mesh.primitive_plane_add(size=200, location=(t.x, t.y, lo.z * S - .002)); f = bpy.context.object; f.is_shadow_catcher = True
    s.view_settings.exposure = exposure; s.render.filepath = path; bpy.ops.render.render(write_still=True)
