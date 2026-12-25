"""Weld and close the small seams in the exported STL files.   python close_meshes.py <print folder>"""
import os, sys, numpy as np, trimesh
for f in sorted(os.listdir(sys.argv[1])):
    if not f.endswith(".stl"): continue
    p = sys.argv[1] + "/" + f; m = trimesh.load(p)
    if m.is_watertight: continue
    v0 = m.volume
    for d in (4, 3, 2):
        k = m.copy(); k.merge_vertices(digits_vertex=d); k.update_faces(k.nondegenerate_faces()); k.update_faces(k.unique_faces())
        if not k.is_watertight: trimesh.repair.fill_holes(k)
        trimesh.repair.fix_normals(k)
        if k.is_watertight: break
    print(f, "closed" if k.is_watertight else "STILL OPEN", "digits", d, "volume %.1f -> %.1f mm3" % (v0, k.volume), "size change %.4f mm" % np.abs(k.bounds - m.bounds).max())
    if k.is_watertight: k.export(p)
# The STEP kernel cannot mesh one tiny face of the pivot and the knee bracket. These four use the closed CAD-program export of the same part.
S = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "simulation", "isaac_lab", "assets", "cad_export", "parts")
for n, k in (("pivot_right", "legA__hip__pivot"), ("pivot_left", "legB__hip__pivot"), ("knee_bracket_right", "legA__shank__Generative"), ("knee_bracket_left", "legB__shank__Generative")):
    f = [x for x in os.listdir(S) if x.startswith(k) and x.endswith(".stl")]; assert len(f) == 1, f
    m = trimesh.load(os.path.join(S, f[0])); old = trimesh.load(f"{sys.argv[1]}/{n}.stl")
    m.apply_transform(trimesh.geometry.align_vectors(m.facets_normal[np.argmax(m.facets_area)], [0, 0, -1]))
    m.apply_translation(-np.append(m.bounds.mean(0)[:2], m.bounds[0][2])); m.export(f"{sys.argv[1]}/{n}.stl")
    print(n, "closed" if m.is_watertight else "OPEN", "size", m.extents.round(1), "was", old.extents.round(1), "volume %.0f was %.0f" % (m.volume, old.volume))
