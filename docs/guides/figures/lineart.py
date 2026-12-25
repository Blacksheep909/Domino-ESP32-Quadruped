"""Line-art renderer for the build-guide figures.

Draws meshes the way a technical illustrator would: white parts with black
outlines and crease lines, dark materials in a flat light grey, and parts that
are already fitted in a previous step drawn in light grey lines ("ghosted").

How it works: the triangles are projected orthographically and painted back
to front three times into off-screen images (part id, surface normal, depth).
Outlines are found where the part id changes, where the normal bends by more
than CREASE_DEG, or where the depth jumps. The image is rendered at 2x and
reduced, which smooths the lines.
"""

import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402

CREASE_DEG = 38.0
FONT = "Arial"

# fill grey for each material class (1.0 = white)
FILL = {"print": 1.0, "dark": 0.80, "carbon": 0.72, "metal": 0.90}


class Item:
    """One part to draw. style: 'new' (black lines) or 'old' (grey ghost)."""

    def __init__(self, mesh, material="print", style="new", key=None, crease=None):
        self.mesh = mesh
        self.material = material
        self.style = style
        self.key = key
        self.crease = crease  # degrees; None = CREASE_DEG


MAX_EDGE_MM = 40.0


def split_long(mesh):
    """Painter's sorting goes wrong with long thin triangles (rails, plates):
    split them so no edge is longer than MAX_EDGE_MM."""
    import trimesh

    v, f = trimesh.remesh.subdivide_to_size(mesh.vertices, mesh.faces, max_edge=MAX_EDGE_MM, max_iter=8)
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1)
    keep = ln > 1e-12
    return tri[keep], n[keep] / ln[keep][:, None]


def view_matrix(elev, azim):
    """Rotation taking world (x fwd, y left, z up) to screen (u right, v up, d toward the viewer)."""
    e, a = math.radians(elev), math.radians(azim)
    # camera looks from direction (cos e cos a, cos e sin a, sin e) toward the origin
    view = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    right = np.array([-math.sin(a), math.cos(a), 0.0])
    up = np.cross(view, right)
    return np.stack([right, up, view])


class Drawing:
    def __init__(self, items, elev=20, azim=-60, width_px=1400, margin=0.06, extent=None):
        self.items = items
        self.R = view_matrix(elev, azim)
        tris, ids, normals = [], [], []
        for i, it in enumerate(items):
            v, n = split_long(it.mesh)
            tris.append(v)
            ids.append(np.full(len(v), i + 1))
            normals.append(n)
        self.tris = np.concatenate(tris)
        self.ids = np.concatenate(ids)
        nrm = np.concatenate(normals) @ self.R.T
        self.nrm = nrm
        p = self.tris @ self.R.T  # (n, 3, 3) in screen coords
        self.p = p
        lo = p.reshape(-1, 3).min(0) if extent is None else extent[0]
        hi = p.reshape(-1, 3).max(0) if extent is None else extent[1]
        span = hi - lo
        pad = margin * max(span[0], span[1])
        self.u0, self.u1 = lo[0] - pad, hi[0] + pad
        self.v0, self.v1 = lo[1] - pad, hi[1] + pad
        self.W = int(width_px)
        self.H = int(round(self.W * (self.v1 - self.v0) / (self.u1 - self.u0)))
        self.scale = self.W / (self.u1 - self.u0)

    # -------------------------------------------------------------- projection
    def to_px(self, xyz):
        """World point -> final image pixel (x right, y down)."""
        s = np.asarray(xyz, float) @ self.R.T
        return np.array([(s[0] - self.u0) * self.scale, (self.v1 - s[1]) * self.scale])

    # -------------------------------------------------------------- raster passes
    def _paint(self, colors, ss):
        W, H = self.W * ss, self.H * ss
        fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
        ax = fig.add_axes([0, 0, 1, 1])
        ax.set_xlim(self.u0, self.u1)
        ax.set_ylim(self.v0, self.v1)
        ax.set_axis_off()
        fig.patch.set_facecolor((0, 0, 0))
        ax.set_facecolor((0, 0, 0))
        order = np.argsort(self.p[:, :, 2].mean(1))  # far first
        pc = PolyCollection(self.p[order][:, :, :2], facecolors=colors[order], edgecolors=colors[order],
                            linewidths=0.9, antialiased=False)
        ax.add_collection(pc)
        fig.canvas.draw()
        img = np.asarray(fig.canvas.buffer_rgba())[..., :3].astype(np.int32).copy()
        plt.close(fig)
        return img[:H, :W]

    def raster(self, ss=2):
        """Z-buffer: part id, view-space normal and depth per pixel."""
        W, H = self.W * ss, self.H * ss
        sc = self.scale * ss
        P = np.empty_like(self.p)
        P[..., 0] = (self.p[..., 0] - self.u0) * sc
        P[..., 1] = (self.v1 - self.p[..., 1]) * sc
        P[..., 2] = self.p[..., 2]
        zb = np.full(H * W, -np.inf)
        tb = np.full(H * W, -1, dtype=np.int64)
        lo = np.floor(P[..., :2].min(1)).astype(np.int64)
        hi = np.ceil(P[..., :2].max(1)).astype(np.int64)
        K = np.maximum(hi - lo).max(1) if False else np.maximum(hi[:, 0] - lo[:, 0], hi[:, 1] - lo[:, 1]) + 1
        keep = (hi[:, 0] >= 0) & (lo[:, 0] < W) & (hi[:, 1] >= 0) & (lo[:, 1] < H)
        edges = [1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 4096, 1 << 20]
        for k0, k1 in zip(edges[:-1], edges[1:]):
            sel = np.nonzero(keep & (K > k0 - 1) & (K <= k1))[0] if k0 > 1 else np.nonzero(keep & (K <= k1))[0]
            if not len(sel):
                continue
            k = int(min(K[sel].max(), k1))
            batch = max(1, int(6e6 // (k * k)))
            ar = np.arange(k) + 0.5
            for s in range(0, len(sel), batch):
                idx = sel[s:s + batch]
                T = P[idx]
                gx = lo[idx, 0][:, None, None] + ar[None, None, :]
                gy = lo[idx, 1][:, None, None] + ar[None, :, None]
                x0, y0 = T[:, 0, 0, None, None], T[:, 0, 1, None, None]
                x1, y1 = T[:, 1, 0, None, None], T[:, 1, 1, None, None]
                x2, y2 = T[:, 2, 0, None, None], T[:, 2, 1, None, None]
                area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
                ok_area = np.abs(area) > 1e-9
                area = np.where(ok_area, area, 1.0)
                w1 = ((gx - x0) * (y2 - y0) - (x2 - x0) * (gy - y0)) / area
                w2 = ((x1 - x0) * (gy - y0) - (gx - x0) * (y1 - y0)) / area
                w0 = 1 - w1 - w2
                eps = -1e-6
                inside = (w0 >= eps) & (w1 >= eps) & (w2 >= eps) & ok_area
                gxi = np.broadcast_to(gx, inside.shape).astype(np.int64)
                gyi = np.broadcast_to(gy, inside.shape).astype(np.int64)
                inside &= (gxi >= 0) & (gxi < W) & (gyi >= 0) & (gyi < H)
                if not inside.any():
                    continue
                z = w0 * T[:, 0, 2, None, None] + w1 * T[:, 1, 2, None, None] + w2 * T[:, 2, 2, None, None]
                tri = np.broadcast_to(idx[:, None, None], inside.shape)
                pix = (gyi * W + gxi)[inside]
                zz = z[inside]
                tt = tri[inside]
                order = np.lexsort((zz, pix))
                pix, zz, tt = pix[order], zz[order], tt[order]
                last = np.ones(len(pix), bool)
                last[:-1] = pix[1:] != pix[:-1]
                pix, zz, tt = pix[last], zz[last], tt[last]
                better = zz > zb[pix]
                zb[pix[better]] = zz[better]
                tb[pix[better]] = tt[better]
        tb = tb.reshape(H, W)
        hit = tb >= 0
        part = np.where(hit, self.ids[np.maximum(tb, 0)], 0)
        nn = self.nrm.copy()
        nn[nn[:, 2] < 0] *= -1  # facing the viewer either way
        nimg = np.where(hit[..., None], nn[np.maximum(tb, 0)], 0.0)
        depth = np.where(hit, zb.reshape(H, W), -1e9)
        return part, nimg, depth

    def image(self, ss=2, line_px=1.6, shade=True):
        part, nimg, depth = self.raster(ss)
        H, W = part.shape
        edge_new = np.zeros((H, W), bool)
        edge_old = np.zeros((H, W), bool)
        cos_by_id = np.full(len(self.items) + 1, math.cos(math.radians(CREASE_DEG)))
        for i, it in enumerate(self.items):
            if it.crease is not None:
                cos_by_id[i + 1] = math.cos(math.radians(it.crease))
        cos_t_img = cos_by_id[part]
        depth_jump = 4.0  # mm
        style = {i + 1: it.style for i, it in enumerate(self.items)}
        style_arr = np.zeros(len(self.items) + 1, dtype=np.int8)
        for k, s in style.items():
            style_arr[k] = 1 if s == "new" else 2
        st = style_arr[part]
        pairs = (
            ((slice(None), slice(0, W - 1)), (slice(None), slice(1, W))),
            ((slice(0, H - 1), slice(None)), (slice(1, H), slice(None))),
        )
        for sl_a, sl_b in pairs:
            a, b = part[sl_a], part[sl_b]
            na, nb = nimg[sl_a], nimg[sl_b]
            da, db = depth[sl_a], depth[sl_b]
            diff_id = a != b
            same = (a == b) & (a > 0)
            crease = same & ((na * nb).sum(-1) < cos_t_img[sl_a])
            jump = same & (np.abs(da - db) > depth_jump)
            e = diff_id | crease | jump
            sa, sb = st[sl_a], st[sl_b]
            owner = np.where(da >= db, sa, sb)  # the line belongs to the nearer pixel
            owner = np.where(owner == 0, np.maximum(sa, sb), owner)
            edge_new[sl_a] |= e & (owner == 1)
            edge_old[sl_a] |= e & (owner == 2)
        # drop specks: tiny edge fragments come from pixel gaps between small triangles
        from scipy import ndimage

        def despeck(m, min_px):
            lab, n = ndimage.label(m, structure=np.ones((3, 3)))
            if n == 0:
                return m
            sizes = ndimage.sum(m, lab, index=np.arange(1, n + 1))
            keep = np.zeros(n + 1, bool)
            keep[1:] = sizes >= min_px
            return keep[lab]

        edge_new = despeck(edge_new, 10 * ss)
        edge_old = despeck(edge_old, 10 * ss)
        # thicken
        def dilate(m, r):
            out = m.copy()
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if dy * dy + dx * dx <= r * r:
                        out |= np.roll(np.roll(m, dy, 0), dx, 1)
            return out
        r = max(1, int(round(line_px * ss / 2)))
        edge_new = dilate(edge_new, r)
        edge_old = dilate(edge_old, max(1, r - 1)) & ~edge_new
        # fill
        fill = np.ones((H, W))
        light = np.array([0.35, 0.45, 0.82])
        light /= np.linalg.norm(light)
        lam = np.clip((nimg * light).sum(-1), 0, 1)
        mat_fill = np.ones(len(self.items) + 1)
        for i, it in enumerate(self.items):
            mat_fill[i + 1] = FILL.get(it.material, 1.0) if it.style == "new" else 1.0
        base = mat_fill[part]
        if shade:
            tone = np.where(st == 1, 0.88 + 0.12 * lam, 1.0)
            fill = np.where(part > 0, base * tone, 1.0)
        else:
            fill = np.where(part > 0, base, 1.0)
        img = fill
        img = np.where(edge_old, 0.68, img)
        img = np.where(edge_new, 0.0, img)
        # reduce by ss (box filter)
        h2, w2 = H // ss, W // ss
        self.part_px = part[:h2 * ss:ss, :w2 * ss:ss]   # part id per output pixel, for the labels
        img = img[:h2 * ss, :w2 * ss].reshape(h2, ss, w2, ss).mean((1, 3))
        return img


def save(drawing, out, labels=(), callouts=(), parts_box=None, size_in=None, dpi=200, shade=True,
         note=None, lines=()):
    """Write the drawing to `out` (PNG).

    labels:   [(xyz, text)] short text labels with a leader to the point.
    callouts: [(xyz, number)] numbered balloons with a leader.
    parts_box: [(number, qty, name)] drawn as a small table in a corner.
    """
    img = drawing.image(shade=shade)
    h, w = img.shape
    if size_in is None:
        size_in = (w / dpi, h / dpi)
    fig = plt.figure(figsize=size_in, dpi=dpi)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img, cmap="gray", vmin=0, vmax=1, interpolation="lanczos", extent=(0, w, h, 0))
    ax.set_xlim(0, w)
    ax.set_ylim(h, 0)
    ax.set_axis_off()
    occupied = img < 0.97
    # text keeps its printed size when a big drawing is shrunk onto the page
    # (page: about 6.5 in wide, figures at most about 3.9 in tall)
    oy, ox = np.nonzero(occupied)
    bw, bh = (np.ptp(ox) + 1, np.ptp(oy) + 1) if len(ox) else (w, h)
    k = max(1.0, min(bw / dpi / 6.5 * 1.15, 2.5), min(bh / dpi / 3.9 * 0.9, 2.5))
    # exploded-view lines: "axis" = thin dash-dot centre line, "arrow" = insertion arrow (tail -> head)
    lw_k = max(1.0, min(bw / dpi / 6.5 * 1.15, 2.5), min(bh / dpi / 3.9 * 0.9, 2.5)) if len(ox) else 1.0
    for a3, b3, kind in lines:
        pa, pb = drawing.to_px(a3), drawing.to_px(b3)
        if kind == "axis":
            ax.plot([pa[0], pb[0]], [pa[1], pb[1]], color="black", lw=0.45 * lw_k, ls=(0, (10, 3, 2, 3)), zorder=2)
        else:
            ax.annotate("", xy=pb, xytext=pa, zorder=3,
                        arrowprops=dict(arrowstyle="-|>", lw=0.8 * lw_k, color="black", mutation_scale=9 * lw_k,
                                        shrinkA=0, shrinkB=0))
    marks = [(drawing.to_px(p) / 1.0, t, "label") for p, t in labels] + \
            [(drawing.to_px(p), str(n), "balloon") for p, n in callouts]
    placed = place_marks(marks, occupied, w, h, k)
    for (ax_pt, text, kind), (bx, by) in zip(marks, placed):
        x0, y0 = ax_pt
        ax.plot([x0, bx], [y0, by], color="black", lw=0.6 * k, solid_capstyle="butt", zorder=3)
        ax.plot([x0], [y0], marker="o", ms=1.6 * k, color="black", zorder=4)
        if kind == "balloon":
            ax.text(bx, by, text, fontsize=(8 if len(text) < 3 else 6.6) * k, family=FONT, ha="center", va="center",
                    zorder=5, bbox=dict(boxstyle="circle,pad=0.28", fc="white", ec="black", lw=0.7))
        else:
            ha = "left" if bx >= x0 else "right"
            ax.text(bx + (4 * k if ha == "left" else -4 * k), by, text, fontsize=7.5 * k, family=FONT, ha=ha, va="center",
                    zorder=5, bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="none"))
    if parts_box:
        draw_parts_box(fig, parts_box)
    if note:
        fig.text(0.01, 0.015, note, fontsize=7, family=FONT, color="0.25")
    fig.savefig(out, dpi=dpi, facecolor="white")
    plt.close(fig)
    trim(out)


def place_marks(marks, occupied, w, h, k=1.0):
    """Put each balloon/label on empty paper near its anchor, pushing outward
    from the drawing's centre, and keep them apart from each other."""
    ys, xs = np.nonzero(occupied)
    if len(xs):
        cx, cy = xs.mean(), ys.mean()
    else:
        cx, cy = w / 2, h / 2
    out = []
    taken = []
    for (pt, text, kind) in marks:
        x0, y0 = pt
        half = (22 if kind == "balloon" else 4 + 5.9 * len(text)) * k
        d = np.array([x0 - cx, y0 - cy])
        if np.linalg.norm(d) < 1:
            d = np.array([1.0, -0.3])
        d /= np.linalg.norm(d)
        best = None
        # try angles around the outward direction, nearest free spot wins
        for dang in (0, 15, -15, 30, -30, 45, -45, 60, -60, 90, -90):
            a = math.radians(dang)
            dd = np.array([d[0] * math.cos(a) - d[1] * math.sin(a), d[0] * math.sin(a) + d[1] * math.cos(a)])
            for dist in range(40, int(max(w, h)), 6):
                bx, by = x0 + dd[0] * dist, y0 + dd[1] * dist
                if not (4 <= bx <= w - 4 and 16 <= by <= h - 16):
                    break
                if kind == "balloon":
                    x_lo, x_hi = bx - 20 * k, bx + 20 * k
                else:  # text runs away from the anchor
                    x_lo, x_hi = (bx, bx + 2 * half) if bx >= x0 else (bx - 2 * half, bx)
                if x_lo < 4 or x_hi > w - 4:
                    continue
                y_lo, y_hi = int(max(by - 16 * k, 0)), int(min(by + 16 * k, h))
                if occupied[y_lo:y_hi, int(x_lo):int(x_hi)].any():
                    continue
                if any(x_lo < tx1 + 8 and x_hi > tx0 - 8 and abs(by - ty) < 30 * k for tx0, tx1, ty in taken):
                    continue
                score = dist + abs(dang) * 1.2
                if best is None or score < best[0]:
                    best = (score, bx, by, x_lo, x_hi)
                break
        if best is None:
            bx, by = x0 + d[0] * 60, y0 + d[1] * 60
            best = (0, bx, by, bx - half, bx + half)
        taken.append((best[3], best[4], best[2]))
        out.append((best[1], best[2]))
    return out


def draw_parts_box(fig, rows):
    lines = [f"{n:>3}   {q} x  {name}" for n, q, name in rows]
    fig.text(0.985, 0.985, "\n".join(lines), fontsize=7, family="Consolas", ha="right", va="top",
             bbox=dict(boxstyle="square,pad=0.5", fc="white", ec="black", lw=0.6), linespacing=1.5)


def trim(file, pad=18):
    img = plt.imread(file)
    ink = (img[..., :3] < 0.97).any(axis=2)
    rows, cols = np.where(ink.any(1))[0], np.where(ink.any(0))[0]
    if len(rows) and len(cols):
        r0, r1 = max(rows[0] - pad, 0), min(rows[-1] + pad, img.shape[0])
        c0, c1 = max(cols[0] - pad, 0), min(cols[-1] + pad, img.shape[1])
        plt.imsave(file, img[r0:r1, c0:c1])
