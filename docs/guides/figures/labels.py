"""Label layout for the line-art figures.

Rules: text never sits on the drawing, on a centre line or on an arrow; leaders
never cross each other or run through text; every label points at a pixel of its
part that can be seen. A label whose part is hidden raises HiddenPart.
"""
from __future__ import annotations

import os

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage

import lineart as L

DPI = 200
PAGE_W, PAGE_H = 6.5, 3.8      # inches available on the page
PRINT_PT = 8.0                 # text size on paper
FONT_FILE = font_manager.findfont(L.FONT)


class HiddenPart(Exception):
    pass


def visible_anchor(part, idx, near, text):
    """A pixel (x, y) well inside the visible area of item idx, close to `near` (px) when given."""
    m = part == idx
    n = int(m.sum())
    if n < 25:
        raise HiddenPart(f"'{text}': only {n} px of the part can be seen")
    ys, xs = np.nonzero(m)
    y0, x0 = max(ys.min() - 1, 0), max(xs.min() - 1, 0)
    sub = np.pad(m[y0:ys.max() + 2, x0:xs.max() + 2], 1)
    dt = ndimage.distance_transform_edt(sub)
    yy, xx = np.nonzero(sub)
    if near is None:
        near = (xs.mean(), ys.mean())
    d = np.hypot(xx - 1 + x0 - near[0], yy - 1 + y0 - near[1])
    room = np.minimum(dt[yy, xx], 12.0)
    i = int(np.argmax(room * 6.0 - d * 0.35))
    return np.array([xx[i] - 1 + x0, yy[i] - 1 + y0], float)


def seg_cross(a, b, c, d):
    """Segments a-b (n,2) against one segment c-d: bool (n,)."""
    def orient(p, q, r):
        return (q[..., 0] - p[..., 0]) * (r[..., 1] - p[..., 1]) - (q[..., 1] - p[..., 1]) * (r[..., 0] - p[..., 0])
    return (orient(a, b, c) * orient(a, b, d) < 0) & (orient(c, d, a) * orient(c, d, b) < 0)


def seg_hits_box(a, b, box):
    """Segments a-b (n,2) against boxes (x0,y0,x1,y1), sampled."""
    t = np.linspace(0, 1, 24)[:, None, None]
    p = a[None] * (1 - t) + b[None] * t
    return ((p[..., 0] > box[..., 0]) & (p[..., 0] < box[..., 2]) & (p[..., 1] > box[..., 1]) &
            (p[..., 1] < box[..., 3])).any(0)


def solve(anchors, sizes, occ, edges, k, seed=0):
    """Best text boxes [(x0, y0, x1, y1)] and leader ends for the labels."""
    H, W = occ.shape
    I = np.pad(occ.astype(np.int64).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    m = int(5 * k)
    step = max(8, int(6 * k))
    cands = []
    for a, (tw, th) in zip(anchors, sizes):
        gx, gy = np.meshgrid(np.arange(m, W - tw - m, step), np.arange(m, H - th - m, step))
        gx, gy = gx.ravel().astype(int), gy.ravel().astype(int)
        x0, y0, x1, y1 = gx - m, gy - m, (gx + tw + m).astype(int), (gy + th + m).astype(int)
        free = (I[y1, x1] - I[y0, x1] - I[y1, x0] + I[y0, x0]) == 0
        gx, gy = gx[free].astype(float), gy[free].astype(float)
        box = np.stack([gx, gy, gx + tw, gy + th], 1)
        end = np.empty((len(gx), 2))
        left, right = a[0] < gx - 6, a[0] > gx + tw + 6
        end[:, 0] = np.where(left, gx - 3 * k, np.where(right, gx + tw + 3 * k, np.clip(a[0], gx + 8, gx + tw - 8)))
        end[:, 1] = np.where(left | right, gy + th / 2,
                             np.where(a[1] < gy, gy - 2 * k, gy + th + 2 * k))
        v = end - a
        ln = np.hypot(v[:, 0], v[:, 1])
        near = ln.argsort()[:7000]
        box, end, ln, v = box[near], end[near], ln[near], v[near]
        t = np.linspace(0.03, 1, 60)[:, None]
        sx = np.clip(a[0] + t * v[None, :, 0], 0, W - 1).astype(int)
        sy = np.clip(a[1] + t * v[None, :, 1], 0, H - 1).astype(int)
        ink = edges[sy, sx].sum(0)
        under = occ[sy, sx].mean(0) * ln
        cost = ln / k + 9.0 * ink + 0.7 * under / k + np.where(ln < 14 * k, 60, 0) + \
            np.where(left[near] | right[near], 0, 14)
        # keep good candidates in every direction
        sec = ((np.arctan2(v[:, 1], v[:, 0]) + np.pi) / (2 * np.pi) * 24).astype(int)
        keep = np.concatenate([np.nonzero(sec == s)[0][cost[sec == s].argsort()[:45]] for s in range(25)])
        if not len(keep):
            raise RuntimeError("no free paper for a label")
        cands.append((box[keep], end[keep], cost[keep]))
    n = len(anchors)
    rng = np.random.default_rng(seed)
    best = None
    g = 4 * k

    def pair(i, j, cj):
        bi, ei, _ = cands[i]
        bj, ej = cands[j][0][cj], cands[j][1][cj]
        A = np.broadcast_to(anchors[i], ei.shape)
        over = (bi[:, 0] < bj[2] + g) & (bi[:, 2] > bj[0] - g) & (bi[:, 1] < bj[3] + g * .6) & (bi[:, 3] > bj[1] - g * .6)
        bad = over * 5000.0 + seg_cross(A, ei, anchors[j], ej) * 3000.0
        bad += seg_hits_box(A, ei, np.broadcast_to(bj + [-g, -g, g, g], bi.shape)) * 3000.0
        bad += seg_hits_box(np.broadcast_to(anchors[j], ei.shape), np.broadcast_to(ej, ei.shape),
                            bi + [-g, -g, g, g]) * 3000.0
        v = ei - A
        t = np.clip(((anchors[j] - A) * v).sum(1) / np.maximum((v * v).sum(1), 1), 0, 1)
        dist = np.hypot(*(A + t[:, None] * v - anchors[j]).T)
        return bad + (dist < 7 * k) * 300.0

    for trial in range(10):
        pick = [int(np.argmin(c[2] + rng.random(len(c[2])) * 60 * trial)) for c in cands]
        for _ in range(14):
            old = list(pick)
            for i in rng.permutation(n):
                tot = cands[i][2].copy()
                for j in range(n):
                    if j != i:
                        tot += pair(i, j, pick[j])
                pick[i] = int(np.argmin(tot))
            if pick == old:
                break
        c = sum(cands[i][2][pick[i]] for i in range(n))
        clash = sum(pair(i, j, pick[j])[pick[i]] for i in range(n) for j in range(i))
        if best is None or c + clash < best[0]:
            best = (c + clash, list(pick), clash)
    boxes = [cands[i][0][p] for i, p in enumerate(best[1])]
    ends = [cands[i][1][p] for i, p in enumerate(best[1])]
    return boxes, ends, best[2]


def save(drawing, out, tags=(), lines=(), shade=True):
    """tags: [(target, text)] with target = Item, (Item, near_xyz) or a world point."""
    img = drawing.image(shade=shade)
    part = drawing.part_px
    # wipe scraps of cropped parts left on the border
    lab, n = ndimage.label(img < 0.97)
    for i, sl in enumerate(ndimage.find_objects(lab), 1):
        hh, ww = sl[0].stop - sl[0].start, sl[1].stop - sl[1].start
        edge = sl[0].start == 0 or sl[1].start == 0 or sl[0].stop == img.shape[0] or sl[1].stop == img.shape[1]
        if edge and min(hh, ww) < 30 and max(hh, ww) < 120:
            img[lab == i] = 1.0
    h, w = img.shape
    ids = {id(it): i + 1 for i, it in enumerate(drawing.items)}
    anchors = []
    for target, text in tags:
        if isinstance(target, list):   # any of these will do: take the one seen best
            target = max(target, key=lambda it: int((part == ids[id(it)]).sum()))
        if isinstance(target, L.Item):
            anchors.append(visible_anchor(part, ids[id(target)], None, text))
        elif isinstance(target, tuple):
            anchors.append(visible_anchor(part, ids[id(target[0])], drawing.to_px(target[1]), text))
        else:
            anchors.append(drawing.to_px(target))
    PX, PY = int(0.42 * w) + 120, int(0.25 * h) + 120
    big = np.pad(img, ((PY, PY), (PX, PX)), constant_values=1.0)
    H, W = big.shape
    off = np.array([PX, PY], float)
    anchors = [a + off for a in anchors]
    ln = [(drawing.to_px(a) + off, drawing.to_px(b) + off, kind) for a, b, kind in lines]
    over = Image.new("L", (W, H), 0)
    dr = ImageDraw.Draw(over)
    for a, b, kind in ln:
        dr.line([tuple(a), tuple(b)], fill=255, width=5 if kind == "axis" else 13)
    occ0 = (big < 0.985)
    occ = occ0 | (np.array(over) > 0)
    body = np.zeros((H, W), bool)
    body[PY:PY + h, PX:PX + w] = part > 0
    occ |= body
    edges = (big < 0.45) | (np.array(over) > 0)
    ys, xs = np.nonzero(occ)
    k = 1.0
    for _ in range(6):
        font = ImageFont.truetype(FONT_FILE, int(round(PRINT_PT * k * DPI / 72)))
        sizes = []
        for _, text in tags:
            rows = text.split("\n")
            sizes.append((max(font.getlength(r) for r in rows) + 4, PRINT_PT * k * DPI / 72 * 1.22 * len(rows)))
        boxes, ends, clash = solve(anchors, sizes, occ, edges, k) if tags else ([], [], 0)
        B = np.array(boxes) if boxes else np.array([[xs.min(), ys.min(), xs.max(), ys.max()]], float)
        x0, x1 = min(xs.min(), B[:, 0].min()), max(xs.max(), B[:, 2].max())
        y0, y1 = min(ys.min(), B[:, 1].min()), max(ys.max(), B[:, 3].max())
        new = max((x1 - x0) / DPI / PAGE_W, (y1 - y0) / DPI / PAGE_H, 0.75)
        if abs(new - k) < 0.03:
            break
        k = new
    if clash:
        print(f"   WARNING {os.path.basename(out)}: labels still clash ({clash:.0f})")
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(big, cmap="gray", vmin=0, vmax=1, interpolation="lanczos", extent=(0, W, H, 0))
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.set_axis_off()
    for a, b, kind in ln:
        if kind == "axis":
            ax.plot([a[0], b[0]], [a[1], b[1]], color="black", lw=0.45 * k, ls=(0, (10, 3, 2, 3)), zorder=2)
        else:
            ax.annotate("", xy=b, xytext=a, zorder=3, arrowprops=dict(
                arrowstyle="-|>", lw=0.9 * k, color="black", mutation_scale=8 * k, shrinkA=0, shrinkB=0))
    for a, e, bx, (_, text) in zip(anchors, ends, boxes, tags):
        ax.plot([a[0], e[0]], [a[1], e[1]], color="white", lw=2.4 * k, zorder=4, solid_capstyle="butt")
        ax.plot([a[0], e[0]], [a[1], e[1]], color="black", lw=0.6 * k, zorder=5, solid_capstyle="butt")
        ax.plot([a[0]], [a[1]], marker="o", ms=2.3 * k, mfc="black", mec="white", mew=0.4 * k, zorder=6)
        right = e[0] > bx[2]
        ax.text(bx[2] if right else bx[0], (bx[1] + bx[3]) / 2, text, fontsize=PRINT_PT * k, family=L.FONT,
                ha="right" if right else "left", va="center", linespacing=1.15, zorder=6)
    fig.savefig(out, dpi=DPI, facecolor="white")
    plt.close(fig)
    L.trim(out)
