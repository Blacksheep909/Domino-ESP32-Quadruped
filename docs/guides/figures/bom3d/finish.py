"""Puts the renders on pure white.   python finish.py RENDERS ../bom"""
import sys, os
import numpy as np
from PIL import Image
for f in sorted(os.listdir(sys.argv[1])):
    if not f.endswith(".png"): continue
    a = np.asarray(Image.open(os.path.join(sys.argv[1], f)).convert("RGBA")).astype(float); h, w = a.shape[:2]; k = a[:, :, 3] / 255
    y, x = np.mgrid[:h, :w]; edge = np.minimum(np.minimum(x, w - 1 - x) / 75, np.minimum(y, h - 1 - y) / 60).clip(0, 1); edge = edge * edge * (3 - 2 * edge)
    floor = (a[:, :, :3].max(2) < 14) & (k < .9)                                                # only the shadow on the floor is black and see-through
    k = np.where(floor, ((k - .03) / .97).clip(0, 1) * edge * .75, k)[:, :, None]              # it fades out well before the picture edge
    Image.fromarray((a[:, :, :3] * k + 255 * (1 - k)).round().clip(0, 255).astype("uint8")).save(os.path.join(sys.argv[2], f[:-4] + ".jpg"), quality=90, optimize=True, subsampling=0)
