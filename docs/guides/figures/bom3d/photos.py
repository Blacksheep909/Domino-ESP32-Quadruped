"""Real photos on pure white, in the same box as the renders (600 x 440, same margins).
python photos.py ORIGINALS OWN_PHOTO OUTDIR.  Only the background is taken away; the part is not retouched."""
import sys, os
import numpy as np
from PIL import Image, ImageOps, ImageDraw, ImageFilter
S, OWN, OUT = sys.argv[1:4]; W, H, M = 600, 440, .90


def load(f):
    im = ImageOps.exif_transpose(Image.open(f))
    if im.mode in ("RGBA", "LA", "P"): im = im.convert("RGBA"); b = Image.new("RGBA", im.size, "white"); b.alpha_composite(im); im = b
    return im.convert("RGB")


def crop(im, b): return im.crop(tuple(round(v * s) for v, s in zip(b, im.size * 2)))


def put(n, im, mask):
    """Cut with the mask, centre on white."""
    b = mask.point(lambda v: 255 if v > 90 else 0).getbbox(); im, mask = im.crop(b), mask.crop(b); k = min(W * M / im.width, H * M / im.height); z = (round(im.width * k), round(im.height * k))
    c = Image.new("RGB", (W, H), "white"); c.paste(im.resize(z, Image.LANCZOS), ((W - z[0]) // 2, (H - z[1]) // 2), mask.resize(z, Image.LANCZOS)); c.save(os.path.join(OUT, n + ".jpg"), quality=92); print(n, im.size)


def flood(im, tol, close=5):
    """Background = what joins the picture edge and stays near its colour."""
    from scipy import ndimage as nd
    a = np.asarray(im.filter(ImageFilter.GaussianBlur(1.2))).astype(float); e = np.concatenate([a[:4].reshape(-1, 3), a[-4:].reshape(-1, 3), a[:, :4].reshape(-1, 3), a[:, -4:].reshape(-1, 3)]); bg = np.median(e, 0)
    d = np.abs(a - bg).max(2) < tol; l, n = nd.label(d); ids = set(l[0]) | set(l[-1]) | set(l[:, 0]) | set(l[:, -1]); ids.discard(0); fg = ~np.isin(l, list(ids))
    fg = nd.binary_closing(np.pad(fg, 20), iterations=close)[20:-20, 20:-20]; fg = nd.binary_opening(nd.binary_fill_holes(fg), iterations=2); l, n = nd.label(fg)
    if n > 1: z = nd.sum(fg, l, range(1, n + 1)); fg = np.isin(l, [i + 1 for i in range(n) if z[i] > .02 * z.max()])
    return Image.fromarray((nd.binary_erosion(fg, iterations=1) * 255).astype("uint8")).filter(ImageFilter.GaussianBlur(1))


def outline(im, pts):
    m = Image.new("L", (im.width * 2, im.height * 2), 0); ImageDraw.Draw(m).polygon([(x * 2, y * 2) for x, y in pts], fill=255); return m.resize(im.size, Image.LANCZOS)


def white(im):
    """Colour balance: the paper behind the part becomes neutral white."""
    a = np.asarray(im).astype(float); e = np.concatenate([a[:6].reshape(-1, 3), a[:, :6].reshape(-1, 3), a[:, -6:].reshape(-1, 3)]); bg = np.median(e, 0); return Image.fromarray(np.clip(a * (np.sqrt(250 / bg.max()) * bg.max() / bg), 0, 255).astype("uint8"))


JOBS = {  # file, crop, then how far the background may differ, or the outline in percent of the crop
    "mg90s": ("mg90s.png", (.13, .14, .70, .616), 14), "gy521": ("gy521.jpg", (.34, .37, .63, .645), 26),
    "lm2596": ("lm2596.jpg", (.215, .04, .83, .515), [(6, 27), (24, 26.5), (24.5, 25), (43, 25), (45, 26), (51, 26), (51.5, 16), (51, 11.5), (53.5, 9), (56, 11), (70.4, 11.2), (70.4, 24), (79, 24.8), (84, 24), (87.8, 24), (88, 30), (90.8, 34), (91.2, 42), (89.6, 53), (90.6, 88.6), (4.4, 91.6), (4.7, 72), (5.2, 60), (4.8, 51), (3, 45), (3, 38), (5.4, 32)]),
    "charger": ("charger.jpg", (0, 0, 1, 1), [(14, 19.6), (85, 19.1), (87.6, 20), (88, 23), (88.2, 35), (89.6, 79), (89.4, 85.5), (88, 87), (12, 87.2), (11, 86), (10.9, 80), (13, 26), (12.6, 21)])}
if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for n, (f, b, tol) in JOBS.items():
        im = white(crop(load(os.path.join(S, f)), b))
        if n == "mg90s":                                                          # the spare-parts bag starts under the cable: keep only the coloured cable there
            a = np.asarray(im).copy(); y = int(a.shape[0] * (.600 - .14) / (.616 - .14)); s = a[y:].astype(int); s[(s.max(2) - s.min(2)) < 45] = 255; a[y:] = s; a[a.min(2) > 236] = 255; im = Image.fromarray(a)
        put(n, im, flood(im, tol) if isinstance(tol, int) else outline(im, [(x * im.width / 100, y * im.height / 100) for x, y in tol]))
    im = load(OWN).crop((0, 1200, 1600, 2800))                                    # the transmitter in our own photo, cut along its outline
    put("transmitter", im, outline(im, [(484, 52), (500, 48), (1058, 41), (1062, 48), (1062, 92), (1045, 102), (832, 107), (836, 248), (854, 256), (866, 290), (878, 374), (1000, 363), (1130, 359), (1180, 366), (1290, 378), (1380, 390), (1430, 408), (1475, 440), (1512, 485), (1535, 540), (1549, 600), (1552, 695), (1560, 708), (1560, 800), (1556, 1000), (1549, 1150), (1545, 1270), (1528, 1330), (1480, 1372), (1400, 1412), (1300, 1448), (1200, 1482), (1000, 1518), (800, 1542), (600, 1556), (450, 1549), (340, 1538), (270, 1513), (222, 1478), (192, 1420), (166, 1310), (140, 1225), (112, 1120), (86, 1000), (52, 850), (22, 740), (10, 670), (0, 655), (0, 636), (28, 598), (80, 541), (140, 492), (220, 463), (300, 441), (380, 415), (500, 392), (640, 378), (787, 371), (779, 290), (788, 256), (800, 248), (778, 110), (510, 108), (490, 95)]))
