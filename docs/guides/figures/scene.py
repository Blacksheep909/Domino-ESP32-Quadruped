"""The populated PCB and the wires of evidence/schedule.py, for every connection drawing in DQ-03.

Board parts sit at their true places. A lead is named by its number in the schedule; the drawing only says where it runs.
"""
import sys
from parts import *
BD = json.load(open(os.path.join(HERE, "../evidence/board.json")))
MM = {k: (x * .0254, y * .0254) for k, (x, y) in PADS.items()}
BOARD = (7.0, -6.0, 152.0, 85.0)
sys.path.insert(0, os.path.join(HERE, "../evidence"))
from schedule import BY, KIND

BR, GN, BL, GY, RD, BK, OR = "#7a4a20", "#3b8f3b", "#1559a8", "#8a8a8a", "#b3261e", "#111", "#d86a00"
BANDS = {"6.8k": [BL, GY, BK, BR, BR], "5.1k": [GN, BR, BK, BR, BR], "10k": [BR, BK, BK, RD, BR], "1k": [BR, BK, BK, BR, BR], "2k": [RD, BK, BK, BR, BR]}
VAL = {"R1": "6.8k", "R2": "5.1k", "R3": "10k", "R4": "1k", "R5": "2k", "R6": "1k", "R7": "2k", "R8": "1k", "R9": "1k"}
PLUGS = ("CRSF", "IBUS", "BUZZER", "SONAR A", "SONAR B", "EYE 1", "EYE 2", "AUX I2C", "GYRO", "DEPTH", "AMP", "ANTENNAS", "FEET", "SPARE IO", "PWR")
NAMES_ = {"szbk07": "6.5 V converter", "lm2596": "5 V\nregulator", "esp32": "ESP32", "pca9685": "Servo driver", "acs712": "Current\nsensor", "vsensor": "Voltage sensor", "relay": "Relay", "xt60": "XT60"}
REF = {"xt60": "CN1", "szbk07": "U11", "lm2596": "LM1", "esp32": "U2", "pca9685": "U10", "acs712": "U9", "vsensor": "U7", "relay": "U5"}
# top left corner and quarter turns of each drawn module on V1.1B; board.json says how far it moved and turned
V11 = {"xt60": (13.0, 61.7, 0), "szbk07": (34.1, 84.4, 0), "lm2596": (96.15, 79.25, 1), "esp32": (119.4, 80.6, 0), "relay": (14.1, 28.9, 0), "vsensor": (108.8, 22.25, 0), "acs712": (108.4, 9.6, 0), "pca9685": (43.2, 20.2, 0)}


def placed(n):
    """x, y (top left, board mm) and quarter turns of module n on V1.2B."""
    x, y, r = V11[n]; w, h = SIZE[n]; w, h = (h, w) if r % 2 else (w, h); u0, v0 = x - 7, 85 - y; a, cx, cy = BD["move"][REF[n]]; o = BD["outl"][REF[n]]; q = []
    for u, v in ((u0, v0), (u0 + w, v0 + h)):
        dx, dy = u - (o[0] + o[2]) / 2, v - (o[1] + o[3]) / 2; dx, dy = {0: (dx, dy), 90: (-dy, dx), 180: (-dx, -dy)}[a]; q.append((cx + dx, cy + dy))
    return 7 + min(q[0][0], q[1][0]), 85 - min(q[0][1], q[1][1]), (r + a // 90) % 4


class Scene(Svg):
    def __init__(s, name, w, h, title): super().__init__(name, w, h, title); s.at = {}; s.done = []; s.top = []

    # ---- the board
    def board(s, X, Y, k, region=(6, -7, 153, 86), show=None, dim=(), names=True, plugs=True, small=True, print_=None):
        """region in board mm; show = the modules to draw; dim = modules drawn pale; print_ = smallest printed text in mm to draw (None: none)."""
        s.k, s.r, s.X, s.Y = k, region, X, Y; W, H = (region[2] - region[0]) * k, (region[3] - region[1]) * k
        xy = lambda x, y: (X + (x - region[0]) * k, Y + (region[3] - y) * k); s.xy = xy; uv = s.uv = lambda u, v: xy(7 + u, 85 - v)
        old = dict(s.at)
        for p, m in MM.items(): s.at[p] = xy(*m)
        full = region[0] <= 7 and region[2] >= 152 and region[1] <= -6 and region[3] >= 85
        if not full: s.add(f'<clipPath id="c_{s.name}_{len(s.o)}"><rect x="{X}" y="{Y}" width="{W:.1f}" height="{H:.1f}"/></clipPath><g clip-path="url(#c_{s.name}_{len(s.o)})">')
        a, b = xy(BOARD[0], BOARD[3]), xy(BOARD[2], BOARD[1]); s.rect(a[0], a[1], b[0] - a[0], b[1] - a[1], "#eef3ea", "#111", 2.4, rx=3)
        for u, v, d in BD["holes"]: s.circle(*uv(u, v), round(d / 2 * k, 1), "#fff", "#555", 1.2)
        show = show if show is not None else [*REF, "capacitor"]
        for n, r in REF.items():
            if n not in show: o = BD["box"][r]; a, b = xy(o[0], o[3]), xy(o[2], o[1]); s.rect(a[0], a[1], b[0] - a[0], b[1] - a[1], "#fff", "#777", 1.2)
        if "capacitor" not in show: s.circle(*uv(45, 56.7), round(6.6 * k, 1), "#fff", "#777", 1.2)
        for n in PLUGS:                                                                  # headers: outline round their pins
            q = [m for p, m in MM.items() if p.startswith(n + ".")]; x0, x1, y0, y1 = min(a for a, _ in q) - 1.27, max(a for a, _ in q) + 1.27, min(b for _, b in q) - 1.27, max(b for _, b in q) + 1.27
            a, b = xy(x0, y1), xy(x1, y0); s.rect(a[0], a[1], b[0] - a[0], b[1] - a[1], "#fff" if n not in s.OPT else "#f1f1f1", "#555", 1.0)
        mod = {"XT60": "xt60", "V-REGULATOR": "lm2596", "ESP32": "esp32", "PCA9685 left": "pca9685", "PCA9685 right": "pca9685", "PCA9685 PWM pad": "pca9685", "CURRENT-SENSOR": "acs712", "V-SENSOR": "vsensor", "RELAY": "relay", "C3": "capacitor"}
        for p in MM:
            g = p.rsplit(".", 1)[0] if p.count(".") == 1 else p.split(".")[0]
            if p.startswith("PCA9685 PWM") or mod.get(g) in show or (mod.get(p.split(".")[0]) in show): continue
            s.pad(p, *s.at[p], k)
        if print_ is not None:
            for i in BD["silk"]:
                if i["side"] == "F" and i["t"] == "text" and i["s"] >= print_ and i["text"] != "DOMINO" and not (small and re.match(r"[RC]\d", i["text"])): 
                    x, y = uv(*i["at"]); z = i["s"] * k; hw = len(i["text"]) * z * .3 + 2; w, h = (z * .6, hw) if i["rot"] % 180 else (hw, z * .6)
                    if X < x - w and x + w < X + W and Y < y - h and y + h < Y + H and not s.under(i["at"], show): s.toptext(x + (z * .36 if i["rot"] % 180 else 0), y + (0 if i["rot"] % 180 else z * .36), {"I15": "IO15"}.get(i["text"], i["text"]), round(z, 1), "middle", "normal", "#333", rot=-i["rot"] or None)
        if small:
            for r in VAL: s.res(r)
            for r in ("C1", "C2"):
                (x0, y0), (x1, y1) = s.at[r + ".1"], s.at[r + ".2"]; s.rect(x0 - 1.25 * k, min(y0, y1) + .2 * k, 2.5 * k, abs(y1 - y0) - .4 * k, "#d9a55b", "#111", 1.0, rx=1.2 * k)
        P = s.P = {}
        for n in ("xt60", "szbk07", "lm2596", "esp32", "relay", "vsensor", "acs712", "pca9685"):
            if n not in show: continue
            x, y, r = placed(n); P[n] = art(s, n, *xy(x, y), k, r, dim=.35 if n in dim else 1.0)
        if "capacitor" in show: P["capacitor"] = art(s, "capstand", *uv(45 - 6.25, 56.7 - 6.25), k, 3)
        if "esp32" in show:
            for p in MM:
                if p.startswith("ESP32."): s.pad(p, *s.at[p], 1, r=round(.85 * k, 1))
        for m, a, ns in (("V-SENSOR", "vsensor", ("S", "VCC", "GND")), ("CURRENT-SENSOR", "acs712", ("VCC", "S", "GND")), ("RELAY", "relay", ("IN", "VCC", "GND")), ("V-REGULATOR", "lm2596", ("IN+", "IN-", "OUT+", "OUT-"))):
            if a in show:
                for n in ns: s.pad(f"{m}.{n}", *s.at[f"{m}.{n}"], 1, r=round((.85 if a != "lm2596" else 1.1) * k, 1))
        if "pca9685" in show:
            q = P["pca9685"].pins
            for c in range(16):
                for a in ("PWM", "V+", "GND"): s.at[f"Channel {c}.{a}"] = q[f"{c}.{a}"]
            s.at["Servo driver.V+ terminal"], s.at["Servo driver.GND terminal"] = q["V+ terminal"], q["GND terminal"]
        if "szbk07" in show:
            for q in ("SZBK07 BATTERY POWER.+", "SZBK07 BATTERY POWER.-", "SZBK07 OUT.+", "SZBK07 OUT.-"): s.pad(q, *s.at[q], 1, r=round(1.7 * k, 1))
        s.W, s.H, s.full = W, H, full
        for p, m in MM.items():                                                          # a second cut-out keeps the pads of the first
            if p in old and not (region[0] <= m[0] <= region[2] and region[1] <= m[1] <= region[3]): s.at[p] = old[p]
        if names: s.names(show, dim)
        if plugs == "names": s.plugnames()

    OPT = ("IBUS", "BUZZER", "SONAR A", "SONAR B", "AUX I2C", "FEET", "SPARE IO", "PWR")

    def res(s, r):
        (x0, y0), (x1, y1) = s.at[r + ".1"], s.at[r + ".2"]; k = s.k; m = (x0 + x1) / 2; s.line([(x0, y0), (x1, y1)], "#888", max(1.2, .55 * k)); s.rect(m - 3.2 * k, y0 - 1.2 * k, 6.4 * k, 2.4 * k, "#a9cfe6", "#111", 1.0, rx=1 * k)
        for i, c in enumerate(BANDS[VAL[r]]): s.rect(m - 2.5 * k + i * 1.1 * k, y0 - 1.1 * k, .6 * k, 2.2 * k, c, "none", 0)

    def under(s, at, show):
        """Is this printed name hidden below a module that is drawn?"""
        x, y = 7 + at[0], 85 - at[1]
        return any(r in REF and r in show and BD["box"][REF[r]][0] < x < BD["box"][REF[r]][2] and BD["box"][REF[r]][1] < y < BD["box"][REF[r]][3] for r in show)

    def plugnames(s, size=None, only=None):
        for n in PLUGS:
            if only and n not in only: continue
            q = [xy for p, xy in s.at.items() if p.startswith(n + ".")]; x = sum(a for a, _ in q) / len(q); y = min(b for _, b in q); z = size or max(9.5, 1.55 * s.k)
            if n in ("GYRO", "DEPTH"): s.toptext(x - 1.9 * s.k, sum(b for _, b in q) / len(q), n, z, "middle", "bold", rot=-90)
            else: s.toptext(x, y - 1.8 * s.k, n, z, "middle", "bold")
        x, y = s.at["5VA IN.+"]; s.toptext(x + 2.1 * s.k, y - 2.4 * s.k, "5VA IN", size or max(9.5, 1.55 * s.k), "middle", "bold")

    def end(s):
        """Close a cut-out of the board."""
        if not s.full: s.add("</g>"); s.rect(s.X, s.Y, s.W, s.H, "none", "#888", 1.3, dash="3 4")

    def tagbox(s, *a, **k): s.top.append(lambda: s._tag(*a, **k))

    def toptext(s, *a, **k): s.top.append(lambda: s.text(*a, **{"halo": True, **k}))

    def _tag(s, x, y, t, size=14, fill="#fff", weight="bold", col="#111"):
        ls = t.split("\n"); w = max(len(l) for l in ls) * size * .56 + 10; h = len(ls) * size * 1.16 + 6
        s.rect(x - w / 2, y - h / 2, w, h, fill, "#111", .9, rx=3)
        for i, l in enumerate(ls): s.text(x, y - h / 2 + size * .98 + 2 + i * size * 1.16, l, size, "middle", weight, col)

    def names(s, show, dim=()):
        z = max(11, min(17, round(s.k * 2.7)))
        for n, (x, y) in {"szbk07": (64, 80), "lm2596": (107, 62), "pca9685": (91, 14), "acs712": (25.5, 62.5), "vsensor": (87, 29.4), "relay": (27.2, 1.4), "esp32": (133.5, 66)}.items():
            if n in show and n not in dim: s.tagbox(*s.xy(x, y), NAMES_[n], z)

    # ---- parts off the board
    def part(s, art_name, name, x, y, k, rot=0, arg="", pins=None, label=None, lx=None, ly=None, size=16):
        p = art(s, art_name, x, y, k, rot, arg); 
        for a, b in (pins or {q: q for q in p.pins}).items(): s.at[f"{name}.{b}"] = p.pins[a]
        if label: X0, Y0, X1, Y1 = p.box; s.toptext(lx if lx is not None else (X0 + X1) / 2, ly if ly is not None else Y1 + size + 4, label, size, "middle", "bold")
        return p

    # ---- wires
    def route(s, a, b, path):
        """path: moves such as "x300 y200 X Y"; X and Y take the coordinate of the end."""
        P = [a]
        for m in path.split():
            x, y = P[-1]; v = m[1:]
            P.append({"x": lambda: (float(v), y), "y": lambda: (x, float(v)), "X": lambda: (b[0] + float(v or 0), y), "Y": lambda: (x, b[1] + float(v or 0)), "r": lambda: (x + float(v), y), "d": lambda: (x, y + float(v))}[m[0]]())
        return P + [b]

    def lead(s, i, path="", rev=False, sw=None, halo=True, dot=None):
        r = BY[i]; a, b = r["from"], r["to"]
        if rev: a, b = b, a
        pts = s.route(s.at[a], s.at[b], path); kd = KIND[r["rail"]]; c = COL["audio"] if r["group"] == "Sound" and kd == "sig" else COL[kd]
        w = sw or max(2.6, WID[kd] * (.9 if r["wire"].startswith(("14", "Batt")) else .62))
        if halo: s.line(pts, "#fff", w + 3.6)
        s.line(pts, c, w, extra=f'class="lead" data-id="{i}" data-from="{escape(a)}" data-to="{escape(b)}" data-kind="{kd}"')
        for e in (pts[0], pts[-1]): s.circle(*e, round(w * .62 + 1, 1), c, "#111", .7)
        s.done.append(i)

    def cable(s, ids, pts, col="#555", w=6):
        """A three-wire servo lead, drawn as one cable."""
        s.line(pts, "#fff", w + 3.6)
        s.line(pts, col, w, extra=f'class="cable" data-ids="{" ".join(ids)}"'); s.line(pts, "#f0d264", 1.3); s.done += ids

    def bus(s, n, x, y0, y1):
        """A wire with several branches."""
        s.bx = getattr(s, "bx", {}); s.bx[n] = x; k = KIND[next(r["rail"] for r in BY.values() if n in (r["from"], r["to"]))]
        s.line([(x, y0), (x, y1)], "#fff", WID[k] * .8 + 3.6); s.line([(x, y0), (x, y1)], COL[k], max(2.6, WID[k] * .75), extra=f'class="bus" data-joint="{n}"')

    def tap(s, i, n, y=None):
        """Lead i meets joint n of a bus; y = the height where it joins (default: the height of its other end)."""
        r = BY[i]; e = r["from"] if r["to"] == n else r["to"]
        s.at[n] = (s.bx[n], s.at[e][1] if y is None else y)

    def pinno(s, size=10, only=None, left_out=False):
        for p in MM:
            if p.startswith("ESP32.") and (only is None or p[6:] in only):
                x, y = s.at[p]; l = MM[p][0] < 130; o = l and left_out; s.toptext(x + (1 if l and not o else -1) * (.85 * s.k + (1.5 if o else 4)), y + size * .36, "GND" if ".GND" in p else p[6:].replace("GPIO", ""), size, "start" if l and not o else "end", "bold")

    def joint(s, n, x, y, t=None, r=7, dx=0, dy=-13, an="middle"):
        s.at[n] = (x, y); s.late = getattr(s, "late", []); s.late.append((x, y, r, t, dx, dy, an))

    def flush(s):
        for f in s.top: f()
        s.top = []
        for x, y, r, t, dx, dy, an in getattr(s, "late", []):
            s.circle(x, y, r, "#fff", "#111", 2)
            if t: s.text(x + dx, y + dy, t, 13, an, "bold", halo=True)
        s.late = []

    def leader(s, x, y, tx, ty, t, an="start", size=15, fill="#111", weight="normal"):
        s.top.append(lambda: s._leader(x, y, tx, ty, t, an, size, fill, weight))

    def _leader(s, x, y, tx, ty, t, an, size, fill, weight):
        e = (tx + (-5 if an == "start" else 5 if an == "end" else 0), ty if an != "middle" else ty - size if ty > y else ty + 5 + t.count("\n") * size * 1.2)
        s.line([(x, y), e], "#fff", 3.6); s.line([(x, y), e], "#111", 1.1); s.circle(x, y, 2.6, "#111", "#111")
        n = t.count("\n"); s.text(tx, ty + (5 - n * size * .6 if an != "middle" else 0), t, size, an, weight, fill, halo=True)
