"""Every drawing of DQ-03.   python draw_figures.py [names]"""
from draw_base import *
from draw_base import _measure
NOTE = "#444"


def edges(s, x0, x1, y0, y1, z=16):
    s.toptext((x0 + x1) / 2, y0 - 12, "Robot's right side, USB edge", z, "middle"); s.toptext((x0 + x1) / 2, y1 + z + 6, "Robot's left side, servo plug edge", z, "middle")
    s.text(x0 - 12, (y0 + y1) / 2, "Rear, battery", z, "middle", rot=-90); s.text(x1 + 22, (y0 + y1) / 2, "Front, head", z, "middle", rot=-90)


def locator(s, X, Y, k, plugs=(), boxes=(), label="On the board"):
    """Small board with the plugs in question marked."""
    s.rect(X, Y, 145 * k, 91 * k, "#eef3ea", "#111", 1.4, rx=2)
    for r, b in BD["box"].items(): s.rect(X + (b[0] - 7) * k, Y + (85 - b[3]) * k, (b[2] - b[0]) * k, (b[3] - b[1]) * k, "#fff" if r not in boxes else RED, "#999", .8)
    for n in (*PLUGS, "5VA IN", "SERVO", "SWITCH"):
        q = [m for p, m in MM.items() if p.startswith(n + ".")]; x0, x1, y0, y1 = min(a for a, _ in q) - 1.3, max(a for a, _ in q) + 1.3, min(b for _, b in q) - 1.3, max(b for _, b in q) + 1.3
        s.rect(X + (x0 - 7) * k, Y + (85 - y1) * k, (x1 - x0) * k, (y1 - y0) * k, RED if n in plugs else "#fff", RED if n in plugs else "#999", .8)
    s.text(X, Y - 7, label, 13, fill=NOTE)


def strip(s, X, Y, k, u0, v0, u1, v1, **kw):
    """Cut-out of the real board, given in mm from its top left corner."""
    s.board(X, Y, k, (7 + u0, 85 - v1, 7 + u1, 85 - v0), names=False, plugs=False, print_=.5, **kw); s.end()


def board():
    s = Scene("board", 1000, 690, "PCB V1.2B, parts side"); s.board(38, 52, 6.35, plugs="names"); edges(s, 38, 971, 52, 642); s.flush()
    s.o = [o for o in s.o]; x, y = s.at["SERVO.-"]; s.text(x - 8, y - 14, "SERVO", 11, "middle", "bold", halo=True); s.text(x - 16, y + 4, "-", 14, "end", "bold", halo=True); x, y = s.at["SERVO.+"]; s.text(x - 14, y + 5, "+", 14, "end", "bold", halo=True)
    for q, t in (("NO", "NO"), ("C", "C")): x, y = s.at["SWITCH." + q]; s.text(x, y - 18, t, 13, "middle", "bold", halo=True)
    x, y = s.at["SWITCH.LED+"]; s.text(x, y - 12, "LED +", 10, "middle", "bold", halo=True); x, y = s.at["SWITCH.LED-"]; s.text(x, y + 17, "LED -", 10, "middle", "bold", halo=True)
    x, y = s.uv(45, 65.5); s.text(x, y + 1, "", 10); s.save()


def template():
    """True size: one drawing unit is one millimetre."""
    s = Svg("template", 172, 112, "V1.2B, true size"); X, Y = 14, 9; q = lambda *a, **k: s.rect(*a, **k)
    q(X, Y, 145, 91, "#fff", "#111", .35)
    for u, v, d in BD["holes"]: s.circle(X + u, Y + v, d / 2, "#fff", "#111", .2); s.line([(X + u - 2.4, Y + v), (X + u + 2.4, Y + v)], "#111", .12); s.line([(X + u, Y + v - 2.4), (X + u, Y + v + 2.4)], "#111", .12)
    for r, b in BD["box"].items(): q(X + b[0] - 7, Y + 85 - b[3], b[2] - b[0], b[3] - b[1], "none", "#111", .25)
    q(X + 26.1, Y - 3, 62, 53, "none", "#b3261e", .25, dash="1.2 .8"); s.circle(X + 45, Y + 56.7, 6.25, "none", "#111", .25)
    for p, (x, y) in MM.items():
        if p.startswith("PCA9685 PWM"): continue
        w = SHAPES[p]["drill"] / 2; s.circle(X + x - 7, Y + 85 - y, max(.3, round(w, 2)), "#fff", "#111", .18)
    for u, v, t in ((57, 12, "6.5 V converter"), (100, 22, "5 V regulator"), (126.5, 34, "ESP32"), (20.3, 78, "Relay"), (67, 83, "Servo driver"), (80, 55.5, "Voltage sensor"), (18.5, 20, "Current"), (18.5, 23, "sensor"), (11.5, 44, "XT60"), (45, 57.5, "C3")): s.text(X + u, Y + v, t, 2.4, "middle")
    s.text(X + 57, Y + 48.6, "heatsinks, about 53 mm wide", 2.1, "middle", fill="#b3261e")
    for n in (*PLUGS, "5VA IN"): m = [a for p, a in MM.items() if p.startswith(n + ".")]; s.text(X + (sum(a for a, _ in m) / len(m)) - 7 - (3 if n in ("GYRO", "DEPTH") else 0), Y + 85 - (max(b for _, b in m) if n not in ("GYRO", "DEPTH") else sum(b for _, b in m) / len(m)) - (1.6 if n not in ("GYRO", "DEPTH") else 0), n, 1.7, "middle", rot=-90 if n in ("GYRO", "DEPTH") else None)
    y = Y + 97; s.line([(X, y), (X + 100, y)], "#111", .3)
    for i in range(11): s.line([(X + i * 10, y - (1.5 if i % 5 == 0 else .9)), (X + i * 10, y)], "#111", .25)
    s.text(X + 102, y + .6, "100 mm. Measure this line first.", 2.6); s.save()


def small_parts():
    s = Scene("small_parts", 1000, 560, "The resistors and small capacitors"); strip(s, 30, 46, 17, 94.5, 44.5, 112.6, 61.8, show=[], small=True)
    for r in ("R1", "R2", "R4", "R5", "R6", "R7"): x, y = s.at[r + ".1"]; s.tagbox(x - 1, y, r, 13) if False else None; s.toptext(s.xy(0, 0)[0] * 0 + 24, y + 5, r, 15, "end", "bold")
    for c in ("C1", "C2"): x, y = s.at[c + ".1"]; s.toptext(352, (s.at[c + ".1"][1] + s.at[c + ".2"][1]) / 2 + 5, c, 15, "start", "bold")
    s.text(30, 30, "Beside the ESP32", 16, weight="bold")
    s.text(30, 390, "Around the voltage sensor", 16, weight="bold"); strip(s, 30, 404, 9.0, 49.5, 48.5, 101, 66.5, show=["vsensor"], small=True)
    for r, d in (("R8", -16), ("R9", 27), ("R3", 27)): (x0, y), (x1, _) = s.at[r + ".1"], s.at[r + ".2"]; s.toptext((x0 + x1) / 2, y + d, r, 15, "middle", "bold")
    s.rect(560, 46, 410, 398, "#fafafa", "#999", 1.2, rx=6); s.text(580, 78, "Colour bands of 1 % resistors", 17, weight="bold")
    for i, (v, rs, t) in enumerate((("6.8k", "R1", "6.8 kilohm: blue, grey, black, brown"), ("5.1k", "R2", "5.1 kilohm: green, brown, black, brown"), ("10k", "R3", "10 kilohm: brown, black, black, red"), ("1k", "R4, R6, R8, R9", "1 kilohm: brown, black, black, brown"), ("2k", "R5, R7", "2 kilohm: red, black, black, brown"))):
        y = 116 + i * 58; art(s, "resistor", 612, y - 8, 5.4, arg=BANDS[v]); s.text(698, y - 2, rs, 16, weight="bold"); s.text(698, y + 18, t, 15, fill="#333")
    art(s, "ceramic", 616, 402, 4.2); s.text(698, 418, "C1, C2", 16, weight="bold"); s.text(698, 437, "100 nF, print 104", 15, fill="#333"); s.h = 580; s.flush(); s.save()


def plug_field():
    s = Scene("plug_field", 1000, 700, "The plug field"); strip(s, 24, 14, 19, 98.2, 55.4, 145.8, 91.3, show=["esp32"]); s.flush(); s.save()


def fit_power():
    s = Scene("fit_power", 1000, 520, "XT60, 6.5 V converter and 5 V regulator"); s.board(24, 62, 8.4, (7, 33, 120, 88.5), show=["xt60", "szbk07", "lm2596"], names=False, plugs=False, small=False); s.end(); P = s.P
    s.tagbox(*s.uv(56, 37.5), "6.5 V converter (SZBK07)", 18); s.tagbox(*s.uv(100, 27), "5 V regulator", 15)
    for q, t, dx, an in (("SZBK07 BATTERY POWER.+", "BAT +", -20, "end"), ("SZBK07 BATTERY POWER.-", "BAT -", -20, "end"), ("SZBK07 OUT.+", "OUT +", 20, "start"), ("SZBK07 OUT.-", "OUT -", 20, "start")): x, y = s.at[q]; s.toptext(x + dx, y + 6, t, 16, an, "bold")
    for q, d in (("IN+", -1), ("IN-", -1), ("OUT+", 1), ("OUT-", 1)): x, y = s.at["V-REGULATOR." + q]; s.toptext(x, y + (24 if d > 0 else -16), q[:-1] + " " + q[-1], 13, "middle", "bold")
    a, b = P["szbk07"].pins["_screw"], P["lm2596"].pins["_screw"]; arc(s, *a, 14); arc(s, *b, 14); s.leader(*a, 360, 40, "Blue trimmer: sets 6.5 V", "middle", 16, RED, "bold"); s.leader(*b, 815, 40, "Blue trimmer: sets 5.0 V", "middle", 16, RED, "bold"); s.h = 545; s.flush(); s.save()


def set_65():
    s = _measure("set_65", "Setting the 6.5 V converter", (32, 36.5, 97, 86.5), 7.4, 236, 60, ["szbk07"], None, ("SZBK07 OUT.+", "SZBK07 OUT.-"), "6.50", "szbk07", "", mx=800)
    b = art(s, "bench", 20, 40, 2.35, arg="15.0|0.50")
    for a, q, c, yy in (("+", "SZBK07 BATTERY POWER.+", RED, 446), ("-", "SZBK07 BATTERY POWER.-", "#111", 466)):
        p, e = b.pins[a], s.at[q]; x = e[0] + (34 if a == "+" else 20); pts = [p, (p[0], yy), (x, yy), (x, e[1]), e]; s.line(pts, "#fff", 8); s.line(pts, c, 5); s.circle(*e, 6, c, "#111", 1)
    x, y = s.P["szbk07"].pins["_screw"]; s.leader(x, y, 500, 40, "Turn the brass screw until the meter reads 6.5 V", "middle", 16, RED, "bold"); s.text(20, 24, "Bench supply at 15 V, limit 0.5 A", 16, weight="bold")
    for q, t, dx, dy, an in (("SZBK07 BATTERY POWER.+", "BAT +", -20, 6, "end"), ("SZBK07 BATTERY POWER.-", "BAT -", -20, 6, "end"), ("SZBK07 OUT.+", "OUT +", 0, 28, "middle"), ("SZBK07 OUT.-", "OUT -", 0, 28, "middle")): x, y = s.at[q]; s.toptext(x + dx, y + dy, t, 14, an, "bold")
    s.h = 490; s.flush(); s.save()


def set_50():
    s = _measure("set_50", "Setting the 5 V regulator", (88, 34, 119.5, 86.5), 8.0, 330, 40, ["szbk07", "lm2596"], None, ("V-REGULATOR.OUT+", "V-REGULATOR.OUT-"), "5.00", "lm2596", "", mx=760, h=480)
    x, y = s.P["lm2596"].pins["_screw"]; s.leader(x, y, 300, y + 4, "Turn the brass screw\nuntil the meter\nreads 5.0 V", "end", 17, RED, "bold")
    for q in ("OUT-", "OUT+", "IN-", "IN+"): x, y = s.at["V-REGULATOR." + q]; s.toptext(x, y + 26, q[:-1] + " " + q[-1], 14, "middle", "bold")
    s.text(20, 60, "Leave the bench supply on\nBAT + and BAT -, as in\nthe drawing before.", 16); s.flush(); s.save()


def fit_modules():
    s = Scene("fit_modules", 1000, 760, "Current sensor, relay, voltage sensor, capacitor and servo wires")
    strip(s, 60, 50, 9.4, 0, 0, 26, 33.5, show=["acs712"], small=False); s.text(60, 34, "Current sensor", 18, weight="bold")
    for q, d in (("IN+", 0), ("IN-", 0)): x, y = s.at["CURRENT-SENSOR." + q]; s.toptext(x, y + 34, q, 14, "middle", "bold")
    for q in ("GND", "S", "VCC"): x, y = s.at["CURRENT-SENSOR." + q]; s.toptext(x, y + 22, {"S": "OUT"}.get(q, q), 11, "middle", "bold")
    strip(s, 380, 50, 9.4, 6, 55, 35, 91, show=["relay"], small=False); s.text(380, 34, "Relay", 18, weight="bold")
    for q in ("NC", "COM", "NO"): x, y = s.at["RELAY." + q]; s.toptext(x, y - 18, q, 14, "middle", "bold")
    for q, an, dx in (("IN", "end", 5), ("VCC", "middle", 0), ("GND", "start", -5)): x, y = s.at["RELAY." + q]; s.toptext(x + dx, y - 13, q, 11.5, an, "bold")
    strip(s, 60, 455, 13, 36, 49.6, 95, 71, show=["vsensor", "capacitor", "pca9685"], small=True); s.text(60, 438, "Voltage sensor, 1500 uF capacitor and servo wires", 18, weight="bold")
    for q, dx, dy, an in (("VIN", -16, 5, "end"), ("GND(in)", -16, 5, "end"), ("S", -16, 5, "end"), ("VCC", -16, 5, "end"), ("GND", -16, 5, "end")): x, y = s.at["V-SENSOR." + q]; s.toptext(x + dx, y + dy, q.replace("(in)", ""), 13, an, "bold")
    s.lead("V5", f"r-30 y{s.uv(0, 68.6)[1]:.1f} X" if False else f"y{s.uv(0, 63.4)[1]:.1f} X" if False else "X", True); s.lead("V6", "r24 y{:.1f} X".format(s.uv(0, 61.4)[1]), True)
    c = s.P["capacitor"]; x, y = s.at["C3.1"]; s.leader(*s.uv(45, 51.4), 700, 420, "Pale stripe to -", "middle", 15, RED, "bold"); s.h = 750; s.flush(); s.save()


CHECK = (("1", "SZBK07 OUT.+", "SZBK07 OUT.-", "6.5 V"), ("2", "ESP32.5V", "ESP32.GND.3", "5.0 V"), ("3", "R3.2", "R3.1", "1.9 V"), ("4", "C1.2", "C1.1", "1.1 V"), ("5", "SERVO.+", "SERVO.-", "0 V"), ("6", "5VA IN.+", "5VA IN.-", "0 V"))


def check_points():
    s = Scene("check_points", 1000, 660, "Where to measure"); s.board(33, 30, 6.35, show=["xt60", "szbk07", "lm2596", "acs712", "vsensor", "relay", "capacitor"], names=False, plugs=False)
    at = {"1": (330, 180), "2": (858, 40), "3": (640, 520), "4": (845, 250), "5": (330, 470), "6": (880, 545)}
    for n, a, b, v in CHECK:
        p, q = s.at[a], s.at[b]; c = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2); s.add(f'<g class="check" data-a="{escape(a)}" data-b="{escape(b)}" data-v="{v}"></g>'); s.circle(*p, 11, "none", RED, 3.2); s.circle(*q, 11, "none", "#111", 3.2)
        x, y = at[n]; s.line([c, (x, y)], "#fff", 4); s.line([c, (x, y)], "#111", 1.3); s.rect(x - 46, y - 17, 92, 34, "#fff", "#111", 1.6, rx=5); s.text(x, y + 6, f"{n}:  {v}", 17, "middle", "bold")
    s.text(33, 640, "Red ring: red probe. Black ring: black probe.", 16); s.save()


def way(s, pts, c, w=9):
    s.line(pts, "#fff", w + 5); s.line(pts, c, w); (x0, y0), (x1, y1) = pts[-2], pts[-1]; L = math.hypot(x1 - x0, y1 - y0) or 1; s.arrow(x1 - (x1 - x0) / L * 2, y1 - (y1 - y0) / L * 2, x1 + (x1 - x0) / L * 9, y1 + (y1 - y0) / L * 9, c, w * .7)


def power_path():
    s = Scene("power_path", 1000, 650, "The way the power takes"); al = [*REF, "capacitor"]; s.board(180, 34, 5.0, dim=al, names=False, plugs=False); q = s.at; uv = s.uv; b, o, g = COL["bat"], COL["v65"], COL["v5"]
    art(s, "battery", 14, 330, 1.6, 1); s.text(42, 468, "Battery", 16, "middle", "bold"); art(s, "fuse", 50, 262, 2.6); s.text(84, 252, "Fuse F1", 16, "middle", "bold"); art(s, "switchfront", 40, 60, 4.4); s.text(88, 48, "Power switch", 16, "middle", "bold")
    xt = uv(1.5, 43.2); way(s, [(34, 330), (34, 276), (48, 276)], b); way(s, [(120, 276), (150, 276), (150, xt[1]), (xt[0] - 8, xt[1])], b)
    c, n = q["SWITCH.C"], q["SWITCH.NO"]; way(s, [(uv(9, 0)[0], uv(0, 37)[1]), (uv(9, 0)[0], c[1]), (c[0] + 9, c[1])], b); way(s, [(c[0] - 10, c[1]), (100, c[1]), (100, 168)], b); way(s, [(132, 84), (164, 84), (164, n[1]), (n[0] - 10, n[1])], b)
    im, ip, bp = q["CURRENT-SENSOR.IN-"], q["CURRENT-SENSOR.IN+"], q["SZBK07 BATTERY POWER.+"]; way(s, [(n[0], n[1] - 9), (n[0], im[1]), (im[0] - 9, im[1])], b); way(s, [(ip[0] + 9, ip[1]), (bp[0] + 24, ip[1]), (bp[0] + 24, bp[1]), (bp[0] + 11, bp[1])], b)
    ob, ri, ro, e5 = q["SZBK07 OUT.+"], q["V-REGULATOR.IN+"], q["V-REGULATOR.OUT+"], q["ESP32.5V"]; yb = uv(0, 48.4)[1]; way(s, [(ob[0], ob[1] + 9), (ob[0], yb), (ri[0], yb), (ri[0], ri[1] + 9)], o); rc, rn = q["RELAY.COM"], q["RELAY.NO"]; way(s, [(ob[0], yb), (rc[0], yb), (rc[0], rc[1] - 9)], o)
    sp, t = q["SERVO.+"], q["Servo driver.V+ terminal"]; way(s, [(rn[0] + 8, rn[1]), (rn[0] + 34, rn[1]), (rn[0] + 34, sp[1]), (sp[0] - 10, sp[1])], o); way(s, [(sp[0] + 8, sp[1]), (t[0], sp[1]), (t[0], t[1] - 6)], o); way(s, [ro, (ro[0], 18), (e5[0], 18), (e5[0], e5[1] - 8)] if False else [(ro[0], ro[1] - 6), (ro[0], uv(0, 2.2)[1]), (e5[0], uv(0, 2.2)[1]), (e5[0], e5[1] - 7)], g, 6)
    top, r = uv(0, 2.2)[1], q["5VA IN.+"]; way(s, [(e5[0], top), (950, top), (950, 130)], g, 6); art(s, "fuse", 934, 142, 2.6, 1, arg="3A"); way(s, [(950, 216), (950, uv(0, 60)[1]), (r[0], uv(0, 60)[1]), (r[0], r[1] - 7)], COL["acc"], 6)
    for i, (x, y) in enumerate(((42, 392), (84, 276), (88, 108), uv(18.5, 17), uv(57, 24), uv(100, 24), uv(126.5, 34), uv(20, 76), uv(50, 78), (950, 120)), 1): s.circle(x, y, 16, "#fff", "#111", 2.2); s.text(x, y + 6.5, str(i), 18, "middle", "bold")
    for i, l in enumerate(("Battery, 12.8 to 16.8 V", "Fuse F1, in the battery lead", "Power switch", "Current sensor", "6.5 V converter", "5 V regulator", "ESP32", "Relay", "Servo driver and leg servos", "Fuse F2, to 5VA IN")): x, y = 40 + (i // 4) * 330, 545 + (i % 4) * 28; s.circle(x, y, 12, "#fff", "#111", 1.8); s.text(x, y + 5, str(i + 1), 14, "middle", "bold"); s.text(x + 22, y + 6, l, 17)
    s.flush(); s.save()


def battery_switch():
    s = Scene("battery_switch", 1000, 560, "Battery, fuse F1, power switch and their pads"); strip(s, 560, 40, 9.0, 0, 13, 44, 53, show=["xt60", "acs712", "szbk07"], small=False)
    p = s.part("switchback", "Power switch", 60, 60, 9, label="Power switch, from behind", ly=46, size=17); f = s.part("fuse", "F1", 250, 398, 3.6, pins={"in": "in", "out": "out"}, arg="15A", label="Fuse F1, 15 A", ly=390, size=17); bt = art(s, "battery", 24, 380, 1.7)
    s.text(87, 368, "Battery", 17, "middle", "bold"); xt = s.uv(1.5, 0)[0]; yp, ym = s.uv(0, 40.2)[1], s.uv(0, 46.4)[1]; X = 478; s.rect(X, yp - 18, 62, ym - yp + 36, "#f2cf54", "#111", 1.4, rx=6); s.text(X + 31, (yp + ym) / 2 + 6, "XT60", 16, "middle", "bold"); s.at["XT60.+"], s.at["XT60.-"] = (X, yp + 4), (X, ym - 4)
    s.line([(X + 62, (yp + ym) / 2), (556, (yp + ym) / 2)], "#111", 1.4, "5 4"); s.at["Battery.+"], s.at["Battery.-"] = (150, 418), (150, 434); s.lead("P1"); s.lead("P2", "r60 Y"); s.lead("P3", "r26 y478 x440 Y")
    s.lead("P5", "d-25 x430 Y"); s.lead("P4", "x400 Y"); s.lead("P6", "d64 x452 Y"); s.lead("P7", "d-104 x474 Y") if False else s.lead("P7", "d92 x466 Y")
    for q, dx, dy, an in (("C", -14, 10, "end"), ("NO", -14, 6, "end"), ("NC", -14, 6, "end"), ("LED+", 12, 0, "start"), ("LED-", 0, -24, "middle")): x, y = s.at["Power switch." + q]; s.toptext(x + dx, y + dy, q.replace("LED", "LED "), 15, an, "bold")
    s.text(24, 520, "C and NO: 14 AWG.  LED: 26 AWG.  NC stays empty.", 16); s.h = 540; s.flush(); s.save()


def pinrow(s, plug, dy=0, col=None): pass


def tofield(s, X, Y, k, u0, u1, v0, v1): strip(s, X, Y, k, u0, v0, u1, v1, show=[], small=False)


def connect_receiver():
    s = Scene("connect_receiver", 1000, 420, "Receiver on CRSF"); tofield(s, 60, 40, 18, 97, 127, 82, 91); s.part("receiver", "Receiver", 720, 80, 11, label="Receiver", size=17)
    for i, (a, l) in enumerate((("R4", 262), ("R3", 280), ("R2", 298), ("R1", 316))): s.lead(a, f"y{l} x{ {'R4': 690, 'R3': 676, 'R2': 662, 'R1': 648}[a] } Y", True)
    for q in ("TX", "RX", "5V", "GND"): x, y = s.at["Receiver." + q]; s.toptext(x + 14, y + 5, q, 15, "start", "bold")
    locator(s, 60, 300 + 40, .0001) if False else None; locator(s, 850, 320, .9, ("CRSF",)); s.h = 420; s.flush(); s.save()


def edgefig(name, title, plug, part, artname, ids, v0, v1, k, pk, py, h, label, order):
    """Plug on the front edge of the board, part to the right."""
    s = Scene(name, 1000, h, title); strip(s, 40, 40, k, 126, v0, 145.6, v1, show=[], small=False); s.part(artname, part, 760, py, pk, 1 if artname == "gy521" else 0, label=label, size=17)
    for i, q in enumerate(ids): x = 640 + 0; s.lead(q, f"x{470 + order[i] * 26} Y", True)
    return s


def connect_gyro():
    s = edgefig("connect_gyro", "Motion sensor on GYRO", "GYRO", "Motion sensor", "gy521", ("G1", "G2", "G3", "G4"), 53.5, 68.2, 20, 11, 70, 400, None, (3, 2, 0, 1)); s.toptext(840, 56, "Motion sensor (GY-521)", 17, "middle", "bold")
    for q in ("VCC", "GND", "SCL", "SDA"): x, y = s.at["Motion sensor." + q]; s.toptext(x + 15, y + 5, q, 15, "start", "bold")
    locator(s, 500, 300, .9, ("GYRO",)); s.flush(); s.save()


def connect_depth():
    s = edgefig("connect_depth", "Depth sensor on DEPTH", "DEPTH", "Depth sensor", "tof", ("D1", "D2", "D3", "D4", "D5", "D6"), 65.4, 83.4, 20, 13, 50, 440, "Depth sensor", (5, 4, 2, 3, 1, 0))
    for q in ("VIN", "GND", "SCL", "SDA", "INT", "LPn"): x, y = s.at["Depth sensor." + q]; s.toptext(x + 16, y + 5, q, 14, "start", "bold")
    locator(s, 500, 336, .9, ("DEPTH",)); s.flush(); s.save()


def connect_eyes():
    s = Scene("connect_eyes", 1000, 600, "Screens on EYE 1 and EYE 2"); tofield(s, 210, 30, 18, 97, 127, 68.5, 76.6)
    for m, x, ids, L in (("Left screen", 60, ("E1", "E2", "E3", "E4"), (246, 230, 214, 198)), ("Right screen", 560, ("H1", "H2", "H3", "H4"), (246, 230, 214, 198))):
        s.part("oled", m, x, 300, 5.2, label=m + (", address 0x3C" if "Left" in m else ", address 0x3D"), size=17)
        for q, l in zip(ids, L if "Left" in m else (198, 214, 230, 246)): s.lead(q, f"y{l} X", True)
        for q, d in (("GND", -13), ("VCC", -4.5), ("SCL", 4.5), ("SDA", 13)): X, Y = s.at[f"{m}.{q}"]; s.toptext(X + 3.5, Y + 32, q, 9.5, "middle", "bold", "#fff", rot=-90, halo=False)
    locator(s, 850, 40, .9, ("EYE 1", "EYE 2")); s.h = 566; s.flush(); s.save()


def connect_fuse():
    s = Scene("connect_fuse", 1000, 640, "Fuse F2 between the 5 V regulator and 5VA IN"); strip(s, 30, 70, 7.6, 86, 0, 145.8, 70, show=["lm2596", "esp32"], small=False)
    s.part("fuse", "F2", 690, 150, 4.6, pins={"in": "in", "out": "out"}, arg="3A", label="Fuse F2, 3 A", ly=138, size=18)
    s.lead("A1", "y44 x620 Y"); s.lead("A2", f"x950 y{s.uv(0, 55.4)[1]:.1f} X"); s.lead("A3", f"y56 x560 y{s.uv(0, 66.65)[1]:.1f} X")
    for q, dx in (("OUT+", 0), ("OUT-", 0)): x, y = s.at["V-REGULATOR." + q]; s.toptext(x + dx, y + 26, q[:-1] + " " + q[-1], 15, "middle", "bold")
    x, y = s.at["5VA IN.+"]; s.toptext(x, y + 30, "5VA IN", 15, "middle", "bold"); s.text(600, 330, "18 AWG wire. The two wires go round\nthe end of the board with the plugs.\nLeave the fuse out for now.", 17); s.h = 625; s.flush(); s.save()


def connect_sound():
    s = Scene("connect_sound", 1000, 440, "Amplifier on AMP"); tofield(s, 40, 40, 18, 97, 124.5, 61.2, 69.2); s.part("amp", "Amplifier", 620, 150, 9.6, 2, arg="bare", label=None); s.part("speaker", "Speaker", 640, 0, 0.001) if False else None
    s.toptext(713, 400, "Amplifier (MAX98357A), turned half round", 17, "middle", "bold")
    s.h = 440; sp = s.part("speaker", "Speaker", 870, 60, 4.0, 2, label="Speaker", size=17) 
    for q, l in (("M1", 216), ("M2", 232), ("M3", 248), ("M4", 264), ("M5", 280)): pass
    for q, l in (("M5", 72), ("M4", 88), ("M3", 104), ("M2", 120), ("M1", 136)): s.lead(q, f"y{ {'M1': 288, 'M2': 272, 'M3': 256, 'M4': 240, 'M5': 224}[q] } x{ {'M1': 596, 'M2': 584, 'M3': 572, 'M4': 560, 'M5': 548}[q] } y{l} X", True)
    s.lead("M6", "y366 x960 Y") if False else None
    a, b = s.at["Amplifier.OUT+"], s.at["Amplifier.OUT-"]; s.lead("M6", f"y{max(a[1], b[1]) + 44:.0f} x846 Y"); s.lead("M7", f"y{max(a[1], b[1]) + 28:.0f} x832 Y")
    for q in ("VIN", "GND", "SD", "GAIN", "DIN", "BCLK", "LRC"): x, y = s.at["Amplifier." + q]; s.toptext(x + 4, y + 13, q, 12, "end", "bold", rot=-90)
    locator(s, 60, 330, .9, ("AMP",)); s.flush(); s.save()


def connect_antennas():
    s = Scene("connect_antennas", 1000, 520, "Antenna servos"); tofield(s, 40, 40, 18, 111, 133, 61.2, 69.2); strip(s, 500, 40, 9, 78, 74, 100, 91, show=["pca9685"], small=False) if False else None
    s.k = 13; pc = art(s, "pca9685", 560, -120, 13) if False else None
    strip(s, 560, 40, 16, 76, 76, 99, 90.6, show=["pca9685"], small=False)
    for m, x, ids, pl, gl in (("Left antenna", 150, ("N1", "N2", "N3"), 236, 252), ("Right antenna", 420, ("N4", "N5", "N6"), 220, 268)):
        s.part("mg90", m, x, 380, 5, label=m, size=17); X = x + 114
        for a, d in (("signal", 40), ("plus", 60), ("ground", 80)): s.at[f"{m}.{a}"] = (X, 380 + d)
        s.lead(ids[0], f"y{ 318 if 'Left' in m else 334 } x{X + (34 if 'Left' in m else 40)} Y", True); s.lead(ids[1], f"y{pl} x{X + (22 if 'Left' in m else 26)} Y", True); s.lead(ids[2], f"y{gl} x{X + (10 if 'Left' in m else 12)} Y", True)
    s.toptext(744, 30, "Servo driver: channels 12 and 13", 15, "middle", "bold"); s.text(690, 420, "Channel 12 and 13 carry only the\nsignal wire. Plus and ground go\nto ANTENNAS.", 16); s.h = 530; s.flush(); s.save()


SLOT = [("FL", "hip", 0), ("FL", "lower", 1), ("FL", "upper", 2), ("FR", "hip", 3), ("FR", "lower", 4), ("FR", "upper", 15), ("BL", "hip", 14), ("BL", "lower", 7), ("BL", "upper", 8), ("BR", "hip", 9), ("BR", "lower", 10), ("BR", "upper", 11)]


def system():
    s = Scene("system", 1200, 1520, "Domino with PCB V1.2B, every wire"); k = 4.5; s.board(260, 60, k, plugs=False, small=True); A = dict(s.at)
    s.text(260 + 340, 24, "PCB V1.2B, parts side: USB edge up, front to the right", 16, "middle", fill=NOTE)
    # battery, F1, switch
    art(s, "battery", 12, 372, 1.5, 1); s.text(38, 502, "Battery", 15, "middle", "bold"); s.part("fuse", "F1", 74, 286, 2.8, pins={"in": "in", "out": "out"}, arg="15A", label="Fuse F1, 15 A", ly=278, size=15); xt = s.uv(1.3, 0)[0]; yp, ym = s.uv(0, 40.5)[1], s.uv(0, 46.0)[1]
    s.rect(xt - 60, yp - 12, 46, ym - yp + 24, "#f2cf54", "#111", 1.3, rx=5); s.text(xt - 37, (yp + ym) / 2 + 4, "XT60", 12, "middle", "bold"); s.at["XT60.+"], s.at["XT60.-"] = (xt - 60, yp), (xt - 60, ym); s.at["Battery.+"], s.at["Battery.-"] = (30, 372), (50, 372)
    s.lead("P1", "Y"); s.lead("P2", "x170 Y"); s.lead("P3", "d-20 x188 Y"); s.part("switchback", "Power switch", 40, 90, 5.2, label="Power switch, from behind", ly=78, size=15, lx=112)
    s.lead("P5", "d-13 x212 Y"); s.lead("P4", "x196 Y"); s.lead("P6", "d24 x228 Y"); s.lead("P7", "d44 x238 Y")
    # leg servos
    SID = {}
    for r in BY.values():
        if r["group"] == "Leg servos": SID.setdefault(r["from"].split(".")[0], []).append(r["id"])
    lane = {0: 520, 1: 528, 2: 536, 3: 544, 4: 552, 7: 560, 8: 568, 9: 552, 10: 544, 11: 536, 14: 576, 15: 584}
    for n, (leg, j, c) in enumerate(SLOT):
        x = 366 + n * 64 + (n // 3) * 14; a, b = s.at[f"Channel {c}.PWM"], s.at[f"Channel {c}.GND"]; s.part("servo", f"{leg} {j}", x - 18, 640, .9, arg=""); s.cable(SID[f"{leg} {j}"], [a, (b[0], lane[c]), (x, lane[c]), (x, 636)], w=5); s.text(x, 692, j, 14, "middle"); s.text(x, 708, f"ch {c}", 13, "middle", fill=NOTE)
        if n % 3 == 1: s.text(x, 730, LEGN[leg], 15, "middle", "bold")
    s.lead("V5", "X", True); s.lead("V6", "r16 y{:.1f} X".format(s.uv(0, 62)[1]), True)
    # plug field, enlarged
    PX, PY, K = 400, 960, 9.4; s.toptext(PX + 24.5 * K, PY - 170 + 6, "", 10); s.board(PX, PY, K, (104.2, -6.3, 152.6, 29.7), show=["esp32"], names=False, plugs=False, print_=.5); s.end(); keep = dict(s.at)
    for p, q in A.items():
        if p.split(".")[0] not in (*PLUGS, "5VA IN"): s.at[p] = q
    s.toptext(PX + 230, PY + 360, "The plug field, enlarged", 16, "middle", "bold")
    for m, q in list(keep.items()):
        if p.startswith("Channel"): s.at[m] = q
    for c in (12, 13):
        for a in ("PWM", "V+", "GND"): s.at[f"Channel {c}.{a}"] = A.get(f"Channel {c}.{a}", s.at[f"Channel {c}.{a}"])
    # 5 V for the amplifier and the antennas
    s.part("fuse", "F2", 985, 250, 2.8, pins={"in": "in", "out": "out"}, arg="3A", label="Fuse F2, 3 A", ly=242, size=15)
    s.lead("A1", "y42 x950 Y"); s.lead("A2", "x1184 y790 X"); s.lead("A3", "y52 x1193 y799 X")
    # sound
    s.part("amp", "Amplifier", 150, 838, 5.2, 3, arg="bare", label=None); s.toptext(196, 958, "Amplifier", 15, "middle", "bold"); 
    s.part("speaker", "Speaker", 30, 1000, 3.0, 3, label="Speaker", size=15); s.lead("M6", "x128 y974 X"); s.lead("M7", "x138 y984 X")
    for i, q in enumerate(("M1", "M2", "M3", "M4", "M5")): s.lead(q, f"y{938 - i * 11} x{ 286 + i * 11 } Y", True)
    # antennas
    for m, x, ids in (("Left antenna", 900, ("N1", "N2", "N3")), ("Right antenna", 1060, ("N4", "N5", "N6"))):
        s.part("mg90", m, x, 824, 3.0, label=m, size=15, ly=780); X = x + 68; L = "Left" in m
        for a, d in (("signal", 14), ("plus", 30), ("ground", 46)): s.at[f"{m}.{a}"] = (X, 824 + d)
        s.lead(ids[0], f"y{592 if L else 600} x{1160 if L else 1172} y{754 if L else 746} x{X + (34 if L else 34)} Y", True); s.lead(ids[1], f"y{900 if L else 892} x{X + 24} Y" if False else f"y{ 908 if L else 896} x{X + 24} Y", True); s.lead(ids[2], f"y{ 920 if L else 932} x{X + 13} Y", True)
    # gyro, depth
    s.part("gy521", "Motion sensor", 1010, 985, 5.2, 1, label="Motion sensor", size=15, ly=979); s.part("tof", "Depth sensor", 1022, 1130, 5.4, label="Depth sensor", size=15)
    for q, o in (("G1", 3), ("G2", 2), ("G3", 0), ("G4", 1)): s.lead(q, f"x{900 + o * 12} Y", True)
    for q, o in (("D1", 5), ("D2", 4), ("D3", 2), ("D4", 3), ("D5", 1), ("D6", 0)): s.lead(q, f"x{ 898 + o * 11} Y", True)
    # screens
    s.part("oled", "Left screen", 60, 1345, 2.6, label="Left screen, EYE 1", size=15); s.part("oled", "Right screen", 890, 1345, 2.6, label="Right screen, EYE 2", size=15)
    for i, q in enumerate(("E1", "E2", "E3", "E4")): s.lead(q, f"y{ s.uv(0, 74.9)[1] + 8 + i * 7:.1f} x{ 388 - i * 9 } y{1282 - i * 8} X" if False else f"y{ s.uv(0, 75.6)[1] + i * 6.4:.1f} x{ 354 + i * 9 } y{1307 + i * 9} X", True)
    for i, q in enumerate(("H1", "H2", "H3", "H4")): s.lead(q, f"y{ s.uv(0, 75.6)[1] + (3 - i) * 6.4:.1f} x{ s.uv(140.2, 0)[0] - i * 6.6:.1f} y{1270 - (3 - i) * 9 if False else 1268 - i * -5 - 0:.0f} X" if False else f"y{ s.uv(0, 75.6)[1] + (3 - i) * 6.4:.1f} x{ s.uv(140.3, 0)[0] - (3 - i) * 6.8:.1f} y{1326 - i * 9} X", True)
    # receiver
    s.part("receiver", "Receiver", 560, 1373, 5.0, label="Receiver", size=15)
    for i, q in enumerate(("R4", "R3", "R2", "R1")): s.lead(q, f"y{1339 + i * 8} x{546 - i * 8} Y", True)
    for m, ns in (("Amplifier", ("VIN", "GND", "DIN", "BCLK", "LRC")),):
        for q in ns: x, y = s.at[f"{m}.{q}"]; s.toptext(x - 8, y + 4, q, 9.5, "end")
    for m, ns in (("Motion sensor", ("VCC", "GND", "SCL", "SDA")), ("Depth sensor", ("VIN", "GND", "SCL", "SDA", "INT", "LPn")), ("Receiver", ("TX", "RX", "5V", "GND"))):
        for q in ns: x, y = s.at[f"{m}.{q}"]; s.toptext(x + 7, y + 3.4, q, 8.6)
    for m in ("Left screen", "Right screen"):
        for q in ("GND", "VCC", "SCL", "SDA"): x, y = s.at[f"{m}.{q}"]; s.toptext(x + 2, y + 16.5, q, 5.2, "middle", "bold", "#fff", rot=-90, halo=False)
    # colours
    y = 1517; s.line([(20, 1495), (1180, 1495)], "#999", 1)
    for i, (kd, t) in enumerate((("bat", "Battery, 12.8 to 16.8 V"), ("v65", "6.5 V"), ("v5", "5 V"), ("acc", "5 V, after fuse F2"), ("v33", "3.3 V"), ("gnd", "Ground or minus"), ("sig", "Signal, 3.3 V"), ("audio", "Sound"))):
        X, Y = 24 + (i % 4) * 292, y + (i // 4) * 28; s.line([(X, Y), (X + 50, Y)], COL[kd], WID[kd]); s.text(X + 60, Y + 6, t, 16)
    s.h = 1567; s.flush(); s.save(); return s


ALL = [board, template, small_parts, plug_field, fit_power, set_65, set_50, fit_modules, check_points, power_path, battery_switch, servo_driver, connect_receiver, connect_gyro, connect_depth, connect_eyes, connect_fuse, connect_sound, connect_antennas, system]
if __name__ == "__main__":
    for f in ALL:
        if len(sys.argv) < 2 or f.__name__ in sys.argv[1:]: f(); print(f.__name__, end=" ", flush=True)
