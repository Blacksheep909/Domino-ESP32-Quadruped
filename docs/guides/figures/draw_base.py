"""Drawings shared with the V1.1B guide: trimmer arrow, meter pictures, servo driver."""
from scene import *
SLOTC = {0: "FL", 1: "FL", 2: "FL", 3: "FR", 4: "FR", 15: "FR", 14: "BL", 7: "BL", 8: "BL", 9: "BR", 10: "BR", 11: "BR"}
LEGC = {"FL": "#cfe0f5", "FR": "#f7dcc0", "BL": "#d8ecd3", "BR": "#ecd6ea"}
LEGN = {"FL": "Front left leg", "FR": "Front right leg", "BL": "Back left leg", "BR": "Back right leg"}
RED = "#b3261e"


def arc(s, x, y, r=16):
    """Turn arrow round a trimmer screw."""
    p = [(x + r * math.cos(a), y + r * math.sin(a)) for a in [math.radians(200 + 14 * i) for i in range(20)]]; s.line(p, "#fff", 7); s.line(p[:-1], RED, 3); s.arrow(*p[-2], *p[-1], RED, 3)


def _measure(name, title, region, k, X, Y, show, feed, probe_at, val, screw, note, w=1000, h=520, mx=790, bench_v="15.0|0.50"):
    s = Scene(name, w, h, title); s.board(X, Y, k, region, show=show, names=False, plugs=False)
    s.end(); b = art(s, "bench", 20, 40, 2.35, arg=bench_v) if feed else None
    if feed:
        for a, q, c, dy in (("+", feed[0], RED, 0), ("-", feed[1], "#111", 0)):
            p = b.pins[a]; e = s.at[q]; d = 26 if a == "+" else 48; pts = [p, (p[0], b.box[3] + d), (X - (22 if a == "+" else 40), b.box[3] + d), (X - (22 if a == "+" else 40), e[1]), e]
            s.line(pts, "#fff", 8); s.line(pts, c, 5); s.circle(*e, 6, c, "#111", 1)
    m = art(s, "meter", mx, 30, 2.9, arg=val)
    for a, q in (("-", probe_at[1]), ("+", probe_at[0])): probe(s, *s.at[q], a, m.pins[a])
    x, y = s.P[screw].pins["_screw"]; arc(s, x, y, 17); return s


def servo_driver():
    s = Scene("servo_driver", 1000, 560, "Servo driver, channels and plugs"); p = art(s, "pca9685", 60, 60, 14.0)
    for c in range(16):
        x, y = p.pins[f"{c}.GND"]; leg = SLOTC.get(c); f = LEGC.get(leg, "#eee"); s.rect(x - 15, y + 30, 30, 66, f, "#111", 1.1, rx=3)
        s.text(x, y + 50, str(c), 16, "middle", "bold")
        j = {0: "hip", 3: "hip", 14: "hip", 9: "hip", 1: "low", 4: "low", 7: "low", 10: "low", 2: "up", 15: "up", 8: "up", 11: "up"}.get(c, {12: "ant", 13: "ant"}.get(c, "-")); s.text(x, y + 68, leg or "", 12, "middle", "bold"); s.text(x, y + 86, j, 12, "middle")
    for a, t in (("PWM", "PWM: signal"), ("V+", "V+: plus"), ("GND", "GND: ground")): x, y = p.pins["0." + a]; s.leader(x - 8, y, 70, y, "", "start"); s.text(52, y + 5, t.split(":")[0], 14, "end", "bold")
    y = 500; 
    for i, (l, n) in enumerate(LEGN.items()): s.rect(60 + i * 222, y, 26, 18, LEGC[l], "#111", 1); s.text(94 + i * 222, y + 15, f"{l}: {n.lower()}", 15)
    s.text(60, 546, "low = lower drive servo (sits low, turns the upper leg), up = upper drive servo (sits high, turns the drive arm), ant = antenna", 15)
    s.flush(); s.save()
