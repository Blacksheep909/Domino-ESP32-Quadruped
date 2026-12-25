"""The only list of screws, nuts, washers and spacers.   python fasteners.py
Fills the screw tables in src/02, writes Domino-Fastener-List-CAD-v9.csv and checks the totals printed in src/01."""
import csv, os, re, sys
H = os.path.dirname(os.path.abspath(__file__)); D = os.path.dirname(H)
N, B, A = "Nyloc nut", "Nylon nut", ""
# step, times fitted per robot, where, screw, qty, goes in from, held by, nut, washers in total, grip of the parts (mm), hole depth limit (mm)
F = [
 ("hip", 4, "Hip servo ears to the end of the hub", "Servo bag screw, 13 mm long at most", 4, "End of the hub", "The plastic of the hub", A, 4, None, 13.5),
 ("drives", 4, "Drive servo ears to the hub, 4 each", "M3 x 30", 8, "Outer side", N, N, 16, 23, None),
 ("rod", 4, "Knee clamp onto the tube", "M3 x 18", 1, "Outer side", N, N, 2, 12.2, None),
 ("rod", 4, "Rod clamp onto the tube", "M3 x 18", 1, "Inner side", N, N, 2, 12.2, None),
 ("rod", 4, "Pivot in the fork of the rod clamp", "M3 x 30", 1, "Inner side", N, N, 2, 20, None),
 ("upper", 4, "Servo clamp to the horn, inside the tube socket", "M3 x 8 countersunk", 1, "Open end of the tube socket", "Thread in the horn", A, 0, None, None),
 ("upper", 4, "Servo clamp onto the tube", "M3 x 20", 1, "Outer side", N, N, 2, 14.2, None),
 ("upper", 4, "Knee clamp onto the tube", "M3 x 18", 1, "Outer side", N, N, 2, 12.2, None),
 ("pivot", 4, "Through the bearing and the servo clamp", "M3 x 18", 1, "Outer side", "Thread in the servo shaft", A, 0, None, None),
 ("arm", 4, "Drive arm, lower hole", "M3 x 18", 1, "Outer side", "Thread in the servo shaft", A, 1, None, None),
 ("arm", 4, "Drive arm, middle hole", "M3 x 18", 1, "Outer side", "Thread in the horn", A, 1, None, None),
 ("push", 4, "Push rod to the drive arm", "M3 x 20", 1, "Outer side", N, N, 1, 15, None),
 ("push", 4, "Push rod to the pivot", "M3 x 20", 1, "Outer side", N, N, 1, 15, None),
 ("shank", 4, "Knee bracket onto the lower leg tube", "M3 x 18", 2, "Outer side", N, N, 4, 12.2, None),
 ("knee", 4, "Bracket to the knee clamp of upper leg (upper)", "M3 x 40", 1, "Outer side", N, N, 2, 32, None),
 ("knee", 4, "Bracket to the knee clamp of upper leg (lower)", "M3 x 40", 1, "Outer side", N, N, 2, 32, None),
 ("face", 1, "Front end plate to the face plate", "M3 x 20 countersunk", 6, "Rear", "The plastic of the face plate", A, 0, None, None),
 ("ear", 1, "Lower ear of each antenna servo", "Screw from the MG90S bag", 2, "Middle of the head", "The plastic of the face plate", A, 0, None, None),
 ("antenna", 1, "Horn arm to the antenna, 2 each", "Small screw from the MG90S bag", 4, "Outer side", "The horn", A, 0, None, None),
 ("antenna", 1, "Horn to the servo shaft, 1 each", "Centre screw from the MG90S bag", 2, "Outer side", "Thread in the servo shaft", A, 0, None, None),
 ("clamps", 1, "Front clamps on the top rails", "M3 x 18", 2, "Above", N, N, 4, 12.2, None),
 ("clamps", 1, "Front and rear clamps on the bottom rails", "M3 x 18", 4, "Below", N, N, 8, 12.2, None),
 ("switch", 1, "Switch bracket and the rear clamps on the top rails", "M3 x 20", 2, "Above", N, N, 2, 15.2, None),
 ("legfit", 4, "End plate, lower hole at the hip servo", "M3 x 18", 1, "Side away from the leg", "Thread in the servo shaft", A, 1, None, None),
 ("legfit", 4, "End plate, upper hole at the hip servo", "M3 x 18", 1, "Side away from the leg", "Thread in the horn", A, 1, None, None),
 ("legfit", 4, "End plate at the other end of the hub, lower hole", "M3 x 14", 1, "Side away from the leg", "The plastic of the end plate", A, 0, None, None),
 ("pcb", 1, "Top plate, spacer and PCB", "M3 x 18", 4, "Above", B, B, 4, None, None),
 ("top", 1, "Top plate and the top middle clamps", "M3 x 30", 4, "Above", N, N, 8, 19.7, None),
 ("gyro", 1, "Keeper and carrier to the two jaws", "M3 x 10", 4, "Below", "The plastic of the jaws", A, 0, None, None),
 ("tof", 1, "Depth sensor to its cradle", "M2 x 5", 2, "Front", "The plastic of the cradle", A, 0, None, None),
 ("eyes", 1, "Bezel to the face plate", "M2.5 x 6 button head", 6, "Front", "The plastic of the face plate", A, 0, None, None),
 ("lower", 1, "Lower plate and the bottom middle clamps", "M3 x 30", 4, "Below", N, N, 8, 19.7, None),
]
SPACER = {"rod": 8, "arm": 4, "knee": 16, "pcb": 4}          # M3 x 3 mm spacers per robot
STEP = {"hip": "Fit the hip servo", "drives": "Fit the two drive servos", "rod": "Build the pivot and upper leg (lower)", "upper": "Fit upper leg (upper)", "pivot": "Fit the pivot", "arm": "Fit the drive arm", "push": "Fit the push rod",
        "shank": "Build the lower leg", "knee": "Join the knee", "face": "Join the two plates", "ear": "Fit the antenna servos", "clamps": "Slide the parts onto the rails", "legfit": "Fit the legs", "switch": "Fit the power switch", "pcb": "Fit the PCB to the top plate",
        "top": "Fit the top plate", "gyro": "Fit the motion sensor", "tof": "Fit the depth sensor to its cradle", "eyes": "Fit the eyes", "antenna": "Fit the antennas", "lower": "Fit the lower plate"}
word = lambda n, w, x: "None" if not w else (f"{w // n} each" if n > 1 else str(w))
def totals():
    t = {}
    for r in F:
        t[r[3]] = t.get(r[3], 0) + r[1] * r[4]; t["Washer"] = t.get("Washer", 0) + r[1] * r[8]
        if r[7]: t[r[7]] = t.get(r[7], 0) + r[1] * r[4]
    t["M3 x 3 mm spacer"] = sum(SPACER.values()); return t
def table(k):
    return "\n".join(["| Where | Screw | Qty | Goes in from | Held by | Washers |", "| --- | --- | ---: | --- | --- | --- |"] + [f"| {w} | {s} | {q} | {i} | {h} | {word(q, wa, h)} |" for st, t, w, s, q, i, h, n, wa, g, l in F if st == k])
SECTION = {"leg": ("hip", "drives", "rod", "upper", "pivot", "arm", "push", "shank", "knee"), "face": ("face", "ear", "antenna", "gyro", "tof", "eyes"),
           "body": ("clamps", "switch", "legfit", "pcb", "top", "lower")}
SHORT = {"hip": "hip servo", "drives": "drive servos", "rod": "upper leg (lower)", "upper": "upper leg (upper)", "pivot": "pivot", "arm": "drive arm", "push": "push rod", "shank": "knee bracket", "knee": "knee", "face": "face plate", "ear": "antenna servos",
         "clamps": "rail clamps", "legfit": "legs to the end plates", "switch": "switch bracket", "pcb": "PCB", "top": "top plate", "gyro": "motion sensor", "tof": "depth sensor", "eyes": "bezel", "antenna": "antennas", "lower": "lower plate"}
def kind(s):
    """(order, type, thread, length)"""
    m = re.match(r"(M[\d.]+) x (\d+)(.*)$", s)
    if not m: return (9, "From the servo bags", "", s.replace(", 13 mm long at most", " of the hip servos, up to 13 mm").replace(" from the MG90S bag", " of the MG90S"))
    ty = "Pan head" if m[1] == "M2" else {"": "Socket head", " low head": "Low head", " countersunk": "Countersunk", " button head": "Button head"}[m[3]]
    return (["Socket head", "Low head", "Countersunk", "Button head", "Pan head"].index(ty), ty, m[1], int(m[2]))
def stock(rows, sp, per=True):
    """Stock list of one section or of the whole robot, by type, thread and length."""
    g = {}; nuts = {}; wash = 0
    for r in rows:
        n = 1 if not per else r[1]; k = kind(r[3]); g.setdefault(k, [0, []]); g[k][0] += n * r[4]
        if SHORT[r[0]] not in g[k][1]: g[k][1].append(SHORT[r[0]])
        if r[7]: nuts.setdefault(r[7], [0, []]); nuts[r[7]][0] += n * r[4]
        wash += n * r[8]
    key = lambda k: (k[0], -float(k[2][1:]) if k[2] else 0, k[3] if isinstance(k[3], int) else 0)
    o = ["| Type | Size | Qty | Where |", "| --- | --- | :---: | --- |"]
    for k in sorted(g, key=key): o.append(f"| {k[1]} screw | {k[2]} x {k[3]} mm | {g[k][0]} | {', '.join(g[k][1])} |" if k[2] else f"| {k[1]} | {k[3]} | {g[k][0]} | {', '.join(g[k][1])} |")
    for k in nuts: o.append(f"| {k} | M3 | {nuts[k][0]} | |")
    if wash: o.append(f"| Flat washer | M3 | {wash} | |")
    if sp: o.append(f"| Aluminium spacer | M3 x 3 mm | {sp} | |")
    return "\n".join(re.sub(r"\| ([a-z])([^|]*) \|$", lambda m: f"| {m[1].upper()}{m[2]} |", l) for l in o)
def section(k):
    return stock([r for r in F if r[0] in SECTION[k]], sum(v // (4 if k == "leg" else 1) for s, v in SPACER.items() if s in SECTION[k]), k != "leg")
def whole(): return stock(F, sum(SPACER.values()))
def check():
    bad = []
    for r in F:
        m = re.match(r"M3 x (\d+)$", r[3])
        if m and r[9] and r[7] == N:      # nyloc: the screw must come through the ring (4 mm) and out by 0.5 mm or more is wanted, never short
            need = r[9] + .5 * r[8] / r[4] + 4
            if int(m[1]) < need: bad.append((r[2], m[1], need))
    return bad
if __name__ == "__main__":
    b = check(); assert not b, b
    f = D + "/src/02-mechanical-assembly.md"; t = open(f, encoding="utf8").read()
    used = re.findall(r"<!-- F:(\w+) -->", t)
    for k in used: t = re.sub(rf"<!-- F:{k} -->.*?<!-- /F -->", lambda m: f"<!-- F:{k} -->\n\n{whole() if k == 'all' else table(k)}\n\n<!-- /F -->", t, flags=re.S)
    t = re.sub(r"<!-- Q:(\w+) -->.*?<!-- /Q -->", lambda m: f"<!-- Q:{m[1]} -->\n\n{section(m[1])}\n\n<!-- /Q -->", t, flags=re.S)
    assert sorted(used) == sorted([*STEP, "all"]), set(STEP) ^ set(used)
    for k, n in STEP.items(): assert f"### Step: {n}\n" in t, n
    open(f, "w", encoding="utf8", newline="\n").write(t)
    with open(D + "/Domino-Fastener-List-CAD-v9.csv", "w", newline="", encoding="utf8") as c:
        w = csv.writer(c); w.writerow(["Step in DQ-02", "Where", "Screw", "Per fitting", "Fittings", "Whole robot", "Goes in from", "Held by", "Washers, whole robot"])
        for r in F: w.writerow([STEP[r[0]], r[2], r[3], r[4], r[1], r[1] * r[4], r[5], r[6], r[1] * r[8]])
    T = totals(); one = open(D + "/src/01-bill-of-materials.md", encoding="utf8").read(); miss = []
    for k, v in T.items():
        if "bag" in k.lower(): continue
        q = {"M2.5 x 6 button head": "M2.5 x 6 button-head screw", "Nyloc nut": "M3 nyloc nut", "Nylon nut": "M3 nylon nut", "Washer": "Flat washer", "M3 x 3 mm spacer": "Aluminium spacer, M3 x 3 mm"}.get(k, k)
        m = [int(x[1]) for x in re.finditer(rf"^\| (\d+) \| {re.escape(q)}(?! countersunk| button| low)", one, re.M)]; ok = m == [v]
        print(("ok   " if ok else "CHECK"), k, v, m); ok or miss.append(k)
    sys.exit(bool(miss))
