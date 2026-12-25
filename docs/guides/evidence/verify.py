"""Checks DQ-03 against the KiCad board, the wire list and the firmware settings.
python verify.py [--break]      --break swaps two wires and one pad: the check must then fail."""
import sys, os, re, json, glob, math, csv, collections
H = os.path.dirname(os.path.abspath(__file__)); ROOT = H + "/.."; SRC = ROOT + "/../../hardware/pcb/domino-quadruped-pcb-v1.2b"; INI = ROOT + "/../../platformio.ini"; BREAK = "--break" in sys.argv
sys.path[:0] = [H]; sys.dont_write_bytecode = True
from sx import parse, get, all_
import schedule as S
n = bad = 0
def ck(ok, what):
    global n, bad; n += 1
    if not ok: bad += 1; print("FAIL", what)
NL = json.load(open(ROOT + "/evidence/netlist.json")); net = {p: a for a, v in zip(NL["names"], NL["nets"]) for p in v}
# 1. the pads again, straight from the board file, by reference and pin number
b = parse(open(SRC + "/kicad/Domino_V1.2B.kicad_pcb", encoding="utf8").read()); K = {}
for f in all_(b, "footprint"):
    at = [float(x) for x in get(f, "at")[1:]]; a = math.radians(at[2] if len(at) > 2 else 0); r = next(p[2] for p in all_(f, "property") if p[1] == "Reference")
    for p in all_(f, "pad"):
        q = [float(x) for x in get(p, "at")[1:3]]
        if str(p[1]).isdigit(): K.setdefault((str(r), int(p[1])), (at[0] + q[0] * math.cos(a) + q[1] * math.sin(a) - 60, at[1] - q[0] * math.sin(a) + q[1] * math.cos(a) - 50, str((get(p, "net") or ["", ""])[-1]).lstrip("/")))
for p, (r, i) in NL["ref"].items():
    u, v, t = K[(r, i)]; x, y = (NL["pads"][p][0] * .0254 - 7, 85 - NL["pads"][p][1] * .0254); ck(math.hypot(u - x, v - y) < .01, f"position of {p}"); ck(net.get(p, "") == t or p not in net and ("unconnected" in t.lower() or not t), f"net of {p}: {t}")
# 2. printed pin names on the board against the pad next to them, for every plug
txt = [(i["text"], i["at"]) for i in json.load(open(ROOT + "/evidence/board.json"))["silk"] if i["t"] == "text" and i["side"] == "F"]
PL = ("CRSF", "IBUS", "BUZZER", "SONAR A", "SONAR B", "EYE 1", "EYE 2", "AUX I2C", "GYRO", "DEPTH", "AMP", "ANTENNAS", "FEET", "SPARE IO", "PWR")
for p, m in NL["pads"].items():
    if p.split(".")[0] in PL:
        u, v = m[0] * .0254 - 7, 85 - m[1] * .0254; want = p.split(".")[1]; near = min((t for t in txt if t[0] not in PL), key=lambda t: math.hypot(t[1][0] - u, t[1][1] - v)); ck(near[0] == want, f"print at {p}: {near[0]}")
# 3. each wire: both ends on the right net, ends join pins of the same meaning
RN = {"bat": {"BAT_IN", "BAT_SWITCHED", "BAT_SENSED"}, "bat-": {"BAT_NEG"}, "v65": {"6V5", "6V5_SERVO"}, "v65-": {"GND"}, "v5": {"5V"}, "v33": {"3V3"}, "gnd": {"GND"}, "acc": {"5V_ACC"}, "acc-": {"GND"}}
SAME = {"VCC": "3V3", "VIN": "3V3", "BCLK": "BCK"}; R = [dict(r) for r in S.R]
if BREAK: i = {r["id"]: r for r in R}; i["G3"]["to"], i["G4"]["to"] = i["G4"]["to"], i["G3"]["to"]; i["A2"]["to"] = "CRSF.5V"
for r in R:
    for e in (r["from"], r["to"]):
        if e in NL["pads"]:
            if r["rail"] in RN: ck(net.get(e) in RN[r["rail"]], f"{r['id']} {e} is on {net.get(e)}")
            else: ck(net.get(e) not in {x for v in RN.values() for x in v}, f"{r['id']} signal on a supply: {e}")
    a, b_ = r["from"], r["to"]
    if b_.split(".")[0] in ("CRSF", "GYRO", "EYE 1", "EYE 2", "DEPTH", "AMP"):
        x, y = a.split(".")[1], b_.split(".")[1]; ck(x == y or SAME.get(x) == y or (b_.startswith("AMP") and (x, y) == ("VIN", "5VA")), f"{r['id']} joins {a} to {b_}")
c = collections.Counter(e for r in R for e in (r["from"], r["to"])); ck(all(v == 1 for k, v in c.items() if k not in ("SZBK07 OUT.+", "SZBK07 OUT.-")), "a terminal is used twice")
ck(not any(r["to"] in (f"Channel {c}.{x}") for r in R for c in (5, 6, 12, 13) for x in ("V+",)), "supply on channel 5, 6, 12 or 13")
# 4. drawings: pads and wires
BY = {r["id"]: r for r in R}; seen = set()
for f in sorted(glob.glob(ROOT + "/figures/*.svg")):
    t = open(f, encoding="utf8").read(); nm = os.path.basename(f); un = lambda s: s.replace("&amp;", "&"); P = collections.defaultdict(list)
    for p, k, x, y in re.findall(r'class="pad" data-pad="([^"]+)" data-net="([^"]*)" data-x="([\d.-]+)" data-y="([\d.-]+)"', t): P[un(p)].append((float(x), float(y)))
    for p in P: ck(p in NL["pads"], f"{nm}: unknown pad {p}")
    for d, i, a, z in re.findall(r'<path d="([^"]+)"[^>]*class="lead" data-id="(\w+)" data-from="([^"]+)" data-to="([^"]+)"', t):
        seen.add((nm, i)); r = BY[i]; ck({un(a), un(z)} == {r["from"], r["to"]}, f"{nm} {i}: drawn {a} to {z}, list {r['from']} to {r['to']}")
        pts = [tuple(map(float, q.split(","))) for q in re.findall(r"[-\d.]+,[-\d.]+", d)]
        # wires to the XT60 end at the loose battery plug drawn beside the board
        for e, q in ((un(a), pts[0]), (un(z), pts[-1])):
            if e in P and not e.startswith("XT60"): ck(min(math.hypot(q[0] - x, q[1] - y) for x, y in P[e]) < 1, f"{nm} {i}: end not on pad {e}")
sy = {i for f, i in seen if f == "system.svg"}; st = open(ROOT + "/figures/system.svg", encoding="utf8").read(); sy |= set(re.findall(r"[A-Z]\d+", " ".join(re.findall(r'data-ids?="([^"]+)"', st))))
for r in R:
    if not r["id"].startswith("V") or r["id"] in ("V5", "V6"): ck(r["id"] in sy, f"{r['id']} missing from the whole-robot drawing")
for i in [r["id"] for r in R if r["id"][0] in "PRGEHDAMN"]: ck(any(f != "system.svg" and i == j for f, j in seen), f"{i} missing from its step drawing")
cp = open(ROOT + "/figures/check_points.svg", encoding="utf8").read()
for a, z, v in re.findall(r'class="check" data-a="([^"]+)" data-b="([^"]+)" data-v="([^"]+)"', cp): ck(net[z] == "GND" , f"check point {a}/{z}"); ck({"6V5": "6.5 V", "5V": "5.0 V", "VBAT_ADC_GPIO36": f"{15/8:.1f} V", "IBAT_ADC_GPIO39": f"{2.5*5.1/11.9:.1f} V", "6V5_SERVO": "0 V", "5V_ACC": "0 V"}[net[a]] == v, f"check value {a}")
# 5. firmware settings against the nets
ini = open(INI, encoding="utf8").read(); g = lambda k: re.search(rf"(?m)^\s*-D{k}=(-?\d+)", ini)[1]
for k, w in (("DOMINO_VOLTAGE_ADC_PIN", "VBAT_ADC_GPIO"), ("DOMINO_CURRENT_ADC_PIN", "IBAT_ADC_GPIO"), ("DOMINO_AUDIO_BCLK_PIN", "AMP_BCLK_GPIO"), ("DOMINO_AUDIO_LRC_PIN", "AMP_LRC_GPIO"), ("DOMINO_AUDIO_DIN_PIN", "AMP_DIN_GPIO"), ("DOMINO_STATUS_LED_PIN", "LED_GPIO")): ck(w + g(k) in NL["names"], f"{k}={g(k)} has no net")
md = open(glob.glob(ROOT + "/src/03*.md")[0], encoding="utf8").read()
for k, v in re.findall(r"`(DOMINO_\w+)`[^|]*\| (-?\d+)", md):
    if k != "DOMINO_FACE_ENABLED": ck(g(k) == v, f"{k}: guide {v}, firmware {g(k)}")
ck(g("DOMINO_VOLTAGE_DIVIDER_RATIO_MILLI") == str(round(1000 * (30000 + 1 / (1 / 7500 + 1 / 10000)) / (1 / (1 / 7500 + 1 / 10000)))), "divider"); ck(abs(int(g("DOMINO_CURRENT_MICROVOLT_PER_AMP")) - 66000 * 5.1 / 11.9) < 1, "current scale")
# 6. the PDF
import pypdfium2
d = pypdfium2.PdfDocument(glob.glob(ROOT + "/pdf/*DQ-03*.pdf")[0]); T = [p.get_textpage().get_text_range() for p in d]
for i, t in enumerate(T): ck(not re.search(r"TBD|TODO|{{|\[\[", t), f"page {i+1} open mark")
i = next(i for i, t in enumerate(T) if "Print this page at 100" in t); im = d[i].render(scale=300 / 72, grayscale=True).to_numpy(); im = im.reshape(im.shape[0], im.shape[1]); k = 25.4 / 300
rows = (im < 140).sum(1); w = sorted({int(r) for r in rows if 140 / k < r < 150 / k}); run = max(rows[int(40 / k):int(130 / k)]); ck(abs(run * k - 145) < .8, f"template: board {run * k:.1f} mm wide, must be 145"); print(f"template width in the PDF {run * k:.2f} mm")
wcsv = list(csv.reader(open(ROOT + "/Domino-Wire-List-PCB-V1.2B.csv", encoding="utf8"))); ck(len(wcsv) - 1 == len(S.R), "wire CSV length")
print(f"{n} checks, {bad} failed, {len(T)} pages"); sys.exit(bool(bad))
