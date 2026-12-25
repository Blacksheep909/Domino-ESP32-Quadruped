"""Checks that every part of PCB V1.2B is in every list, with the same quantity.   python parts.py [--break]

Compares the KiCad board, its BOM.csv, the shopping list, and the parts tables of DQ-01 and DQ-03.
--break changes one quantity in memory. The check must then fail.
"""
import collections, csv, os, re, sys
from sx import parse, all_
HERE = os.path.dirname(os.path.abspath(__file__)); G = os.path.dirname(HERE); B = os.path.join(G, "..", "..", "hardware", "pcb", "domino-quadruped-pcb-v1.2b")
rd = lambda *p: open(os.path.join(*p), encoding="utf-8-sig").read()
bad = []; n = 0


def ck(ok, what):
    global n; n += 1
    if not ok: bad.append(what); print("FAIL", what)


fp = {}
for f in all_(parse(rd(B, "kicad", "Domino_V1.2B.kicad_pcb")), "footprint"):
    p = {x[1]: x[2] for x in all_(f, "property")}
    if not p["Reference"].startswith("H"): fp[p["Reference"]] = (p["Value"], len({q[1] for q in all_(f, "pad") if q[1]}))
bom = {r["Ref"]: r for r in csv.DictReader(rd(B, "docs", "BOM.csv").splitlines())}
ck(set(fp) == set(bom), f"references differ: {sorted(set(fp) ^ set(bom))}")
for r in set(fp) & set(bom): ck(fp[r][0] == bom[r]["Value"], f"{r}: board {fp[r][0]}, BOM.csv {bom[r]['Value']}")

shop = list(csv.DictReader(rd(G, "Domino-Shopping-List-PCB-V1.2B.csv").splitlines()))
one = rd(G, "src", "01-bill-of-materials.md"); three = rd(G, "src", "03-electronics-and-wiring.md")
stock = three[three.index("### Parts"):three.index("### Tools")]      # only the parts table of DQ-03
if "--break" in sys.argv: next(r for r in shop if r["Part"] == "Resistor 1 kilohm, 1 %")["Quantity for one robot"] = "3"
val = collections.Counter(v for v, _ in fp.values())


def num(t): return float(re.match(r"[\d.]+", t).group())


def table(text, pat, qcol, ncol):
    out = [c for c in ([x.strip() for x in l.strip("|").split("|")] for l in text.splitlines() if l.startswith("|")) if len(c) > max(qcol, ncol) and re.search(pat, c[ncol], re.I) and re.match(r"\d", c[qcol])]
    return sum(num(c[qcol]) for c in out) if out else None


#        name, quantity, shopping list, DQ-01, DQ-03
Q = [("resistor 1k", val["1k"], r"^Resistor 1 kilohm", r"^1 kilohm resistor", r"^Resistor, 1 %, 1 kilohm"),
     ("resistor 2k", val["2k"], r"^Resistor 2 kilohm", r"^2 kilohm resistor", r"^Resistor, 1 %, 2 kilohm"),
     ("resistor 5.1k", val["5.1k 1%"], r"^Resistor 5\.1 kilohm", r"6\.8 kilohm and 5\.1 kilohm", r"^Resistor, 1 %, 5\.1"),
     ("resistor 6.8k", val["6.8k 1%"], r"^Resistor 6\.8 kilohm", r"6\.8 kilohm and 5\.1 kilohm", r"^Resistor, 1 %, 6\.8"),
     ("resistor 10k", val["10k 1%"], r"^Resistor 10 kilohm", r"^10 kilohm resistor", r"^Resistor, 1 %, 10 kilohm"),
     ("100 nF", val["100nF"], r"^Ceramic capacitor", r"^100 nF ceramic", r"^Ceramic capacitor"),
     ("1500 uF", val["1500uF 16V"], r"^Electrolytic capacitor 1500", r"^1500 uF", r"^Low-ESR capacitor, 1500"),
     ("ESP32", 1, r"^ESP32 board", r"^ESP32-DevKitC", r"^ESP32-DevKitC"), ("servo driver", 1, r"^Servo driver", r"^PCA9685", r"^PCA9685"),
     ("6.5 V converter", 1, r"^20 A buck", r"^SZBK07", r"^SZBK07"), ("5 V regulator", 1, r"^5 V step-down", r"^LM2596", r"^LM2596"),
     ("voltage sensor", 1, r"^Voltage sensor", r"^0-25 V voltage", r"^Voltage sensor"), ("current sensor", 1, r"^Current sensor", r"^ACS712", r"^ACS712"),
     ("relay", 1, r"^Relay", r"^KY-019", r"^KY-019"), ("XT60PW", 1, r"^Battery connector for the PCB", r"^XT60PW", r"^XT60PW"), ("power switch", 1, r"^Power switch", r"^Panel push-button", r"^Power switch"),
     ("receiver", 1, r"^Radio receiver", r"ExpressLRS 2\.4 GHz receiver", r"^ExpressLRS receiver"), ("motion sensor", 1, r"^Motion sensor", r"^GY-521", r"^GY-521"),
     ("screens, EYE 1 and EYE 2", 2, r"^Eye screen", r"SSD1309", r"OLED screen"), ("amplifier", 1, r"^Amplifier", r"^MAX98357A", r"^MAX98357A"), ("speaker", 1, r"^Speaker$", r"^2831 speaker", r"^Speaker"),
     ("antenna servo", 2, r"^Antenna servo", r"^MG90S", r"^MG90S"), ("depth sensor", 1, r"^Depth sensor", r"^VL53L5CX", r"^VL53L5CX"),
     ("fuse holder, F1 and F2", 2, r"^In-line blade fuse holder", r"^In-line holder", r"^In-line fuse holder"), ("XT60 pair", 1, r"^XT60 plug and socket", r"^XT60 plug and socket", r"^XT60 plug and socket"),
     ("servo extension lead", 8, r"^Servo extension", r"^Servo extension", r"^Servo extension"), ("braided sleeve", 1.3, r"^Braided", r"^Braided", r"^Braided"),
     ("PCB", 1, r"^Domino PCB V1\.2B", r"^Domino PCB V1\.2B", r"^Domino PCB V1\.2B")]
for name, q, a, b, c in Q:
    s = [num(r["Quantity for one robot"]) for r in shop if re.search(a, r["Part"], re.I)]
    ck(sum(s) == q, f"shopping list, {name}: {s}, wanted {q}"); ck(table(one, b, 0, 1) == q, f"DQ-01, {name}: {table(one, b, 0, 1)}, wanted {q}"); ck(table(stock, c, 1, 0) == q, f"DQ-03, {name}: {table(stock, c, 1, 0)}, wanted {q}")

# plugs in use, and what they need
use = {"J1": 4, "J4": 4, "J7": 4, "J11": 4, "J9": 4, "J8": 5, "J6": 6}
for r, k in use.items(): ck(fp[r][1] == k, f"{r} has {fp[r][1]} pins, wanted {k}")
ways = collections.Counter(use.values()); ck(ways == {4: 5, 5: 1, 6: 1} and sum(use.values()) <= 40, "headers in use")
for t, w in ((one, "DQ-01"), (three, "DQ-03")): ck("five 4-way, one 5-way, one 6-way" in t, w + " plug housings")
for t, w in ((one, "DQ-01"), (three, "DQ-03"), (" ".join(" ".join(map(str, r.values())) for r in shop), "shopping list")): ck("19-way" in t and "6-way" in t and "40-way" in t, w + " sockets and headers")
ck(fp["U2"][1] == 38 and fp["U10"][1] == 28, "module pins")
# every part in DQ-01 has a picture that exists
for l in one.splitlines():
    c = [x.strip() for x in l.strip("|").split("|")]
    if l.startswith("|") and len(c) == 4 and re.match(r"\d", c[0]):
        m = re.search(r"\((\.\./figures/bom/[^)]+)\)", c[3]); ck(bool(m) and os.path.exists(os.path.join(G, "src", m.group(1))), "DQ-01 picture: " + c[1][:50])
# only the two converters
for t, w in ((one, "DQ-01"), (three, "DQ-03")): ck(not re.search(r"S13V30|accessory (regulator|supply)|third regulator", t, re.I), w + " names another regulator")
print(f"{len(fp)} parts on the board, {n} checks, {len(bad)} failed"); sys.exit(bool(bad))
