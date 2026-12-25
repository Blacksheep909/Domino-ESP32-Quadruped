"""The one list of every lead of a Domino with the V1.2B board. Figures, tables and Domino-Wire-List-PCB-V1.2B.csv are made from it.   python schedule.py"""
import csv, json, os, re
H = os.path.dirname(os.path.abspath(__file__)); D = os.path.dirname(H)
NL = json.load(open(H + "/netlist.json")); PADS = NL["pads"]; NETOF = {p: i for i, n in enumerate(NL["nets"]) for p in n}
RAIL = {"bat": "Battery +", "bat-": "Battery -", "v65": "6.5 V", "v65-": "6.5 V ground", "v5": "5 V", "v33": "3.3 V", "gnd": "Ground", "acc": "5 V, after fuse F2", "acc-": "Ground", "spk": "Speaker, no ground", "sig": "Signal, 3.3 V"}
R = []
def add(group, pre, rows):
    for i, r in enumerate(rows, 1): R.append(dict(zip(("id", "group", "from", "to", "rail", "wire"), (f"{pre}{i}", group, *r))))
A14, A18, A22, A26 = "14 AWG", "18 AWG", "22 AWG", "26 AWG"
add("Battery and power switch", "P", [("Battery.+", "F1.in", "bat", A14), ("F1.out", "XT60.+", "bat", A14), ("Battery.-", "XT60.-", "bat-", A14),
 ("Power switch.C", "SWITCH.C", "bat", A14), ("Power switch.NO", "SWITCH.NO", "bat", A14), ("Power switch.LED+", "SWITCH.LED+", "sig", A26), ("Power switch.LED-", "SWITCH.LED-", "gnd", A26)])
add("Converter and servo driver", "V", [("6.5 V converter.IN+", "SZBK07 BATTERY POWER.+", "bat", A14), ("6.5 V converter.IN-", "SZBK07 BATTERY POWER.-", "bat-", A14), ("6.5 V converter.OUT+", "SZBK07 OUT.+", "v65", A14), ("6.5 V converter.OUT-", "SZBK07 OUT.-", "v65-", A14),
 ("Servo driver.V+ terminal", "SERVO.+", "v65", A14), ("Servo driver.GND terminal", "SERVO.-", "v65-", A14)])
CH = {"FL": (0, 1, 2), "FR": (3, 4, 15), "BL": (14, 7, 8), "BR": (9, 10, 11)}
add("Leg servos", "S", [(f"{leg} {j}.{a}", f"Channel {c}.{b}", k, "Servo lead") for leg, cs in CH.items() for j, c in zip(("hip", "lower", "upper"), cs) for a, b, k in (("signal", "PWM", "sig"), ("plus", "V+", "v65"), ("ground", "GND", "v65-"))])
add("Receiver", "R", [("Receiver.GND", "CRSF.GND", "gnd", A26), ("Receiver.5V", "CRSF.5V", "v5", A26), ("Receiver.RX", "CRSF.RX", "sig", A26), ("Receiver.TX", "CRSF.TX", "sig", A26)])
four = lambda part, plug, v="VCC": [(f"{part}.{v}", f"{plug}.3V3", "v33", A26), (f"{part}.GND", f"{plug}.GND", "gnd", A26), (f"{part}.SDA", f"{plug}.SDA", "sig", A26), (f"{part}.SCL", f"{plug}.SCL", "sig", A26)]
add("Motion sensor", "G", four("Motion sensor", "GYRO")); add("Left screen", "E", four("Left screen", "EYE 1")); add("Right screen", "H", four("Right screen", "EYE 2"))
add("Depth sensor", "D", four("Depth sensor", "DEPTH", "VIN") + [("Depth sensor.INT", "DEPTH.INT", "sig", A26), ("Depth sensor.LPn", "DEPTH.LPn", "sig", A26)])
add("5 V for the amplifier and antennas", "A", [("V-REGULATOR.OUT+", "F2.in", "v5", A18), ("F2.out", "5VA IN.+", "acc", A18), ("V-REGULATOR.OUT-", "5VA IN.-", "acc-", A18)])
add("Sound", "M", [("Amplifier.LRC", "AMP.LRC", "sig", A26), ("Amplifier.BCLK", "AMP.BCK", "sig", A26), ("Amplifier.DIN", "AMP.DIN", "sig", A26), ("Amplifier.GND", "AMP.GND", "acc-", A22), ("Amplifier.VIN", "AMP.5VA", "acc", A22), ("Amplifier.OUT+", "Speaker.+", "spk", A22), ("Amplifier.OUT-", "Speaker.-", "spk", A22)])
add("Antennas", "N", [("Left antenna.signal", "Channel 12.PWM", "sig", "Servo lead"), ("Left antenna.plus", "ANTENNAS.5VA", "acc", "Servo lead"), ("Left antenna.ground", "ANTENNAS.GND", "acc-", "Servo lead"),
 ("Right antenna.signal", "Channel 13.PWM", "sig", "Servo lead"), ("Right antenna.plus", "ANTENNAS.5VA.2", "acc", "Servo lead"), ("Right antenna.ground", "ANTENNAS.GND.2", "acc-", "Servo lead")])
BY = {r["id"]: r for r in R}
KIND = {"bat": "bat", "bat-": "gnd", "v65": "v65", "v65-": "gnd", "v5": "v5", "v33": "v33", "gnd": "gnd", "sig": "sig", "acc": "acc", "acc-": "gnd", "spk": "audio"}
def nice(p):
    for a, b in (("SZBK07 BATTERY POWER.", "Converter pads, battery "), ("SZBK07 OUT.", "Converter pads, 6.5 V "), ("V-REGULATOR.", "5 V regulator "), ("SERVO.", "SERVO "), ("SWITCH.", "SWITCH ")):
        if p.startswith(a): return b + p[len(a):]
    p = re.sub(r"\.2$", ", second pin", p).replace("6.5 V", "6~5 V")
    for f in ("F1", "F2"):
        if p in (f + ".in", f + ".out"): return f"Fuse {f} {p[3:]}"
    return p.replace(".", " ").replace("~", ".")
def table(*groups):
    return "\n".join(["| No. | From | To | Carries | Wire |", "| --- | --- | --- | --- | --- |"] + [f"| {r['id']} | {nice(r['from'])} | {nice(r['to'])} | {RAIL[r['rail']]} | {r['wire']} |" for r in R if r["group"] in groups])
def listing():
    out = []
    for g in dict.fromkeys(r["group"] for r in R):
        if g != "Leg servos": out += [f"### {g}", "", table(g), ""]
    return "\n".join(out)
if __name__ == "__main__":
    with open(D + "/Domino-Wire-List-PCB-V1.2B.csv", "w", newline="", encoding="utf8") as f:
        w = csv.writer(f); w.writerow(["No.", "Group", "From", "To", "Carries", "Wire"])
        for r in R: w.writerow([r["id"], r["group"], nice(r["from"]), nice(r["to"]), RAIL[r["rail"]], r["wire"]])
    print(len(R), "leads")
