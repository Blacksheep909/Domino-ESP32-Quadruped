"""How to give the ExpressLRS receiver and transmitter one binding phrase over Wi-Fi (DQ-04).   python draw_bind.py

The page is a simplified drawing of the ExpressLRS 4.x Web UI (Binding page), not a screenshot.
"""
from svgkit import *
from parts import *
import math
s = Svg("bind_wifi", 1000, 660, "Binding phrase over Wi-Fi")
G, B, L = "#2e7d32", "#111", "#777"


def head(x, n, t):
    s.add(f'<circle cx="{x + 15}" cy="24" r="15" fill="#111"/>'); s.text(x + 15, 30.5, n, 18, "middle", "bold", fill="#fff"); s.text(x + 38, 30.5, t, 18, "start", "bold")


def rx(x, y):
    """The receiver, with its light on."""
    s.rect(x, y, 130, 80, "#eef3ea", B, 2, 5)
    s.rect(x + 30, y + 19, 44, 42, "#d9d9d9", B, 1.4, 3); s.rect(x + 86, y + 28, 28, 28, "#fff", B, 1.4, 2)
    for i in range(4): s.add(f'<circle cx="{x + 12}" cy="{y + 13 + i * 18}" r="4.5" fill="#fff" stroke="#111" stroke-width="1.4"/>')
    s.add(f'<circle cx="{x + 119}" cy="{y + 12}" r="6.5" fill="{G}" stroke="#111" stroke-width="1.4"/>')
    for a in range(0, 360, 45): c, d = math.cos(math.radians(a)), math.sin(math.radians(a)); s.line([(x + 119 + 10 * c, y + 12 + 10 * d), (x + 119 + 17 * c, y + 12 + 17 * d)], G, 2)


def wifi(x, y):
    for r in (6, 12, 18): s.path(f"M{x - r * .7:.1f},{y - r * .7:.1f} A{r},{r} 0 0 1 {x + r * .7:.1f},{y - r * .7:.1f}", B, 2)
    s.add(f'<circle cx="{x}" cy="{y}" r="2.6" fill="#111"/>')


def wave(x, y, seq, k, h=18, col=G):
    """On and off against time; seq = (on, length) pairs."""
    s.line([(x, y), (x + sum(q for _, q in seq) * k, y)], "#999", 1.2)
    for on, q in seq:
        if on: s.rect(x, y - h, max(q * k, 2), h, col, col, 0)
        x += q * k


head(16, "1", "Start Wi-Fi"); head(262, "2", "Join its network"); head(512, "3", "Type the phrase"); head(772, "4", "Save and reboot")
# 1 and 2: the receiver above, the transmitter below
s.text(16, 72, "Receiver", 17, "start", "bold"); rx(48, 96)
s.text(113, 204, "Transmitter off, robot on USB.\nWait about 60 seconds.", 14.5, "middle")
s.text(16, 276, "Transmitter", 17, "start", "bold")
s.rect(24, 290, 184, 112, "#f4f4f4", B, 2, 12); s.rect(36, 302, 160, 88, "#fff", B, 1.6, 3); s.rect(36, 302, 160, 21, "#111", B, 0)
s.text(44, 317.5, "ExpressLRS", 14, "start", "bold", fill="#fff"); s.text(44, 343, "WiFi Connectivity", 14); s.rect(42, 354, 148, 23, "#111", B, 0); s.text(50, 370.5, "Enable WiFi", 14, "start", "bold", fill="#fff")
s.text(116, 424, "SYS > Tools > ExpressLRS", 14.5, "middle")
for y, n in ((96, "ExpressLRS RX"), (302, "ExpressLRS TX")):
    s.rect(266, y, 204, 80, "#fff", B, 1.8, 6); wifi(292, y + 36); s.text(318, y + 33, n, 17, "start", "bold"); s.text(280, y + 63, "Password: expresslrs", 15)
    s.arrow(214, y + 40, 260, y + 40)
s.line([(470, 136), (488, 136), (488, 342), (470, 342)], B, 2); s.arrow(488, 239, 508, 239)
s.line([(16, 244), (470, 244)], "#bbb", 1.2)
# 3: the page
s.rect(516, 56, 220, 376, "#f4f4f4", B, 2, 16); s.rect(526, 72, 200, 344, "#fff", B, 1.4, 3)
s.rect(534, 80, 184, 26, "#fff", L, 1.4, 13); s.text(626, 98, "http://10.0.0.1", 14.5, "middle")
for i in range(3): s.line([(538, 122 + i * 6), (556, 122 + i * 6)], B, 2.2)
s.text(568, 134, "Binding", 18, "start", "bold"); s.line([(526, 148), (726, 148)], L, 1.2)
s.text(538, 174, "Binding storage", 13, fill="#555"); s.text(538, 194, "Persistent", 15.5); s.line([(538, 201), (714, 201)], L, 1.2); s.text(538, 218, "(receiver only)", 13, fill="#555")
s.text(538, 252, "Binding Phrase", 13, fill="#555"); s.rect(536, 259, 180, 30, "#fff7d6", B, 1.8, 2); s.text(545, 280, "your phrase", 15.5, fill="#444")
s.text(538, 318, "Binding UID", 13, fill="#555"); s.text(538, 338, "six numbers", 15.5, fill="#555"); s.line([(538, 345), (714, 345)], L, 1.2)
s.rect(538, 364, 78, 34, "#111", B, 0, 3); s.text(577, 386.5, "SAVE", 15.5, "middle", "bold", fill="#fff")
# 4: the question after saving
s.arrow(742, 239, 768, 239)
s.rect(776, 150, 208, 178, "#fff", B, 1.8, 6); s.text(880, 184, "Configuration Update\nSucceeded", 16, "middle", "bold"); s.text(880, 236, "Reboot to take effect", 15, "middle")
s.rect(792, 268, 84, 36, "#111", B, 0, 3); s.text(834, 291.5, "Reboot", 15.5, "middle", "bold", fill="#fff"); s.rect(888, 268, 80, 36, "#fff", B, 1.4, 3); s.text(928, 291.5, "Close", 15.5, "middle")
# the light
s.line([(16, 462), (984, 462)], "#111", 1.4); s.text(16, 490, "Receiver light", 17, "start", "bold")
for i, (t, m, q) in enumerate((("Very fast blink", "Wi-Fi mode", [(1, .025), (0, .025)] * 60), ("Slow blink", "Looking for the transmitter", [(1, .5), (0, .5)] * 3), ("Solid", "Connected", [(1, 3)]), ("Two blinks, then a pause", "No phrase saved yet", [(1, .1), (0, .1), (1, .1), (0, .7)] * 3))):
    y = 524 + i * 34; s.text(16, y, t, 16); wave(260, y + 3, q, 140); s.text(715, y, m, 16)
s.save()
