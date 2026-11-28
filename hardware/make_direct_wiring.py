"""Draws hardware/gridmap_direct_wiring.svg (+ .png via Chrome): the build sheet for the
DIRECT-ON-SHIELD layout (no breadboard, no soldered header).

  Panel 1 - where everything goes on the chassis.
  Panel 2 - every wire as a numbered tag: the same number sits at both ends of a wire,
            and the wire list says what goes where. Two twisted Y-joins and the ECHO
            resistor pigtail are drawn separately.

Power and ground come from the shield's SERVO_2 and SER1 headers and the GND screw in
the middle of each motor terminal block. The drive-command wire goes into the A0 hole.

Run:  python3 hardware/make_direct_wiring.py
"""
from pathlib import Path
import subprocess

W, H = 2400, 1540
out = []
add = out.append

RED, BLK, YEL, ORG, BRN, GRN, PUR, CYN, PNK, GRY = (
    "#d62828", "#1e1e1e", "#d9a400", "#f77f00", "#8b5a2b", "#239b3a", "#8e44ad", "#0a9bb0", "#e8559a", "#5c5c5c")


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def rect(x, y, w, h, fill, stroke="#333", sw=2, rx=6):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')


def text(x, y, s, size=18, weight=500, fill="#1b1b1b", anchor="start"):
    add(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" fill="{fill}" text-anchor="{anchor}">{esc(s)}</text>')


def line(x1, y1, x2, y2, color, sw=4):
    add(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="{sw}" stroke-linecap="round"/>')


def wire(points, color, sw=5):
    d = "M " + " L ".join(f"{x} {y}" for x, y in points)
    add(f'<path d="{d}" fill="none" stroke="#fff" stroke-width="{sw + 5}" stroke-linejoin="round" stroke-linecap="round"/>')
    add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{sw}" stroke-linejoin="round" stroke-linecap="round"/>')


def dot(x, y, color="#c9a227", r=6):
    add(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{color}" stroke="#fff" stroke-width="2"/>')


def badge(x, y, n, color, r=15):
    add(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{color}" stroke="#fff" stroke-width="2.5"/>')
    text(x, y + 6, str(n), 16, 800, "#1b1b1b" if color == YEL else "#fff", "middle")


def tag(px, py, n, color, dx=0, dy=0):
    """leader line from a pin to a numbered badge"""
    line(px, py, px + dx, py + dy, color, 4)
    dot(px, py, "#c9a227", 6)
    badge(px + dx, py + dy, n, color)


def resistor(x, y, label, vertical=False):
    if vertical:
        rect(x - 9, y, 18, 46, "#e6c79c", "#8a6b3f", 1.5, 8)
        text(x + 16, y + 29, label, 16, 800, "#6b4f2a")
    else:
        rect(x, y - 9, 46, 18, "#e6c79c", "#8a6b3f", 1.5, 8)
        text(x + 23, y - 16, label, 16, 800, "#6b4f2a", "middle")


def joint(x, y):
    rect(x - 16, y - 9, 32, 18, "#7d7d7d", "#555", 1, 7)
    dot(x, y, "#e0e0e0", 4)


def fend(x, y, label, anchor="start"):
    rect(x - 10, y - 7, 20, 14, "#222", "#000", 1, 2)
    text(x + (16 if anchor == "start" else -16), y + 6, label, 15, 700, "#333", anchor)


add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    'font-family="Helvetica, Arial, sans-serif">')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(40, 56, "GRIDMAP robot - build sheet, direct on the shield (no breadboard)", 36, 800)
text(40, 90, "Power and ground come straight from the shield's SERVO_2 / SER1 pins and the GND screws. "
             "Two twisted joins and one resistor pigtail replace the breadboard.", 20, 400, "#555")
add('<line x1="900" y1="120" x2="900" y2="1510" stroke="#e2e2e2" stroke-width="3"/>')

# =====================================================================
# PANEL 1 - chassis layout (same as the breadboard sheet, minus the breadboard)
# =====================================================================
text(40, 160, "1   Where everything goes  (top view)", 28, 800)
PX0, PY0, PX1, PY1 = 150, 250, 750, 1210
rect(PX0, PY0, PX1 - PX0, PY1 - PY0, "#f3f1ea", "#a09a8d", 3, 24)
text((PX0 + PX1) / 2, PY0 - 16, "FRONT", 22, 800, "#a09a8d", "middle")
text((PX0 + PX1) / 2, PY1 + 34, "BACK", 22, 800, "#a09a8d", "middle")


def motor(left, front, term, name):
    gx = PX0 + 18 if left else PX1 - 18 - 74
    wx = PX0 - 78 if left else PX1 + 8
    if front:
        gy, cy, wy = PY0 + 50, PY0 + 175, PY0 + 40
        tab_y = cy + 128
    else:
        gy, cy, wy = PY1 - 175, PY1 - 300, PY1 - 230
        tab_y = cy - 16
    rect(wx, wy, 70, 190, "#2b2b2b", "#111", 2, 14)
    for i in range(5):
        add(f'<line x1="{wx + 8}" y1="{wy + 25 + i * 35}" x2="{wx + 62}" y2="{wy + 25 + i * 35}" stroke="#575757" stroke-width="3"/>')
    rect(gx, gy, 74, 125, "#f4c430", "#a07d00", 2, 8)
    sx0, sx1 = (gx, wx + 70) if left else (gx + 74, wx)
    add(f'<line x1="{sx0}" y1="{gy + 62}" x2="{sx1}" y2="{gy + 62}" stroke="#7a7a7a" stroke-width="11"/>')
    rect(gx + 9, cy, 56, 125, "#d3d8dc", "#7d858c", 2, 22)
    rect(gx + 18, tab_y, 10, 16, "#b08d57", "#6b532f", 1, 2)
    rect(gx + 46, tab_y, 10, 16, "#b08d57", "#6b532f", 1, 2)
    text(gx + 37, gy + 72, term, 30, 800, "#1f5fbf", "middle")
    text(gx + 37, cy + 58, name.split("-")[0][:1] + name.split("-")[1][:1], 20, 800, "#555", "middle")
    return (gx + 23 if left else gx + 51), (tab_y + 16 if front else tab_y)


m_fl = motor(True, True, "M1", "FRONT-LEFT")
m_fr = motor(False, True, "M4", "FRONT-RIGHT")
m_rl = motor(True, False, "M2", "REAR-LEFT")
m_rr = motor(False, False, "M3", "REAR-RIGHT")
cx = (PX0 + PX1) / 2
rect(cx - 90, PY0 + 22, 180, 56, "#1e88c7", "#0f5a87", 2, 6)
for dx in (-45, 45):
    add(f'<circle cx="{cx + dx}" cy="{PY0 + 50}" r="21" fill="#dde2e6" stroke="#555" stroke-width="3"/>')
rect(cx - 40, PY0 + 84, 80, 40, "#2f6fd6", "#1c4791", 2, 6)
text(cx, PY0 + 110, "SERVO", 14, 800, "#fff", "middle")
text(cx, PY0 + 148, "HC-SR04 on the servo arm", 15, 700, "#0f5a87", "middle")
for x, lbl in ((PX0 + 110, "IR LEFT"), (PX1 - 170, "IR RIGHT")):
    rect(x, PY0 + 22, 60, 44, "#3a3a3a", "#111", 2, 5)
    add(f'<circle cx="{x + 18}" cy="{PY0 + 40}" r="8" fill="#ddd"/><circle cx="{x + 42}" cy="{PY0 + 40}" r="8" fill="#222" stroke="#888"/>')
    text(x + 30, PY0 + 88, lbl, 13, 800, "#333", "middle")
rect(cx - 55, PY0 + 345, 110, 160, "#1c1c1c", "#000", 2, 6)
text(cx, PY0 + 432, "ESP32", 17, 800, "#fff", "middle")
text(cx, PY0 + 540, "ESP32 on its own, close to the shield  (USB to the back)", 14, 600, "#666", "middle")
rect(cx - 140, PY0 + 600, 280, 190, "#1d7a5f", "#0f4a39", 3, 10)
text(cx, PY0 + 690, "UNO + HW-130", 19, 800, "#fff", "middle")
text(cx, PY0 + 714, "M1 M2 on the left, M3 M4 on the right", 13, 500, "#d6efe6", "middle")
term = {"M1": (cx - 140, PY0 + 640), "M2": (cx - 140, PY0 + 750),
        "M3": (cx + 140, PY0 + 750), "M4": (cx + 140, PY0 + 640)}
for k, (x, y) in term.items():
    rect(x - 16 if x < cx else x - 22, y - 18, 38, 36, "#2d8cff", "#0d4fa3", 2, 3)
    text(x + (36 if x < cx else -36), y + 6, k, 16, 800, "#fff", "middle")
rect(cx - 120, PY1 - 120, 240, 90, "#ececec", "#777", 2, 10)
for i in range(2):
    rect(cx - 105, PY1 - 108 + i * 40, 210, 32, "#3f6fb5", "#1d3b66", 2, 15)
    text(cx, PY1 - 86 + i * 40, "18650", 14, 800, "#fff", "middle")
text(cx, PY1 - 132, "battery (lower deck)", 14, 600, "#555", "middle")
for (sx, sy), t in ((m_fl, "M1"), (m_rl, "M2"), (m_rr, "M3"), (m_fr, "M4")):
    tx, ty = term[t]
    tx = tx - 16 if tx < cx else tx + 16
    wire([(sx, sy), (sx, ty), (tx, ty)], GRY, 4)
ny = 1300
for s in ("M1 = front-left (FL), M2 = rear-left (RL), M3 = rear-right (RR), M4 = front-right (FR).",
          "Yellow gearbox + shaft at the corner, by the wheel. Silver can with the 2 solder tabs",
          "points to the CENTRE (front tabs face back, rear tabs face forward). Same screw side on all 4.",
          "Motor wire order doesn't matter - a backwards wheel is fixed in code.",
          "Keep the ESP32 within a jumper's reach of the shield: about 15-20 cm."):
    text(40, ny, s, 17, 500, "#333")
    ny += 28

# =====================================================================
# PANEL 2 - numbered wires
# =====================================================================
text(940, 160, "2   How to wire it:  the same number is at both ends of a wire", 28, 800)

# ---- the shield, top view
SX, SY, SW, SH = 990, 250, 470, 400
rect(SX - 8, SY + 8, SW, SH, "#1d7a5f", "#0f4a39", 2, 10)
rect(SX, SY, SW, SH, "#1d5fa8", "#123d6e", 2, 10)
text(SX + SW / 2, SY + 200, "HW-130 shield on the Uno", 20, 800, "#fff", "middle")
text(SX + SW / 2, SY + 226, "(top view)", 15, 600, "#cfe0f3", "middle")


def block(x, labels, gnd_y_key):
    rect(x, SY + 70, 40, 190, "#2d8cff", "#0d4fa3", 2, 4)
    pts = {}
    for i, lb in enumerate(labels):
        y = SY + 92 + i * 37
        add(f'<circle cx="{x + 20}" cy="{y}" r="11" fill="#d9dde2" stroke="#556" stroke-width="2"/>')
        add(f'<line x1="{x + 13}" y1="{y}" x2="{x + 27}" y2="{y}" stroke="#556" stroke-width="2.5"/>')
        pts[i] = (x + 20, y)
    return pts


lb = block(SX, ["M1", "M1", "GND", "M2", "M2"], 2)
rb = block(SX + SW - 40, ["M4", "M4", "GND", "M3", "M3"], 2)
text(SX + 50, SY + 110, "M1", 17, 800, "#fff"); text(SX + 50, SY + 172, "GND", 15, 800, "#ffe08a"); text(SX + 50, SY + 234, "M2", 17, 800, "#fff")
text(SX + SW - 50, SY + 110, "M4", 17, 800, "#fff", "end"); text(SX + SW - 50, SY + 172, "GND", 15, 800, "#ffe08a", "end"); text(SX + SW - 50, SY + 234, "M3", 17, 800, "#fff", "end")


def header(x, name):
    rect(x - 12, SY + 28, 84, 26, "#111", "#000", 1, 3)
    pts = {}
    for i, s in enumerate(("-", "+", "S")):
        px = x + 2 + i * 28
        add(f'<circle cx="{px}" cy="{SY + 41}" r="6" fill="#bbb"/>')
        text(px, SY + 76, "−" if s == "-" else s, 17, 800, "#fff", "middle")
        pts[s] = (px, SY + 41)
    text(x + 30, SY + 98, name, 13, 800, "#dbe7f5", "middle")
    return pts


s2 = header(SX + 110, "SERVO_2")
s1 = header(SX + 240, "SER1")
# EXT_PWR, PWR jumper, A0-5 row
rect(SX + 70, SY + SH - 62, 76, 44, "#2d8cff", "#0d4fa3", 2, 4)
ep = {"+": (SX + 90, SY + SH - 40), "-": (SX + 126, SY + SH - 40)}
for k, (x, y) in ep.items():
    add(f'<circle cx="{x}" cy="{y}" r="11" fill="#d9dde2" stroke="#556" stroke-width="2"/>')
text(SX + 108, SY + SH - 72, "EXT_PWR  +  −", 14, 800, "#fff", "middle")
rect(SX + 196, SY + SH - 50, 34, 18, "#ffd166", "#fff", 2, 3)
text(SX + 213, SY + SH - 14, "PWR jumper ON", 13, 800, "#ffe08a", "middle")
a0 = None
for i in range(6):
    x, y = SX + 270 + i * 26, SY + SH - 30
    add(f'<circle cx="{x}" cy="{y}" r="{7 if i == 0 else 5}" fill="{"#ffd166" if i == 0 else "#9fb8d6"}" stroke="#123d6e" stroke-width="1.5"/>')
    text(x, y - 14, f"A{i}", 12, 800 if i == 0 else 600, "#fff" if i == 0 else "#cfe0f3", "middle")
    if i == 0:
        a0 = (x, y)
text(SX + 335, SY + SH - 62, "row printed  A0-5", 13, 700, "#dbe7f5", "middle")

# shield tags
tag(*s2["+"], 3, RED, 0, -62)
tag(*s2["-"], 4, BLK, -20, -62)
tag(*s1["+"], 5, RED, 0, -62)
tag(*s1["-"], 6, BRN, -20, -62)
tag(*lb[2], 9, BLK, -52, 0)
tag(*rb[2], 13, BLK, 52, 0)
tag(*a0, 11, YEL, 0, 58)
tag(*ep["+"], 1, RED, -10, 58)
tag(*ep["-"], 2, BLK, 10, 58)

# battery
BX, BY = SX + 20, SY + SH + 100
rect(BX, BY, 260, 64, "#ececec", "#777", 2, 10)
for i in range(2):
    rect(BX + 12, BY + 8 + i * 26, 236, 22, "#3f6fb5", "#1d3b66", 2, 10)
text(BX + 130, BY + 88, "2 x 18650 in series (7.4 V)", 15, 700, "#555", "middle")
tag(BX + 30, BY, 1, RED, 0, -24)
tag(BX + 230, BY, 2, BLK, 0, -24)
text(BX + 52, BY - 18, "+", 20, 800, RED)
text(BX + 208, BY - 18, "−", 22, 800, BLK)

# ---- ESP32 (real pin order, USB at the bottom)
EX, EY, EW, P = 1600, 250, 220, 30
left = ["EN", "VP", "VN", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14", "D12", "D13", "GND", "VIN"]
right = ["D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "TX2", "RX2", "D4", "D2", "D15", "GND", "3V3"]
EH = P * 15 + 70
rect(EX, EY, EW, EH, "#1c1c1c", "#000", 2, 8)
rect(EX + 60, EY + 8, 100, 46, "#b9bec4", "#777", 2, 4)
text(EX + EW / 2, EY + 38, "ESP32", 18, 800, "#333", "middle")
rect(EX + 85, EY + EH - 12, 50, 22, "#9aa0a6", "#555", 2, 3)
text(EX + EW / 2, EY + EH + 30, "USB", 14, 700, "#666", "middle")
text(EX + EW / 2, EY - 14, "ESP32 DevKit V1", 17, 800, "#333", "middle")
L, R = {}, {}
usedL = {"D25": (8, GRN), "D26": (9, PUR), "GND": (4, BLK), "VIN": (3, RED)}
usedR = {"D23": (10, ORG), "D19": (15, CYN), "D18": (14, CYN), "TX2": (11, YEL), "GND": (7, BLK), "3V3": (12, PNK)}
for i, n in enumerate(left):
    y = EY + 70 + i * P
    on = n in usedL
    text(EX + 14, y + 5, n, 15 if on else 12, 800 if on else 500, "#fff" if on else "#8a8a8a")
    if on:
        tag(EX, y, usedL[n][0], usedL[n][1], -40, 0)
    else:
        dot(EX, y, "#5a5a5a", 4)
for i, n in enumerate(right):
    y = EY + 70 + i * P
    on = n in usedR
    text(EX + EW - 14, y + 5, "TX2 (D17)" if n == "TX2" else n, 15 if on else 12, 800 if on else 500, "#fff" if on else "#8a8a8a", "end")
    if on:
        tag(EX + EW, y, usedR[n][0], usedR[n][1], 40, 0)
    else:
        dot(EX + EW, y, "#5a5a5a", 4)


# ---- devices on the right
def device(x, y, w, title, pins, fill="#3a3a3a"):
    h = 26 + len(pins) * 30
    rect(x, y, w, h, fill, "#111", 2, 6)
    text(x + w / 2, y - 12, title, 17, 800, "#333", "middle")
    for i, (n, num, col) in enumerate(pins):
        py = y + 28 + i * 30
        text(x + 14, py + 5, n, 14, 800, "#fff")
        tag(x, py, num, col, -40, 0)


DX = 2120
device(DX, 250, 200, "HC-SR04 (on the servo)", [("VCC", 5, RED), ("TRIG", 8, GRN), ("ECHO", 9, PUR), ("GND", 7, BLK)], "#1e88c7")
device(DX, 430, 200, "SERVO (SG90)", [("orange", 10, ORG), ("red", 5, RED), ("brown", 6, BRN)], "#2f6fd6")
device(DX, 580, 200, "IR LEFT (optional)", [("VCC", 12, PNK), ("GND", 13, BLK), ("OUT", 14, CYN)])
device(DX, 730, 200, "IR RIGHT (optional)", [("VCC", 12, PNK), ("GND", 13, BLK), ("OUT", 15, CYN)])

# ---- wire list
TX0, TY0 = 940, 905
text(TX0, TY0 - 18, "Wire list", 24, 800)
cols = [(TX0, "#"), (TX0 + 50, "From"), (TX0 + 400, "To"), (TX0 + 790, "Note")]
rect(TX0, TY0, 1050, 32, "#e8eef7", "#c9d4e5", 1, 4)
for x, h in cols:
    text(x + (16 if h == "#" else 8), TY0 + 22, h, 16, 800, "#1f3b63")
ROWS = [
    (1, RED, "Battery holder red (+)", "EXT_PWR +", "series holder: pack reads 7.4-8.4 V"),
    (2, BLK, "Battery holder black (−)", "EXT_PWR −", "PWR jumper stays ON"),
    (3, RED, "SERVO_2  +", "ESP32 VIN", "unplug this one before ESP32 USB"),
    (4, BLK, "SERVO_2  −", "ESP32 GND (left, above VIN)", ""),
    (5, RED, "SER1  +", "HC-SR04 VCC  and  servo red", "twisted 5 V Y-join (inset A)"),
    (6, BRN, "SER1  −", "servo brown", ""),
    (7, BLK, "ESP32 GND (right, above 3V3)", "HC-SR04 GND", ""),
    (8, GRN, "ESP32 D25", "HC-SR04 TRIG", ""),
    (9, PUR, "HC-SR04 ECHO", "1 kΩ → ESP32 D26;  2 kΩ → left GND screw", "resistor pigtail (inset C)"),
    (10, ORG, "ESP32 D23", "servo orange", ""),
    (11, YEL, "ESP32 TX2 (D17)", "shield A0 hole", "male end in the hole, bent, taped"),
    (12, PNK, "ESP32 3V3", "IR left VCC  and  IR right VCC", "twisted 3.3 V Y-join (inset B)"),
    (13, BLK, "IR left GND + IR right GND", "right GND screw (M3/M4 block)", "both bare ends under one screw"),
    (14, CYN, "ESP32 D18", "IR left OUT", ""),
    (15, CYN, "ESP32 D19", "IR right OUT", ""),
]
for k, (n, col, a, b, note) in enumerate(ROWS):
    y = TY0 + 32 + k * 34
    if k % 2:
        rect(TX0, y, 1050, 34, "#f6f8fb", "none", 0, 0)
    badge(TX0 + 24, y + 17, n, col, 13)
    text(TX0 + 58, y + 23, a, 16, 600)
    text(TX0 + 408, y + 23, b, 16, 600)
    text(TX0 + 798, y + 23, note, 14, 500, "#b00020" if n == 3 else "#555")

# ---- insets: the joins
IX, IY = 2030, 905
text(IX, IY - 18, "Joins (no solder)", 24, 800)
rect(IX, IY, 340, 535, "#fafafa", "#d8d8d8", 2, 10)
# A: 5 V Y
text(IX + 16, IY + 32, "A  5 V Y-join (wire 5)", 17, 800, RED)
fend(IX + 40, IY + 80, "", "start"); text(IX + 40, IY + 62, "SER1 +", 13, 700, "#333", "middle")
wire([(IX + 50, IY + 80), (IX + 170, IY + 80)], RED, 4)
wire([(IX + 170, IY + 80), (IX + 210, IY + 60), (IX + 250, IY + 60)], RED, 4)
wire([(IX + 170, IY + 80), (IX + 210, IY + 104), (IX + 250, IY + 104)], RED, 4)
joint(IX + 170, IY + 80)
fend(IX + 258, IY + 60, "", "start"); text(IX + 274, IY + 54, "HC VCC", 13, 700, "#333")
fend(IX + 258, IY + 104, "", "start"); text(IX + 274, IY + 120, "servo red", 13, 700, "#333")
# B: 3.3 V Y
text(IX + 16, IY + 172, "B  3.3 V Y-join (wire 12)", 17, 800, PNK)
fend(IX + 40, IY + 220, "", "start"); text(IX + 40, IY + 202, "ESP32 3V3", 13, 700, "#333", "middle")
wire([(IX + 50, IY + 220), (IX + 170, IY + 220)], PNK, 4)
wire([(IX + 170, IY + 220), (IX + 210, IY + 200), (IX + 250, IY + 200)], PNK, 4)
wire([(IX + 170, IY + 220), (IX + 210, IY + 244), (IX + 250, IY + 244)], PNK, 4)
joint(IX + 170, IY + 220)
fend(IX + 258, IY + 200, "", "start"); text(IX + 274, IY + 194, "IR L VCC", 13, 700, "#333")
fend(IX + 258, IY + 244, "", "start"); text(IX + 274, IY + 262, "IR R VCC", 13, 700, "#333")
# C: ECHO pigtail
text(IX + 16, IY + 312, "C  ECHO pigtail (wire 9)", 17, 800, PUR)
fend(IX + 30, IY + 370, "", "start"); text(IX + 30, IY + 352, "ECHO", 13, 700, "#333", "middle")
wire([(IX + 40, IY + 370), (IX + 80, IY + 370)], PUR, 4)
resistor(IX + 80, IY + 370, "1 kΩ")
wire([(IX + 126, IY + 370), (IX + 290, IY + 370)], PUR, 4)
joint(IX + 190, IY + 370)
fend(IX + 300, IY + 370, "", "start"); text(IX + 300, IY + 352, "D26", 13, 700, "#333", "middle")
wire([(IX + 190, IY + 378), (IX + 190, IY + 396)], PUR, 3)
resistor(IX + 190, IY + 396, "2 kΩ", vertical=True)
wire([(IX + 190, IY + 442), (IX + 190, IY + 462), (IX + 290, IY + 462)], BLK, 4)
text(IX + 250, IY + 484, "left GND screw", 13, 700, "#333", "middle")
text(IX + 16, IY + 500, "Twist bare ends tightly, fold flat,", 14, 500, "#555")
text(IX + 16, IY + 520, "wrap well with tape or heat-shrink.", 14, 500, "#555")

# ---- warnings
wy = 1500
text(940, wy, "Before powering on:", 17, 800, "#b00020")
text(1120, wy, "ECHO only through the 1 kΩ / 2 kΩ pigtail.   IR VCC on 3.3 V, never 5 V.   No bare metal touching.   "
               "Wheels off the ground for the first test.", 16, 500, "#333")

add("</svg>")
p = Path(__file__).with_name("gridmap_direct_wiring.svg")
p.write_text("\n".join(out))
print("wrote", p)

chrome = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
if Path(chrome).exists():
    png = p.with_suffix(".png")
    subprocess.run([chrome, "--headless=new", "--disable-gpu", "--hide-scrollbars",
                    f"--window-size={W},{H}", f"--screenshot={png}", p.as_uri()],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    print("wrote", png)
