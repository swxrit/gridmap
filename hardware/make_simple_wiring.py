"""Draws hardware/gridmap_simple_wiring.svg (+ .png via Chrome):

  Panel 1 - WHERE EVERYTHING GOES: top view of the chassis, motor orientation,
            which motor goes to which shield terminal.
  Panel 2 - HOW TO WIRE IT: every wire as a short labelled line, ESP32 pins
            drawn in their real positions (DOIT DevKit V1, 30 pins).

Build: Arduino Uno + HW-130 shield (motors), ESP32 beside a breadboard (brain),
SG90 servo + HC-SR04, 2 IR sensors, 4 TT motors, 2 x 18650 in series.
The Uno's 5 V powers the ESP32 - no buck converter.

Run:  python3 hardware/make_simple_wiring.py
"""
from pathlib import Path
import shutil
import subprocess

W, H = 2400, 1420
out = []
add = out.append

RED, BLK, YEL, ORG, BRN, BLU, GRN, PUR, CYN, PNK, GRY = (
    "#d62828", "#1e1e1e", "#d9a400", "#f77f00", "#8b5a2b", "#1f6feb", "#239b3a",
    "#8e44ad", "#0a9bb0", "#e8559a", "#5c5c5c")


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def rect(x, y, w, h, fill, stroke="#333", sw=2, rx=6):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')


def text(x, y, s, size=18, weight=500, fill="#1b1b1b", anchor="start"):
    add(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" fill="{fill}" text-anchor="{anchor}">{esc(s)}</text>')


def wire(points, color, sw=5):
    d = "M " + " L ".join(f"{x} {y}" for x, y in points)
    add(f'<path d="{d}" fill="none" stroke="#fff" stroke-width="{sw + 5}" stroke-linejoin="round" stroke-linecap="round"/>')
    add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{sw}" stroke-linejoin="round" stroke-linecap="round"/>')


def dot(x, y, color="#c9a227", r=6):
    add(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{color}" stroke="#fff" stroke-width="2"/>')


def chip(x, y, s, color, anchor="middle"):
    """small rounded label sitting on a wire"""
    w = 11 * len(s) + 18
    x0 = x - w / 2 if anchor == "middle" else (x if anchor == "start" else x - w)
    add(f'<rect x="{x0}" y="{y - 15}" width="{w}" height="26" rx="13" fill="{color}"/>')
    text(x0 + w / 2, y + 4, s, 15, 700, "#fff", "middle")


def resistor(x, y, label, vertical=False):
    if vertical:
        rect(x - 9, y, 18, 50, "#e6c79c", "#8a6b3f", 1.5, 8)
        text(x + 16, y + 31, label, 16, 800, "#6b4f2a")
    else:
        rect(x, y - 9, 50, 18, "#e6c79c", "#8a6b3f", 1.5, 8)
        text(x + 25, y - 15, label, 16, 800, "#6b4f2a", "middle")


add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    'font-family="Helvetica, Arial, sans-serif">')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(40, 56, "GRIDMAP robot - build sheet", 36, 800)
text(40, 90, "Arduino Uno + HW-130 drives the 4 motors.  ESP32 next to the breadboard is the brain.  "
             "The Uno's 5V powers the ESP32 - no buck converter needed.", 20, 400, "#555")
add('<line x1="900" y1="120" x2="900" y2="1390" stroke="#e2e2e2" stroke-width="3"/>')

# =====================================================================
# PANEL 1 - chassis layout
# =====================================================================
text(40, 160, "1   Where everything goes  (top view)", 28, 800)
PX0, PY0, PX1, PY1 = 150, 250, 750, 1210                 # plate
rect(PX0, PY0, PX1 - PX0, PY1 - PY0, "#f3f1ea", "#a09a8d", 3, 24)
text((PX0 + PX1) / 2, PY0 - 16, "FRONT", 22, 800, "#a09a8d", "middle")
text((PX0 + PX1) / 2, PY1 + 34, "BACK", 22, 800, "#a09a8d", "middle")

def motor(left, front, term, name):
    gx = PX0 + 18 if left else PX1 - 18 - 74            # gearbox x
    wx = PX0 - 78 if left else PX1 + 8                  # wheel x
    if front:
        gy, cy, wy = PY0 + 50, PY0 + 175, PY0 + 40
        tab_y = cy + 128
    else:
        gy, cy, wy = PY1 - 175, PY1 - 300, PY1 - 230
        tab_y = cy - 16
    rect(wx, wy, 70, 190, "#2b2b2b", "#111", 2, 14)
    for i in range(5):
        add(f'<line x1="{wx + 8}" y1="{wy + 25 + i * 35}" x2="{wx + 62}" y2="{wy + 25 + i * 35}" stroke="#575757" stroke-width="3"/>')
    rect(gx, gy, 74, 125, "#f4c430", "#a07d00", 2, 8)                   # gearbox
    sx0, sx1 = (gx, wx + 70) if left else (gx + 74, wx)
    add(f'<line x1="{sx0}" y1="{gy + 62}" x2="{sx1}" y2="{gy + 62}" stroke="#7a7a7a" stroke-width="11"/>')
    rect(gx + 9, cy, 56, 125, "#d3d8dc", "#7d858c", 2, 22)               # silver can
    rect(gx + 18, tab_y, 10, 16, "#b08d57", "#6b532f", 1, 2)             # solder tabs
    rect(gx + 46, tab_y, 10, 16, "#b08d57", "#6b532f", 1, 2)
    # terminal name on the gearbox, position name on the can
    text(gx + 37, gy + 72, term, 30, 800, "#1f5fbf", "middle")
    text(gx + 37, cy + 58, name.split("-")[0][:1] + name.split("-")[1][:1], 20, 800, "#555", "middle")
    return (gx + 23 if left else gx + 51), (tab_y + 16 if front else tab_y)


m_fl = motor(True, True, "M1", "FRONT-LEFT")
m_fr = motor(False, True, "M4", "FRONT-RIGHT")
m_rl = motor(True, False, "M2", "REAR-LEFT")
m_rr = motor(False, False, "M3", "REAR-RIGHT")

# HC-SR04 on servo, front centre
cx = (PX0 + PX1) / 2
rect(cx - 90, PY0 + 22, 180, 56, "#1e88c7", "#0f5a87", 2, 6)
for dx in (-45, 45):
    add(f'<circle cx="{cx + dx}" cy="{PY0 + 50}" r="21" fill="#dde2e6" stroke="#555" stroke-width="3"/>')
rect(cx - 40, PY0 + 84, 80, 40, "#2f6fd6", "#1c4791", 2, 6)
text(cx, PY0 + 110, "SERVO", 14, 800, "#fff", "middle")
text(cx, PY0 + 148, "HC-SR04 on the servo arm", 15, 700, "#0f5a87", "middle")
# IR sensors at the front corners, angled out
for x, lbl in ((PX0 + 110, "IR LEFT"), (PX1 - 170, "IR RIGHT")):
    rect(x, PY0 + 22, 60, 44, "#3a3a3a", "#111", 2, 5)
    add(f'<circle cx="{x + 18}" cy="{PY0 + 40}" r="8" fill="#ddd"/><circle cx="{x + 42}" cy="{PY0 + 40}" r="8" fill="#222" stroke="#888"/>')
    text(x + 30, PY0 + 88, lbl, 13, 800, "#333", "middle")
# breadboard + ESP32
rect(cx - 130, PY0 + 330, 260, 190, "#fafafa", "#b8b8b8", 2, 8)
rect(cx - 55, PY0 + 345, 110, 160, "#1c1c1c", "#000", 2, 6)
text(cx, PY0 + 432, "ESP32", 17, 800, "#fff", "middle")
text(cx, PY0 + 540, "breadboard + ESP32 beside it  (USB to the back)", 14, 600, "#666", "middle")
# Uno + shield
rect(cx - 140, PY0 + 600, 280, 190, "#1d7a5f", "#0f4a39", 3, 10)
text(cx, PY0 + 690, "UNO + HW-130", 19, 800, "#fff", "middle")
text(cx, PY0 + 714, "M1 M2 on the left, M3 M4 on the right", 13, 500, "#d6efe6", "middle")
term = {"M1": (cx - 140, PY0 + 640), "M2": (cx - 140, PY0 + 750),
        "M3": (cx + 140, PY0 + 750), "M4": (cx + 140, PY0 + 640)}
for k, (x, y) in term.items():
    rect(x - 16 if x < cx else x - 22, y - 18, 38, 36, "#2d8cff", "#0d4fa3", 2, 3)
    text(x + (36 if x < cx else -36), y + 6, k, 16, 800, "#fff", "middle")
# battery (lower deck / under the Uno)
rect(cx - 120, PY1 - 120, 240, 90, "#ececec", "#777", 2, 10)
for i in range(2):
    rect(cx - 105, PY1 - 108 + i * 40, 210, 32, "#3f6fb5", "#1d3b66", 2, 15)
    text(cx, PY1 - 86 + i * 40, "18650", 14, 800, "#fff", "middle")
text(cx, PY1 - 132, "battery (lower deck)", 14, 600, "#555", "middle")
# motor wires to their terminals
for (sx, sy), t in ((m_fl, "M1"), (m_rl, "M2"), (m_rr, "M3"), (m_fr, "M4")):
    tx, ty = term[t]
    tx = tx - 16 if tx < cx else tx + 16
    wire([(sx, sy), (sx, ty), (tx, ty)], GRY, 4)

# mounting notes
ny = 1262
for s in ("M1 = front-left (FL), M2 = rear-left (RL), M3 = rear-right (RR), M4 = front-right (FR).",
          "Yellow gearbox + shaft at the corner, by the wheel. Silver can with the 2 solder tabs",
          "points to the CENTRE (front tabs face back, rear tabs face forward). Same screw side on all 4.",
          "Motor wire order doesn't matter - a backwards wheel is fixed in code."):
    text(40, ny, s, 17, 500, "#333")
    ny += 28

# =====================================================================
# PANEL 2 - wiring
# =====================================================================
text(940, 160, "2   How to wire it", 28, 800)
BUS5, BUSG = 225, 1150                     # +5V rail (top) and GND rail (bottom)
X0, X1 = 960, 2360
add(f'<line x1="{X0}" y1="{BUS5}" x2="{X1}" y2="{BUS5}" stroke="{RED}" stroke-width="9" stroke-linecap="round"/>')
add(f'<line x1="{X0}" y1="{BUSG}" x2="{X1}" y2="{BUSG}" stroke="{BLK}" stroke-width="9" stroke-linecap="round"/>')
text(X0, BUS5 - 16, "+5V  =  breadboard red (+) rail", 18, 800, RED)
text(X1, BUSG + 34, "GND  =  breadboard blue (-) rail", 18, 800, BLK, "end")

# ---- ESP32 with real pin order (antenna at the top, USB at the bottom)
EX, EY, EW = 1560, 330, 250
PITCH = 44
left_pins = ["EN", "VP", "VN", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14", "D12", "D13", "GND", "VIN"]
right_pins = ["D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "TX2", "RX2", "D4", "D2", "D15", "GND", "3V3"]
EH = PITCH * 15 + 40
rect(EX, EY, EW, EH, "#1c1c1c", "#000", 2, 8)
rect(EX + 70, EY + 10, 110, 70, "#b9bec4", "#777", 2, 4)
text(EX + EW / 2, EY + 52, "ESP32", 20, 800, "#333", "middle")
rect(EX + 100, EY + EH - 14, 50, 24, "#9aa0a6", "#555", 2, 3)
text(EX + EW / 2, EY + EH + 32, "USB", 15, 700, "#666", "middle")
used = {"D25", "D26", "GND", "VIN", "D23", "D19", "D18", "TX2", "3V3"}
P = {}
for i, n in enumerate(left_pins):
    y = EY + 40 + i * PITCH
    on = n in used
    dot(EX, y, "#c9a227" if on else "#5a5a5a", 7 if on else 5)
    text(EX + 16, y + 6, n, 17 if on else 14, 800 if on else 500, "#fff" if on else "#8a8a8a")
    P["L" + n] = (EX, y)
for i, n in enumerate(right_pins):
    y = EY + 40 + i * PITCH
    on = n in used
    dot(EX + EW, y, "#c9a227" if on else "#5a5a5a", 7 if on else 5)
    lbl = "TX2 (D17)" if n == "TX2" else n
    text(EX + EW - 16, y + 6, lbl, 17 if on else 14, 800 if on else 500, "#fff" if on else "#8a8a8a", "end")
    P["R" + n] = (EX + EW, y)
text(EX + EW / 2, EY - 18, "ESP32 DevKit V1", 17, 800, "#333", "middle")

# ---- Uno + HW-130 (left)
UX, UY, UW, UH = 960, 650, 330, 330
rect(UX, UY, UW, UH, "#1d7a5f", "#0f4a39", 3, 10)
text(UX + 24, UY + 40, "UNO + HW-130 shield", 21, 800, "#fff")
text(UX + 24, UY + 66, "M1 front-left   M2 rear-left", 16, 600, "#d6efe6")
text(UX + 24, UY + 90, "M3 rear-right   M4 front-right", 16, 600, "#d6efe6")
u5, ug, ua0 = (UX + UW, UY + 140), (UX + UW, UY + 190), (UX + UW, UY + 250)
for (x, y), s in ((u5, "5V   (SERVO_2 header, middle pin +)"), (ug, "GND  (SERVO_2 header, pin -)"), (ua0, "A0   (hole on the shield edge)")):
    dot(x, y, "#c9a227", 7)
    text(x - 14, y + 6, s, 15, 700, "#fff", "end")
ext = (UX + 120, UY + UH)
rect(ext[0] - 50, ext[1] - 40, 100, 40, "#2d8cff", "#0d4fa3", 2, 3)
text(ext[0], ext[1] - 14, "EXT_PWR  +  -", 14, 800, "#fff", "middle")
text(UX + UW - 20, UY + UH - 14, "PWR jumper ON", 14, 800, "#ffe08a", "end")

# battery
BAX, BAY = 960, 1200
rect(BAX, BAY, 330, 80, "#ececec", "#777", 2, 10)
for i in range(2):
    rect(BAX + 15, BAY + 10 + i * 32, 300, 26, "#3f6fb5", "#1d3b66", 2, 12)
text(BAX + 165, BAY + 106, "2 x 18650 in series (7.4 V)", 16, 700, "#555", "middle")
wire([(BAX + 40, BAY), (BAX + 40, 1080), (ext[0] - 30, 1080), (ext[0] - 30, ext[1])], RED, 5)
wire([(BAX + 290, BAY), (BAX + 290, 1100), (ext[0] + 30, 1100), (ext[0] + 30, ext[1])], BLK, 5)
text(BAX + 52, BAY - 8, "+", 22, 800, RED)
text(BAX + 302, BAY - 8, "-", 24, 800, BLK)

# Uno power -> rails, A0 <- ESP32 TX2
wire([u5, (1350, u5[1]), (1350, BUS5)], RED, 5)
wire([ug, (1380, ug[1]), (1380, BUSG)], BLK, 5)
tx2 = P["RTX2"]
wire([tx2, (1880, tx2[1]), (1880, 1100), (1420, 1100), (1420, ua0[1]), ua0], YEL, 5)
chip(1650, 1100, "signal: ESP32 TX2 -> Uno A0", YEL)
chip(1350, 420, "Uno 5V", RED)

# ESP32 power
wire([P["LVIN"], (1500, P["LVIN"][1]), (1500, BUS5)], RED, 5)
chip(1500, 300, "VIN", RED)
wire([P["LGND"], (1470, P["LGND"][1]), (1470, BUSG)], BLK, 4)
wire([P["RGND"], (1850, P["RGND"][1]), (1850, BUSG)], BLK, 4)

# ---- HC-SR04 (top-left)
HX, HY = 1000, 300
rect(HX, HY, 260, 90, "#1e88c7", "#0f5a87", 2, 6)
for dx in (65, 195):
    add(f'<circle cx="{HX + dx}" cy="{HY + 45}" r="30" fill="#dde2e6" stroke="#555" stroke-width="3"/>')
text(HX + 130, HY - 12, "HC-SR04 (on the servo)", 17, 800, "#0f5a87", "middle")
hp = {}
for i, n in enumerate(("VCC", "TRIG", "ECHO", "GND")):
    x = HX + 40 + i * 60
    dot(x, HY + 90, "#c9a227", 6)
    text(x, HY + 80, n, 12, 800, "#ffffff", "middle")
    hp[n] = (x, HY + 90)
wire([hp["VCC"], (hp["VCC"][0], HY + 135), (1040 - 30, HY + 135), (1010, BUS5)], RED, 3)
wire([hp["GND"], (hp["GND"][0], 470), (1320, 470), (1320, BUSG)], BLK, 3)
wire([hp["TRIG"], (hp["TRIG"][0], 520), (1440, 520), (1440, P["LD25"][1]), P["LD25"]], GRN, 4)
chip(1370, 520, "TRIG -> D25", GRN)
# ECHO -> 1k -> D26, D26 -> 2k -> GND
ey = P["LD26"][1]
wire([hp["ECHO"], (hp["ECHO"][0], 570), (1300, 570), (1300, ey), (1395, ey)], PUR, 4)
resistor(1395, ey, "1k")
wire([(1445, ey), P["LD26"]], PUR, 4)
wire([(1480, ey), (1480, ey + 30)], PUR, 3)
resistor(1480, ey + 30, "2k", vertical=True)
wire([(1480, ey + 80), (1480, ey + 100), (1530, ey + 100), (1530, BUSG)], BLK, 3)
chip(1215, 570, "ECHO -> 1k -> D26", PUR)

# ---- right side: servo, IR right, IR left
def device(x, y, w, h, fill, title, pins):
    rect(x, y, w, h, fill, "#111", 2, 6)
    text(x + w / 2, y - 12, title, 17, 800, "#333", "middle")
    pts = {}
    for i, n in enumerate(pins):
        py = y + 24 + i * 28
        dot(x, py, "#c9a227", 6)
        text(x + 14, py + 5, n, 13, 800, "#fff")
        pts[n] = (x, py)
    return pts

sv = device(2090, 300, 150, 100, "#2f6fd6", "SERVO (SG90)", ["orange", "red", "brown"])
wire([sv["orange"], (1990, sv["orange"][1]), (1990, P["RD23"][1]), P["RD23"]], ORG, 4)
chip(1990, 380, "D23", ORG)
wire([sv["red"], (2050, sv["red"][1]), (2050, BUS5)], RED, 3)
wire([sv["brown"], (2075, sv["brown"][1]), (2075, BUSG)], BRN, 3)

irr = device(2090, 520, 150, 100, "#3a3a3a", "IR RIGHT", ["VCC", "GND", "OUT"])
wire([irr["OUT"], (1950, irr["OUT"][1]), (1950, P["RD19"][1]), P["RD19"]], CYN, 4)
chip(1985, irr["OUT"][1], "D19", CYN)
wire([irr["GND"], (2065, irr["GND"][1]), (2065, BUSG)], BLK, 3)
wire([irr["VCC"], (2030, irr["VCC"][1]), (2030, P["R3V3"][1]), P["R3V3"]], PNK, 3)

irl = device(2090, 700, 150, 100, "#3a3a3a", "IR LEFT", ["VCC", "GND", "OUT"])
wire([irl["OUT"], (1920, irl["OUT"][1]), (1920, P["RD18"][1]), P["RD18"]], CYN, 4)
chip(1985, irl["OUT"][1], "D18", CYN)
wire([irl["GND"], (2055, irl["GND"][1]), (2055, BUSG)], BLK, 3)
wire([irl["VCC"], (2030, irl["VCC"][1])], PNK, 3)
chip(2030, 920, "IR VCC -> 3V3", PNK)

# warnings
wy = 1240
text(1340, wy, "Before powering on", 20, 800, "#b00020")
for s in ("• ECHO never goes straight to the ESP32 (it is 5 V) - always through the 1k / 2k pair.",
          "• No 2k resistor? Use two 1k in series.     • Battery pack must read 7.4 - 8.4 V.",
          "• Unplug the Uno 5V wire before plugging the ESP32 into the laptop by USB.",
          "• First test with the wheels off the ground."):
    wy += 30
    text(1340, wy, s, 16, 500, "#333")

add("</svg>")
p = Path(__file__).with_name("gridmap_simple_wiring.svg")
p.write_text("\n".join(out))
print("wrote", p)

chrome = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
if Path(chrome).exists():
    png = p.with_suffix(".png")
    subprocess.run([chrome, "--headless=new", "--disable-gpu", "--hide-scrollbars",
                    f"--window-size={W},{H}", f"--screenshot={png}", p.as_uri()],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    print("wrote", png)
