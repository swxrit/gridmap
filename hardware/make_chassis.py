"""
Generates hardware/gridmap_chassis.svg - 4WD two-deck chassis layout for the
ESP32 version (top view of both decks + side view). Dimensions in mm.
Run:  python hardware/make_chassis.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import schem_lib as L                      # noqa: E402
from schem_lib import text, mono, section  # noqa: E402

HW130 = not (len(sys.argv) > 1 and sys.argv[1] == 'l298n')
L.begin(1760, 1080)
out = L.out
S = 1.9          # px per mm

out.append('<rect width="1760" height="1080" fill="#ffffff"/>')
text(40, 46, "GRIDMAP  ·  4WD chassis layout (ESP32 DevKit V1" + (" + Uno/HW-130 motor controller)" if HW130 else ", L298N)"), 24, "start", "800")
text(40, 70, "Two decks · plate about 250 × 150 mm · all sizes in mm, adjust to your chassis kit · wiring: gridmap_circuit.png",
     13, "start", "normal", "#5a6474")


def rect(x, y, w, h, fill, stroke="#2a3342", rx=6, sw=1.6, dash=None, opacity=1):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" '
               f'stroke="{stroke}" stroke-width="{sw}" fill-opacity="{opacity}"{d}/>')


def part(cx, cy, w_mm, h_mm, label, sub, fill, stroke="#2a3342", rot=0):
    w, h = w_mm * S, h_mm * S
    g = f'<g transform="rotate({rot} {cx} {cy})">' if rot else "<g>"
    out.append(g)
    rect(cx - w / 2, cy - h / 2, w, h, fill, stroke)
    out.append("</g>")
    text(cx, cy - (2 if sub else -4), label, 12, "middle", "700", "#1d2430")
    if sub:
        text(cx, cy + 13, sub, 10, "middle", "normal", "#3b4554")


def plate(ox, oy, title):
    """Draw chassis plate (front = top of the drawing). Returns origin of plate centre."""
    pw, ph = 150 * S, 250 * S
    cx, cy = ox + pw / 2, oy + ph / 2
    rect(ox, oy, pw, ph, "#eef1f5", "#8a94a3", rx=22, sw=2)
    # mounting holes
    for hx in (0.15, 0.85):
        for hy in (0.08, 0.5, 0.92):
            out.append(f'<circle cx="{ox + pw * hx}" cy="{oy + ph * hy}" r="4" fill="#fff" stroke="#8a94a3"/>')
    out.append(f'<ellipse cx="{cx}" cy="{cy}" rx="{18 * S}" ry="{10 * S}" fill="#fff" stroke="#8a94a3" '
               f'stroke-dasharray="4 3"/>')
    text(cx, 150, title, 14, "middle", "800")
    # front arrow
    out.append(f'<path d="M{cx},{oy - 22} l-8,12 h16 z" fill="#d6452f"/>')
    text(cx + 14, oy - 10, "FRONT", 10, "start", "700", "#d6452f")
    return cx, cy, pw, ph


def wheels(ox, oy, pw, ph):
    for wx in (ox - 30 * S, ox + pw + 4 * S):
        for wy in (oy + 18 * S, oy + ph - 18 * S - 65 * S):
            rect(wx, wy, 26 * S, 65 * S, "#3a3f47", "#1d2430", rx=10)
            for k in range(1, 6):
                out.append(f'<line x1="{wx + 3}" y1="{wy + k * 65 * S / 6}" x2="{wx + 26 * S - 3}" '
                           f'y2="{wy + k * 65 * S / 6}" stroke="#5c636e" stroke-width="2"/>')


# ================= LOWER DECK =================
section(30, 92, 560, 960, "A · Lower deck (top view)")
ox, oy = 125, 235
cx, cy, pw, ph = plate(ox, oy, "LOWER DECK - motors, battery, driver")
wheels(ox, oy, pw, ph)
# TT motors (yellow) under the plate at the corners
for side in (-1, 1):
    for wy in (oy + 22 * S, oy + ph - 22 * S - 60 * S):
        mx = cx + side * (pw / 2 - 36 * S) - (0 if side > 0 else 0)
        rect(mx - 22 * S / 2 + side * 10, wy, 22 * S, 60 * S, "#f7d24a", "#8a6d00", rx=4)
        text(mx + side * 10, wy + 30 * S, "TT", 11, "middle", "700", "#5a4600")
        text(mx + side * 10, wy + 30 * S + 13, "motor", 9.5, "middle", "normal", "#5a4600")
part(cx, cy - 5 * S, 42, 78, "2S 18650", "battery holder", "#cfe6ff", "#1f5fa8")
if HW130:
    part(cx, oy + ph - 44 * S, 50, 69, "Uno +", "HW-130", "#f6c9c9", "#8a1f1f")
else:
    part(cx, oy + ph - 42 * S, 44, 44, "L298N", "heatsink up", "#f6c9c9", "#8a1f1f")
if not HW130:
    part(cx, oy + 40 * S, 42, 24, "Buck 5 V", "ESP32 + servo", "#e1e6ee")
part(cx - 45 * S, cy - 5 * S, 18, 24, "SW1", "", "#e1e6ee", rot=0)
mono(ox, oy + ph + 30, "• Battery in the MIDDLE and LOW: keeps the robot", 11)
mono(ox, oy + ph + 46, "  balanced so all 4 wheels grip equally.", 11)
if HW130:
    mono(ox, oy + ph + 66, "• Motors → HW-130: LF→M1, LR→M2, RF→M3, RR→M4.", 11)
    mono(ox, oy + ph + 82, "  Twist each motor's two wires together.", 11)
    mono(ox, oy + ph + 102, "• Uno + shield at the rear: short motor wires; its", 11)
    mono(ox, oy + ph + 118, "  USB port must face outward for reflashing.", 11)
else:
    mono(ox, oy + ph + 66, "• Left motors → L298N OUT1/OUT2 (in parallel),", 11)
    mono(ox, oy + ph + 82, "  right motors → OUT3/OUT4. Twist each pair of wires.", 11)
    mono(ox, oy + ph + 102, "• L298N at the rear: short motor wires, and its", 11)
    mono(ox, oy + ph + 118, "  heat stays away from the battery.", 11)
mono(ox, oy + ph + 138, "• Switch where you can reach it without lifting", 11)
mono(ox, oy + ph + 154, "  the top deck.", 11)

# ================= UPPER DECK =================
section(600, 92, 560, 960, "B · Upper deck (top view)")
ox2, oy2 = 725, 235
cx2, cy2, pw2, ph2 = plate(ox2, oy2, "UPPER DECK - brains and sensors")
# sweep fan for the sonar
fx, fy = cx2, oy2 + 6 * S
out.append(f'<path d="M{fx},{fy} L{fx - 95},{fy} A95,95 0 0 1 {fx + 95},{fy} Z" fill="#35c2a5" '
           f'fill-opacity="0.10" stroke="#35c2a5" stroke-dasharray="5 4"/>')
text(fx + 100, fy - 60, "sonar sweep ±90°:", 10.5, "start", "600", "#0e8c99")
text(fx + 100, fy - 46, "keep it clear", 10.5, "start", "600", "#0e8c99")
part(cx2, oy2 + 14 * S, 23, 12, "Servo", "", "#fdf0dc", "#a35b00")
part(cx2, oy2 + 2 * S, 45, 10, "HC-SR04", "", "#d7f0ee", "#0e8c99")
# IR sensors angled outward at the front corners
part(ox2 + 18 * S, oy2 + 18 * S, 14, 32, "IR", "L", "#dff3e4", "#2c9b5a", rot=-30)
part(ox2 + pw2 - 18 * S, oy2 + 18 * S, 14, 32, "IR", "R", "#dff3e4", "#2c9b5a", rot=30)
part(cx2, cy2 + 38 * S, 62, 32, "ESP32 DevKit V1", "USB port to the rear", "#dce8f8", "#163a6b")
part(cx2, cy2 - 34 * S, 34, 16, "MPU6050", "", "#e3f1de", "#356b2b")
part(cx2, oy2 + ph2 - 32 * S, 82, 34, "half breadboard", "5V / 3V3 / GND rails + dividers", "#f4f4f4")
mono(ox2 - 20, oy2 + ph2 + 30, "• HC-SR04 at the very FRONT, centred on the robot, on", 11)
mono(ox2 - 20, oy2 + ph2 + 46, "  the servo horn; it must clear the IR sensors.", 11)
mono(ox2 - 20, oy2 + ph2 + 66, "• MPU6050 flat, near the CENTRE of rotation, chip side", 11)
mono(ox2 - 20, oy2 + ph2 + 82, "  up, away from motors (vibration), stuck down firmly.", 11)
mono(ox2 - 20, oy2 + ph2 + 102, "• IR sensors at the front corners, angled ~30° out:", 11)
mono(ox2 - 20, oy2 + ph2 + 118, "  they catch what the sonar misses (chair legs).", 11)
mono(ox2 - 20, oy2 + ph2 + 138, "• ESP32 in the middle (short wires everywhere), USB", 11)
mono(ox2 - 20, oy2 + ph2 + 154, "  port facing the rear so you can reflash it in place.", 11)
mono(ox2 - 20, oy2 + ph2 + 174, "• Breadboard: 5V/3V3/GND rails + resistor dividers.", 11)
mono(ox2 - 20, oy2 + ph2 + 190, "  Motor/battery wires go through the centre hole.", 11)

# ================= SIDE VIEW =================
section(1170, 92, 560, 600, "C · Side view")
gx, gy = 1210, 560           # ground line, left end
out.append(f'<line x1="{gx}" y1="{gy}" x2="{gx + 480}" y2="{gy}" stroke="#8a94a3" stroke-width="2"/>')
for k in range(0, 480, 16):
    out.append(f'<line x1="{gx + k}" y1="{gy}" x2="{gx + k - 8}" y2="{gy + 8}" stroke="#c3cad5"/>')
s2 = 1.3
wr = 32.5 * s2
x0 = gx + 30           # rear end of plate (front is to the RIGHT in this view)
plen = 250 * s2
for wxc in (x0 + 45 * s2, x0 + plen - 45 * s2):
    out.append(f'<circle cx="{wxc}" cy="{gy - wr}" r="{wr}" fill="#3a3f47" stroke="#1d2430" stroke-width="2"/>')
    out.append(f'<circle cx="{wxc}" cy="{gy - wr}" r="{wr * 0.35}" fill="#f7d24a" stroke="#8a6d00"/>')
low_y = gy - wr - 8
rect(x0, low_y - 4, plen, 6, "#c9d0da", "#8a94a3", rx=2)
rect(x0 + 132 * s2, low_y - 4 - 22 * s2, 50 * s2, 22 * s2, "#cfe6ff", "#1f5fa8", rx=4)
text(x0 + 157 * s2, low_y - 4 - 8 * s2, "battery", 11, "middle", "700")
rect(x0 + 82 * s2, low_y - 4 - 26 * s2, 44 * s2, 26 * s2, "#f6c9c9", "#8a1f1f", rx=4)
text(x0 + 104 * s2, low_y - 4 - 11 * s2, "Uno+HW" if HW130 else "L298N", 11, "middle", "700")
up_y = low_y - 4 - 45 * s2
for sx in (x0 + 12, x0 + plen - 12):
    out.append(f'<line x1="{sx}" y1="{low_y - 4}" x2="{sx}" y2="{up_y + 6}" stroke="#8a94a3" stroke-width="3"/>')
rect(x0, up_y, plen, 6, "#c9d0da", "#8a94a3", rx=2)
rect(x0 + plen / 2 - 26 * s2, up_y - 12 * s2, 52 * s2, 12 * s2, "#dce8f8", "#163a6b", rx=3)
text(x0 + plen / 2, up_y - 3 * s2, "ESP32", 11, "middle", "700")
# servo + sonar at the front (right)
sx0 = x0 + plen - 30 * s2
rect(sx0, up_y - 24 * s2, 23 * s2, 24 * s2, "#fdf0dc", "#a35b00", rx=3)
text(sx0 + 11 * s2, up_y - 10 * s2, "servo", 10, "middle", "700")
rect(sx0 + 2 * s2, up_y - 46 * s2, 15 * s2, 20 * s2, "#d7f0ee", "#0e8c99", rx=3)
for k in (0, 1):
    out.append(f'<circle cx="{sx0 + 17 * s2 + 4}" cy="{up_y - 41 * s2 + k * 10 * s2}" r="{6 * s2}" '
               f'fill="#c7d2d6" stroke="#0e8c99"/>')
beam_y = up_y - 36 * s2
out.append(f'<path d="M{sx0 + 30 * s2},{beam_y} l60,-12 v24 z" fill="#35c2a5" fill-opacity="0.15" '
           f'stroke="#35c2a5" stroke-dasharray="4 3"/>')
# height dimension
hx = x0 + plen + 80
out.append(f'<line x1="{hx}" y1="{gy}" x2="{hx}" y2="{beam_y}" stroke="#d6452f" stroke-width="1.5"/>')
out.append(f'<line x1="{hx - 6}" y1="{beam_y}" x2="{hx + 6}" y2="{beam_y}" stroke="#d6452f" stroke-width="1.5"/>')
out.append(f'<line x1="{hx - 6}" y1="{gy}" x2="{hx + 6}" y2="{gy}" stroke="#d6452f" stroke-width="1.5"/>')
text(hx + 8, (gy + beam_y) / 2, "sonar", 10.5, "start", "700", "#d6452f")
text(hx + 8, (gy + beam_y) / 2 + 14, "~12-18 cm", 10.5, "start", "normal", "#d6452f")
text(x0 + plen, gy + 28, "FRONT →", 11, "end", "700", "#d6452f")
mono(1190, 610, "• Sonar 12-18 cm above the floor: sees walls and", 11)
mono(1190, 626, "  furniture, not the floor or carpet edges.", 11)
mono(1190, 646, "• Standoffs 40-50 mm so wires fit between decks.", 11)

# ================= MEASURE THESE =================
section(1170, 705, 560, 347, "D · Measure these and type them in")
rows = [
    ("TRACK_M", "gridmap_esp32.ino", "left wheel centre → right wheel centre"),
    ("VMAX_MPS", "gridmap_esp32.ino", "drive 2 s at full PWM, distance ÷ 2"),
    ("TURN_SLIP", "gridmap_esp32.ino", "4WD skid: see README calibration"),
    ("sensor_offset_x", "gridmap/config.py", "robot centre → sonar, in metres"),
    ("wheel_base", "gridmap/config.py", "same as TRACK_M"),
]
mono(1190, 754, "value", 11, weight="700", fill="#6b7685")
mono(1330, 754, "file", 11, weight="700", fill="#6b7685")
mono(1480, 754, "how", 11, weight="700", fill="#6b7685")
for i, (a, b, c) in enumerate(rows):
    yy = 782 + i * 40
    if i % 2 == 0:
        out.append(f'<rect x="1182" y="{yy - 18}" width="536" height="40" fill="#f3f5f8"/>')
    mono(1190, yy, a, 11.5, weight="700")
    mono(1330, yy, b, 10, fill="#3b4554")
    words = c.split(" ")
    l1 = " ".join(words[:4]); l2 = " ".join(words[4:])
    mono(1480, yy, l1, 10.5)
    if l2:
        mono(1480, yy + 14, l2, 10.5)
mono(1190, 990, "The centre of the robot = midpoint between the", 11, fill="#5a6474")
mono(1190, 1006, "4 wheels. That's the point the map tracks.", 11, fill="#5a6474")

name = "gridmap_chassis.svg" if HW130 else "gridmap_chassis_l298n.svg"
L.save(os.path.join(os.path.dirname(os.path.abspath(__file__)), name))
print("wrote", name)
