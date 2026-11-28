"""
Generates hardware/gridmap_circuit.svg - wiring for the ESP32 4WD robot
(L298N, 4 TT motors, HC-SR04 on servo, IR sensors, optional MPU6050).
Pins MUST match firmware/gridmap_esp32/gridmap_esp32.ino.
Run:  python hardware/make_schematic.py          -> gridmap_circuit.svg       (Uno + HW-130 motors)
      python hardware/make_schematic.py l298n    -> gridmap_circuit_l298n.svg (L298N motors)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import schem_lib as L                      # noqa: E402
from schem_lib import (text, mono, wire, dot, module, net, gnd, resistor_v, cap_v,  # noqa: E402
                       section, COL)

HW130 = not (len(sys.argv) > 1 and sys.argv[1] == 'l298n')
L.begin(1760, 1240)
out = L.out
COL = dict(COL, srv="#c2410c")

out.append('<rect width="1760" height="1240" fill="#ffffff"/>')
text(40, 46, "GRIDMAP  ·  robot circuit (ESP32, 4WD" + (", Uno + HW-130 motor controller)" if HW130 else ", L298N)"), 24, "start", "800")
text(40, 70, "ESP32 DevKit V1 · " + ("Arduino Uno + HW-130 (L293D) shield" if HW130 else "L298N") + " · 4× TT gear motors · HC-SR04 on servo · 2× IR sensors · "
     "MPU6050 (recommended) · 2S 18650", 13, "start", "normal", "#5a6474")
text(1720, 46, "rev 2.1 · matches gridmap_esp32.ino (MOTOR_DRIVER_HW130 " + ("1) + motor_controller_uno.ino" if HW130 else "0)"), 12, "end", "normal", "#5a6474")

section(30, 92, 520, 330, "1 · Power")
section(30, 435, 520, 775, "2 · Motor controller (Uno + HW-130) & 4 motors" if HW130 else "2 · Motor driver & 4 motors")
section(570, 92, 520, 1118, "3 · Controller")
section(1110, 92, 620, 1118, "4 · Sensors")

# ---------------- 1. POWER ----------------
bx, by = 60, 140
out.append(f'<rect x="{bx}" y="{by}" width="120" height="150" rx="8" fill="#f4f6f9" stroke="#2a3342" stroke-width="1.6"/>')
for i in range(2):
    cy = by + 22 + i * 56
    out.append(f'<rect x="{bx + 22}" y="{cy}" width="76" height="34" rx="6" fill="#dfe6ef" stroke="#2a3342"/>')
    mono(bx + 60, cy + 21, "18650", 11, "middle", weight="700")
text(bx + 60, by + 136, "2 in SERIES · 7.4 V", 10.5, "middle", "600", "#5a6474")
mono(bx + 126, by + 18, "+", 14, "start", COL["vbat"], "700")
mono(bx + 126, by + 146, "−", 14, "start", COL["gnd"], "700")
sy, sx = 160, 205
wire([(bx + 120, sy), (sx, sy)], COL["vbat"])
out.append(f'<circle cx="{sx + 3}" cy="{sy}" r="3.5" fill="#fff" stroke="#1d2430" stroke-width="1.8"/>')
out.append(f'<circle cx="{sx + 45}" cy="{sy}" r="3.5" fill="#fff" stroke="#1d2430" stroke-width="1.8"/>')
out.append(f'<line x1="{sx + 6}" y1="{sy - 2}" x2="{sx + 42}" y2="{sy - 18}" stroke="#1d2430" stroke-width="2"/>')
mono(sx + 24, sy + 20, "SW1", 10.5, "middle")
if HW130:
    # no buck converter: the Uno's own regulator makes the 5 V rail
    jx = 290
    wire([(sx + 48, sy), (jx, sy), (jx, 262)], COL["vbat"]); net(jx, 262, "VBAT", COL["vbat"])
    gy0 = by + 142
    wire([(bx + 120, gy0), (250, gy0), (250, gy0 + 6)], COL["gnd"]); gnd(250, gy0 + 6)
    text(340, 150, "No buck converter needed:", 11, "start", "700", "#1d2430")
    text(340, 166, "the Uno's regulator makes 5 V.", 11, "start", "normal", "#5a6474")
    text(340, 190, "VBAT → HW-130 EXT_PWR (motors)", 11, "start", "normal", "#5a6474")
    text(340, 206, "VBAT → Uno DC jack", 11, "start", "normal", "#5a6474")
    text(340, 222, "Uno 5V pin → +5V rail", 11, "start", "normal", "#5a6474")
    text(60, 330, "Uno 5V powers ESP32 VIN, servo, HC-SR04.", 11, "start", "600", "#1d2430")
    text(60, 346, "ESP32's 3V3 pin powers MPU6050 + IR sensors.", 11, "start", "normal", "#5a6474")
    text(60, 362, "Use 2 cells in SERIES (7.4 V): the Uno jack", 11, "start", "normal", "#5a6474")
    text(60, 378, "needs at least ~7 V. One cell (3.7 V) won't work.", 11, "start", "600", "#d6452f")
    text(60, 396, "Uno regulator getting hot / resets? Add a", 11, "start", "normal", "#5a6474")
    text(60, 412, "buck converter later (gridmap_circuit_l298n).", 11, "start", "normal", "#5a6474")
else:
    kp, kh = module(330, 125, 150, "Buck converter", "LM2596 · set 5.0 V", ["IN+", "IN−"], ["OUT+", "OUT−"])
    jx = 290
    wire([(sx + 48, sy), (jx, sy), (jx, kp["IN+"][1]), kp["IN+"]], COL["vbat"])
    dot(jx, sy, COL["vbat"])
    wire([(jx, sy), (jx, 262)], COL["vbat"]); net(jx, 262, "VBAT", COL["vbat"])
    gy0 = by + 142
    wire([(bx + 120, gy0), (250, gy0), (250, kp["IN−"][1]), kp["IN−"]], COL["gnd"])
    dot(250, gy0, COL["gnd"])
    wire([(250, gy0), (250, gy0 + 6)], COL["gnd"]); gnd(250, gy0 + 6)
    wire([kp["OUT+"], (528, kp["OUT+"][1]), (528, 262)], COL["5v"])
    net(528, 262, "+5V", COL["5v"], "left")
    wire([kp["OUT−"], (506, kp["OUT−"][1]), (506, 226)], COL["gnd"]); gnd(506, 226)
    text(60, 330, "VBAT (7.4 V) feeds the HW-130 motors + Uno jack." if HW130 else "VBAT (7.4 V) feeds the L298N = the motors.", 11, "start", "600", "#1d2430")
    text(60, 346, "Buck makes +5 V for ESP32 VIN, servo, HC-SR04.", 11, "start", "normal", "#5a6474")
    text(60, 362, "ESP32's 3V3 pin powers MPU6050 + IR sensors.", 11, "start", "normal", "#5a6474")
    text(60, 380, "Set the buck to 5.0 V BEFORE connecting it.", 11, "start", "600", "#d6452f")
    text(60, 396, "Bench test: USB can power the ESP32; battery", 11, "start", "normal", "#5a6474")
    text(60, 412, "still runs the motors. ONE common GND.", 11, "start", "600", "#d6452f")

# ---------------- 3. UNO ----------------
ROW0 = 460
ux = 720
uno_left = ["GPIO25", "GPIO26", "GPIO27", "GPIO13", "GPIO33", "GPIO32", "GND#1", None, "VIN (5V)", "3V3", "GND#2",
            None, "GPIO39 (VN)"]
if HW130:
    uno_left = ["GPIO25", "GND#1", None, None, None, None, None, None, "VIN (5V)", "3V3", "GND#2", None, "GPIO39 (VN)"]
uno_right = ["GPIO17", "GPIO16", "GPIO23", "GPIO21", "GPIO22", None, "GPIO18", "GPIO19", None,
             "GPIO34", "GPIO35", "GPIO2 (LED)", "GND#3"]
up, uh = module(ux, ROW0, 190, "ESP32 DevKit V1", "ESP-WROOM-32 · 3.3 V logic", uno_left, uno_right,
                fill="#eef3fb", head="#163a6b")

# ---------------- 2. UNO + HW-130 ----------------
def hw130_section():
    dx = 300
    st_left = ["EXT_PWR +", "EXT_PWR −", "Uno DC jack", "Uno 5V out", "M1", "M2", "M3", "M4"]
    st_right = ["D2 (RX)", "GND#b"]
    dp, dh = module(dx, ROW0, 150, "Uno + HW-130", "L293D shield on the Uno", st_left, st_right,
                    fill="#fbeeee", head="#8a1f1f")
    wire([dp["D2 (RX)"], up["GPIO25"]], COL["enc"])
    wire([dp["GND#b"], up["GND#1"]], COL["gnd"])
    mono((dp["D2 (RX)"][0] + up["GPIO25"][0]) / 2, dp["D2 (RX)"][1] - 7, "drive commands, 38400 baud", 10, "middle", "#5a6474")
    wire([dp["EXT_PWR +"], (240, dp["EXT_PWR +"][1])], COL["vbat"]); net(240, dp["EXT_PWR +"][1], "VBAT", COL["vbat"], "left")
    wire([dp["EXT_PWR −"], (256, dp["EXT_PWR −"][1]), (256, dp["EXT_PWR −"][1] + 6)], COL["gnd"]); gnd(256, dp["EXT_PWR −"][1] + 6)
    x, y = dp["Uno DC jack"]
    wire([(x, y), (226, y)], COL["vbat"]); net(226, y, "VBAT", COL["vbat"], "left")
    x, y = dp["Uno 5V out"]
    wire([(x, y), (240, y)], COL["5v"]); net(240, y, "+5V", COL["5v"], "left")
    for pin in ("M1", "M2", "M3", "M4"):
        x, y = dp[pin]
        wire([(x, y), (240, y)], COL["motor"]); net(240, y, pin, COL["motor"], "left")
    mono(dx + 75, ROW0 + dh + 18, "REMOVE the PWR jumper on the shield.", 10, "middle", "#d6452f", "700")
    mono(dx + 75, ROW0 + dh + 31, "Each M terminal = 2 screw terminals", 10, "middle", "#5a6474")
    # four motors, each on its own channel
    text(60, 815, "Each motor has its own channel on the HW-130", 11, "start", "700", "#6b4a2b")
    for i, (pin, name) in enumerate((("M1", "left front"), ("M2", "left rear"),
                                     ("M3", "right front"), ("M4", "right rear"))):
        cx = 120 + (i % 2) * 230
        cy = 880 + (i // 2) * 150
        out.append(f'<circle cx="{cx}" cy="{cy}" r="28" fill="#fff" stroke="#6b4a2b" stroke-width="2"/>')
        text(cx, cy + 7, "M", 20, "middle", "700", "#6b4a2b")
        text(cx, cy + 48, name, 10.5, "middle", "normal", "#5a6474")
        wire([(cx + 28, cy - 8), (cx + 70, cy - 8)], COL["motor"])
        wire([(cx + 28, cy + 8), (cx + 70, cy + 8)], COL["motor"], dash="7 4")
        wire([(cx + 70, cy - 8), (cx + 70, cy + 8)], COL["motor"])
        wire([(cx + 70, cy), (cx + 86, cy)], COL["motor"]); net(cx + 86, cy, pin, COL["motor"])
    text(60, 1160, "TT gear motors (3-6 V). A motor spins the wrong way? Swap its two wires,", 10.5, "start", "normal", "#5a6474")
    text(60, 1175, "or set REVERSED[] in motor_controller_uno.ino. Slower motor? Raise its TRIM[].", 10.5, "start", "normal", "#5a6474")


def l298n_section():
    # ---------------- 2. L298N ----------------
    dx = 300
    drv_left = ["+12V", "GND#a", "5V", None, "OUT1", "OUT2", "OUT3", "OUT4"]
    drv_right = ["ENA", "IN1", "IN2", "ENB", "IN3", "IN4", "GND#b"]
    dp, dh = module(dx, ROW0, 150, "L298N", "dual H-bridge driver", drv_left, drv_right,
                    fill="#fbeeee", head="#8a1f1f")
    for a, b, c in (("ENA", "GPIO25", COL["pwm"]), ("IN1", "GPIO26", COL["dir"]), ("IN2", "GPIO27", COL["dir"]),
                    ("ENB", "GPIO13", COL["pwm"]), ("IN3", "GPIO33", COL["dir"]), ("IN4", "GPIO32", COL["dir"]),
                    ("GND#b", "GND#1", COL["gnd"])):
        wire([dp[a], up[b]], c)
    wire([dp["+12V"], (240, dp["+12V"][1])], COL["vbat"]); net(240, dp["+12V"][1], "VBAT", COL["vbat"], "left")
    wire([dp["GND#a"], (256, dp["GND#a"][1]), (256, dp["GND#a"][1] + 6)], COL["gnd"]); gnd(256, dp["GND#a"][1] + 6)
    x, y = dp["5V"]
    mono(x - 6, y + 4, "not used", 10, "end", "#5a6474")
    for pin, lab in (("OUT1", "MOT_L+"), ("OUT2", "MOT_L−"), ("OUT3", "MOT_R+"), ("OUT4", "MOT_R−")):
        x, y = dp[pin]
        wire([(x, y), (240, y)], COL["motor"]); net(240, y, lab, COL["motor"], "left")
    mono(dx + 75, ROW0 + dh + 18, "REMOVE the ENA/ENB jumpers.", 10, "middle", "#d6452f", "700")
    mono(dx + 75, ROW0 + dh + 31, "'12V' terminal is fine at 7.4 V", 10, "middle", "#5a6474")


    def motor_pair(y, side, plus, minus):
        """Two motors of one side wired in parallel."""
        text(60, y - 10, f"{side} side - front + rear motors in parallel", 11, "start", "700", "#6b4a2b")
        bus_p, bus_m = 330, 350
        for i, name in enumerate(("front", "rear")):
            cx, cy = 130 + i * 120, y + 55
            out.append(f'<circle cx="{cx}" cy="{cy}" r="28" fill="#fff" stroke="#6b4a2b" stroke-width="2"/>')
            text(cx, cy + 7, "M", 20, "middle", "700", "#6b4a2b")
            text(cx - 34, cy + 4, f"{side[0]}-{name}", 10.5, "end", "normal", "#5a6474")
            # top terminal -> + bus, bottom terminal -> - bus
            wire([(cx, cy - 28), (cx, y + 10), (bus_p, y + 10)], COL["motor"])
            wire([(cx, cy + 28), (cx, y + 105), (bus_m, y + 105)], COL["motor"], dash="7 4")
            if i:
                dot(cx, y + 10, COL["motor"]); dot(cx, y + 105, COL["motor"])
        wire([(bus_p, y + 10), (390, y + 10)], COL["motor"]); net(390, y + 10, plus, COL["motor"])
        wire([(bus_m, y + 105), (390, y + 105)], COL["motor"], dash="7 4"); net(390, y + 105, minus, COL["motor"])


    motor_pair(820, "LEFT", "MOT_L+", "MOT_L−")
    motor_pair(1000, "RIGHT", "MOT_R+", "MOT_R−")
    text(60, 1160, "TT gear motors (3-6 V). If one motor of a pair spins the wrong way,", 10.5, "start", "normal", "#5a6474")
    text(60, 1175, "swap ITS two wires. If a whole side is backwards, set *_REVERSED in the code.", 10.5, "start", "normal", "#5a6474")



hw130_section() if HW130 else l298n_section()

# ESP32 power pins
wire([up["VIN (5V)"], (up["VIN (5V)"][0] - 34, up["VIN (5V)"][1])], COL["5v"])
net(up["VIN (5V)"][0] - 34, up["VIN (5V)"][1], "+5V", COL["5v"], "left")
wire([up["3V3"], (up["3V3"][0] - 34, up["3V3"][1])], COL["3v3"])
net(up["3V3"][0] - 34, up["3V3"][1], "+3V3", COL["3v3"], "left")
wire([up["GPIO39 (VN)"], (up["GPIO39 (VN)"][0] - 34, up["GPIO39 (VN)"][1])], COL["sensor"])
net(up["GPIO39 (VN)"][0] - 34, up["GPIO39 (VN)"][1], "VSENSE", COL["sensor"], "left")
x, y = up["GND#3"]
wire([(x, y), (x + 26, y), (x + 26, y + 4)], COL["gnd"]); gnd(x + 26, y + 4)
x, y = up["GPIO2 (LED)"]
mono(x + 8, y + 4, "on-board LED", 10, "start", "#5a6474")
x, y = up["GND#2"]
wire([(x, y), (x - 24, y), (x - 24, y + 4)], COL["gnd"]); gnd(x - 24, y + 4)
mono(ux + 95, ROW0 + uh + 18, "GPIO34/35: optional LM393 wheel-speed sensors", 10, "middle", "#5a6474")
mono(ux + 95, ROW0 + uh + 31, "(power them from 3V3; set USE_WHEEL_SENSORS)", 10, "middle", "#5a6474")

# Uno right side -> net labels
right_nets = [("GPIO17", "TRIG", COL["sensor"]), ("GPIO16", "ECHO_3V3", COL["sensor"]),
              ("GPIO23", "SERVO", COL["srv"]), ("GPIO21", "SDA", COL["i2c"]), ("GPIO22", "SCL", COL["i2c"]),
              ("GPIO18", "IR_L", COL["dir"]), ("GPIO19", "IR_R", COL["dir"]),
              ("GPIO34", "WHEEL_L", COL["pwm"]), ("GPIO35", "WHEEL_R", COL["pwm"])]
for pin, lab, c in right_nets:
    x, y = up[pin]
    wire([(x, y), (x + 60, y)], c); net(x + 60, y, lab, c)

# support parts: battery sense + C1
SY = 1035
text(590, SY - 18, "SUPPORT PARTS (connect by the labels)", 11, "start", "700", "#6b7685")
cx = 640
net(cx, SY + 8, "VBAT", COL["vbat"])
wire([(cx, SY + 8), (cx, SY + 20)], COL["vbat"])
resistor_v(cx, SY + 20, 56, "R3", "100k", COL["vbat"], "left")
dot(cx, SY + 76, COL["sensor"])
wire([(cx, SY + 76), (cx + 30, SY + 76)], COL["sensor"]); net(cx + 30, SY + 76, "VSENSE", COL["sensor"])
resistor_v(cx, SY + 76, 56, "R4", "33k", COL["gnd"], "left")
wire([(cx, SY + 132), (cx, SY + 136)], COL["gnd"]); gnd(cx, SY + 136)
mono(cx - 30, SY + 165, "battery sense (GPIO39)", 10, "start", "#5a6474")
for i, (lab, val, nn, c) in enumerate((("C1", "470µF", "+5V", COL["5v"]), ("C2", "100µF", "VBAT", COL["vbat"]))):
    cx = 840 + i * 90
    net(cx, SY + 8, nn, c)
    wire([(cx, SY + 8), (cx, SY + 30)], c)
    cap_v(cx, SY + 30, lab, "", c)
    mono(cx + 16, SY + 57, val, 10.5)
mono(810, SY + 165, "C1 near servo · C2 at " + ("HW-130 EXT_PWR" if HW130 else "L298N"), 10, "start", "#5a6474")

# ---------------- 4. SENSORS ----------------
SX, GAP = 1500, 26


def sensor(y, title, sub, pins, fill="#f4f6f9", head="#2a3342"):
    """pins: list of (pin_name, net_label or None for GND, colour)."""
    p, h = module(SX, y, 190, title, sub, [n for n, _, _ in pins], [], fill=fill, head=head, gap=GAP)
    for name, lab, c in pins:
        x, yy = p[name]
        if lab is None:
            wire([(x, yy), (x - 16, yy), (x - 16, yy + 4)], COL["gnd"]); gnd(x - 16, yy + 4)
        else:
            wire([(x, yy), (x - 36, yy)], c); net(x - 36, yy, lab, c, "left")
    return p, h


y = 122
p, h = module(SX, y, 190, "HC-SR04", "on the servo · 5 V", ["VCC", "TRIG", "GND", "ECHO"], [], gap=GAP)
x, yy = p["VCC"]; wire([(x, yy), (x - 36, yy)], COL["5v"]); net(x - 36, yy, "+5V", COL["5v"], "left")
x, yy = p["TRIG"]; wire([(x, yy), (x - 36, yy)], COL["sensor"]); net(x - 36, yy, "TRIG", COL["sensor"], "left")
x, yy = p["GND"]; wire([(x, yy), (x - 16, yy), (x - 16, yy + 4)], COL["gnd"]); gnd(x - 16, yy + 4)
x, yy = p["ECHO"]
nx = 1380
L.resistor_h(nx, yy, x - nx, "R1", "1k", COL["sensor"])
dot(nx, yy, COL["sensor"])
wire([(nx, yy), (1260, yy)], COL["sensor"]); net(1260, yy, "ECHO_3V3", COL["sensor"], "left")
resistor_v(nx, yy, 50, "R2", "2k", COL["gnd"], "right")
wire([(nx, yy + 50), (nx, yy + 54)], COL["gnd"]); gnd(nx, yy + 54)
y += h + 12
p, h = sensor(y, "Servo (SG90/MG90)", "sweeps the HC-SR04", [("SIG", "SERVO", COL["srv"]),
              ("+5V", "+5V", COL["5v"]), ("GND", None, None)], fill="#fdf6ec", head="#a35b00")
y += h + 12
p, h = sensor(y, "MPU6050 (recommended)", "GY-521 · flat at robot centre", [("VCC", "+3V3", COL["3v3"]),
              ("SCL", "SCL", COL["i2c"]), ("SDA", "SDA", COL["i2c"]), ("GND", None, None)],
              fill="#f2f7ef", head="#356b2b")
y += h + 12
for i, t in enumerate(("ECHO is 5 V: R1/R2 divide it to 3.3 V.", "Never wire ECHO straight to the ESP32.")):
    mono(1130, y + 6 + i * 13, t, 10, "start", "#d6452f")
y += 40
p, h = sensor(y, "IR sensor LEFT", "front-left · LOW = obstacle", [("OUT", "IR_L", COL["dir"]),
              ("VCC", "+3V3", COL["3v3"]), ("GND", None, None)])
y += h + 12
p, h = sensor(y, "IR sensor RIGHT", "front-right · LOW = obstacle", [("OUT", "IR_R", COL["dir"]),
              ("VCC", "+3V3", COL["3v3"]), ("GND", None, None)])

# legend
lx, ly = 1130, 1150
items = [("VBAT 7.4 V", COL["vbat"]), ("+5 V", COL["5v"]), ("+3.3 V", COL["3v3"]), ("GND", COL["gnd"]),
         ("PWM", COL["pwm"]), ("dir / IR", COL["dir"]), ("servo", COL["srv"]),
         ("sonar", COL["sensor"]), ("I²C", COL["i2c"]), ("motor", COL["motor"])]
for i, (n, c) in enumerate(items):
    xx = 1130 + (i % 5) * 112
    yy = 1150 + (i // 5) * 18
    out.append(f'<line x1="{xx}" y1="{yy - 4}" x2="{xx + 22}" y2="{yy - 4}" stroke="{c}" stroke-width="3"/>')
    mono(xx + 28, yy, n, 10.5)

name = "gridmap_circuit.svg" if HW130 else "gridmap_circuit_l298n.svg"
L.save(os.path.join(os.path.dirname(os.path.abspath(__file__)), name))
print("wrote", name)
