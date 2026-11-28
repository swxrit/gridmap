# GRIDMAP: parts list (ESP32, 4WD)

Reference designators (R1, C1, …) match `gridmap_circuit.png`. Layout: `gridmap_chassis.png`.

| # | Part | Qty | Status / notes |
|---|------|-----|-------|
| 1 | **ESP32 DevKit V1** (ESP-WROOM-32, 30-pin) | 1 | have |
| 2 | **Arduino Uno + HW-130 (L293D) motor shield** | 1 each | have. The Uno only drives the motors, on commands from the ESP32. **Remove the shield's PWR jumper** |
| 2b | *Alternative:* L298N module | 1 | If you buy one, you can drop the Uno: set `MOTOR_DRIVER_HW130 0`, use `gridmap_circuit_l298n.png` |
| 3 | TT gear motors (3–6 V) + wheels | 4 | have. One per HW-130 channel: LF→M1, LR→M2, RF→M3, RR→M4 |
| 4 | 4WD chassis plates, standoffs, screws | 1 set | have |
| 5 | **HC-SR04** ultrasonic sensor | 1 | have (4). Only one is needed, on the servo |
| 6 | **SG90 / MG90** servo + small bracket for the HC-SR04 | 1 | have |
| 7 | IR obstacle sensor modules (FC-51 type) | 2 | have. Front-left and front-right |
| 8 | **MPU6050 (GY-521)** gyro | 1 | **buy, strongly recommended**: without it the map smears (see README) |
| 9 | 18650 Li-ion cells (3.7 V each) | 2 | have. **Test them first** (`POWER.md`); replace if they sag |
| 10 | 2-cell 18650 holder, **cells in series** (7.4 V) | 1 | have. One cell is not enough: the Uno needs ≥ ~7 V |
| 11 | *Optional later:* buck converter LM2596 | 1 | Not needed now: the Uno's regulator makes the 5 V. Add one only if the Uno gets hot or resets |
| 12 | SPST power switch | 1 | SW1 |
| 13 | Resistors 1 kΩ (R1), 2 kΩ (R2) | 1 each | HC-SR04 ECHO divider (5 V → 3.3 V). 2 kΩ = two 1 kΩ in series |
| 14 | Resistors 100 kΩ (R3), 33 kΩ (R4) | 1 each | Battery voltage sense into GPIO39 |
| 15 | Capacitor 470 µF 16 V (C1) | 1 | On +5 V near the servo |
| 16 | Capacitor 100 µF 16 V (C2) | 1 | On VBAT at the HW-130's EXT_PWR terminal |
| 17 | Half breadboard + jumper wires (M-M, M-F) | 1 set | |
| 18 | *Optional:* LM393 wheel-speed sensors + 20-slot encoder discs | 2 | GPIO34/35, set `USE_WHEEL_SENSORS = true` |

## Assembly order

1. **Lower deck:** mount the 4 motors at the corners, wheels on, then the battery holder in the
   middle, the Uno with the HW-130 plugged on top at the rear, switch at the side.
2. **Upper deck:** servo at the front-centre with the HC-SR04 on its horn, IR sensors at the
   front corners angled ~30° outward, MPU6050 flat at the centre, ESP32 behind it (USB to the
   rear), breadboard at the back.
3. **Power:** battery + → SW1 → (a) HW-130 EXT_PWR "+M" and (b) the Uno's barrel jack
   (or VIN pin). Battery − → EXT_PWR GND and Uno GND.
4. **Motors:** left front → M1, left rear → M2, right front → M3, right rear → M4 on the HW-130.
   Battery + → HW-130 EXT_PWR "+M", battery − → EXT_PWR "GND". **Take the PWR jumper off.**
   Battery also → the Uno's DC barrel jack (powers the Uno separately from the motors).
5. **Link:** ESP32 GPIO25 → Uno D2 (the shield leaves D2 free), ESP32 GND → Uno GND. That's it:
   two wires. Upload `firmware/motor_controller_uno` to the Uno first and test it from the
   Serial Monitor (`D,150,150` then `S`).
6. **5 V rail:** Uno **5V** pin → ESP32 **VIN**, servo red wire, HC-SR04 VCC. All grounds together.
7. **Sonar:** VCC +5 V, TRIG→GPIO17, ECHO→**R1 1 kΩ**→GPIO16, **R2 2 kΩ** from GPIO16 to GND.
8. **Servo:** signal→GPIO23, red +5 V, brown GND, C1 across +5 V/GND.
9. **IR sensors:** OUT→GPIO18 (left) / GPIO19 (right), VCC→**3V3**, GND.
10. **MPU6050:** VCC→3V3, GND, SDA→GPIO21, SCL→GPIO22.
11. **Battery sense:** VBAT→R3 100 kΩ→GPIO39→R4 33 kΩ→GND.

Before the first power-on, check with a multimeter that there is **no short** between +5 V and
GND, or between VBAT and GND.
