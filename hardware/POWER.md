# Powering the ESP32 4WD robot (and why it was slow last time)

## What probably went wrong last time

Slow motors, and some wheels faster than others, almost always come from one of these:

1. **The cells can't deliver the current.** "UltraFire 5800 mAh" is not a real
   capacity: no 18650 cell holds more than about 3600 mAh. Independent tests of
   UltraFire cells labelled 5000–6000 mAh measured roughly 800–2000 mAh. They also
   have high internal resistance, so when four motors pull current the voltage
   **sags** and the motors slow down. Different cells sag differently, which makes
   wheel speeds uneven.
2. **Too few cells.** One 18650 (3.7 V) is not enough. The motor driver itself drops
   about 2 V, so a single cell leaves the motors with almost nothing.
3. **The motor driver's voltage drop.** The L293D chips on the HW-130 (like an L298N)
   eat roughly 1.5–2.5 V. With 2 cells (7.4 V) the motors get about 5–6 V. That's right
   for TT motors, but only if the cells don't sag.
4. **Normal motor differences.** No two TT motors are identical. That's what
   `LEFT_TRIM` / `RIGHT_TRIM` in the ESP32 code are for.

## Test your cells first (5 minutes, needs a multimeter)

1. Charge all cells fully and leave them for an hour. Each should read **4.1–4.2 V**.
   Throw away any cell below 3.0 V, or one that gets hot while charging.
2. Put 2 cells in the holder, connect the robot, and lift the wheels off the table.
3. Measure the battery while all 4 motors run at full speed (press W in the dashboard):
   - **7.0 V or more**: good, the cells are fine for this robot.
   - **6.0–7.0 V**: weak. It will work, but slowly, and slower as the battery drains.
   - **Below 6 V**: the cells are the problem. Replace them.

   (The dashboard's battery reading shows the same number once R3/R4 are wired.)

## Recommended setup

| Part | Use |
|---|---|
| **2 × 18650 in series (2S, 7.4 V)** | Main battery. Use 2 cells of the same brand, age and charge. |
| Better cells, if yours fail the test | Genuine Samsung 25R / 30Q, LG HG2, Sony/Murata VTC5/VTC6 or Molicel P26A from a trustworthy shop. Rated 15–20 A, so they won't sag. Or a **2S LiPo pack (1000–2200 mAh)** from an RC shop, which is excellent for motors. |
| HW-130 EXT_PWR terminal ← battery (PWR jumper OFF) | Motors |
| Uno barrel jack ← battery; **Uno 5V pin** → +5 V rail | ESP32 **VIN**, servo, HC-SR04 (no buck converter needed) |
| ESP32 **3V3** pin | MPU6050, IR sensors (light loads) |
| 470 µF capacitor on +5 V | Stops the ESP32 resetting when the servo moves |
| One common ground | Battery −, HW-130 GND, Uno GND, ESP32 GND, all sensors |

**Don't use 3 cells (11.1 V) with TT motors at full PWM.** That pushes about 9 V
into 3–6 V motors. If you do use 3S, set `MAX_PWM = 160` in the ESP32 code.

## Today, for the demo

- **Laptop USB → ESP32** is fine for power while you test on the desk (data still goes over Wi-Fi).
- **The battery must still power the motors** through the HW-130. USB can't run motors.
- Connect the battery's − to the ESP32's GND (common ground), or nothing works.
- **Add the 470 µF capacitor across the +5 V rail near the servo.** Servo current spikes can
  otherwise dip the 5 V and reset the ESP32.
- The Uno's regulator is small: if it gets too hot to touch, or the ESP32 keeps resetting,
  that's the moment to add a buck converter (LM2596 set to 5.0 V) for the +5 V rail.

## Safety with cheap Li-ion cells

- Never charge them unattended, and never leave them charging overnight.
- Don't mix old and new cells, or cells at different charge levels, in series.
- Stop when the battery reads **6.6 V** (3.3 V per cell). The ESP32 code stops the motors
  automatically, and the dashboard shows the battery level.
- A dented, hot or swollen cell goes in the e-waste, not the robot.
