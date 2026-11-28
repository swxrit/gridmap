# GRIDMAP: an ultrasonic mapping robot with a database backend

GRIDMAP is a small robot that sweeps an ultrasonic sensor back and forth and
builds a **map of a room** (an *occupancy grid*). It then uses that map to work
out **where it is** (*Monte Carlo Localization*, a particle filter). Every
reading the robot takes is stored in a **SQLite database**, so any map can be
rebuilt, compared and analysed with SQL.

```
 ESP32 robot  ──Wi-Fi (UDP/JSON)──►  Python mapping server  ──►  SQLite database
 (sonar, encoders, gyro, motors) ◄──drive commands──   │
                                                       └──►  live dashboard in your browser
```

**You can run the whole software without any hardware**, because a built-in
simulator behaves like the real robot (noisy sonar, drifting wheels).

## The robot running

<img src="docs/media/robot_photo.jpg" alt="The finished GRIDMAP robot" width="300">

- [Video of the real robot driving](docs/media/robot_running.mp4) (29 s, no sound)
- [Video of the simulator mapping a room](docs/gridmap_demo.mp4) (78 s, no sound)
- [Project report (PDF)](docs/GRIDMAP_Report.pdf)

## The robot as built (November 2026)

The final robot uses an **ESP32-CAM** (camera switched off) instead of the
ESP32 DevKit V1 the guides in `hardware/` were first drawn for. Set
`BOARD_ESP32_CAM 1` at the top of `firmware/gridmap_esp32/gridmap_esp32.ino`
(it is already set) and build it as "ESP32 Dev Module" with PSRAM *Disabled*
and Flash Mode *DIO*.

| ESP32-CAM pin | Goes to |
|---|---|
| 5V / GND | the hub's 5 V and ground (from the ESP32 battery, through the second Uno) |
| IO13 | motor Uno, SER1 S pin (drive commands, 38400 baud) |
| IO14 | servo signal |
| IO2 | HC-SR04 TRIG |
| IO15 | HC-SR04 ECHO, through a 10k / 10k divider |
| IO12 | leave empty (it sets the flash voltage at power-on) |

The motors and servo run from one 2-cell battery, the ESP32 and sensor from
another. Wi-Fi details go in `WIFI_SSID` / `WIFI_PASSWORD` in the firmware
(they are blanked out in this copy). A phone hotspot must be on 2.4 GHz.

On the laptop, `robot_calibration.json` holds the speeds measured on the real
robot; the app works out the robot's position from them and runs auto-explore
in short stop-and-go hops (`gridmap/realdrive.py`).

---

## 1. What's in the folder

```
gridmap/
├── gridmap/                  the Python software
│   ├── occupancy_grid.py     the map + sonar sensor model           (mapping)
│   ├── particle_filter.py    Monte Carlo Localization               (localization)
│   ├── mapper.py             combines the two
│   ├── simulator.py          a virtual robot + room for testing
│   ├── planner.py            frontier exploration + Dijkstra/A* path planning
│   ├── explorer.py           simple "wander and avoid" (used before localization locks)
│   ├── schema.sql            database tables, triggers, views       (DBMS)
│   ├── database.py           all database reads/writes
│   ├── app.py, server.py     runs everything + the mission console
│   ├── web/index.html        the mission console (live dashboard)
│   └── __main__.py           the commands you type
├── firmware/gridmap_esp32/   Arduino code for the ESP32 4WD robot (Wi-Fi)
├── firmware/motor_controller_uno/  Uno + HW-130 motor shield: drives the 4 motors
├── hardware/                 wiring diagram, chassis layout, parts list, POWER.md
├── docs/                     demo video, console screenshots, results
├── sql/analytics_queries.sql 14 ready-made SQL queries for your report
├── tools/fake_robot.py       pretends to be the ESP32 over Wi-Fi (for testing)
└── tests/                    automated tests
```

---

## 2. Quick start, no hardware (10 minutes)

**Step 1: install Python 3.9 or newer** from python.org. On Windows, tick
**"Add Python to PATH"** in the installer.

**Step 2: open a terminal in this folder.**
Windows: open the `gridmap` folder in File Explorer, click the address bar, type `cmd`, press Enter.
Mac: right-click the folder → *New Terminal at Folder*.

**Step 3: install the two libraries:**
```
pip install -r requirements.txt
```

**Step 4: start the simulator:**
```
python -m gridmap sim
```
Your browser opens `http://localhost:8000`. Click **Start auto-explore** and
watch the map build. You can also drive yourself with **W A S D** or the arrow keys.

**Step 5: save the map.** Type a name and click **Save to DB**.
Press **Ctrl+C** in the terminal to stop (the map is also auto-saved).

**Step 6: list what's in the database:**
```
python -m gridmap list
```

**Step 7: localization demo.** Take the map id from step 6 (say it's 2):
```
python -m gridmap localize --map 2 --sim --auto
```
The robot starts somewhere unknown. The purple dots (particles) are guesses
of where it might be; within a few seconds they collapse onto the true pose
(green circle). Click **Kidnap robot** to teleport it and watch it recover.

### All commands

| Command | What it does |
|---|---|
| `python -m gridmap sim` | map the simulated room, live dashboard |
| `python -m gridmap sim --speed 3` | same, 3× faster |
| `python -m gridmap robot` | map with the **real** robot |
| `python -m gridmap localize --map 2` | localize the real robot on saved map 2 (add `--sim` for the simulator) |
| `python -m gridmap benchmark` | full simulated exploration in ~3 seconds, prints accuracy numbers (add `--verbose` to see every planning decision) |
| `python -m gridmap replay --session 1 --png out.png` | rebuild a map **purely from the database** |
| `python -m gridmap list` | sessions and saved maps |
| `python -m gridmap export --map 2 map.png` | save a map as an image |
| `python -m gridmap sql "SELECT * FROM v_session_summary"` | run any SQL |

Add `--slam` to `sim`, `robot`, `benchmark` or `replay` to let the particle
filter correct the pose *while* mapping (see section 7 for when this helps).


### The mission console

What opens at `http://localhost:8000` while the robot runs:

* **Tactical plot:** the map as it builds, the robot's track, range rings, the latest sonar
  ping, and (localization) the particle cloud. Hover for coordinates and cell probability.
* **Sonar PPI:** a radar-style scope in the robot's frame. The beam follows the real servo
  angle, and returns fade over 5 seconds.
* **Own ship / power & link:** pose, heading, speed, uncertainty, battery, Wi-Fi signal,
  sensor rate, live drive command.
* **Database:** live row counts and query time from the SQLite file.
* **Strip charts + event log:** area mapped, pose error (or uncertainty), sonar rate, and
  timestamped events (map saved, obstacle, kidnap, localization lock / loss).
* **Controls:** auto-explore, halt, save map, export PNG, kidnap test (simulator), re-localize,
  plus W A S D to drive.

`docs/gridmap_demo.mp4` is an 83-second walkthrough of all of this.

---

## 3. Results (simulator, 5-minute runs)

`python -m gridmap benchmark --seed N` for N = 1…5, in a 6 m × 4.5 m room
with internal walls, a table, a pillar and a cupboard:

| Metric | Median | Range |
|---|---|---|
| Wall coverage (real walls that appear on the map, ±10 cm) | 91 % | 62 – 94 % |
| Wall precision (mapped walls that are real, ±10 cm) | 77 % | 44 – 81 % |
| Time to explore the room and return to base | 189 s | 142 – 244 s |
| Pose error (RMSE) | 5.0 cm | 3.2 – 35 cm |

Exploration is **frontier-based**: the robot finds the edges between known and unknown
space, picks the best one by true travel distance (Dijkstra) and size, plans an **A\*** route
around walls inflated by its radius, follows it, and returns to base when nothing useful is
left. The earlier random "wander and avoid" behaviour reached only 80 % coverage in 5 minutes.
| Rebuilt map from DB vs. live map | identical (0 cells differ) | |

**Localization** (start pose unknown, 1500 particles): the robot localized to
within 25 cm / 15° in **7 of 8** random starts, most within about 15 seconds.
The typical failure is locking onto the 180°-rotated pose: rectangular rooms
are nearly symmetric, and that is a real limitation of a single sonar.

These runs use a simulated robot whose odometry is as good as a gyro + calibrated
wheels. The worst run (59 % coverage) had the most drift (22 cm): **odometry quality
matters more than anything else.** With TT motors and no encoders, the gyro is what
provides that quality. In tests, position from motor commands alone gave only 30 %
wall coverage; adding an MPU6050 brought it to 82 %
(`docs/map_with_vs_without_encoders.png`).

---

## 4. Building the hardware

* **Chassis layout:** `hardware/gridmap_chassis.png` (two decks: motors + battery + Uno/HW-130
  below, ESP32 + sensors on top)
* **Circuit:** `hardware/gridmap_circuit.png` (vector version: `.svg`)

**How the motors are driven.** The ESP32 can't power motors directly. Its pins give a few
milliamps at 3.3 V. Your **HW-130 (L293D) shield** does the heavy lifting, but it is built
for a 5 V Arduino, so it sits on an **Arduino Uno that acts as the motor controller**. The
ESP32 (Wi-Fi, sonar, gyro, mapping) sends it lines like `D,150,150` over **one wire**
(GPIO25 → Uno D2) plus GND, about 7 times a second. If they stop, the Uno stops the motors
within 0.5 s. Each motor has its own channel, so each wheel can be trimmed separately.
The **servo needs no driver**: it takes a 50 Hz signal straight from GPIO23.

**Power without a buck converter.** The Uno has a 5 V regulator built in (that's why your
Arduino-only robots never needed one), while the ESP32 board only makes 3.3 V. So the 2-cell
battery (7.4 V, cells in series) feeds the HW-130 motors and the Uno's barrel jack, and the
**Uno's 5V pin powers the ESP32 (VIN), the servo and the ultrasonic sensor**.

*If you later buy an L298N:* set `MOTOR_DRIVER_HW130 0` in `gridmap_esp32.ino`, drop the
Uno, and wire it as `hardware/gridmap_circuit_l298n.png` / `gridmap_chassis_l298n.png`.
* **Parts list and assembly order:** `hardware/BOM.md`
* **Power (read before buying cells):** `hardware/POWER.md`

Four things that will damage parts or stop it working if you skip them:
1. Two cells **in series** (7.4 V). One 3.7 V cell can't run the Uno or the motors.
2. HC-SR04 **ECHO is 5 V**: always go through the 1 k / 2 k divider into GPIO16.
3. All grounds must be connected together.
4. Remove the HW-130's **PWR jumper** and power the Uno through its own barrel jack, so motor
   noise can't reset it. (L298N option: remove its ENA/ENB jumpers instead.)

Mounting tips: sensor on the servo horn pointing straight ahead when the
servo is centred; servo at the front-centre of the robot; MPU6050 flat
and level near the middle.

---

## 5. Firmware: flashing and calibration

### Flash the Uno motor controller (once)
1. Plug the HW-130 onto the Uno. In the Arduino IDE: *Library Manager* → install
   **Adafruit Motor Shield library** (the V1 one, "AFMotor").
2. Open `firmware/motor_controller_uno/motor_controller_uno.ino`, board **Arduino Uno**, upload.
3. With the battery connected and wheels lifted, open the Serial Monitor (115200, "Newline")
   and type `D,150,150` (all forward), `D,-150,150` (turn left), `S` (stop). Fix any motor that
   spins backwards with `REVERSED[]` in that file.

### Flash the ESP32
1. Install the **Arduino IDE** (arduino.cc).
2. *File → Preferences → Additional boards manager URLs*, add
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. *Tools → Board → Boards Manager*, install **esp32 by Espressif Systems**.
4. *Sketch → Include Library → Manage Libraries*, install **ESP32Servo** (by Kevin Harrington).
5. Open `firmware/gridmap_esp32/gridmap_esp32.ino`, fill in `WIFI_SSID` and `WIFI_PASSWORD`.
6. *Tools → Board*: **ESP32 Dev Module**. Pick the COM port, click Upload.
   (If uploading hangs at "Connecting…", hold the **BOOT** button on the board.)
7. *Tools → Serial Monitor* at **115200** baud shows the robot's IP address.

The firmware was compile-tested against ESP32 Arduino core 3.0.7 and ESP32Servo 3.2.1.

### Wi-Fi tip
College and office Wi-Fi usually **blocks devices from talking to each
other**. Use a **phone hotspot** and connect both the laptop and the robot to
it. On Windows, allow Python through the firewall when asked (tick **Private
networks**), otherwise the robot's packets are silently dropped.

### Calibration (do it once, takes about 15 minutes)
Edit the constants at the top of the `.ino`, upload again.

| Check | How | Fix |
|---|---|---|
| Wheels spin the right way | Uno Serial Monitor `D,150,150`, then `python -m gridmap robot` + **W**, wheels lifted | one wheel → `REVERSED[]` in `motor_controller_uno.ino` (or swap its two wires); a whole side → `LEFT_REVERSED` / `RIGHT_REVERSED` in the ESP32 code |
| Drives straight | drive 2 m with **W** | curves right → raise `TRIM[]` of the right motors (10–20) in `motor_controller_uno.ino`; curves left → the left motors |
| Speed | hold **W** for exactly 2 s at full speed, measure the distance | `VMAX_MPS` = distance ÷ 2 |
| Turning (no gyro) | hold **D** until the console heading has changed 90°, see how far it really turned | real 60° → `TURN_SLIP` × 60/90 |
| Heading (with gyro) | turn the robot by hand 90° left; heading should go up by ~90° | wrong sign → `GYRO_SIGN = -1`; serial says "No MPU6050" → check SDA/SCL |
| Sensor position | measure robot centre → sonar | `sensor_offset_x` in `gridmap/config.py` (metres) |
| Sensor aim | at "0" the sensor should look straight ahead | adjust `SERVO_TRIM_DEG` |
| Sweep direction | put a box on the robot's left: it should appear on the left of the map | `SERVO_REVERSED = true` |

Keep the robot **still for 2 seconds after switching on** (the LED blinks fast);
that's when the gyro calibrates.

### Test the network path without hardware
```
terminal 1:   python -m gridmap robot
terminal 2:   python tools/fake_robot.py
```
The fake robot speaks exactly the firmware's protocol, so if this works, only
the hardware is left to debug.

---

## 6. The database (DBMS part)

Everything lives in `gridmap.db` (SQLite, single file). Open it in the free
**DB Browser for SQLite** to look around, or use `python -m gridmap sql "..."`.

```mermaid
erDiagram
    ROBOTS ||--o{ SESSIONS : runs
    SESSIONS ||--o{ SONAR_READINGS : records
    SESSIONS ||--o{ POSES : tracks
    SESSIONS ||--o{ TELEMETRY : logs
    SESSIONS ||--o{ EVENTS : logs
    SESSIONS ||--o{ MAPS : produces
    MAPS ||--o{ MAP_CELLS : contains
    MAPS |o--o{ SESSIONS : "used by (localization)"

    ROBOTS { int robot_id PK
             text name UK
             text kind
             real wheel_base_m }
    SESSIONS { int session_id PK
               int robot_id FK
               text mode
               int base_map_id FK
               real resolution_m
               text started_at
               text ended_at }
    SONAR_READINGS { int reading_id PK
                     int session_id FK
                     int t_ms
                     real servo_rad
                     real range_m
                     real odom_x
                     real odom_y
                     real odom_theta }
    POSES { int pose_id PK
            int session_id FK
            int t_ms
            text source
            real x
            real y
            real theta }
    MAPS { int map_id PK
           int session_id FK
           text name }
    MAP_CELLS { int map_id PK
                int ix PK
                int iy PK
                real log_odds
                text state "generated" }
    TELEMETRY { int telemetry_id PK
                int session_id FK
                real battery_v
                int wifi_rssi_dbm }
    EVENTS { int event_id PK
             int session_id FK
             text kind
             text detail }
```

**DBMS concepts the project demonstrates** (all in `gridmap/schema.sql`):

| Concept | Where |
|---|---|
| Normalisation (3NF) | robot specs, run settings, raw data and derived maps in separate tables; map geometry stored once per session |
| Primary / foreign / composite keys | `map_cells` has a composite PK `(map_id, ix, iy)`, `WITHOUT ROWID` |
| Referential actions | `ON DELETE CASCADE` (session → readings), `ON DELETE RESTRICT` (can't delete a map a localization run used) |
| CHECK constraints | sensor ranges, angles, modes, "localization needs a map" |
| Generated column | `map_cells.state` is computed from `log_odds`, so it can never be inconsistent |
| Triggers | block data into an ended session; auto-log an event when a map is saved; a session can't be "un-ended" |
| Views | `v_session_summary`, `v_map_stats`, `v_distance_travelled`, `v_pose_error`, `v_latest_battery` |
| Window functions | `LAG()` for distance travelled, `RANK()` in the analytics queries |
| Transactions | sensor data is written in batches, one transaction every 0.5 s |
| Indexes | `(session_id, t_ms)` on every time-series table |
| Concurrency | WAL journal mode, so the dashboard reads while the robot writes |
| Sparse storage | only known cells are stored (≈12k of 57.6k cells) |
| Reproducibility | `replay` rebuilds any map from the raw readings: the raw table is the source of truth |

`sql/analytics_queries.sql` has 14 example queries (joins, subqueries, CTEs,
GROUP BY/HAVING, self-join map comparison, and two integrity demos that are
*supposed* to fail).

---

## 7. How the algorithms work (short version)

**Occupancy grid.** The room is cut into 5 cm squares. Each square stores the
*log-odds* that it's a wall, starting at 0 (unknown). For each sonar
reading at range *r*: squares inside the 20° cone closer than *r* get
"more likely free"; squares on the arc at *r* get "more likely wall",
weighted toward the beam centre because that's where echoes usually come from.
Log-odds make this plain addition. If there's no echo, only the first 1.2 m
is marked free, because sonar often misses walls hit at a shallow angle.

**Monte Carlo Localization.** 300–1500 guesses (particles) of the pose. When
the wheels move, every particle moves the same way plus random noise. When a
reading arrives, each particle casts 5 rays across the sonar cone on the map
and asks "would I have measured this range?". Particles that agree gain
weight, and unlikely ones are replaced by copies of likely ones. *Augmented
MCL* adds random particles when readings suddenly stop matching, which is
how it recovers from a kidnap or a wrong guess.

**`--slam` (pose correction while mapping).** In simulator tests with a badly
drifting gyro (0.23°/s), it cut pose error about 2× (1.2–6× across 4 runs).
With a well-calibrated gyro it made results *worse* (e.g. 7 cm → 31 cm),
because it compares readings against a map that is itself still rough. That
is why it's off by default. Try it only if your robot's map smears after a
few minutes and calibration doesn't fix it.

**Odometry.** Encoders give distance travelled, the gyro gives heading
(much better than wheel-based heading because wheels slip when turning).

---

## 8. Troubleshooting

| Problem | Likely cause |
|---|---|
| Dashboard says *robot offline* | robot and laptop on different networks, firewall, or college Wi-Fi isolation; use a phone hotspot |
| ESP32 resets when the servo moves | missing C1 470 µF on +5 V, weak battery, or the Uno regulator overheating |
| Map is a smeared mess | odometry: redo the calibration table above |
| Walls appear on the wrong side | `SERVO_REVERSED` |
| All readings are 3.0 m | ECHO not reaching GPIO16 (check the divider), or the sensor needs 5 V |
| Robot stops near walls by itself | that's the 15 cm safety stop in the firmware |
| `pip` not found | reinstall Python with "Add to PATH" ticked, or use `py -m pip` |

Run the tests any time: `python -m unittest discover tests`

---

## License

Copyright (C) 2026 Swarit Singh and contributors.

GRIDMAP is free software: you can redistribute it and/or modify it under the
terms of the GNU General Public License, version 3, as published by the Free
Software Foundation. It comes with no warranty. See [LICENSE](LICENSE) for the
full text.

This repository, including the project report in `docs/GRIDMAP_Report.pdf`, is
published so that the design is a matter of public record.
