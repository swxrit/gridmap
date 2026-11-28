/*
 * ===================================================================
 *  GRIDMAP robot firmware - ESP32 DevKit V1, 4WD
 * ===================================================================
 *  Motors: EITHER an Arduino Uno + HW-130 (L293D) shield that receives
 *  drive commands over one wire (MOTOR_DRIVER_HW130 = 1, default), OR an
 *  L298N wired straight to the ESP32 (MOTOR_DRIVER_HW130 = 0).
 *  Hardware: 4 TT gear motors (left pair / right pair),
 *  HC-SR04 on a servo, 2 IR obstacle sensors, optional MPU6050 gyro,
 *  optional LM393 wheel-speed sensors.
 *  Wiring: hardware/gridmap_simple_wiring.png (Uno + HW-130, the build we use)
 *
 *  What it does
 *   - sweeps the HC-SR04 from -90 to +90 degrees on the servo
 *   - estimates position (odometry):
 *       heading  : MPU6050 gyro if connected (auto-detected), else motor commands
 *       distance : wheel-speed sensors if USE_WHEEL_SENSORS, else motor commands
 *   - streams every reading + pose to the laptop over Wi-Fi (UDP / JSON)
 *   - drives the motors from the laptop's commands
 *   - safety: stops if commands stop (0.7 s), if anything is < 15 cm ahead,
 *     if an IR sensor triggers, or if the battery is too low
 *
 *  Arduino IDE: board "ESP32 Dev Module", library "ESP32Servo".
 *  ESP32-CAM instead of the DevKit: set BOARD_ESP32_CAM 1 below, and build as
 *  "ESP32 Dev Module" with PSRAM "Disabled" and Flash Mode "DIO" (the camera stays unused).
 *
 *  Packets to the laptop (one JSON object per UDP packet):
 *   {"k":"s","t":ms,"x":m,"y":m,"th":rad,"a":servo_rad,"r":range_m}
 *   {"k":"o","t":ms,"x":m,"y":m,"th":rad,"v":volts,"q":rssi,"b":stop,"f":flags}
 *      flags: 2 = gyro in use, 4 = wheel sensors in use, 8 = IR triggered
 *  Commands:  D,<left>,<right> (-255..255, repeat < 0.7 s) | S | W,<0|1>
 * =================================================================== */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>

// ======================= USER SETTINGS =============================
// Which ESP32 board is on the robot:
// 0 = ESP32 DevKit V1 (30 pins)
// 1 = AI-Thinker ESP32-CAM (camera unused). Its few free pins are used like this:
//       5V  <- hub 5V          GND  <- GND
//       IO13 -> Uno SER1 S (D10)   IO14 -> servo orange
//       IO2  -> HC-SR04 TRIG       IO15 <- HC-SR04 ECHO through the divider
//     Never feed power into the CAM's 3V3 or VCC pins (VCC is an OUTPUT).
//     Wire it with everything switched off: GND first, 5V last.
#ifndef BOARD_ESP32_CAM
#define BOARD_ESP32_CAM 1
#endif
// 1 = motors on an Arduino Uno + HW-130 shield (firmware/motor_controller_uno)
// 0 = motors on an L298N connected directly to the ESP32
#define MOTOR_DRIVER_HW130 1
const long UNO_LINK_BAUD = 38400;    // must match LINK_BAUD in motor_controller_uno.ino

// Two networks: tries the first, then the backup, alternating until one works.
// The laptop (and phone) must be on the SAME network. 2.4 GHz only.
const char* WIFI_SSID       = "YOUR_WIFI_NAME";
const char* WIFI_PASSWORD   = "YOUR_WIFI_PASSWORD";
const char* WIFI_SSID_2     = "YOUR_PHONE_HOTSPOT";          // "" = no backup network
const char* WIFI_PASSWORD_2 = "YOUR_WIFI_PASSWORD";
// Laptop IP, or "" to broadcast until the laptop answers (recommended).
// College Wi-Fi usually blocks device-to-device traffic: use a phone hotspot.
const char* SERVER_IP      = "";
const uint16_t SERVER_PORT = 4210;
const uint16_t LOCAL_PORT  = 4211;

const int   MAX_PWM        = 255;    // lower (e.g. 180) if the robot is too fast
const int   MIN_MOVE_PWM   = 70;     // below this the motors only hum
const int   LEFT_TRIM      = 0;      // robot curves left?  -> raise LEFT_TRIM
const int   RIGHT_TRIM     = 0;      // robot curves right? -> raise RIGHT_TRIM
const bool  LEFT_REVERSED  = false;  // a whole side spins backwards -> flip
const bool  RIGHT_REVERSED = false;

// Odometry from motor commands - MEASURE (README "Calibration")
const float VMAX_MPS  = 0.45;        // speed at PWM 255 on a full battery
const float TRACK_M   = 0.15;        // left wheel centre -> right wheel centre
const float TURN_SLIP = 0.55;        // 4WD skid: real turn / ideal turn

const bool  USE_WHEEL_SENSORS = false;   // LM393 slot sensors + 20-slot discs on 34/35
const float WHEEL_DIAMETER_M  = 0.065;
const int   SLOTS_PER_REV     = 20;
#if BOARD_ESP32_CAM
const bool  USE_IR_SENSORS    = false;   // the ESP32-CAM has no free pins for them
#else
const bool  USE_IR_SENSORS    = true;    // IR modules on 18/19, LOW = obstacle
#endif

const int   SERVO_TRIM_DEG = 0;      // + if the sensor points right of straight at "0"
const bool  SERVO_REVERSED = false;  // true if +angle turns the sensor RIGHT
const float GYRO_SIGN      = 1.0;    // -1 if the MPU6050 is upside down
const float LOW_BATTERY_V  = 6.6;    // 2S Li-ion = 3.3 V per cell
const bool  USE_BATTERY_SENSE = false;   // true only with the 100k/33k divider on GPIO39
// ===================================================================

// ------------------------- pin map ---------------------------------
#if BOARD_ESP32_CAM
#if !MOTOR_DRIVER_HW130
#error "The ESP32-CAM has no free pins for an L298N: use the Uno + HW-130 (MOTOR_DRIVER_HW130 1)"
#endif
// Free pins only (the camera uses the rest). IO12 is left empty on purpose: if it is HIGH at
// power-on, the ESP32 picks the wrong flash voltage and won't boot (the Uno's pull-up would do it).
const int PIN_ENA = -1, PIN_IN1 = -1, PIN_IN2 = -1;   // L298N: not possible on the CAM
const int PIN_ENB = -1, PIN_IN3 = -1, PIN_IN4 = -1;
const int PIN_TRIG = 2;                               // HC-SR04 TRIG
const int PIN_ECHO = 15;                              // HC-SR04 ECHO via the divider!
const int PIN_SERVO = 14;
const int PIN_SDA = -1, PIN_SCL = -1;                 // no MPU6050 on the CAM
const int PIN_IR_L = -1, PIN_IR_R = -1;               // no IR sensors on the CAM
const int PIN_WHEEL_L = -1, PIN_WHEEL_R = -1;         // no wheel sensors on the CAM
const int PIN_BATT = -1;                              // no battery sense on the CAM
const int PIN_LED = 33;                               // small red LED on the back (lights when LOW)
const bool LED_ACTIVE_LOW = true;
const int PIN_UNO_TX = 13;                            // IO13 -> Uno SER1 S pin (D10)
const int PIN_UNO_RX = 16;                            // not connected; also keeps the unused PSRAM chip deselected
const int PIN_CAM_PWDN = 32, PIN_FLASH_LED = 4;       // camera power-down, bright flash LED
#else
const int PIN_ENA = 4,  PIN_IN1 = 5,  PIN_IN2 = 27;   // L298N left side (L298N mode only)
const int PIN_ENB = 13, PIN_IN3 = 33, PIN_IN4 = 32;   // L298N right side
const int PIN_TRIG = 25;                              // HC-SR04 TRIG
const int PIN_ECHO = 26;                              // HC-SR04 ECHO via 1k/2k divider!
const int PIN_SERVO = 23;
const int PIN_SDA = 21, PIN_SCL = 22;                 // MPU6050 (optional)
const int PIN_IR_L = 18, PIN_IR_R = 19;               // IR obstacle sensors (3.3 V)
const int PIN_WHEEL_L = 34, PIN_WHEEL_R = 35;         // optional wheel-speed sensors
const int PIN_BATT = 39;                              // 100k/33k divider
const int PIN_LED = 2;
const bool LED_ACTIVE_LOW = false;
const int PIN_UNO_TX = 17;                            // HW-130 mode: ESP32 GPIO17 (TX2) -> Uno A0
const int PIN_UNO_RX = 16;                            // not connected (needs a pin number)
#endif

// ------------------------- constants --------------------------------
const float MAX_RANGE_M = 3.0;
const unsigned long ECHO_TIMEOUT_US = 20000;
const int SWEEP_MIN = -90, SWEEP_MAX = 90, SWEEP_STEP = 15;
const unsigned long SERVO_SETTLE_MS = 45, PING_GAP_MS = 15, CMD_TIMEOUT_MS = 700;
const float SAFETY_STOP_M = 0.15;
const uint8_t MPU_ADDR = 0x68;
const float M_PER_SLOT = (float)M_PI * WHEEL_DIAMETER_M / SLOTS_PER_REV;

// ------------------------- state ------------------------------------
WiFiUDP udp;
Servo sweepServo;
ESP32PWM pwmLeft, pwmRight;
IPAddress serverAddr;
bool serverKnown = false;
volatile uint32_t ticksL = 0, ticksR = 0;
float odomX = 0, odomY = 0, odomTh = 0;
bool imuOk = false;
float gyroBias = 0;
unsigned long lastOdomUs = 0;
int cmdLeft = 0, cmdRight = 0, outL = 0, outR = 0;
unsigned long lastCmdMs = 0;
bool sweepOn = true, waitingToPing = false;
int sweepAngle = SWEEP_MIN, sweepDir = 1;
unsigned long sweepNextMs = 0;
float frontRange = MAX_RANGE_M;
bool safetyStop = false, irHit = false;
float batteryV = 0;
unsigned long lastSendMs = 0, lastWifiTryMs = 0, lastBattMs = 0;

void IRAM_ATTR isrWheelL() { ticksL = ticksL + 1; }
void IRAM_ATTR isrWheelR() { ticksR = ticksR + 1; }

// ------------------------- MPU6050 ----------------------------------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
bool mpuReadGyroZ(int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 2) != 2) return false;
  gz = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}
bool mpuInit() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x08);
  delay(100);
  long sum = 0; int n = 0;
  for (int i = 0; i < 400; i++) {            // keep the robot STILL ~2 s
    int16_t gz;
    if (mpuReadGyroZ(gz)) { sum += gz; n++; }
    digitalWrite(PIN_LED, (i / 20) % 2);
    delay(5);
  }
  if (n < 300) return false;
  gyroBias = (float)sum / n;
  return true;
}

// ------------------------- motors (L298N) ---------------------------
void driveSide(ESP32PWM &pwm, int a, int b, int speed, bool reversed, int trim) {
  if (speed != 0) speed += (speed > 0 ? trim : -trim);
  if (reversed) speed = -speed;
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  digitalWrite(a, speed > 0 ? HIGH : LOW);
  digitalWrite(b, speed < 0 ? HIGH : LOW);
  pwm.write(abs(speed));
}
unsigned long lastUnoSendMs = 0;
void sendToUno(int l, int r) {
  // the Uno applies per-motor trims; we only flip whole sides here
  if (LEFT_REVERSED) l = -l;
  if (RIGHT_REVERSED) r = -r;
  Serial2.printf("D,%d,%d\n", constrain(l, -MAX_PWM, MAX_PWM), constrain(r, -MAX_PWM, MAX_PWM));
  lastUnoSendMs = millis();
}
void setMotors(int l, int r) {
  outL = l; outR = r;
#if MOTOR_DRIVER_HW130
  sendToUno(l, r);
#else
  driveSide(pwmLeft,  PIN_IN1, PIN_IN2, l, LEFT_REVERSED,  LEFT_TRIM);
  driveSide(pwmRight, PIN_IN3, PIN_IN4, r, RIGHT_REVERSED, RIGHT_TRIM);
#endif
}

// ------------------------- sonar ------------------------------------
float readSonarM() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return MAX_RANGE_M;
  return min(us * 0.0001715f, MAX_RANGE_M);
}
void writeServo(int deg) {
  int d = SERVO_REVERSED ? -deg : deg;
  sweepServo.write(constrain(90 + d + SERVO_TRIM_DEG, 0, 180));
}

// ------------------------- odometry ----------------------------------
float pwmToSpeed(int pwm) {
  int a = abs(pwm);
  if (a < MIN_MOVE_PWM) return 0;
  float v = VMAX_MPS * (a - MIN_MOVE_PWM) / (255.0f - MIN_MOVE_PWM);
  return pwm > 0 ? v : -v;
}
float wrapAngle(float a) {
  while (a >  (float)M_PI) a -= 2 * (float)M_PI;
  while (a < -(float)M_PI) a += 2 * (float)M_PI;
  return a;
}
void updateOdometry() {
  unsigned long now = micros();
  float dt = (now - lastOdomUs) * 1e-6f;
  if (dt < 0.01f) return;
  lastOdomUs = now;
  float dl = pwmToSpeed(outL) * dt, dr = pwmToSpeed(outR) * dt;
  if (USE_WHEEL_SENSORS) {
    noInterrupts(); uint32_t tl = ticksL, tr = ticksR; ticksL = 0; ticksR = 0; interrupts();
    dl = tl * M_PER_SLOT * (outL < 0 ? -1 : 1);     // slot sensors can't see direction
    dr = tr * M_PER_SLOT * (outR < 0 ? -1 : 1);
  }
  float ds = 0.5f * (dl + dr);
  float dth = (dr - dl) / TRACK_M * TURN_SLIP;
  if (imuOk) {
    int16_t gz;
    if (mpuReadGyroZ(gz)) dth = GYRO_SIGN * ((gz - gyroBias) / 65.5f) * (float)M_PI / 180.0f * dt;
  }
  float mid = odomTh + 0.5f * dth;
  odomX += ds * cosf(mid);
  odomY += ds * sinf(mid);
  odomTh = wrapAngle(odomTh + dth);
}

// ------------------------- networking --------------------------------
void sendPacket(const char* buf) {
  udp.beginPacket(serverKnown ? serverAddr : IPAddress(255, 255, 255, 255), SERVER_PORT);
  udp.write((const uint8_t*)buf, strlen(buf));
  udp.endPacket();
}
void sendReading(float servoRad, float range) {
  char buf[160];
  snprintf(buf, sizeof(buf), "{\"k\":\"s\",\"t\":%lu,\"x\":%.4f,\"y\":%.4f,\"th\":%.4f,\"a\":%.4f,\"r\":%.3f}",
           millis(), odomX, odomY, odomTh, servoRad, range);
  sendPacket(buf);
}
void sendOdometry() {
  char buf[180];
  int flags = (imuOk ? 2 : 0) | (USE_WHEEL_SENSORS ? 4 : 0) | (irHit ? 8 : 0);
  snprintf(buf, sizeof(buf),
           "{\"k\":\"o\",\"t\":%lu,\"x\":%.4f,\"y\":%.4f,\"th\":%.4f,\"v\":%.2f,\"q\":%d,\"b\":%d,\"f\":%d}",
           millis(), odomX, odomY, odomTh, batteryV, (int)WiFi.RSSI(), safetyStop ? 1 : 0, flags);
  sendPacket(buf);
}
void handleCommands() {
  int size = udp.parsePacket();
  while (size > 0) {
    char buf[64];
    int n = udp.read(buf, sizeof(buf) - 1);
    buf[max(n, 0)] = 0;
    if (!serverKnown || udp.remoteIP() != serverAddr) {
      serverAddr = udp.remoteIP(); serverKnown = true;
      Serial.print("Laptop is "); Serial.println(serverAddr);
    }
    if (buf[0] == 'D') {
      int l, r;
      if (sscanf(buf, "D,%d,%d", &l, &r) == 2) { cmdLeft = l; cmdRight = r; lastCmdMs = millis(); }
    } else if (buf[0] == 'S') {
      cmdLeft = cmdRight = 0;
    } else if (buf[0] == 'W') {
      sweepOn = (buf[2] == '1');
    }
    size = udp.parsePacket();
  }
}
void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  static int slot = 1;                       // alternate networks, trying the backup (phone hotspot) first
  bool backup = slot == 1 && strlen(WIFI_SSID_2) > 0;
  const char* ssid = backup ? WIFI_SSID_2 : WIFI_SSID;
  WiFi.begin(ssid, backup ? WIFI_PASSWORD_2 : WIFI_PASSWORD);
  if (strlen(WIFI_SSID_2) > 0) slot = 1 - slot;
  Serial.print("Wi-Fi: connecting to "); Serial.println(ssid);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Wi-Fi: connected, robot IP = "); Serial.println(WiFi.localIP());
    udp.begin(LOCAL_PORT);
  } else {
    Serial.println("Wi-Fi: failed (will retry)");
  }
}

// ------------------------- setup / loop ------------------------------
void setup() {
  Serial.begin(115200);
#if BOARD_ESP32_CAM
  pinMode(PIN_CAM_PWDN, OUTPUT);  digitalWrite(PIN_CAM_PWDN, HIGH);   // keep the unused camera powered down
  pinMode(PIN_FLASH_LED, OUTPUT); digitalWrite(PIN_FLASH_LED, LOW);   // and the bright flash LED off
  Serial.println("Board: ESP32-CAM (TRIG IO2, ECHO IO15, servo IO14, Uno link IO13)");
#endif
  pinMode(PIN_LED, OUTPUT);
#if MOTOR_DRIVER_HW130
  Serial2.begin(UNO_LINK_BAUD, SERIAL_8N1, PIN_UNO_RX, PIN_UNO_TX);
#else
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
#endif
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
  if (USE_IR_SENSORS) { pinMode(PIN_IR_L, INPUT_PULLUP); pinMode(PIN_IR_R, INPUT_PULLUP); }
  if (USE_BATTERY_SENSE) analogSetPinAttenuation(PIN_BATT, ADC_11db);

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
#if !MOTOR_DRIVER_HW130
  pwmLeft.attachPin(PIN_ENA, 1000, 8);      // L298N likes ~1 kHz PWM
  pwmRight.attachPin(PIN_ENB, 1000, 8);
#endif
  setMotors(0, 0);
  sweepServo.setPeriodHertz(50);
  sweepServo.attach(PIN_SERVO, 500, 2400);
  writeServo(0);

  if (USE_WHEEL_SENSORS) {
    pinMode(PIN_WHEEL_L, INPUT); pinMode(PIN_WHEEL_R, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_WHEEL_L), isrWheelL, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_WHEEL_R), isrWheelR, RISING);
  }
  imuOk = (PIN_SDA >= 0) && mpuInit();
  Serial.println(imuOk ? "MPU6050 ok, gyro calibrated" : "No MPU6050 - heading from motor commands");
  if (strlen(SERVER_IP) > 0) { serverAddr.fromString(SERVER_IP); serverKnown = true; }
  connectWifi();
  lastOdomUs = micros();
}

void loop() {
  unsigned long now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    setMotors(0, 0);       // (HW-130: the Uno also stops by itself after 0.5 s)
    if (now - lastWifiTryMs > 5000) { lastWifiTryMs = now; WiFi.disconnect(); connectWifi(); }
    return;
  }
  handleCommands();
  updateOdometry();

  if (USE_BATTERY_SENSE && now - lastBattMs > 1000) {
    lastBattMs = now;
    batteryV = analogReadMilliVolts(PIN_BATT) * (100.0f + 33.0f) / 33.0f / 1000.0f;
  }

  int l = cmdLeft, r = cmdRight;
  if (now - lastCmdMs > CMD_TIMEOUT_MS) l = r = 0;
  irHit = USE_IR_SENSORS && (digitalRead(PIN_IR_L) == LOW || digitalRead(PIN_IR_R) == LOW);
  safetyStop = (l + r > 0) && (frontRange < SAFETY_STOP_M || irHit);
  if (safetyStop) l = r = 0;
  if (batteryV > 3.0f && batteryV < LOW_BATTERY_V) l = r = 0;
  if (l != outL || r != outR) setMotors(l, r);
#if MOTOR_DRIVER_HW130
  if (now - lastUnoSendMs > 150) sendToUno(outL, outR);   // keep the Uno's 0.5 s watchdog fed
#endif

  if (sweepOn && now >= sweepNextMs) {
    if (!waitingToPing) {
      writeServo(sweepAngle);
      waitingToPing = true;
      sweepNextMs = now + SERVO_SETTLE_MS;
    } else {
      updateOdometry();
      float range = readSonarM();
      if (abs(sweepAngle) <= 15) frontRange = range;
      sendReading(sweepAngle * (float)M_PI / 180.0f, range);
      sweepAngle += sweepDir * SWEEP_STEP;
      if (sweepAngle >= SWEEP_MAX || sweepAngle <= SWEEP_MIN) {
        sweepAngle = constrain(sweepAngle, SWEEP_MIN, SWEEP_MAX);
        sweepDir = -sweepDir;
      }
      waitingToPing = false;
      sweepNextMs = millis() + PING_GAP_MS;
    }
  }

  if (now - lastSendMs >= 100) {
    lastSendMs = now;
    sendOdometry();
    digitalWrite(PIN_LED, (serverKnown ? 1 : (now / 500) % 2) ^ (LED_ACTIVE_LOW ? 1 : 0));   // solid = laptop found
  }
}
