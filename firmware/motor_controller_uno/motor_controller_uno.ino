/*
 * ===================================================================
 *  GRIDMAP motor controller - Arduino Uno + HW-130 (L293D) motor shield
 * ===================================================================
 *  The ESP32 is the robot's brain (Wi-Fi, sonar, gyro, mapping).
 *  This Uno only drives the 4 motors. The ESP32 sends it one line
 *  over a single wire, many times a second:
 *        D,<left>,<right>\n      -255..255 each
 *        S\n                     stop
 *  If no command arrives for 0.5 s, the motors stop (safety).
 *
 *  Motors on the HW-130 shield (hardware/gridmap_simple_wiring.png):
 *     M1 = front left    M2 = rear left      (left side of the shield)
 *     M3 = rear right    M4 = front right    (right side)
 *
 *  Wiring to the ESP32 (1 signal wire + ground):
 *     ESP32 GPIO17 (TX2) ->  the S pin of the shield's SER1 or SERVO_2 header
 *                            (Uno D10 / D9), or the A0 hole. The Uno finds out
 *                            by itself which of the three the wire is on.
 *     ESP32 GND          ->  Uno GND
 *  (3.3 V from the ESP32 is enough for the Uno to read as HIGH.)
 *  The USB serial port reports which pin the commands arrive on.
 *
 *  Arduino IDE: board "Arduino Uno".
 *  Library Manager: install "Adafruit Motor Shield library" (the V1 one, AFMotor).
 *
 *  Test without the ESP32: open Serial Monitor at 115200, "Newline" line ending,
 *  type  D,150,150  (forward)  /  D,-150,150 (turn left)  /  S  (stop).
 *
 *  One-motor test and direction fix (USB Serial Monitor):
 *     M,<port>,<speed>   spin ONE motor alone for 2 s. port = 1..4 as printed
 *                        on the shield (M1..M4), speed -255..255. Example: M,1,200
 *     R,<port>,<0|1>     1 = that motor runs reversed, 0 = normal. Saved in the
 *                        Uno's EEPROM, so it survives power-off (no reflash needed).
 *     R                  show which motors are reversed
 * =================================================================== */

#include <AFMotor.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>

// ======================= SETTINGS =================================
const long LINK_BAUD = 38400;            // must match UNO_LINK_BAUD in gridmap_esp32.ino
// Per-motor fixes: a motor spinning backwards -> set its REVERSED to true,
// or send R,<port>,1 over USB (saved in EEPROM; EEPROM wins once anything is saved).
// A slower motor -> give it a positive TRIM (e.g. 15).
//                        LF     LR     RF     RR
const bool REVERSED[4] = { false, true,  true,  true  };   // one-motor test, Nov 25 2026: M2, M3, M4 ran backwards
const int  TRIM[4]     = { 0,     0,     0,     0     };
const int  MAX_PWM     = 255;
// These TT motors barely start below ~170 PWM (the L293D drops ~2 V of the battery).
// Any non-zero speed is lifted into MIN_RUN_PWM..MAX_PWM so every command really moves;
// speeds below DEADBAND count as stop.
const int  MIN_RUN_PWM = 170;
const int  DEADBAND    = 20;
const unsigned long TIMEOUT_MS = 500;
// ===================================================================

// The ESP32's command wire may be on any of these three pins. Each gets its own
// SoftwareSerial; only the one that shows activity listens. TX pins are unused spares.
SoftwareSerial linkA0(A0, A1), link9(9, A2), link10(10, A3);
SoftwareSerial* links[3] = { &linkA0, &link9, &link10 };
const uint8_t LINK_PINS[3] = { A0, 9, 10 };
const char* LINK_NAMES[3] = { "A0 hole", "D9 (SERVO_2 S pin)", "D10 (SER1 S pin)" };
int8_t active = -1;                      // which link is listening
unsigned long lastLinkMs = 0;            // last valid command over the link
bool announced = false;
AF_DCMotor mLF(1, MOTOR12_1KHZ), mLR(2, MOTOR12_1KHZ);
AF_DCMotor mRR(3, MOTOR34_1KHZ), mRF(4, MOTOR34_1KHZ);
AF_DCMotor* motors[4] = { &mLF, &mLR, &mRF, &mRR };
// Shield port number (M1..M4) -> index into motors[] / REVERSED[] / TRIM[]
const int8_t PORT_IDX[5] = { -1, 0, 1, 3, 2 };

bool rev[4];                             // live REVERSED settings (EEPROM overrides REVERSED[])
const uint8_t EE_MAGIC = 0x5A;           // EEPROM byte 0 = magic, bytes 1..4 = rev[] by index
int8_t testIdx = -1;                     // motor running a one-motor test, or -1
unsigned long testStartMs = 0;
const unsigned long TEST_MS = 2000;

char bufLink[24], bufUsb[24];
uint8_t lenLink = 0, lenUsb = 0;
unsigned long lastCmdMs = 0;
int curL = 0, curR = 0;

void setOne(int i, int speed) {
  if (rev[i]) speed = -speed;
  if (speed != 0) speed += (speed > 0 ? TRIM[i] : -TRIM[i]);
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  int a = abs(speed);
  if (a < DEADBAND) { a = 0; speed = 0; }
  else a = MIN_RUN_PWM + (long)a * (MAX_PWM - MIN_RUN_PWM) / MAX_PWM;
  motors[i]->setSpeed(a);
  motors[i]->run(speed > 0 ? FORWARD : speed < 0 ? BACKWARD : RELEASE);
}

void drive(int l, int r) {
  if (l == curL && r == curR) return;
  curL = l; curR = r;
  testIdx = -1;                          // a real drive command ends any one-motor test
  setOne(0, l); setOne(1, l);
  setOne(2, r); setOne(3, r);
}

void stopAll() {
  for (int i = 0; i < 4; i++) { motors[i]->setSpeed(0); motors[i]->run(RELEASE); }
  curL = curR = 0;
  testIdx = -1;
}

void printPort(int port) {
  static const char* const NAMES[5] = { "", "M1 front-left", "M2 rear-left", "M3 rear-right", "M4 front-right" };
  Serial.print(NAMES[port]);
}

void printRev() {
  Serial.print(F("Reversed:"));
  for (int p = 1; p <= 4; p++) {
    Serial.print(F("  ")); printPort(p);
    Serial.print(rev[PORT_IDX[p]] ? F(" YES") : F(" no"));
  }
  Serial.println();
}

bool handle(const char* s) {
  int l, r;
  if (s[0] == 'D' && sscanf(s, "D,%d,%d", &l, &r) == 2) {
    drive(l, r);
    lastCmdMs = millis();
    return true;
  } else if (s[0] == 'S') {
    stopAll();
    return true;
  } else if (s[0] == 'M' && sscanf(s, "M,%d,%d", &l, &r) == 2 && l >= 1 && l <= 4) {
    stopAll();
    testIdx = PORT_IDX[l];
    testStartMs = millis();
    setOne(testIdx, constrain(r, -255, 255));
    Serial.print(F("Test: ")); printPort(l); Serial.print(F(" alone at ")); Serial.print(r);
    Serial.println(F(" for 2 s"));
    return true;
  } else if (s[0] == 'R') {
    if (sscanf(s, "R,%d,%d", &l, &r) == 2 && l >= 1 && l <= 4) {
      stopAll();
      rev[PORT_IDX[l]] = (r != 0);
      EEPROM.update(0, EE_MAGIC);
      for (int i = 0; i < 4; i++) EEPROM.update(1 + i, rev[i] ? 1 : 0);
      Serial.print(F("Saved. "));
    }
    printRev();
    return true;
  }
  return false;
}

bool feed(char c, char* buf, uint8_t &len) {
  bool ok = false;
  if (c == '\n' || c == '\r') {
    if (len) { buf[len] = 0; ok = handle(buf); len = 0; }
  } else if (len < 23) {
    buf[len++] = c;
  } else {
    len = 0;                             // garbage line: drop it
  }
  return ok;
}

// Watch the three candidate pins for ~0.4 s and listen on the one that toggles.
// The ESP32 sends a command at least every 150 ms, so the right pin always shows edges.
void scanLinks() {
  if (active >= 0) links[active]->stopListening();
  uint16_t edges[3] = { 0, 0, 0 };
  uint8_t last[3];
  for (int i = 0; i < 3; i++) last[i] = digitalRead(LINK_PINS[i]);
  unsigned long t0 = millis();
  while (millis() - t0 < 400) {
    for (int i = 0; i < 3; i++) {
      uint8_t v = digitalRead(LINK_PINS[i]);
      if (v != last[i]) { edges[i]++; last[i] = v; }
    }
  }
  int best = -1;
  for (int i = 0; i < 3; i++) if (edges[i] >= 6 && (best < 0 || edges[i] > edges[best])) best = i;
  if (best < 0) best = (active >= 0) ? active : 0;   // nothing seen: keep listening where we were
  if (best != active) {
    active = best; announced = false;
    Serial.print(F("Link: listening on ")); Serial.print(LINK_NAMES[active]);
    Serial.print(F(" (")); Serial.print(edges[active]); Serial.println(F(" edges seen)"));
  }
  links[active]->listen();
  lenLink = 0;
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 3; i++) links[i]->begin(LINK_BAUD);
  pinMode(13, OUTPUT);
  bool saved = EEPROM.read(0) == EE_MAGIC;
  for (int i = 0; i < 4; i++) rev[i] = saved ? EEPROM.read(1 + i) == 1 : REVERSED[i];
  stopAll();
  Serial.println(F("GRIDMAP motor controller ready. Try: D,150,150  then  S.  One motor: M,1,200"));
  printRev();
  scanLinks();
  lastLinkMs = millis();
}

void loop() {
  SoftwareSerial* link = links[active];
  while (link->available()) {
    if (feed(link->read(), bufLink, lenLink)) {
      lastLinkMs = millis();
      if (!announced) { announced = true; Serial.print(F("Link: ESP32 commands arriving on ")); Serial.println(LINK_NAMES[active]); }
    }
  }
  while (Serial.available()) feed(Serial.read(), bufUsb, lenUsb);
  if (millis() - lastLinkMs > 1500) { scanLinks(); lastLinkMs = millis(); }   // lost the ESP32: look again
  if (millis() - lastCmdMs > TIMEOUT_MS && (curL || curR)) drive(0, 0);   // safety stop
  if (testIdx >= 0 && millis() - testStartMs >= TEST_MS) { stopAll(); Serial.println(F("Test: stopped")); }
  digitalWrite(13, (curL || curR || testIdx >= 0) ? HIGH : LOW);          // LED = motors on
}
