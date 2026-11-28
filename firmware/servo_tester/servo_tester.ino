/*
 * ===================================================================
 *  GRIDMAP servo tester - Arduino Uno on the Mac's USB, one servo on D6
 * ===================================================================
 *  Wiring:  servo orange (signal) -> D6,  red -> 5V,  brown -> GND
 *
 *  Use it from hardware/servo_tester.html in Chrome (buttons + score card),
 *  or from Serial Monitor at 115200 with "Newline" line ending:
 *     A,<deg>      move to 0..180 and hold (90 = straight ahead on the robot)
 *     ROBOT,<s>    the robot's real sweep for <s> seconds: 15 deg steps, 60 ms each
 *     SMOOTH,<n>   n slow full sweeps 0 -> 180 -> 0, 1 deg every 15 ms
 *     TEST         automatic health test (~25 s), ends with a RESULT line
 *     V            supply voltage now
 *     OFF          stop sending pulses (servo goes limp)
 *  Any new line stops a running sweep or test.
 *
 *  How it measures: the Uno reads its own 5 V rail against its internal 1.1 V
 *  reference. A servo that pulls more current makes the USB 5 V dip further.
 *  The numbers are for comparing servos on the SAME Uno and USB cable; the
 *  absolute volts can be off by up to ~10 % (the 1.1 V reference isn't exact).
 *  Pulse range 500-2400 us and the sweep timing match gridmap_esp32.ino.
 * =================================================================== */

#include <Servo.h>

const int PIN_SERVO = 6;
const int MIN_US = 500, MAX_US = 2400;      // same as the robot (ESP32Servo attach)
const int STEP_DEG = 15;
const unsigned long STEP_MS = 60;           // robot: 45 ms settle + 15 ms ping gap

Servo sv;
int angle = 90;
bool stopReq = false;
char line[32];
uint8_t len = 0;

// (declared before any function: Arduino puts its auto-generated prototypes there)
struct Stats {
  uint16_t mn, mx;
  uint32_t sum, n;
  unsigned long lastLow;                    // ms after the start when a 10 ms average was last "low"
  uint16_t bmin;                            // lowest 10 ms average
};
const unsigned long BLOCK_US = 10000;       // "still moving" is judged on 10 ms averages, not single
                                            // readings: one reading jitters by ~3 ADC steps (~65 mV)

// ---------------- supply measurement ----------------
uint16_t vcc() {                            // 5 V rail in mV, via the internal 1.1 V reference
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint16_t r = ADC;
  return r ? (uint16_t)(1125300UL / r) : 0;
}

void clearStats(Stats &s) { s.mn = 65535; s.mx = 0; s.sum = 0; s.n = 0; s.lastLow = 0; s.bmin = 65535; }
uint16_t avg(const Stats &s) { return s.n ? (uint16_t)(s.sum / s.n) : 0; }

// Any byte from the host aborts the running sweep/test; loop() then reads that line normally.
bool aborted() {
  if (Serial.available()) stopReq = true;
  return stopReq;
}

// Sample the rail for `ms`. lowThr > 0: remember when a 10 ms average was last below lowThr
// (the servo was still pulling move current).
void sample(Stats &s, unsigned long ms, uint16_t lowThr = 0) {
  unsigned long t0 = millis(), b0 = micros();
  uint32_t bsum = 0, bn = 0;
  while (millis() - t0 < ms) {
    uint16_t v = vcc();
    if (v < s.mn) s.mn = v;
    if (v > s.mx) s.mx = v;
    s.sum += v; s.n++;
    bsum += v; bn++;
    if (micros() - b0 >= BLOCK_US) {
      uint16_t b = bsum / bn;
      if (b < s.bmin) s.bmin = b;
      if (lowThr && b < lowThr) s.lastLow = millis() - t0;
      bsum = 0; bn = 0; b0 = micros();
    }
    if (aborted()) return;
  }
}

void waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) if (aborted()) return;
}

// ---------------- servo helpers ----------------
void moveTo(int deg) {
  angle = constrain(deg, 0, 180);
  if (!sv.attached()) sv.attach(PIN_SERVO, MIN_US, MAX_US);
  sv.write(angle);
}

void report(const __FlashStringHelper *k, long v) { Serial.print(' '); Serial.print(k); Serial.print('='); Serial.print(v); }

// The robot's sweep: 0..180 in 15 deg steps, bouncing, one step per 60 ms. Fills `s`.
void robotSweep(unsigned long ms, Stats &s, bool live) {
  int a = 0, dir = 1;
  unsigned long t0 = millis(), lastPrint = t0;
  Stats sec; clearStats(sec);
  while (millis() - t0 < ms) {
    moveTo(a);
    Stats step; clearStats(step);
    sample(step, STEP_MS);
    if (step.n) {
      if (step.mn < s.mn) s.mn = step.mn;
      if (step.mx > s.mx) s.mx = step.mx;
      s.sum += step.sum; s.n += step.n;
      if (step.mn < sec.mn) sec.mn = step.mn;
      sec.sum += step.sum; sec.n += step.n;
    }
    if (stopReq) return;
    if (live && millis() - lastPrint >= 1000) {
      lastPrint = millis();
      Serial.print(F("SWEEP")); report(F("t"), (millis() - t0) / 1000); report(F("min"), sec.mn); report(F("avg"), avg(sec));
      Serial.println();
      clearStats(sec);
    }
    a += dir * STEP_DEG;
    if (a > 180) { a = 180 - STEP_DEG; dir = -1; }
    if (a < 0)   { a = STEP_DEG;       dir = 1; }
  }
}

// ---------------- automatic health test ----------------
void step(int n, const __FlashStringHelper *what) {
  Serial.print(F("STEP ")); Serial.print(n); Serial.print(F("/8 ")); Serial.println(what);
}

void healthTest() {
  Stats s;
  Serial.println(F("TEST start"));

  step(1, F("supply with the servo idle (no pulses)"));
  sv.detach(); waitMs(400);
  clearStats(s); sample(s, 600);
  uint16_t base = avg(s);
  if (stopReq) return;

  step(2, F("holding still at 90"));
  moveTo(90); waitMs(900);
  clearStats(s); sample(s, 1200);
  uint16_t hold = avg(s), ripple = hold > s.bmin ? hold - s.bmin : 0;   // 10 ms-average wobble while holding
  if (stopReq) return;
  uint16_t busyThr = s.bmin - 30;           // below the lowest 10 ms average seen while holding = still moving

  step(3, F("90 degree move, 45 -> 135"));
  moveTo(45); waitMs(900);
  clearStats(s); moveTo(135); sample(s, 1200, busyThr);
  uint16_t moveA = s.lastLow, sagA = hold > s.mn ? hold - s.mn : 0;
  if (stopReq) return;

  step(4, F("90 degree move back, 135 -> 45"));
  clearStats(s); moveTo(45); sample(s, 1200, busyThr);
  uint16_t moveB = s.lastLow, sagB = hold > s.mn ? hold - s.mn : 0;
  if (stopReq) return;

  step(5, F("end stop at 0"));
  moveTo(0); waitMs(800);
  clearStats(s); sample(s, 1000);
  int strain0 = (int)hold - (int)avg(s);
  if (stopReq) return;

  step(6, F("full swing 0 -> 180"));
  clearStats(s); moveTo(180); sample(s, 1500, busyThr);
  uint16_t full = s.lastLow, sagFull = hold > s.mn ? hold - s.mn : 0;
  if (stopReq) return;

  step(7, F("end stop at 180"));
  clearStats(s); sample(s, 1000);
  int strain180 = (int)hold - (int)avg(s);
  if (stopReq) return;

  step(8, F("robot sweep for 10 s"));
  moveTo(90); waitMs(700);
  clearStats(s); robotSweep(10000, s, false);
  if (stopReq) return;
  moveTo(90);

  Serial.print(F("RESULT"));
  report(F("base"), base);       report(F("hold"), hold);       report(F("ripple"), ripple);
  report(F("moveA"), moveA);     report(F("moveB"), moveB);     report(F("full"), full);
  report(F("sagA"), sagA);       report(F("sagB"), sagB);       report(F("sagFull"), sagFull);
  report(F("strain0"), strain0); report(F("strain180"), strain180);
  report(F("sweepMin"), s.mn);   report(F("sweepAvg"), avg(s));
  Serial.println();
}

// ---------------- commands ----------------
void handle(char *c) {
  stopReq = false;
  int n;
  if (c[0] == 'A' && sscanf(c, "A,%d", &n) == 1) {
    moveTo(n);
    Serial.print(F("AT ")); Serial.println(angle);
  } else if (!strncmp(c, "ROBOT", 5)) {
    if (sscanf(c, "ROBOT,%d", &n) != 1) n = 30;
    Serial.print(F("ROBOT sweep for ")); Serial.print(n); Serial.println(F(" s"));
    Stats s; clearStats(s);
    robotSweep((unsigned long)constrain(n, 1, 600) * 1000UL, s, true);
    moveTo(90);
    Serial.print(stopReq ? F("ROBOT stopped") : F("ROBOT done"));
    report(F("min"), s.mn); report(F("avg"), avg(s)); Serial.println();
  } else if (!strncmp(c, "SMOOTH", 6)) {
    if (sscanf(c, "SMOOTH,%d", &n) != 1) n = 2;
    Serial.print(F("SMOOTH x")); Serial.println(n);
    for (int k = 0; k < constrain(n, 1, 50) && !stopReq; k++) {
      for (int a = 0; a <= 180 && !stopReq; a++)  { moveTo(a); waitMs(15); }
      for (int a = 180; a >= 0 && !stopReq; a--) { moveTo(a); waitMs(15); }
    }
    moveTo(90);
    Serial.println(stopReq ? F("SMOOTH stopped") : F("SMOOTH done"));
  } else if (!strcmp(c, "TEST")) {
    healthTest();
    if (stopReq) { moveTo(90); Serial.println(F("TEST stopped")); }
  } else if (c[0] == 'V') {
    Stats s; clearStats(s); sample(s, 300);
    Serial.print(F("V")); report(F("avg"), avg(s)); report(F("min"), s.mn); report(F("max"), s.mx); Serial.println();
  } else if (!strcmp(c, "OFF")) {
    sv.detach();
    Serial.println(F("OFF servo limp"));
  } else if (!strcmp(c, "STOP")) {
    Serial.print(F("HOLD ")); Serial.println(angle);
  } else {
    Serial.print(F("ERR unknown: ")); Serial.println(c);
  }
}

void setup() {
  Serial.begin(115200);
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);   // AVcc reference, measure the 1.1 V bandgap
  delay(5); vcc(); vcc();                                     // let it settle, discard the first readings
  moveTo(90);
  Serial.println(F("SERVO TESTER READY pin=6 pulse=500-2400us"));
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) { line[len] = 0; len = 0; handle(line); }
    } else if (len < sizeof(line) - 1) {
      line[len++] = ch;
    }
  }
}
