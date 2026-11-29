// TeleArm slave - A4988 x3 bring-up test (ESP32 + 3 x A4988 + 35BYGH220 NEMA14).
// Plain Arduino code, no libraries. Serial monitor 115200, line ending "Newline".
// Moves are blocking; send any character while a move runs to abort it.
//
// Before the first run:
//   1. Set the A4988 current limit for 0.4 A:  Vref = I * 8 * Rsense  (Rsense is 0.068 or 0.1 ohm - check your board).
//   2. Make sure RESET and SLEEP of each A4988 are tied together / high, otherwise it will never step.
//   3. Fix the pin map below and MICROSTEP to match the MS1/MS2/MS3 jumpers (J3/J4).
#include <Arduino.h>

// ======================= PIN MAP - EDIT TO MATCH YOUR SLAVE PCB =======================
// Placeholder GPIOs (safe output pins, not I2C 21/22, not strapping pins). Index 0..2 = joint a, b, d.
// /EN is NOT routed on the fabricated PCB -> bodge wires. If you wire the three /EN pins together to
// ONE GPIO, put that same GPIO in all three EN_PIN entries (the code handles it).
const uint8_t STEP_PIN[3] = { 23, 18, 16 };
const uint8_t DIR_PIN[3]  = {19, 17, 4};
const uint8_t EN_PIN[3]   = {32, 32, 32};

// ======================= Settings =======================
const int   MICROSTEP       = 16;        // must match the jumpers: 1, 2, 4, 8 or 16 (shared by all 3 drivers)
const float FULL_STEPS_REV  = 200.0f;    // 1.8 deg motor
const bool  DIR_INVERT[3]   = {false, false, false};  // flip if a motor turns the wrong way
const float START_DEG_S     = 20.0f;     // speed at the start/end of a move [deg/s of motor shaft]
const float TEST_DEG        = 360.0f;     // amplitude of the 't' / 'y' auto tests
const float MAX_SPS         = 20000.0f;  // upper limit of step rate (of the fastest motor) this loop can generate

float vmaxDegS = 90.0f;                 // cruise speed [deg/s]   (change with 'v')
float accDegS2 = 360.0f;                 // acceleration [deg/s^2] (change with 'a')

// ======================= State =======================
long pos[3]      = {0, 0, 0};            // microsteps since boot / 'z'
bool enabled[3]  = {false, false, false};

static float stepsPerDeg() { return FULL_STEPS_REV * MICROSTEP / 360.0f; }

// A4988 /ENABLE is active LOW: LOW = outputs on (holding torque), HIGH = outputs off (shaft free).
static void setEnable(int m, bool on) {
  digitalWrite(EN_PIN[m], on ? LOW : HIGH);
  for (int j = 0; j < 3; j++)
    if (EN_PIN[j] == EN_PIN[m]) enabled[j] = on;   // motors sharing one EN pin switch together
  if (on) delay(2);                                // charge pump / current settle before stepping
}

// Move all three motors at the same time. steps[i] = signed microsteps for motor i (0 = motor stays).
// The motor with the most steps is the "master": it follows the trapezoidal profile (speed v/acc/START
// apply to ITS shaft). The other motors are paced with a Bresenham accumulator, so every motor starts
// and finishes together and the whole move is a straight line in joint space.
// Returns false if aborted by a key press.
static bool moveSteps3(const long steps[3]) {
  long n[3];
  long master = 0;
  for (int m = 0; m < 3; m++) {
    n[m] = labs(steps[m]);
    if (n[m] > master) master = n[m];
    if (n[m]) digitalWrite(DIR_PIN[m], ((steps[m] > 0) != DIR_INVERT[m]) ? HIGH : LOW);
  }
  if (master == 0) return true;
  delayMicroseconds(5);                            // DIR setup time

  long acc[3];
  for (int m = 0; m < 3; m++) acc[m] = master / 2; // centre the error so the rounding is symmetric

  const float vmax = fminf(vmaxDegS * stepsPerDeg(), MAX_SPS);
  const float a    = accDegS2 * stepsPerDeg();
  const float vmin = fminf(START_DEG_S * stepsPerDeg(), vmax);
  float v = vmin;
  uint32_t next = micros();

  for (long i = 0; i < master;) {
    uint32_t now = micros();
    if ((int32_t)(now - next) < 0) continue;

    bool fire[3];
    for (int m = 0; m < 3; m++) {                  // decide which motors step on this tick
      fire[m] = false;
      if (!n[m]) continue;
      acc[m] += n[m];
      if (acc[m] >= master) { acc[m] -= master; fire[m] = true; }
    }
    for (int m = 0; m < 3; m++) if (fire[m]) digitalWrite(STEP_PIN[m], HIGH);
    delayMicroseconds(2);                          // A4988 minimum STEP pulse is 1 us
    for (int m = 0; m < 3; m++) if (fire[m]) { digitalWrite(STEP_PIN[m], LOW); pos[m] += (steps[m] > 0) ? 1 : -1; }
    i++;

    const float dt = 1.0f / v;                     // time of the tick just made
    if ((float)(master - i) <= v * v / (2.0f * a)) v -= a * dt;   // decelerate
    else if (v < vmax)                             v += a * dt;   // accelerate
    v = constrain(v, vmin, vmax);
    next = now + (uint32_t)(1e6f / v);

    if ((i & 63) == 0 && Serial.available()) {     // abort on any key
      while (Serial.available()) Serial.read();
      return false;
    }
  }
  return true;
}

// Single motor = special case of the synchronous move.
static bool moveSteps(int m, long steps) {
  long s[3] = {0, 0, 0};
  s[m] = steps;
  return moveSteps3(s);
}

// Very slow stepping for wiring / signal checks: one visible step every 'ms' milliseconds.
// STEP is HIGH for half of 'ms' and LOW for the other half, so a multimeter on the STEP pin sees it toggle.
static void slowSteps(int m, long n, uint32_t ms) {
  digitalWrite(DIR_PIN[m], ((n > 0) != DIR_INVERT[m]) ? HIGH : LOW);
  delay(1);
  for (long i = 0; i < labs(n); i++) {
    digitalWrite(STEP_PIN[m], HIGH); delay(ms / 2);
    digitalWrite(STEP_PIN[m], LOW);  delay(ms - ms / 2);
    pos[m] += (n > 0) ? 1 : -1;
    if (Serial.available()) { while (Serial.available()) Serial.read(); Serial.println("aborted"); return; }
  }
  Serial.println("done");
}

static void printStatus() {
  Serial.printf("microstep 1/%d, %.2f steps/deg, v=%.0f deg/s, a=%.0f deg/s^2\n",
                MICROSTEP, stepsPerDeg(), vmaxDegS, accDegS2);
  for (int m = 0; m < 3; m++)
    Serial.printf("  M%d  STEP=%u DIR=%u EN=%u  %s  pos=%.2f deg\n", m, STEP_PIN[m], DIR_PIN[m], EN_PIN[m],
                  enabled[m] ? "ENABLED " : "disabled", pos[m] / stepsPerDeg());
}

static void printHelp() {
  Serial.println("Commands:");
  Serial.println("  e <0|1|2|a> <0|1>   enable(1)/disable(0) motor, a = all");
  Serial.println("  m <0|1|2> <deg>     move motor shaft by signed degrees (motor must be enabled)");
  Serial.println("  g <d0> <d1> <d2>    move ALL motors simultaneously by signed degrees (0 = stay), e.g. g 90 -45 180");
  Serial.println("  v <deg/s>           cruise speed (of the fastest-moving motor in a 'g' move)");
  Serial.println("  a <deg/s2>          acceleration");
  Serial.println("  t                   auto test: each motor +/-TEST_DEG one after another");
  Serial.println("  y                   auto test: all motors simultaneously (equal, then unequal/mixed directions)");
  Serial.println("  s <0|1|2> <n> <ms>  slow test: n signed microsteps, one every ms (e.g. s 0 20 500)");
  Serial.println("  z                   zero position counters");
  Serial.println("  p                   status      h  help      (any key aborts a running move)");
}

static void autoTest() {
  for (int m = 0; m < 3; m++) {
    const bool was = enabled[m];
    Serial.printf("M%d: +%.0f deg\n", m, TEST_DEG);
    setEnable(m, true);
    bool ok = moveSteps(m, lroundf(TEST_DEG * stepsPerDeg()));
    delay(300);
    if (ok) { Serial.printf("M%d: -%.0f deg\n", m, TEST_DEG); ok = moveSteps(m, -lroundf(TEST_DEG * stepsPerDeg())); }
    delay(300);
    setEnable(m, was);
    if (!ok) { Serial.println("aborted"); return; }
  }
  Serial.println("test done");
}

// Move all three by 'deg[]' degrees at once. Every motor with a non-zero target must be enabled.
static bool moveDeg3(const float deg[3]) {
  long s[3];
  for (int m = 0; m < 3; m++) {
    s[m] = lroundf(deg[m] * stepsPerDeg());
    if (s[m] && !enabled[m]) { Serial.printf("M%d not enabled - use: e %d 1\n", m, m); return false; }
  }
  return moveSteps3(s);
}

// Automatic simultaneous test. Enables all motors, runs the sequence, restores the previous enable state.
// Every step ends with the shafts back at the start, so net position error shows up in 'p' as non-zero.
static void autoTestSync() {
  struct Step { const char *name; float k[3]; };
  const Step seq[] = {
    { "all +",                 { 1.00f,  1.00f,  1.00f} },
    { "all -",                 {-1.00f, -1.00f, -1.00f} },
    { "ratio 1 : 1/2 : 1/4",   { 1.00f,  0.50f,  0.25f} },
    { "back",                  {-1.00f, -0.50f, -0.25f} },
    { "mixed dir +,-,+/2",     { 1.00f, -1.00f,  0.50f} },
    { "back",                  {-1.00f,  1.00f, -0.50f} },
  };
  bool was[3];
  for (int m = 0; m < 3; m++) { was[m] = enabled[m]; setEnable(m, true); }

  bool ok = true;
  for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]) && ok; i++) {
    float d[3];
    for (int m = 0; m < 3; m++) d[m] = seq[i].k[m] * TEST_DEG;
    Serial.printf("%s: %.0f / %.0f / %.0f deg\n", seq[i].name, d[0], d[1], d[2]);
    ok = moveDeg3(d);
    delay(300);
  }
  for (int m = 0; m < 3; m++) setEnable(m, was[m]);
  Serial.println(ok ? "sync test done" : "aborted");
  printStatus();
}

static void handleLine(char *line) {
  char t[8];
  int m, on;
  long n;
  float x;
  switch (line[0]) {
    case 'h': case '?': printHelp(); break;
    case 'p': printStatus(); break;
    case 'z': pos[0] = pos[1] = pos[2] = 0; Serial.println("zeroed"); break;
    case 't': autoTest(); break;
    case 'y': autoTestSync(); break;
    case 'e':
      if (sscanf(line, "e %7s %d", t, &on) == 2) {
        if (t[0] == 'a') { for (int j = 0; j < 3; j++) setEnable(j, on); }
        else if ((m = atoi(t)) >= 0 && m <= 2) setEnable(m, on);
        else { Serial.println("motor must be 0-2 or a"); break; }
        printStatus();
      } else Serial.println("usage: e <0|1|2|a> <0|1>");
      break;
    case 'm':
      if (sscanf(line, "m %d %f", &m, &x) == 2 && m >= 0 && m <= 2) {
        if (!enabled[m]) { Serial.println("motor not enabled - use: e <m> 1"); break; }
        Serial.println(moveSteps(m, lroundf(x * stepsPerDeg())) ? "done" : "aborted");
      } else Serial.println("usage: m <0|1|2> <deg>");
      break;
    case 'g': {
      float d[3];
      if (sscanf(line, "g %f %f %f", &d[0], &d[1], &d[2]) == 3) {
        bool any = d[0] != 0 || d[1] != 0 || d[2] != 0;
        if (!any) { Serial.println("nothing to move"); break; }
        bool ok = true;
        for (int j = 0; j < 3; j++) if (d[j] != 0 && !enabled[j]) { Serial.printf("M%d not enabled - use: e %d 1\n", j, j); ok = false; }
        if (!ok) break;
        Serial.println(moveDeg3(d) ? "done" : "aborted");
      } else Serial.println("usage: g <d0> <d1> <d2>  (signed degrees, 0 = motor stays)");
      break;
    }
    case 's':
      if (sscanf(line, "s %d %ld %f", &m, &n, &x) == 3 && m >= 0 && m <= 2 && x >= 2) {
        if (!enabled[m]) { Serial.println("motor not enabled - use: e <m> 1"); break; }
        slowSteps(m, n, (uint32_t)x);
      } else Serial.println("usage: s <0|1|2> <n> <ms>, ms >= 2");
      break;
    case 'v':
      if (sscanf(line, "v %f", &x) == 1 && x > START_DEG_S) vmaxDegS = x;
      else Serial.printf("usage: v <deg/s>, must be > %.0f\n", START_DEG_S);
      printStatus();
      break;
    case 'a':
      if (sscanf(line, "a %f", &x) == 1 && x > 0) accDegS2 = x;
      else Serial.println("usage: a <deg/s2>, must be > 0");
      printStatus();
      break;
    default: Serial.println("unknown command, h for help");
  }
}

void setup() {
  Serial.begin(115200);
  for (int m = 0; m < 3; m++) {
    digitalWrite(EN_PIN[m], HIGH);                 // latch HIGH (disabled) before the pin becomes an output
    pinMode(EN_PIN[m], OUTPUT);
    digitalWrite(STEP_PIN[m], LOW);
    pinMode(STEP_PIN[m], OUTPUT);
    digitalWrite(DIR_PIN[m], LOW);
    pinMode(DIR_PIN[m], OUTPUT);
  }
  delay(300);
  Serial.println("\nTeleArm A4988 test - all drivers start DISABLED");
  printStatus();
  printHelp();
}

void loop() {
  static char buf[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; handleLine(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) buf[len++] = c;
  }
}