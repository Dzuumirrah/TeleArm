// AS5600 bring-up test for the SLAVE ESP32 (3 x AS5600 behind a TCA9548A, shared I2C bus).
//
// Same pins, mux channels and register access as lib/actuation/encoders.cpp, but standalone: only Wire and
// configurations.h, no stepper library. STEP is held LOW and the A4988 drivers are DISABLED (EN# = HIGH), so
// nothing moves and every motor shaft can be turned by hand.
//
// Serial monitor, 115200. Live line at 10 Hz (the encoders are sampled at 200 Hz like the slave loop):
//   [E  12.345] J0 OK raw=2048 abs=180.00 rel=+12.30 jnt=+4.10 | J1 ... | J2 ... | cyc=0.9ms err=0/0/0
//     raw  RAW ANGLE register, 0..4095          abs  raw in degrees, 0..360
//     rel  multi-turn motor-shaft angle since boot / last 'z' (deg)
//     jnt  rel / ENC_TURNS_PER_JOINT_TURN = what the slave firmware would call the joint angle (deg)
//     OK = magnet detected and AGC in range; otherwise NO-MAGNET / MAGNET-WEAK / MAGNET-STRONG / NO-ANSWER
//     cyc  worst time of one 3-encoder read in the last 100 ms (budget: 5 ms per 200 Hz cycle)
// Commands (one character):
//   s  scan I2C: main bus (expect only the TCA9548A) and behind each mux channel (expect one AS5600 at 0x36)
//   z  zero rel/jnt of all three encoders at the current position
//   i  info dump: STATUS, RAW/ANGLE, AGC, MAGNITUDE, ZPOS, CONF of each encoder
//   n  noise test: 400 samples (2 s) with the shafts still -> peak-to-peak and std in counts
//   e  toggle A4988 enable: OFF (default, shaft free) <-> ON (holding torque; use it to see motor-coil noise)
//   h  help
#include <Arduino.h>
#include <Wire.h>
#include "configurations.h"

// ---- AS5600 / TCA9548A ----------------------------------------------------------------------------------
static const uint8_t AS5600_ADDR   = 0x36;
static const uint8_t REG_ZPOS      = 0x01;   // 2 bytes, 12 bit
static const uint8_t REG_CONF      = 0x07;   // 2 bytes
static const uint8_t REG_STATUS    = 0x0B;
static const uint8_t REG_RAW_ANGLE = 0x0C;   // 2 bytes, 12 bit
static const uint8_t REG_ANGLE     = 0x0E;   // 2 bytes, 12 bit (after ZPOS/MPOS and the slow filter)
static const uint8_t REG_AGC       = 0x1A;
static const uint8_t REG_MAGNITUDE = 0x1B;   // 2 bytes, 12 bit
static const uint8_t AS5600_MH = 0x08;       // STATUS: magnet too strong
static const uint8_t AS5600_ML = 0x10;       // STATUS: magnet too weak
static const uint8_t AS5600_MD = 0x20;       // STATUS: magnet detected
static const uint8_t ENC_NO_ANSWER = 0xFF;

static const float    COUNTS_TO_DEG = 360.0f / 4096.0f;
static const uint32_t LOOP_US  = 5000;       // 200 Hz, same as the slave loop
static const uint32_t PRINT_MS = 1000;       // 1 Hz status line

static int curCh = -1;                       // mux channel currently selected, -1 = unknown / none

static bool muxWrite(uint8_t mask) {
    Wire.beginTransmission(TCA9548A_ADDR);
    Wire.write(mask);
    return Wire.endTransmission() == 0;
}

static bool muxSelect(uint8_t ch) {          // same behaviour as encoders.cpp
    if (curCh == ch) return true;
    if (!muxWrite((uint8_t)(1u << ch))) { curCh = -1; return false; }
    curCh = ch;
    return true;
}

static bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(AS5600_ADDR, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
    return true;
}

static bool encRead(int j, uint8_t reg, uint8_t *buf, uint8_t n) {
    return muxSelect(SLV_ENC_MUX_CH[j]) && readRegs(reg, buf, n);
}

static uint8_t encStatus(int j) {            // = encoderStatus() in the slave firmware
    uint8_t s;
    if (!encRead(j, REG_STATUS, &s, 1)) return ENC_NO_ANSWER;
    return s & (AS5600_MD | AS5600_ML | AS5600_MH);
}

static bool enc12(int j, uint8_t reg, uint16_t &v) {   // any 12-bit register pair; RAW ANGLE = encoderRaw()
    uint8_t b[2];
    if (!encRead(j, reg, b, 2)) return false;
    v = (uint16_t)(((b[0] & 0x0F) << 8) | b[1]);
    return true;
}

static const char *statusText(uint8_t s) {
    if (s == ENC_NO_ANSWER) return "NO-ANSWER";
    if (s & AS5600_ML)      return "MAGNET-WEAK";
    if (s & AS5600_MH)      return "MAGNET-STRONG";
    if (!(s & AS5600_MD))   return "NO-MAGNET";
    return "OK";
}

static int wrapDelta(int d) {                // shortest signed step between two 12-bit angles
    if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
    return d;
}

// ---- live state -----------------------------------------------------------------------------------------
struct Enc {
    uint8_t  status   = ENC_NO_ANSWER;
    uint16_t raw      = 0;
    uint16_t prev     = 0;
    bool     havePrev = false;
    int32_t  total    = 0;                   // unwrapped counts since boot / last zero
    uint32_t errs     = 0;                   // failed reads
};
static Enc      enc[3];
static uint32_t nextLoopUs = 0, lastPrintMs = 0, cycMaxUs = 0;
static bool     driversOn  = false;

static void sampleAll() {
    for (int j = 0; j < 3; j++) {
        Enc &e = enc[j];
        uint16_t raw;
        e.status = encStatus(j);
        if (e.status == ENC_NO_ANSWER || !enc12(j, REG_RAW_ANGLE, raw)) {
            e.status = ENC_NO_ANSWER; e.errs++; continue;
        }
        if (e.havePrev) e.total += wrapDelta((int)raw - (int)e.prev);
        e.prev = e.raw = raw; e.havePrev = true;
    }
}

static void printLine() {
    char buf[320];
    int n = snprintf(buf, sizeof(buf), "[E %7.3f]", millis() / 1000.0f);
    for (int j = 0; j < 3 && n < (int)sizeof(buf); j++) {
        const Enc &e = enc[j];
        if (e.status == ENC_NO_ANSWER) {
            n += snprintf(buf + n, sizeof(buf) - n, " J%d NO-ANSWER |", j);
        } else {
            const float rel = e.total * COUNTS_TO_DEG;
            n += snprintf(buf + n, sizeof(buf) - n, " J%d %s raw=%4u abs=%6.2f rel=%+8.2f jnt=%+7.2f |",
                          j, statusText(e.status), (unsigned)e.raw, e.raw * COUNTS_TO_DEG,
                          rel, rel / ENC_TURNS_PER_JOINT_TURN[j]);
        }
    }
    if (n < (int)sizeof(buf))
        snprintf(buf + n, sizeof(buf) - n, " cyc=%.2fms err=%lu/%lu/%lu", cycMaxUs / 1000.0f,
                 (unsigned long)enc[0].errs, (unsigned long)enc[1].errs, (unsigned long)enc[2].errs);
    Serial.println(buf);
}

// ---- commands -------------------------------------------------------------------------------------------
static void scanBus() {
    Serial.println("[S] I2C scan");
    curCh = -1;
    if (!muxWrite(0x00)) {                   // all channels off: only devices NOT behind the mux stay visible
        Serial.printf("[S] TCA9548A does not answer at 0x%02X -> check 3V3, SDA=GPIO%d SCL=GPIO%d, A0..A2, pull-ups\n",
                      TCA9548A_ADDR, SLV_I2C_SDA, SLV_I2C_SCL);
    }
    Serial.print("[S] main bus  :");
    int cnt = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X%s", a, a == TCA9548A_ADDR ? "(TCA9548A)" : ""); cnt++; }
    }
    Serial.println(cnt ? "" : " nothing");
    for (int j = 0; j < 3; j++) {
        const uint8_t ch = SLV_ENC_MUX_CH[j];
        Serial.printf("[S] J%d, mux ch%u:", j, ch);
        if (!muxSelect(ch)) { Serial.println(" cannot select channel"); continue; }
        cnt = 0;
        bool as5600 = false;
        for (uint8_t a = 0x08; a < 0x78; a++) {
            if (a == TCA9548A_ADDR) continue;
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); cnt++; if (a == AS5600_ADDR) as5600 = true; }
        }
        if (!cnt)         Serial.println(" nothing -> check the AS5600 cable, 3V3/GND and the SDx/SCx wires of this channel");
        else if (as5600)  Serial.printf("  -> AS5600 found, %s\n", statusText(encStatus(j)));
        else              Serial.println("  -> no AS5600 at 0x36");
    }
    curCh = -1;                              // the scan changed the selection: force a fresh muxSelect()
}

static void printInfo() {
    Serial.println("[I] AS5600 registers (AGC target at 3.3 V: about half of 0..255; 0 = magnet too strong, 255 = too weak)");
    for (int j = 0; j < 3; j++) {
        uint8_t st = encStatus(j), agc = 0, c[2] = {0, 0};
        uint16_t raw = 0, ang = 0, mag = 0, zpos = 0;
        if (st == ENC_NO_ANSWER) { Serial.printf("[I] J%d (mux ch%u): NO ANSWER\n", j, SLV_ENC_MUX_CH[j]); continue; }
        enc12(j, REG_RAW_ANGLE, raw); enc12(j, REG_ANGLE, ang); enc12(j, REG_MAGNITUDE, mag);
        enc12(j, REG_ZPOS, zpos);     encRead(j, REG_AGC, &agc, 1); encRead(j, REG_CONF, c, 2);
        const uint16_t conf = (uint16_t)((c[0] << 8) | c[1]);
        Serial.printf("[I] J%d (mux ch%u): %s  STATUS=0x%02X MD=%d ML=%d MH=%d | RAW=%u ANGLE=%u | AGC=%u MAG=%u\n",
                      j, SLV_ENC_MUX_CH[j], statusText(st), st, !!(st & AS5600_MD), !!(st & AS5600_ML), !!(st & AS5600_MH),
                      raw, ang, agc, mag);
        Serial.printf("      ZPOS=%u CONF=0x%04X (PM=%u HYST=%u SF=%u FTH=%u WD=%u; power-up default is all 0)\n",
                      zpos, conf, conf & 3, (conf >> 2) & 3, (conf >> 8) & 3, (conf >> 10) & 7, (conf >> 13) & 1);
    }
}

static void noiseTest() {
    const int N = 400;                       // 2 s at 200 Hz
    Serial.printf("[N] noise test: keep all shafts still (drivers %s), %d samples at 200 Hz ...\n",
                  driversOn ? "ON" : "OFF", N);
    int  ref[3] = {0, 0, 0}, mn[3] = {0, 0, 0}, mx[3] = {0, 0, 0}, cnt[3] = {0, 0, 0};
    long sum[3] = {0, 0, 0}, sum2[3] = {0, 0, 0};
    uint32_t next = micros();
    for (int k = 0; k < N; k++) {
        next += LOOP_US;
        while ((int32_t)(micros() - next) < 0) yield();
        for (int j = 0; j < 3; j++) {
            uint16_t raw;
            if (!enc12(j, REG_RAW_ANGLE, raw)) continue;
            if (cnt[j] == 0) ref[j] = raw;
            const int d = wrapDelta((int)raw - ref[j]);
            sum[j] += d; sum2[j] += (long)d * d;
            if (d < mn[j]) mn[j] = d;
            if (d > mx[j]) mx[j] = d;
            cnt[j]++;
        }
    }
    for (int j = 0; j < 3; j++) {
        if (cnt[j] == 0) { Serial.printf("[N] J%d: NO ANSWER\n", j); continue; }
        const float mean = (float)sum[j] / cnt[j];
        const float var  = (float)sum2[j] / cnt[j] - mean * mean;
        const float sd   = var > 0 ? sqrtf(var) : 0.0f;
        Serial.printf("[N] J%d: n=%d  p-p=%d counts (%.3f deg)  std=%.2f counts (%.3f deg)\n",
                      j, cnt[j], mx[j] - mn[j], (mx[j] - mn[j]) * COUNTS_TO_DEG, sd, sd * COUNTS_TO_DEG);
    }
}

static void setDrivers(bool on) {
    driversOn = on;
    digitalWrite(SLV_EN_PIN, on ? LOW : HIGH);   // EN#: LOW = enabled
    Serial.printf("[A] A4988 drivers %s (EN# GPIO%d = %s); STEP stays LOW, nothing moves\n",
                  on ? "ON, holding torque" : "OFF, shafts free", SLV_EN_PIN, on ? "LOW" : "HIGH");
}

static void printHelp() {
    Serial.println("[H] s scan I2C | z zero rel/jnt | i info registers | n noise test | e drivers on/off | h help");
}

static void handleSerial() {
    while (Serial.available()) {
        const int c = Serial.read();
        switch (c) {
            case 's': scanBus(); break;
            case 'z':
                for (int j = 0; j < 3; j++) enc[j].total = 0;
                Serial.println("[Z] rel/jnt set to 0 at the current position");
                break;
            case 'i': printInfo(); break;
            case 'n': noiseTest(); break;
            case 'e': setDrivers(!driversOn); break;
            case 'h': case '?': printHelp(); break;
            default: break;                  // ignore CR/LF/space and anything else
        }
    }
}

// ---- Arduino --------------------------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(300);

    // Keep the A4988 drivers off and the STEP/DIR lines at a defined level, so nothing can move or twitch.
    pinMode(SLV_EN_PIN, OUTPUT);
    digitalWrite(SLV_EN_PIN, HIGH);
    for (int j = 0; j < 3; j++) {
        pinMode(SLV_STEP_PIN[j], OUTPUT); digitalWrite(SLV_STEP_PIN[j], LOW);
        pinMode(SLV_DIR_PIN[j],  OUTPUT); digitalWrite(SLV_DIR_PIN[j],  LOW);
    }

    Wire.begin(SLV_I2C_SDA, SLV_I2C_SCL, SLV_I2C_HZ);
    Wire.setTimeOut(100);                      // ms; a missing device must not stall the loop (as in the slave)

    Serial.println();
    Serial.println("=== TeleArm slave: AS5600 test ===");
    Serial.printf("I2C SDA=GPIO%d SCL=GPIO%d %lu Hz, TCA9548A 0x%02X, AS5600 on mux ch %u/%u/%u, A4988 drivers OFF\n",
                  SLV_I2C_SDA, SLV_I2C_SCL, (unsigned long)SLV_I2C_HZ, TCA9548A_ADDR,
                  SLV_ENC_MUX_CH[0], SLV_ENC_MUX_CH[1], SLV_ENC_MUX_CH[2]);
    scanBus();
    printHelp();
    nextLoopUs  = micros() + LOOP_US;
    lastPrintMs = millis();
}

void loop() {
    handleSerial();
    if ((int32_t)(micros() - nextLoopUs) < 0) return;
    nextLoopUs += LOOP_US;
    if ((int32_t)(micros() - nextLoopUs) > (int32_t)(10 * LOOP_US))
        nextLoopUs = micros() + LOOP_US;     // fell far behind (long command): resync instead of catching up

    const uint32_t t0 = micros();
    sampleAll();
    const uint32_t dt = micros() - t0;
    if (dt > cycMaxUs) cycMaxUs = dt;

    if (millis() - lastPrintMs >= PRINT_MS) {
        lastPrintMs += PRINT_MS;
        printLine();
        cycMaxUs = 0;
    }
}