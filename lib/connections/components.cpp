#include "connections.h"
#include "configurations.h"
#include <SPI.h>
#include <math.h>

static LedMode  ledMode  = LED_OFF;
static bool     ledLevel = false;
static uint32_t ledLastMs = 0;

// Two independent SPI buses (pins are final, see configurations.cpp)
static SPIClass spi6500(VSPI);
static SPIClass spi9250(HSPI);

MPU6500_WE imu6500 = MPU6500_WE(&spi6500, csPin_6500, mosiPin_6500, misoPin_6500, sckPin_6500, useSPI);
MPU9250_WE imu9250 = MPU9250_WE(&spi9250, csPin_9250, mosiPin_9250, misoPin_9250, sckPin_9250, useSPI);

// The upper-arm slot normally holds an MPU9250 (WHO_AM_I 0x71). If a plain MPU6500 (WHO_AM_I 0x70) is fitted there
// instead, MPU9250_WE::init() refuses it and never wakes the chip, so a second driver object on the same
// pins is used for that case (6-axis only, no magnetometer).
MPU6500_WE imuUpper6500 = MPU6500_WE(&spi9250, csPin_9250, mosiPin_9250, misoPin_9250, sckPin_9250, useSPI);
static MPU6500_WE *upper = &imu9250;
static bool upperIs9250 = true;

static bool magOk = false, upperOk = false, foreOk = false, benchLoaded = false;

// Same settings for both IMUs (MPU9250_WE derives from MPU6500_WE).
// Internal rate 1 kHz + DLPF 4, polled at SAMPLE_RATE_HZ: every poll reads the freshest sample.
// (With a 200 Hz internal rate the poll would sometimes see a sample twice or skip one.)
static void configureIMU(MPU6500_WE &m) {
    m.enableGyrDLPF();
    m.setGyrDLPF(MPU9250_DLPF_4);
    m.setSampleRateDivider(0);
    m.setGyrRange(MPU9250_GYRO_RANGE_500);
    m.setAccRange(MPU9250_ACC_RANGE_2G);
    m.enableAccDLPF(true);
    m.setAccDLPF(MPU9250_DLPF_4);
}
static void applyFlip(IMUData &d, const float f[3]) {
    d.acc = xyzFloat(d.acc.x * f[0], d.acc.y * f[1], d.acc.z * f[2]);
    d.gyr = xyzFloat(d.gyr.x * f[0], d.gyr.y * f[1], d.gyr.z * f[2]);
    // raw mag is in AK8963 axes: MPU x = AK y, MPU y = AK x, MPU z = -AK z
    d.mag = xyzFloat(d.mag.x * f[1], d.mag.y * f[0], d.mag.z * f[2]);
}


IMUData obtainIMUData(MPU6500_WE &mpu) {
    IMUData d;
    d.time = micros();
    d.acc = mpu.getGValues();
    d.gyr = mpu.getGyrValues();
    d.mag = xyzFloat(0.0f, 0.0f, 0.0f); // Zero value because mpu6500 has no magnetometer.
    return d;
}

IMUData obtainIMUData(MPU9250_WE &mpu) {
    IMUData d = obtainIMUData(static_cast<MPU6500_WE &>(mpu));
    d.mag = mpu.getMagValues();
    return d;
}

bool MPUInit() {
    bool ok = true;

    upper = &imu9250; upperIs9250 = true; magOk = false; upperOk = foreOk = benchLoaded = false;
    if (imu9250.init()) {
        upperOk = true; logMsg(LOGLVL_INFO, "[IMU] upper arm: MPU9250 found");
        magOk = imu9250.initMagnetometer();
        if (!magOk) logMsg(LOGLVL_WARN, "[IMU] AK8963 magnetometer does not respond -> 6-axis only");
    } else if (imuUpper6500.init()) {
        upper = &imuUpper6500; upperIs9250 = false; upperOk = true;
        logMsg(LOGLVL_WARN, "[IMU] upper arm: MPU6500 found (no magnetometer) -> 6-axis only");
    } else {
        logMsg(LOGLVL_ERROR, "[IMU] upper arm: no MPU9250/MPU6500 answers - check wiring CS=%d MOSI=%d MISO=%d SCK=%d and 3.3 V", csPin_9250, mosiPin_9250, misoPin_9250, sckPin_9250);
        ok = false;
    }
    if (imu6500.init()) { foreOk = true; logMsg(LOGLVL_INFO, "[IMU] forearm: MPU6500 found"); }
    else { logMsg(LOGLVL_ERROR, "[IMU] forearm: MPU6500 does not respond - check wiring CS=%d MOSI=%d MISO=%d SCK=%d and 3.3 V", csPin_6500, mosiPin_6500, misoPin_6500, sckPin_6500); ok = false; }
    if (!ok) return false;

    BenchOffsets b;
    if (loadBenchOffsets(b)) {
        benchLoaded = true;
        upper->setAccOffsets(b.acc9250);
        upper->setGyrOffsets(b.gyr9250);
        imu6500.setAccOffsets(b.acc6500);
        imu6500.setGyrOffsets(b.gyr6500);
    } else {
        logMsg(LOGLVL_WARN, "[IMU] no bench offsets stored: hold the button while powering on to create them");
    }

    configureIMU(*upper);
    configureIMU(imu6500);
    if (magOk) imu9250.setMagOpMode(AK8963_CONT_MODE_100HZ);
    delay(100);
    return true;
}

bool magnetometerAvailable() { return magOk; }

ImuHardwareInfo imuHardwareInfo() { ImuHardwareInfo h; h.upperOk = upperOk; h.foreOk = foreOk; h.upperIs9250 = upperIs9250; h.magOk = magOk; h.benchLoaded = benchLoaded; return h; }

static bool plausible(const IMUData &d) {
    const float a = vnorm(d.acc), g = vnorm(d.gyr);
    return isfinite(a) && isfinite(g) && a > 0.3f && a < 3.0f && g < 2000.0f;
}

bool readIMUs(IMUData &i9250, IMUData &i6500) {
    i9250 = upperIs9250 ? obtainIMUData(imu9250) : obtainIMUData(*upper);
    i6500 = obtainIMUData(imu6500);
    applyFlip(i9250, FLIP_UPPER);
    applyFlip(i6500, FLIP_FORE);
    const bool ok = plausible(i9250) && plausible(i6500);
    static uint32_t bad = 0;
    if (!ok && (bad++ % 200) == 0)       // visible diagnosis instead of a silent stall
        logMsg(LOGLVL_WARN, "[IMU] implausible data: upper |acc|=%.2f g |gyr|=%.0f dps, forearm |acc|=%.2f g |gyr|=%.0f dps (0 = chip asleep / not wired)",
                      vnorm(i9250.acc), vnorm(i9250.gyr), vnorm(i6500.acc), vnorm(i6500.gyr));
    return ok;
}

bool benchCalibrateIMUs() {
    logMsg(LOGLVL_INFO, "[BENCH] keep both IMUs flat (z up) and still (takes a few seconds)...");
    logFlush(300);                       // autoOffsets() blocks for seconds: get the prompt out first
    upper->autoOffsets();
    imu6500.autoOffsets();

    BenchOffsets b;
    b.acc9250 = upper->getAccOffsets();  b.gyr9250 = upper->getGyrOffsets();
    b.acc6500 = imu6500.getAccOffsets();  b.gyr6500 = imu6500.getGyrOffsets();

    // autoOffsets assumes z = +1 g. An IMU that is not flat gives huge offsets: refuse them.
    const xyzFloat *acc[2] = { &b.acc9250, &b.acc6500 };
    const xyzFloat *gyr[2] = { &b.gyr9250, &b.gyr6500 };
    bool sane = true;
    for (int i = 0; i < 2; i++) {
        if (fabsf(acc[i]->x) > 4000.0f || fabsf(acc[i]->y) > 4000.0f || fabsf(acc[i]->z) > 4000.0f) sane = false;
        if (fabsf(gyr[i]->x) > 2000.0f || fabsf(gyr[i]->y) > 2000.0f || fabsf(gyr[i]->z) > 2000.0f) sane = false;
    }
    configureIMU(*upper);        // autoOffsets changed the ranges / DLPF
    configureIMU(imu6500);
    if (!sane) {
        logMsg(LOGLVL_ERROR, "[BENCH] offsets implausible (IMU not flat or moving) - NOT saved");
        upper->setAccOffsets(xyzFloat(0, 0, 0)); upper->setGyrOffsets(xyzFloat(0, 0, 0));
        imu6500.setAccOffsets(xyzFloat(0, 0, 0)); imu6500.setGyrOffsets(xyzFloat(0, 0, 0));
        return false;
    }
    const bool saved = saveBenchOffsets(b);
    if (saved) logMsg(LOGLVL_INFO, "[BENCH] offsets saved"); else logMsg(LOGLVL_ERROR, "[BENCH] could not write offsets to flash");
    return saved;
}

void LEDSet(LedMode m) {
    if (m == ledMode) return;                 // keep blink phase if mode unchanged
    ledMode = m; ledLastMs = millis();
    ledLevel = (m != LED_OFF);                // every pattern starts ON (except OFF)
    digitalWrite(LED_CAL, ledLevel ? HIGH : LOW);
}

void LEDService() {
    if (ledMode == LED_OFF || ledMode == LED_ON) return;
    const uint32_t half = (ledMode == LED_SLOW) ? LED_BLINK_INT / 2
                        : (ledMode == LED_NORMAL) ? LED_BLINK_INT / 4
                        : LED_BLINK_INT / 13;   // FAST ≈ 150 ms
    const uint32_t now = millis();
    if (now - ledLastMs >= half) {
        ledLastMs = now; ledLevel = !ledLevel;
        digitalWrite(LED_CAL, ledLevel ? HIGH : LOW);
    }
}