// Debug stream for tools/imu_viewer (protocol: docs/imu-stream-protocol.md).
//
// One line per SH-2 report:   @<TAG>,<t_us>,<acc>,<v1>,<v2>,...
// Lines not starting with '@' are free text and show up in the viewer console.
//
// Serial commands (calibration workflow, see the Calibrate example):
//   a = calibrate accel+gyro+mag   s = save DCD   l = lock (mag cal off)
//   d = hub default calibration    c = clear DCD + reset   i = statistics

#include <Arduino.h>
#include <Wire.h>
#include <BNO086.h>

#define SDA_PIN         4
#define SCL_PIN         3
#define INT_PIN         BNO086_NO_PIN
#define RST_PIN         BNO086_NO_PIN

#define INTERVAL_US     20000       // 50 Hz per report
#define STATUS_MS       5000        // free-text status line interval

BNO086_I2C imu(Wire, BNO086_I2C_ADDRESS, INT_PIN, RST_PIN);

static void onImuReport(const BNO086::SensorReport& e, void* ctx)
{
    const unsigned acc = e.status & 3;
    const unsigned long long t = e.timestamp;
    switch(e.sensorId)
    {
        case SH2_ACCELEROMETER:
            Serial.printf("@A,%llu,%u,%.4f,%.4f,%.4f\n", t, acc,
                e.un.accelerometer.x, e.un.accelerometer.y, e.un.accelerometer.z);
            break;
        case SH2_LINEAR_ACCELERATION:
            Serial.printf("@L,%llu,%u,%.4f,%.4f,%.4f\n", t, acc,
                e.un.linearAcceleration.x, e.un.linearAcceleration.y, e.un.linearAcceleration.z);
            break;
        case SH2_GRAVITY:
            Serial.printf("@G,%llu,%u,%.4f,%.4f,%.4f\n", t, acc,
                e.un.gravity.x, e.un.gravity.y, e.un.gravity.z);
            break;
        case SH2_GYROSCOPE_CALIBRATED:
            Serial.printf("@W,%llu,%u,%.4f,%.4f,%.4f\n", t, acc,
                e.un.gyroscope.x, e.un.gyroscope.y, e.un.gyroscope.z);
            break;
        case SH2_MAGNETIC_FIELD_CALIBRATED:
            Serial.printf("@M,%llu,%u,%.4f,%.4f,%.4f\n", t, acc,
                e.un.magneticField.x, e.un.magneticField.y, e.un.magneticField.z);
            break;
        case SH2_MAGNETIC_FIELD_UNCALIBRATED:
            Serial.printf("@U,%llu,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n", t, acc,
                e.un.magneticFieldUncal.x, e.un.magneticFieldUncal.y, e.un.magneticFieldUncal.z,
                e.un.magneticFieldUncal.biasX, e.un.magneticFieldUncal.biasY, e.un.magneticFieldUncal.biasZ);
            break;
        case SH2_ROTATION_VECTOR:
            Serial.printf("@R,%llu,%u,%.6f,%.6f,%.6f,%.6f,%.4f\n", t, acc,
                e.un.rotationVector.i, e.un.rotationVector.j, e.un.rotationVector.k,
                e.un.rotationVector.real, e.un.rotationVector.accuracy);
            break;
        case SH2_GAME_ROTATION_VECTOR:
            Serial.printf("@Q,%llu,%u,%.6f,%.6f,%.6f,%.6f\n", t, acc,
                e.un.gameRotationVector.i, e.un.gameRotationVector.j, e.un.gameRotationVector.k,
                e.un.gameRotationVector.real);
            break;
        default:
            break;
    };
};

static void result(const char* what, const bool ok)
{
    Serial.printf("# %s: %s (err %d)\n", what, ok ? "ok" : "FAILED", imu.lastError());
};

static void status()
{
    static const BNO086::Sensor sensors[] =
    {
        BNO086::ACCELEROMETER, BNO086::LINEAR_ACCELERATION, BNO086::GRAVITY, BNO086::GYROSCOPE,
        BNO086::MAGNETIC_FIELD, BNO086::MAGNETIC_FIELD_UNCALIBRATED,
        BNO086::ROTATION_VECTOR, BNO086::GAME_ROTATION_VECTOR,
    };
    static const char tags[] = "ALGWMURQ";

    const BNO086::Stats& s = imu.stats();
    Serial.printf("# resets %lu  recoveries %lu  reapply errors %lu  missed:",
        (unsigned long)s.resets, (unsigned long)s.recoveries, (unsigned long)s.reapplyErrors);
    for(uint8_t n = 0; n < sizeof(sensors) / sizeof(sensors[0]); n++)
        Serial.printf(" %c=%lu", tags[n], (unsigned long)imu.sensorStats(sensors[n]).gaps);
    Serial.println();
};

void setup()
{
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    // Never block on USB-CDC when no terminal is reading
    Serial.setTxTimeoutMs(0);
#endif
    // Give the USB host up to 3 s to (re)open the port, or the first lines are lost
    for(uint32_t t0 = millis(); !Serial && (millis() - t0) < 3000; )
        delay(10);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    if(!imu.begin())
    {
        while(true)
        {
            Serial.printf("# BNO086 not found (err %d)\n", imu.lastError());
            delay(1000);
        };
    };

    const BNO086::ProductIds& ids = imu.productIds();
    if(ids.numEntries > 0)
        Serial.printf("# BNO086 sw %u.%u.%u build %lu\n", ids.entry[0].swVersionMajor,
            ids.entry[0].swVersionMinor, ids.entry[0].swVersionPatch,
            (unsigned long)ids.entry[0].swBuildNumber);

    imu.onReport(onImuReport);
    imu.enable(BNO086::ACCELEROMETER, INTERVAL_US);
    imu.enable(BNO086::LINEAR_ACCELERATION, INTERVAL_US);
    imu.enable(BNO086::GRAVITY, INTERVAL_US);
    imu.enable(BNO086::GYROSCOPE, INTERVAL_US);
    imu.enable(BNO086::MAGNETIC_FIELD, INTERVAL_US);
    imu.enable(BNO086::MAGNETIC_FIELD_UNCALIBRATED, INTERVAL_US);
    imu.enable(BNO086::ROTATION_VECTOR, INTERVAL_US);
    imu.enable(BNO086::GAME_ROTATION_VECTOR, INTERVAL_US);
    imu.setWatchdog(1000);

    Serial.println("# streaming; keys: a=cal all, s=save, l=lock, d=default, c=clear+reset, i=stats");
};

void loop()
{
    imu.service();

    if(Serial.available())
    {
        switch(Serial.read())
        {
            case 'a':
                result("calibrate accel+gyro+mag",
                    imu.setCalibration(BNO086::CAL_ACCEL | BNO086::CAL_GYRO | BNO086::CAL_MAG));
                break;
            case 's':
                result("save DCD", imu.saveCalibration());
                break;
            case 'l':
                result("calibrate accel+gyro only",
                    imu.setCalibration(BNO086::CAL_ACCEL | BNO086::CAL_GYRO));
                result("auto-save off", imu.setCalibrationAutoSave(false));
                break;
            case 'd':
                result("calibration default", imu.setCalibration(BNO086::CAL_DEFAULT));
                break;
            case 'c':
                result("clear DCD and reset", imu.clearCalibration());
                break;
            case 'i':
                status();
                break;
            default:
                break;
        };
    };

    static uint32_t last = 0;
    if(millis() - last >= STATUS_MS)
    {
        last = millis();
        status();
    };
};
