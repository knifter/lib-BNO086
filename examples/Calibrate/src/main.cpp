// Calibration workflow, driven from the serial monitor.
//
//  1. 'a'  enable accel + gyro + mag calibration
//  2. In a clean magnetic environment, move the sensor slowly through all
//     orientations (figure-8s, tumbling) until MAG accuracy shows 3.
//     Leave it still for a few seconds for the gyro bias.
//  3. 's'  save the calibration (DCD) to the hub's flash
//  4. 'l'  lock: magnetometer calibration off, accel + gyro on, auto-save off
//          (on a boat the mag calibration would otherwise keep adapting to
//          local disturbances: engine, steel, loudspeakers)
//
//  'd' back to the hub default (accel + mag), 'c' clear DCD and reset,
//  'q' query the current calibration enable mask, 'i' info / statistics.
//
// The enable mask is runtime state on the hub: it is back to default after
// a hub reset. The library re-applies whatever you set last, so in your
// application call setCalibration() once in setup().

#include <Arduino.h>
#include <Wire.h>
#include <BNO086.h>

#define SDA_PIN     4
#define SCL_PIN     3
#define INT_PIN     BNO086_NO_PIN
#define RST_PIN     BNO086_NO_PIN

BNO086_I2C imu(Wire, BNO086_I2C_ADDRESS, INT_PIN, RST_PIN);

static void result(const char* what, const bool ok)
{
    Serial.printf(">> %s: %s (err %d)\n", what, ok ? "ok" : "FAILED", imu.lastError());
};

static void info()
{
    const BNO086::ProductIds& ids = imu.productIds();
    for(uint8_t n = 0; n < ids.numEntries; n++)
    {
        Serial.printf(">> part %lu  sw %u.%u.%u  build %lu\n",
            (unsigned long)ids.entry[n].swPartNumber, ids.entry[n].swVersionMajor,
            ids.entry[n].swVersionMinor, ids.entry[n].swVersionPatch,
            (unsigned long)ids.entry[n].swBuildNumber);
    };
    const BNO086::Stats& s = imu.stats();
    Serial.printf(">> resets %lu  recoveries %lu  reapply errors %lu\n",
        (unsigned long)s.resets, (unsigned long)s.recoveries, (unsigned long)s.reapplyErrors);
    BNO086::SensorStats rv = imu.sensorStats(BNO086::ROTATION_VECTOR);
    Serial.printf(">> RV: %lu reports, %lu missed, requested %lu us, granted %lu us\n",
        (unsigned long)rv.count, (unsigned long)rv.gaps,
        (unsigned long)rv.interval_us, (unsigned long)rv.granted_us);
};

void setup()
{
    Serial.begin(115200);
    // Give the USB host up to 3 s to (re)open the port, or the first lines are lost
    for(uint32_t t0 = millis(); !Serial && (millis() - t0) < 3000; )
        delay(10);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    if(!imu.begin())
    {
        Serial.printf("BNO086 not found (err %d)\n", imu.lastError());
        while(true)
            delay(1000);
    };

    imu.enable(BNO086::ROTATION_VECTOR, 100000);
    imu.enable(BNO086::ACCELEROMETER, 100000);
    imu.enable(BNO086::GYROSCOPE, 100000);
    imu.enable(BNO086::MAGNETIC_FIELD, 100000);

    Serial.println("keys: a=cal all, s=save, l=lock (mag off), d=default, c=clear+reset, q=query, i=info");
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
            case 'q':
            {
                uint8_t mask = 0;
                bool ok = imu.getCalibration(mask);
                Serial.printf(">> calibration: accel %d gyro %d mag %d planar %d\n",
                    (mask & BNO086::CAL_ACCEL) != 0, (mask & BNO086::CAL_GYRO) != 0,
                    (mask & BNO086::CAL_MAG) != 0, (mask & BNO086::CAL_PLANAR) != 0);
                result("query", ok);
                break;
            };
            case 'i':
                info();
                break;
            default:
                break;
        };
    };

    static uint32_t last = 0;
    if(millis() - last >= 500)
    {
        last = millis();
        BNO086::Vector m = imu.mag();
        float field = sqrtf(m.x * m.x + m.y * m.y + m.z * m.z);
        Serial.printf("acc: ACC %d GYR %d MAG %d RV %d   |B| %5.1f uT   heading %6.1f deg (+/-%.1f)\n",
            imu.accuracy(BNO086::ACCELEROMETER), imu.accuracy(BNO086::GYROSCOPE),
            imu.accuracy(BNO086::MAGNETIC_FIELD), imu.accuracy(BNO086::ROTATION_VECTOR),
            field, degrees(imu.heading()), degrees(imu.headingAccuracy()));
    };
};
