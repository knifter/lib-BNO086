// Stream raw and calibrated sensor vectors as CSV, one line per report.
// For qualifying the fusion output against the underlying data.
//
//   t_us,sensor,x,y,z,accuracy
//
// sensor: RAWACC/RAWGYR/RAWMAG in ADC counts, ACC m/s^2, GYR rad/s,
// MAG uT (calibrated), MAGU uT (uncalibrated, hard-iron bias not removed),
// RV quaternion as w,x,y,z instead of x,y,z.
//
// Built on BNO086_Core with an explicit BNO086_I2CLink: every report goes to
// the onReport() handler and nothing else is needed, so the BNO086 class (its
// getters and per-sensor value storage, ~2 KB) is left out.

#include <Arduino.h>
#include <Wire.h>
#include <BNO086_Core.h>
#include <BNO086_I2CLink.h>

#define SDA_PIN     4
#define SCL_PIN     3
#define INT_PIN     BNO086_NO_PIN
#define RST_PIN     BNO086_NO_PIN

#define INTERVAL_US 50000           // 20 Hz per sensor

BNO086_I2CLink imuLink(Wire, BNO086_I2C_ADDRESS, INT_PIN, RST_PIN);
BNO086_Core imu(imuLink);

static const char* nameOf(const uint8_t id)
{
    switch(id)
    {
        case BNO086_Core::RAW_ACCELEROMETER:             return "RAWACC";
        case BNO086_Core::RAW_GYROSCOPE:                 return "RAWGYR";
        case BNO086_Core::RAW_MAGNETOMETER:              return "RAWMAG";
        case BNO086_Core::ACCELEROMETER:                 return "ACC";
        case BNO086_Core::GYROSCOPE:                     return "GYR";
        case BNO086_Core::MAGNETIC_FIELD:                return "MAG";
        case BNO086_Core::MAGNETIC_FIELD_UNCALIBRATED:   return "MAGU";
        case BNO086_Core::ROTATION_VECTOR:               return "RV";
        default:                                         return "?";
    };
};

// Called for every report. Printing here is fine for a demo at these rates;
// in a real application copy the report into a buffer instead.
static void onReport(const BNO086_Core::SensorReport& ev, void* ctx)
{
    BNO086_Core::Vector v;
    BNO086_Core::Quaternion q;
    if(BNO086_Core::vectorOf(ev, v))
    {
        Serial.printf("%llu,%s,%.4f,%.4f,%.4f,%d\n", ev.timestamp, nameOf(ev.sensorId),
            v.x, v.y, v.z, ev.status & 0x03);
    }
    else if(BNO086_Core::quaternionOf(ev, q))
    {
        Serial.printf("%llu,%s,%.5f,%.5f,%.5f,%.5f,%d\n", ev.timestamp, nameOf(ev.sensorId),
            q.w, q.x, q.y, q.z, ev.status & 0x03);
    };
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

    imu.onReport(onReport);
    imu.enable(BNO086_Core::RAW_ACCELEROMETER, INTERVAL_US);
    imu.enable(BNO086_Core::RAW_GYROSCOPE, INTERVAL_US);
    imu.enable(BNO086_Core::RAW_MAGNETOMETER, INTERVAL_US);
    imu.enable(BNO086_Core::ACCELEROMETER, INTERVAL_US);
    imu.enable(BNO086_Core::GYROSCOPE, INTERVAL_US);
    imu.enable(BNO086_Core::MAGNETIC_FIELD, INTERVAL_US);
    imu.enable(BNO086_Core::MAGNETIC_FIELD_UNCALIBRATED, INTERVAL_US);
    imu.enable(BNO086_Core::ROTATION_VECTOR, INTERVAL_US);

    Serial.println("t_us,sensor,x,y,z,accuracy");
};

void loop()
{
    imu.service();
};
