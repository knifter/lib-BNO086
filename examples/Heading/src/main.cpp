// Simple getters: heading / pitch / roll plus gyro, acceleration and magnetic
// field, printed at 5 Hz. No reports or callbacks: every getter returns the
// latest value of its own sensor.
//
// Also a quick frame check: with the board's +Y axis pointing forward and +Z
// up, turning it clockwise (seen from above) must increase the heading;
// lifting the +Y end must give positive pitch; dipping the +X side positive roll.

#include <Arduino.h>
#include <Wire.h>
#include <BNO086.h>
#include <BNO086_I2C.h>

#define SDA_PIN     4
#define SCL_PIN     3
#define INT_PIN     BNO086_NO_PIN   // H_INTN, strongly recommended
#define RST_PIN     BNO086_NO_PIN   // NRST, optional

BNO086_I2C bus(Wire, BNO086_I2C_ADDRESS, INT_PIN, RST_PIN);
BNO086 imu(bus);

void setup()
{
    Serial.begin(115200);
    // Give the USB host up to 3 s to (re)open the port, or the first lines are lost
    for(uint32_t t0 = millis(); !Serial && (millis() - t0) < 3000; )
        delay(10);
    Serial.println("Heading example starting");
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    if(!imu.begin())
    {
        while(true)
        {
            Serial.printf("BNO086 not found (err %d)\n", imu.lastError());
            delay(1000);
        };
    };
    Serial.println("BNO086 ok");

    imu.enable(BNO086::ROTATION_VECTOR, 100000);    // 100 ms = 10 Hz
    imu.enable(BNO086::GYROSCOPE, 100000);
    imu.enable(BNO086::ACCELEROMETER, 100000);
    imu.enable(BNO086::MAGNETIC_FIELD, 100000);
    imu.setWatchdog(1000);                          // reset the hub if reports stop for 1 s
};

void loop()
{
    imu.service();                                  // call often: reads the reports

    static uint32_t last = 0;
    if(millis() - last < 200)
        return;
    last = millis();

    BNO086::Vector w = imu.gyro();
    BNO086::Vector a = imu.accel();
    BNO086::Vector m = imu.mag();

    Serial.printf("heading %6.1f  pitch %6.1f  roll %6.1f deg (acc %d, +/-%.1f deg)  "
                  "gyro %6.2f %6.2f %6.2f rad/s  acc %6.2f %6.2f %6.2f m/s2  mag %6.1f %6.1f %6.1f uT\n",
        degrees(imu.heading()), degrees(imu.pitch()), degrees(imu.roll()),
        imu.accuracy(BNO086::ROTATION_VECTOR), degrees(imu.headingAccuracy()),
        w.x, w.y, w.z, a.x, a.y, a.z, m.x, m.y, m.z);
};
