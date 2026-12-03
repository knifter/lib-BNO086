#ifndef __BNO086_H
#define __BNO086_H

// BNO086 (BNO08x) driver: BNO086_Core plus the latest values for simple getters.
//
// BNO086_Core configures and supervises the hub and hands every report to
// processReport(). This class stores the latest report of each sensor there
// and interprets it on demand (quaternion -> Euler once per report), so the
// getters (heading(), pitch(), gyro(), ...) read the latest value of their
// own sensor. Values of different sensors never mix.
//
// For every report as it arrives (high-rate analysis) use onReport(); it is
// called after the values here are updated. Use BNO086_Core directly to skip
// the value storage (~2 KB).
//
// BNO086_I2C (below) is BNO086 with its own BNO086_I2CLink built in: the class
// to use in an application.

#include "BNO086_Core.h"
#include "BNO086_I2CLink.h"

class BNO086 : public BNO086_Core
{
    public:
        BNO086(BNO086_Link& bus);

        // The static conversions of BNO086_Core stay visible next to the getters
        using BNO086_Core::euler;
        using BNO086_Core::heading;

        // ---- Simple getters --------------------------------------------------
        // Each returns the latest value of one sensor. The sensor must be
        // enabled; until its first report arrives the value is 0 (identity
        // quaternion). Orientation getters default to ROTATION_VECTOR; pass e.g.
        // GAME_ROTATION_VECTOR to use another rotation vector.
        bool updated(const Sensor sensor = ROTATION_VECTOR);    // new report since the last updated()/read()? clears the flag
        float heading(const Sensor sensor = ROTATION_VECTOR) const;  // rad 0..2pi, clockwise from (magnetic) north
        float yaw(const Sensor sensor = ROTATION_VECTOR) const;      // rad -pi..pi, clockwise positive
        float pitch(const Sensor sensor = ROTATION_VECTOR) const;    // rad, +Y (bow) up positive
        float roll(const Sensor sensor = ROTATION_VECTOR) const;     // rad, +X (starboard) down positive
        Euler euler(const Sensor sensor = ROTATION_VECTOR) const;
        Quaternion quaternion(const Sensor sensor = ROTATION_VECTOR) const;
        float headingAccuracy(const Sensor sensor = ROTATION_VECTOR) const; // rad, hub's estimate (ROTATION_VECTOR, GEOMAGNETIC_ROTATION_VECTOR, ARVR_ROTATION_VECTOR)
        Vector accel() const;                       // ACCELEROMETER, m/s^2 (incl. gravity)
        Vector linearAccel() const;                 // LINEAR_ACCELERATION, m/s^2
        Vector gravity() const;                     // GRAVITY, m/s^2
        Vector gyro() const;                        // GYROSCOPE, rad/s
        Vector mag() const;                         // MAGNETIC_FIELD, uT
        Vector vector(const Sensor sensor) const;   // any vector sensor (raw: ADC counts)
        uint8_t accuracy(const Sensor sensor) const;    // Accuracy, 0..3

        // ---- Latest full report ----------------------------------------------
        bool available(const Sensor sensor) const;      // new report since the last updated()/read()
        bool read(const Sensor sensor, SensorReport& report); // copy latest, clears the flag
        const SensorReport& latest(const Sensor sensor) const; // latest (zeroed if never received)

    protected:
        void processReport(const SensorReport& report, const uint8_t index) override;

    private:
        struct Value
        {
            SensorReport report;
            bool fresh;
            // Euler angles of report, computed on first use after each report
            mutable bool eulerValid;
            mutable Euler euler;
        };

        const Value* _value(const Sensor sensor) const;
        Euler _euler(const Sensor sensor) const;

        Value _values[NUM_SENSORS];
};

// BNO086 over I2C in one object:
//
//   BNO086_I2C imu(Wire, BNO086_I2C_ADDRESS, INT_PIN, RST_PIN);
//
// For other combinations (BNO086_Core without the getters, a shared or custom
// link) construct a BNO086_I2CLink and a BNO086 / BNO086_Core separately.
class BNO086_I2C : public BNO086
{
    public:
        // Same arguments as BNO086_I2CLink. The base class only stores a
        // reference to _link here; the link is first used in begin().
        BNO086_I2C(TwoWire& wire, const uint8_t addr = BNO086_I2C_ADDRESS,
                   const int8_t intPin = BNO086_NO_PIN, const int8_t rstPin = BNO086_NO_PIN)
            : BNO086(_link), _link(wire, addr, intPin, rstPin)
        {
        };

        // Built-in link: statistics and chunk size only. The link itself stays
        // private: its open()/read()/write() belong to the core.
        const BNO086_Link::Stats& linkStats() const { return _link.stats(); };
        bool setChunkSize(const uint8_t bytes) { return _link.setChunkSize(bytes); };

    private:
        BNO086_I2CLink _link;
};

#endif // __BNO086_H
