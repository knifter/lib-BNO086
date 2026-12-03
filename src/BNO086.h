#ifndef __BNO086_H
#define __BNO086_H

// BNO086 (BNO08x) driver: BNO086Core plus the latest values for simple getters.
//
// BNO086Core configures and supervises the hub and hands every report to
// processReport(). This class stores the latest report of each sensor there
// and interprets it on demand (quaternion -> Euler once per report), so the
// getters (heading(), pitch(), gyro(), ...) read the latest value of their
// own sensor. Values of different sensors never mix.
//
// For every report as it arrives (high-rate analysis) use onReport(); it is
// called after the values here are updated. Use BNO086Core directly to skip
// the value storage (~2 KB).

#include "BNO086Core.h"

class BNO086 : public BNO086Core
{
    public:
        BNO086(BNO086Bus& bus);

        // The static conversions of BNO086Core stay visible next to the getters
        using BNO086Core::euler;
        using BNO086Core::heading;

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

#endif // __BNO086_H
