#include "BNO086.h"

#include <string.h>
#include <math.h>

BNO086::BNO086(BNO086_Link& bus) : BNO086_Core(bus)
{
    memset(_values, 0, sizeof(_values));
};

// ---------------------------------------------------------------------------
// Report processing (called by BNO086_Core for every report)
// ---------------------------------------------------------------------------
void BNO086::processReport(const SensorReport& report, const uint8_t index)
{
    Value& v = _values[index];
    v.report = report;
    v.fresh = true;
    v.eulerValid = false;
};

const BNO086::Value* BNO086::_value(const Sensor sensor) const
{
    int8_t index = sensorIndex(sensor);
    return (index >= 0) ? &_values[index] : nullptr;
};

// Euler angles of a sensor's latest report: converted once per report, then
// served from the cache (the quaternion -> Euler math is software floating
// point on cores without an FPU).
BNO086::Euler BNO086::_euler(const Sensor sensor) const
{
    const Value* v = _value(sensor);
    if(!v)
        return euler(quaternion(sensor));
    if(!v->eulerValid)
    {
        v->euler = euler(quaternion(sensor));
        v->eulerValid = true;
    };
    return v->euler;
};

// ---------------------------------------------------------------------------
// Simple getters
// ---------------------------------------------------------------------------
bool BNO086::updated(const Sensor sensor)
{
    int8_t index = sensorIndex(sensor);
    if(index < 0 || !_values[index].fresh)
        return false;
    _values[index].fresh = false;
    return true;
};

float BNO086::heading(const Sensor sensor) const
{
    float yaw = _euler(sensor).yaw;
    if(yaw < 0.0f)
        yaw += 2.0f * (float)M_PI;
    return yaw;
};

float BNO086::yaw(const Sensor sensor) const
{
    return _euler(sensor).yaw;
};

float BNO086::pitch(const Sensor sensor) const
{
    return _euler(sensor).pitch;
};

float BNO086::roll(const Sensor sensor) const
{
    return _euler(sensor).roll;
};

BNO086::Euler BNO086::euler(const Sensor sensor) const
{
    return _euler(sensor);
};

BNO086::Quaternion BNO086::quaternion(const Sensor sensor) const
{
    Quaternion q = {1.0f, 0.0f, 0.0f, 0.0f};
    quaternionOf(latest(sensor), q);
    return q;
};

float BNO086::headingAccuracy(const Sensor sensor) const
{
    const SensorReport& e = latest(sensor);
    switch(e.sensorId)
    {
        case SH2_ROTATION_VECTOR:
            return e.un.rotationVector.accuracy;
        case SH2_GEOMAGNETIC_ROTATION_VECTOR:
            return e.un.geoMagRotationVector.accuracy;
        case SH2_ARVR_STABILIZED_RV:
            return e.un.arvrStabilizedRV.accuracy;
        default:
            return NAN;
    };
};

BNO086::Vector BNO086::accel() const
{
    return vector(ACCELEROMETER);
};

BNO086::Vector BNO086::linearAccel() const
{
    return vector(LINEAR_ACCELERATION);
};

BNO086::Vector BNO086::gravity() const
{
    return vector(GRAVITY);
};

BNO086::Vector BNO086::gyro() const
{
    return vector(GYROSCOPE);
};

BNO086::Vector BNO086::mag() const
{
    return vector(MAGNETIC_FIELD);
};

BNO086::Vector BNO086::vector(const Sensor sensor) const
{
    Vector v = {0.0f, 0.0f, 0.0f};
    vectorOf(latest(sensor), v);
    return v;
};

uint8_t BNO086::accuracy(const Sensor sensor) const
{
    return latest(sensor).status & 0x03;
};

// ---------------------------------------------------------------------------
// Latest full report
// ---------------------------------------------------------------------------
bool BNO086::available(const Sensor sensor) const
{
    const Value* v = _value(sensor);
    return v && v->fresh;
};

bool BNO086::read(const Sensor sensor, SensorReport& report)
{
    int8_t index = sensorIndex(sensor);
    if(index < 0 || sensorStats(sensor).count == 0)
        return false;
    report = _values[index].report;
    bool fresh = _values[index].fresh;
    _values[index].fresh = false;
    return fresh;
};

const BNO086::SensorReport& BNO086::latest(const Sensor sensor) const
{
    static const SensorReport empty = {};
    const Value* v = _value(sensor);
    return v ? v->report : empty;
};
