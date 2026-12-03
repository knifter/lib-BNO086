#include "BNO086_Core.h"

#include <string.h>
#include <math.h>

extern "C"
{
#include "sh2/euler.h"
}

BNO086_Core* BNO086_Core::s_active = nullptr;

// Sensors the library tracks (bookkeeping, and values in BNO086). The index
// in this table is the sensor index used by derived classes.
const uint8_t BNO086_Core::SENSOR_IDS[BNO086_Core::NUM_SENSORS] =
{
    RAW_ACCELEROMETER, ACCELEROMETER, LINEAR_ACCELERATION, GRAVITY,
    RAW_GYROSCOPE, GYROSCOPE, GYROSCOPE_UNCALIBRATED,
    RAW_MAGNETOMETER, MAGNETIC_FIELD, MAGNETIC_FIELD_UNCALIBRATED,
    ROTATION_VECTOR, GAME_ROTATION_VECTOR, GEOMAGNETIC_ROTATION_VECTOR,
    ARVR_ROTATION_VECTOR, ARVR_GAME_ROTATION_VECTOR, GYRO_INTEGRATED_RV,
    STABILITY_CLASSIFIER,
};

// Sensors that only report on change: never watched by the watchdog
static bool reportsOnChange(const uint8_t id)
{
    return id == SH2_STABILITY_CLASSIFIER;
};

// ---------------------------------------------------------------------------
// HAL trampolines (C callbacks from the sh2 driver into the bus)
// ---------------------------------------------------------------------------
static BNO086_Link* halBus(sh2_Hal_t* self)
{
    return reinterpret_cast<BNO086_Hal*>(self)->bus;
};

static int hal_open(sh2_Hal_t* self)
{
    return halBus(self)->open() ? SH2_OK : SH2_ERR;
};

static void hal_close(sh2_Hal_t* self)
{
    halBus(self)->close();
};

static int hal_read(sh2_Hal_t* self, uint8_t* buf, unsigned len, uint32_t* t_us)
{
    return halBus(self)->read(buf, len, t_us);
};

static int hal_write(sh2_Hal_t* self, uint8_t* buf, unsigned len)
{
    return halBus(self)->write(buf, len);
};

static uint32_t hal_getTimeUs(sh2_Hal_t* self)
{
    return halBus(self)->timeUs();
};

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------
BNO086_Core::BNO086_Core(BNO086_Link& bus) : _bus(bus)
{
    memset(&_hal, 0, sizeof(_hal));
    _hal.hal.open = hal_open;
    _hal.hal.close = hal_close;
    _hal.hal.read = hal_read;
    _hal.hal.write = hal_write;
    _hal.hal.getTimeUs = hal_getTimeUs;
    _hal.bus = &_bus;

    memset(&_prodIds, 0, sizeof(_prodIds));
    memset(&_stats, 0, sizeof(_stats));
    memset(_tracks, 0, sizeof(_tracks));
    for(uint8_t n = 0; n < NUM_SENSORS; n++)
        _tracks[n].id = SENSOR_IDS[n];
};

BNO086_Core::~BNO086_Core()
{
    end();
};

int8_t BNO086_Core::sensorIndex(const uint8_t id)
{
    for(uint8_t n = 0; n < NUM_SENSORS; n++)
    {
        if(SENSOR_IDS[n] == id)
            return (int8_t)n;
    };
    return -1;
};

// ---------------------------------------------------------------------------
// Open / close
// ---------------------------------------------------------------------------
bool BNO086_Core::begin()
{
    if(s_active != nullptr && s_active != this)
    {
        _lastError = SH2_ERR;   // the sh2 driver supports one hub per program
        return false;
    };
    if(_open)
        end();

    if(!_bus.probe())
    {
        _lastError = SH2_ERR_IO;
        return false;
    };

    _resetPending = false;
    _asleep = false;
    int rc = sh2_open(&_hal.hal, _onAsync, this);
    if(rc != SH2_OK)
    {
        _lastError = rc;
        return false;
    };
    _open = true;
    s_active = this;
    sh2_setSensorCallback(_onSensor, this);

    // Proves the hub is talking (sh2_open does not fail on a missing reset notice)
    rc = sh2_getProdIds(&_prodIds);
    if(rc != SH2_OK)
    {
        _lastError = rc;
        end();
        return false;
    };

    // The boot reset is part of begin(), not an unexpected reset
    _resetPending = false;
    for(uint8_t n = 0; n < NUM_SENSORS; n++)
        _tracks[n].seqValid = false;
    _lastRecovery_ms = millis();

    // Re-open: restore whatever was configured before
    _reapplyPending = false;
    if(!_reapply())
    {
        _stats.reapplyErrors++;
        _reapplyPending = true;
        _reapplyAt = millis() + BNO086_REAPPLY_RETRY_MS;
    };
    _lastError = SH2_OK;
    return true;
};

void BNO086_Core::end()
{
    if(!_open)
        return;
    sh2_close();
    _open = false;
    if(s_active == this)
        s_active = nullptr;
};

// ---------------------------------------------------------------------------
// Service
// ---------------------------------------------------------------------------
uint16_t BNO086_Core::service()
{
    if(!_open)
        return 0;

    _rxCount = 0;
    uint8_t reads = 0;
    do
    {
        sh2_service();
    }
    while(++reads < BNO086_SERVICE_MAX_READS && _bus.dataReady());

    if(_resetPending)
    {
        _resetPending = false;
        _stats.resets++;
        _asleep = false;
        for(uint8_t n = 0; n < NUM_SENSORS; n++)
            _tracks[n].seqValid = false;
        _reapplyPending = true;
        _reapplyAt = millis();
    };

    if(_reapplyPending && (int32_t)(millis() - _reapplyAt) >= 0)
    {
        _reapplyPending = false;
        if(!_reapply())
        {
            _stats.reapplyErrors++;
            _reapplyPending = true;
            _reapplyAt = millis() + BNO086_REAPPLY_RETRY_MS;
        };
    };

    _watchdog();
    return _rxCount;
};

void BNO086_Core::onReport(ReportHandler handler, void* ctx)
{
    _handler = handler;
    _handlerCtx = ctx;
};

// ---------------------------------------------------------------------------
// Callbacks from the sh2 driver
// ---------------------------------------------------------------------------
void BNO086_Core::_onAsync(void* cookie, sh2_AsyncEvent_t* event)
{
    BNO086_Core* self = static_cast<BNO086_Core*>(cookie);
    switch(event->eventId)
    {
        case SH2_RESET:
            // Hub (re)started: all sensors are off. Re-applied from service(),
            // never from here (we may be inside a blocking sh2 call).
            self->_resetPending = true;
            break;
        case SH2_SHTP_EVENT:
            if(event->shtpEvent < 8)
                self->_stats.shtp[event->shtpEvent]++;
            break;
        case SH2_GET_FEATURE_RESP:
        {
            Track* track = self->_track(event->sh2SensorConfigResp.sensorId);
            if(track)
                track->granted_us = event->sh2SensorConfigResp.sensorConfig.reportInterval_us;
            break;
        };
        default:
            break;
    };
};

void BNO086_Core::_onSensor(void* cookie, sh2_SensorEvent_t* event)
{
    BNO086_Core* self = static_cast<BNO086_Core*>(cookie);
    SensorReport report;
    if(sh2_decodeSensorEvent(&report, event) != SH2_OK)
    {
        self->_stats.decodeErrors++;
        return;
    };
    self->_rxCount++;

    int8_t index = sensorIndex(report.sensorId);
    if(index >= 0)
    {
        // 1. Bookkeeping
        Track& track = self->_tracks[index];
        // Gyro-integrated RV reports carry no sequence number
        if(report.sensorId != SH2_GYRO_INTEGRATED_RV)
        {
            if(track.seqValid)
            {
                uint8_t step = (uint8_t)(report.sequence - track.lastSeq);
                if(step > 1)
                    track.gaps += step - 1;
            };
            track.lastSeq = report.sequence;
            track.seqValid = true;
        };
        track.rx_ms = millis();
        track.count++;

        // 2. Derived class (e.g. BNO086 stores the values for its getters)
        self->processReport(report, (uint8_t)index);
    }
    else
    {
        self->_stats.untracked++;
    };

    // 3. Application
    if(self->_handler)
        self->_handler(report, self->_handlerCtx);
};

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
bool BNO086_Core::_check(const int rc)
{
    _lastError = rc;
    return rc == SH2_OK;
};

BNO086_Core::Track* BNO086_Core::_track(const uint8_t id)
{
    int8_t index = sensorIndex(id);
    return (index >= 0) ? &_tracks[index] : nullptr;
};

const BNO086_Core::Track* BNO086_Core::_track(const uint8_t id) const
{
    int8_t index = sensorIndex(id);
    return (index >= 0) ? &_tracks[index] : nullptr;
};

bool BNO086_Core::_configure(const Track& track)
{
    sh2_SensorConfig_t config;
    memset(&config, 0, sizeof(config));
    if(track.enabled)
    {
        config.reportInterval_us = track.interval_us;
        config.batchInterval_us = track.batch_us;
        config.sensorSpecific = track.specific;
    };
    if(!_check(sh2_setSensorConfig(track.id, &config)))
        return false;
    // Ask what the hub actually granted; the answer arrives as an async event
    sh2_SensorConfig_t granted;
    sh2_getSensorConfig(track.id, &granted);
    return true;
};

bool BNO086_Core::_reapply()
{
    bool ok = true;
    if(_calSet)
        ok &= _check(sh2_setCalConfig(_calMask));
    if(_autoSaveSet)
        ok &= _check(sh2_setDcdAutoSave(_autoSave));
    if(_orientSet)
    {
        sh2_Quaternion_t q = {_orient.x, _orient.y, _orient.z, _orient.w};
        ok &= _check(sh2_setReorientation(&q));
    };
    for(uint8_t n = 0; n < NUM_SENSORS; n++)
    {
        if(_tracks[n].enabled)
        {
            _tracks[n].enabled_ms = millis();
            ok &= _configure(_tracks[n]);
        };
    };
    return ok;
};

bool BNO086_Core::enable(const Sensor sensor, const uint32_t interval_us, const uint32_t batch_us, const uint32_t sensorSpecific)
{
    Track* track = _track(sensor);
    if(!track || interval_us == 0)
    {
        _lastError = SH2_ERR_BAD_PARAM;
        return false;
    };
    track->enabled = true;
    track->interval_us = interval_us;
    track->batch_us = batch_us;
    track->specific = sensorSpecific;
    track->granted_us = 0;
    track->enabled_ms = millis();
    if(!_open)
        return true;    // applied by begin()
    return _configure(*track);
};

bool BNO086_Core::disable(const Sensor sensor)
{
    Track* track = _track(sensor);
    if(!track)
    {
        _lastError = SH2_ERR_BAD_PARAM;
        return false;
    };
    track->enabled = false;
    track->interval_us = 0;
    track->granted_us = 0;
    if(!_open)
        return true;
    return _configure(*track);
};

bool BNO086_Core::flush(const Sensor sensor)
{
    return _check(sh2_flush(sensor));
};

// ---------------------------------------------------------------------------
// Bookkeeping
// ---------------------------------------------------------------------------
uint32_t BNO086_Core::age(const Sensor sensor) const
{
    const Track* track = _track(sensor);
    if(!track || track->count == 0)
        return UINT32_MAX;
    return millis() - track->rx_ms;
};

BNO086_Core::SensorStats BNO086_Core::sensorStats(const Sensor sensor) const
{
    SensorStats s = {0, 0, 0, 0, UINT32_MAX};
    const Track* track = _track(sensor);
    if(!track)
        return s;
    s.count = track->count;
    s.gaps = track->gaps;
    s.interval_us = track->enabled ? track->interval_us : 0;
    s.granted_us = track->granted_us;
    s.age_ms = age(sensor);
    return s;
};

// ---------------------------------------------------------------------------
// Conversions
// ---------------------------------------------------------------------------
bool BNO086_Core::vectorOf(const SensorReport& e, Vector& v)
{
    switch(e.sensorId)
    {
        case SH2_RAW_ACCELEROMETER:
            v = {(float)e.un.rawAccelerometer.x, (float)e.un.rawAccelerometer.y, (float)e.un.rawAccelerometer.z};
            return true;
        case SH2_ACCELEROMETER:
            v = {e.un.accelerometer.x, e.un.accelerometer.y, e.un.accelerometer.z};
            return true;
        case SH2_LINEAR_ACCELERATION:
            v = {e.un.linearAcceleration.x, e.un.linearAcceleration.y, e.un.linearAcceleration.z};
            return true;
        case SH2_GRAVITY:
            v = {e.un.gravity.x, e.un.gravity.y, e.un.gravity.z};
            return true;
        case SH2_RAW_GYROSCOPE:
            v = {(float)e.un.rawGyroscope.x, (float)e.un.rawGyroscope.y, (float)e.un.rawGyroscope.z};
            return true;
        case SH2_GYROSCOPE_CALIBRATED:
            v = {e.un.gyroscope.x, e.un.gyroscope.y, e.un.gyroscope.z};
            return true;
        case SH2_GYROSCOPE_UNCALIBRATED:
            v = {e.un.gyroscopeUncal.x, e.un.gyroscopeUncal.y, e.un.gyroscopeUncal.z};
            return true;
        case SH2_RAW_MAGNETOMETER:
            v = {(float)e.un.rawMagnetometer.x, (float)e.un.rawMagnetometer.y, (float)e.un.rawMagnetometer.z};
            return true;
        case SH2_MAGNETIC_FIELD_CALIBRATED:
            v = {e.un.magneticField.x, e.un.magneticField.y, e.un.magneticField.z};
            return true;
        case SH2_MAGNETIC_FIELD_UNCALIBRATED:
            v = {e.un.magneticFieldUncal.x, e.un.magneticFieldUncal.y, e.un.magneticFieldUncal.z};
            return true;
        case SH2_GYRO_INTEGRATED_RV:
            v = {e.un.gyroIntegratedRV.angVelX, e.un.gyroIntegratedRV.angVelY, e.un.gyroIntegratedRV.angVelZ};
            return true;
        default:
            return false;
    };
};

bool BNO086_Core::quaternionOf(const SensorReport& e, Quaternion& q)
{
    switch(e.sensorId)
    {
        case SH2_ROTATION_VECTOR:
            q = {e.un.rotationVector.real, e.un.rotationVector.i, e.un.rotationVector.j, e.un.rotationVector.k};
            return true;
        case SH2_GAME_ROTATION_VECTOR:
            q = {e.un.gameRotationVector.real, e.un.gameRotationVector.i, e.un.gameRotationVector.j, e.un.gameRotationVector.k};
            return true;
        case SH2_GEOMAGNETIC_ROTATION_VECTOR:
            q = {e.un.geoMagRotationVector.real, e.un.geoMagRotationVector.i, e.un.geoMagRotationVector.j, e.un.geoMagRotationVector.k};
            return true;
        case SH2_ARVR_STABILIZED_RV:
            q = {e.un.arvrStabilizedRV.real, e.un.arvrStabilizedRV.i, e.un.arvrStabilizedRV.j, e.un.arvrStabilizedRV.k};
            return true;
        case SH2_ARVR_STABILIZED_GRV:
            q = {e.un.arvrStabilizedGRV.real, e.un.arvrStabilizedGRV.i, e.un.arvrStabilizedGRV.j, e.un.arvrStabilizedGRV.k};
            return true;
        case SH2_GYRO_INTEGRATED_RV:
            q = {e.un.gyroIntegratedRV.real, e.un.gyroIntegratedRV.i, e.un.gyroIntegratedRV.j, e.un.gyroIntegratedRV.k};
            return true;
        default:
            return false;
    };
};

BNO086_Core::Euler BNO086_Core::euler(const Quaternion& q)
{
    // CEVA's decomposition (sh2/euler.c): yaw clockwise from north of the
    // device +Y axis, pitch about X (+Y up), roll about Y (+Z towards +X).
    Euler e;
    e.yaw = q_to_yaw(q.w, q.x, q.y, q.z);
    e.pitch = q_to_pitch(q.w, q.x, q.y, q.z);
    e.roll = q_to_roll(q.w, q.x, q.y, q.z);
    return e;
};

float BNO086_Core::heading(const Quaternion& q)
{
    float yaw = q_to_yaw(q.w, q.x, q.y, q.z);
    if(yaw < 0.0f)
        yaw += 2.0f * (float)M_PI;
    return yaw;
};

// ---------------------------------------------------------------------------
// Calibration
// ---------------------------------------------------------------------------
bool BNO086_Core::setCalibration(const uint8_t sensors)
{
    _calSet = true;
    _calMask = sensors;
    if(!_open)
        return true;
    return _check(sh2_setCalConfig(sensors));
};

bool BNO086_Core::getCalibration(uint8_t& sensors)
{
    return _check(sh2_getCalConfig(&sensors));
};

bool BNO086_Core::saveCalibration()
{
    return _check(sh2_saveDcdNow());
};

bool BNO086_Core::setCalibrationAutoSave(const bool enabled)
{
    _autoSaveSet = true;
    _autoSave = enabled;
    if(!_open)
        return true;
    return _check(sh2_setDcdAutoSave(enabled));
};

bool BNO086_Core::clearCalibration()
{
    // The hub resets; service() re-applies the configuration afterwards
    return _check(sh2_clearDcdAndReset());
};

// ---------------------------------------------------------------------------
// Tare / orientation
// ---------------------------------------------------------------------------
bool BNO086_Core::tare(const uint8_t axes, const TareBasis basis)
{
    return _check(sh2_setTareNow(axes, (sh2_TareBasis_t)basis));
};

bool BNO086_Core::persistTare()
{
    return _check(sh2_persistTare());
};

bool BNO086_Core::clearTare()
{
    return _check(sh2_clearTare());
};

bool BNO086_Core::setOrientation(const Quaternion& q)
{
    _orientSet = true;
    _orient = q;
    if(!_open)
        return true;
    sh2_Quaternion_t sq = {q.x, q.y, q.z, q.w};
    return _check(sh2_setReorientation(&sq));
};

bool BNO086_Core::clearOrientation()
{
    _orientSet = false;
    _orient = {1.0f, 0.0f, 0.0f, 0.0f};
    if(!_open)
        return true;
    sh2_Quaternion_t zero = {0.0, 0.0, 0.0, 0.0};   // all zero = no rotation
    return _check(sh2_setReorientation(&zero));
};

// ---------------------------------------------------------------------------
// Hub control / watchdog
// ---------------------------------------------------------------------------
bool BNO086_Core::reset()
{
    return _check(sh2_devReset());
};

bool BNO086_Core::sleep()
{
    if(!_check(sh2_devSleep()))
        return false;
    _asleep = true;
    return true;
};

bool BNO086_Core::wake()
{
    if(!_check(sh2_devOn()))
        return false;
    _asleep = false;
    _lastRecovery_ms = millis();    // restart the watchdog window
    return true;
};

void BNO086_Core::setWatchdog(const uint32_t timeout_ms)
{
    _watchdog_ms = timeout_ms;
    _lastRecovery_ms = millis();
};

void BNO086_Core::_watchdog()
{
    if(_watchdog_ms == 0 || _asleep || _reapplyPending)
        return;
    uint32_t now = millis();
    if((now - _lastRecovery_ms) < _watchdog_ms)
        return;     // hold-off after begin, wake or a recovery

    for(uint8_t n = 0; n < NUM_SENSORS; n++)
    {
        const Track& track = _tracks[n];
        if(!track.enabled || reportsOnChange(track.id))
            continue;
        // Reference: last report, but never earlier than the last (re)start
        uint32_t ref = (track.count > 0) ? track.rx_ms : track.enabled_ms;
        if((int32_t)(ref - _lastRecovery_ms) < 0)
            ref = _lastRecovery_ms;
        if((now - ref) > _watchdog_ms)
        {
            _stats.recoveries++;
            _lastRecovery_ms = now;
            if(!_bus.hardwareReset())
                sh2_devReset();
            return;     // reset completes asynchronously; service() re-applies
        };
    };
};

// ---------------------------------------------------------------------------
// Info
// ---------------------------------------------------------------------------
bool BNO086_Core::metadata(const Sensor sensor, Metadata& meta)
{
    return _check(sh2_getMetadata(sensor, &meta));
};
