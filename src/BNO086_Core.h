#ifndef __BNO086_CORE_H
#define __BNO086_CORE_H

// BNO086 (BNO08x) core on top of the CEVA SH-2 driver (vendored in src/sh2).
//
// The core talks to the hub and keeps it healthy; it does not store or
// interpret report values (that is BNO086, the class most users want):
//
//  - Configuration: sensors, calibration, tare, orientation, hub control.
//  - Service: reads every report of every packet and hands each one to
//    processReport() (for derived classes) and then to the onReport() handler.
//  - Supervision: a hub reset (brownout, watchdog, our own commands) is
//    detected and the full configuration (sensors, calibration settings,
//    reorientation) is re-applied. An optional watchdog resets the hub when an
//    enabled sensor stops reporting.
//  - Bookkeeping per sensor: report count, missed reports (sequence numbers),
//    age, the interval the hub granted.
//  - Configuration calls (begin, enable, calibration, tare, ...) block until
//    the hub answers (milliseconds; begin ~0.3 s). Call them from setup().
//    service() itself does not wait for data.
//
// One BNO086 per program: the CEVA driver keeps global state.
//
// Frames (Android/ENU convention, see README): with the device +Y axis
// pointing at the bow and +Z up, euler() gives yaw = compass heading
// (clockwise positive), pitch = bow up positive, roll = starboard down
// positive. Use setOrientation() for other mountings.

#include <Arduino.h>

#include "BNO086_Link.h"

extern "C"
{
#include "sh2/sh2.h"
#include "sh2/sh2_err.h"
#include "sh2/sh2_SensorValue.h"
}

// Max reads per service() call while the hub keeps INT asserted
#define BNO086_SERVICE_MAX_READS    (8)

// Retry interval when re-applying the configuration after a reset failed
#define BNO086_REAPPLY_RETRY_MS     (100)

// sh2 HAL with a back-pointer to the bus. sh2_Hal_t must be the first member:
// the C callbacks receive &hal and cast it back to this struct.
struct BNO086_Hal
{
    sh2_Hal_t hal;
    BNO086_Link* bus;
};

class BNO086_Core
{
    public:
        // Sensor (report) ids, values are SH-2 report ids
        enum Sensor : uint8_t
        {
            RAW_ACCELEROMETER            = SH2_RAW_ACCELEROMETER,           // ADC counts
            ACCELEROMETER                = SH2_ACCELEROMETER,               // m/s^2, incl. gravity
            LINEAR_ACCELERATION          = SH2_LINEAR_ACCELERATION,         // m/s^2, gravity removed
            GRAVITY                      = SH2_GRAVITY,                     // m/s^2
            RAW_GYROSCOPE                = SH2_RAW_GYROSCOPE,               // ADC counts
            GYROSCOPE                    = SH2_GYROSCOPE_CALIBRATED,        // rad/s
            GYROSCOPE_UNCALIBRATED       = SH2_GYROSCOPE_UNCALIBRATED,      // rad/s + bias
            RAW_MAGNETOMETER             = SH2_RAW_MAGNETOMETER,            // ADC counts
            MAGNETIC_FIELD               = SH2_MAGNETIC_FIELD_CALIBRATED,   // uT
            MAGNETIC_FIELD_UNCALIBRATED  = SH2_MAGNETIC_FIELD_UNCALIBRATED, // uT + hard-iron bias
            ROTATION_VECTOR              = SH2_ROTATION_VECTOR,             // 9-axis, magnetic north
            GAME_ROTATION_VECTOR         = SH2_GAME_ROTATION_VECTOR,        // 6-axis, no magnetometer
            GEOMAGNETIC_ROTATION_VECTOR  = SH2_GEOMAGNETIC_ROTATION_VECTOR, // accel + mag, no gyro
            ARVR_ROTATION_VECTOR         = SH2_ARVR_STABILIZED_RV,
            ARVR_GAME_ROTATION_VECTOR    = SH2_ARVR_STABILIZED_GRV,
            GYRO_INTEGRATED_RV           = SH2_GYRO_INTEGRATED_RV,          // fast quaternion + rate
            STABILITY_CLASSIFIER         = SH2_STABILITY_CLASSIFIER,        // only reports on change
        };

        // Calibration routines, see setCalibration()
        enum Calibration : uint8_t
        {
            CAL_ACCEL   = SH2_CAL_ACCEL,
            CAL_GYRO    = SH2_CAL_GYRO,
            CAL_MAG     = SH2_CAL_MAG,
            CAL_PLANAR  = SH2_CAL_PLANAR,
            CAL_DEFAULT = SH2_CAL_ACCEL | SH2_CAL_MAG,  // hub default after reset
        };

        enum TareAxes : uint8_t
        {
            TARE_X   = SH2_TARE_X,
            TARE_Y   = SH2_TARE_Y,
            TARE_Z   = SH2_TARE_Z,
            TARE_ALL = SH2_TARE_X | SH2_TARE_Y | SH2_TARE_Z,
        };

        enum TareBasis : uint8_t
        {
            TARE_BASIS_ROTATION_VECTOR             = SH2_TARE_BASIS_ROTATION_VECTOR,
            TARE_BASIS_GAME_ROTATION_VECTOR        = SH2_TARE_BASIS_GAMING_ROTATION_VECTOR,
            TARE_BASIS_GEOMAGNETIC_ROTATION_VECTOR = SH2_TARE_BASIS_GEOMAGNETIC_ROTATION_VECTOR,
        };

        // Accuracy / status (low 2 bits of every report's status)
        enum Accuracy : uint8_t
        {
            ACCURACY_UNRELIABLE = 0,
            ACCURACY_LOW        = 1,
            ACCURACY_MEDIUM     = 2,
            ACCURACY_HIGH       = 3,
        };

        // One decoded SH-2 input report (sensor id, sequence, status, values)
        // plus its timestamp in us (host time base). See sh2_SensorValue.h.
        typedef sh2_SensorValue_t SensorReport;
        typedef sh2_ProductIds_t ProductIds;
        typedef sh2_SensorMetadata_t Metadata;

        struct Vector
        {
            float x, y, z;
        };

        struct Quaternion
        {
            float w, x, y, z;                       // w = real, x/y/z = i/j/k
        };

        struct Euler
        {
            float yaw, pitch, roll;                 // radians
        };

        struct SensorStats
        {
            uint32_t count;                         // reports received
            uint32_t gaps;                          // reports missed (sequence number jumps)
            uint32_t interval_us;                   // requested interval (0 = disabled)
            uint32_t granted_us;                    // interval the hub reports it runs at (0 = unknown)
            uint32_t age_ms;                        // ms since last report (UINT32_MAX = never)
        };

        struct Stats
        {
            uint32_t resets;                        // hub resets seen after begin()
            uint32_t reapplyErrors;                 // failed attempts to re-apply the configuration
            uint32_t recoveries;                    // watchdog-triggered hub resets
            uint32_t decodeErrors;                  // reports the decoder rejected
            uint32_t untracked;                     // reports for sensors not in the sensor table
            uint32_t shtp[8];                       // SHTP events, indexed by SH2_SHTP_* (sh2.h)
        };

        typedef void (*ReportHandler)(const SensorReport& report, void* ctx);

        BNO086_Core(BNO086_Link& bus);
        virtual ~BNO086_Core();

        // Probe, reset and open the hub, read the product ids. Blocking (~0.3 s).
        // Calling it again re-opens the hub and re-applies the configuration.
        bool begin();
        void end();

        // Read and dispatch pending reports, handle resets and the watchdog.
        // Call often (at least ~10x the fastest report rate with INT wired).
        // Returns the number of reports received during this call.
        uint16_t service();

        // Called for every report, from within service() (or from within a
        // blocking configuration call), after the library has processed it
        // (statistics, watchdog, and in BNO086 the values for the getters).
        // Must not call methods that talk to the hub. Keep it short: copy the
        // report into your own buffer.
        void onReport(ReportHandler handler, void* ctx = nullptr);

        // Sensors. interval_us is a request: the hub runs the nearest rate it
        // supports (see SensorStats::granted_us). batch_us > 0 lets the hub
        // buffer reports up to that long (fewer, larger transfers).
        bool enable(const Sensor sensor, const uint32_t interval_us, const uint32_t batch_us = 0, const uint32_t sensorSpecific = 0);
        bool disable(const Sensor sensor);
        bool flush(const Sensor sensor);            // send batched reports now

        // Bookkeeping
        uint32_t age(const Sensor sensor) const;    // ms since last report, UINT32_MAX if never
        SensorStats sensorStats(const Sensor sensor) const;

        // Conversions (static: usable on reports in the handler)
        static bool vectorOf(const SensorReport& report, Vector& v);
        static bool quaternionOf(const SensorReport& report, Quaternion& q);
        static Euler euler(const Quaternion& q);
        static float heading(const Quaternion& q);  // yaw wrapped to 0..2pi

        // Calibration (dynamic calibration data, "DCD").
        // The enable mask is runtime state on the hub; it is remembered and
        // re-applied after every reset. Typical marine use: calibrate with
        // CAL_ACCEL | CAL_GYRO | CAL_MAG in a clean environment, saveCalibration(),
        // then setCalibration(CAL_ACCEL | CAL_GYRO) and setCalibrationAutoSave(false).
        bool setCalibration(const uint8_t sensors);
        bool getCalibration(uint8_t& sensors);
        bool saveCalibration();                     // save DCD to flash now
        bool setCalibrationAutoSave(const bool enabled); // periodic DCD save, remembered
        bool clearCalibration();                    // clear DCD in RAM and reset the hub

        // Tare and mounting orientation
        bool tare(const uint8_t axes = TARE_ALL, const TareBasis basis = TARE_BASIS_ROTATION_VECTOR);
        bool persistTare();
        bool clearTare();
        // Runtime reorientation (not stored on the hub, re-applied after resets).
        // q rotates the sensor frame into the frame you want reported.
        bool setOrientation(const Quaternion& q);
        bool clearOrientation();

        // Hub control
        bool reset();                               // soft reset (asynchronous: config re-applied by service())
        bool sleep();                               // non always-on sensors stop; watchdog paused
        bool wake();

        // Watchdog: if an enabled (continuous) sensor has not reported for
        // timeout_ms, reset the hub (RST pin if wired, else soft reset).
        // 0 = off (default). Must be well above the slowest report interval.
        void setWatchdog(const uint32_t timeout_ms);

        // Info / diagnostics
        bool isOpen() const { return _open; };
        const ProductIds& productIds() const { return _prodIds; };
        bool metadata(const Sensor sensor, Metadata& meta);
        const Stats& stats() const { return _stats; };
        int lastError() const { return _lastError; };   // last SH2_ERR_* code

    protected:
        // Sensor table: every sensor the library tracks has an index 0..NUM_SENSORS-1
        static const uint8_t NUM_SENSORS = 17;
        static int8_t sensorIndex(const uint8_t id);    // -1 if not in the table

        // Hook for derived classes: called for every report of a tracked
        // sensor, after the bookkeeping and before the onReport() handler.
        virtual void processReport(const SensorReport& report, const uint8_t index) {};

    private:
        // Bookkeeping per sensor (no report values)
        struct Track
        {
            uint8_t id;
            bool enabled;
            bool seqValid;
            uint8_t lastSeq;
            uint32_t interval_us;
            uint32_t batch_us;
            uint32_t specific;
            uint32_t granted_us;
            uint32_t enabled_ms;
            uint32_t rx_ms;
            uint32_t count;
            uint32_t gaps;
        };

        Track* _track(const uint8_t id);
        const Track* _track(const uint8_t id) const;
        bool _configure(const Track& track);
        bool _reapply();
        void _watchdog();
        bool _check(const int rc);

        static void _onAsync(void* cookie, sh2_AsyncEvent_t* event);
        static void _onSensor(void* cookie, sh2_SensorEvent_t* event);

        BNO086_Link& _bus;
        BNO086_Hal _hal;
        bool _open = false;
        bool _asleep = false;
        volatile bool _resetPending = false;
        bool _reapplyPending = false;
        uint32_t _reapplyAt = 0;
        uint16_t _rxCount = 0;

        bool _calSet = false;
        uint8_t _calMask = CAL_DEFAULT;
        bool _autoSaveSet = false;
        bool _autoSave = false;
        bool _orientSet = false;
        Quaternion _orient = {1.0f, 0.0f, 0.0f, 0.0f};

        uint32_t _watchdog_ms = 0;
        uint32_t _lastRecovery_ms = 0;

        ReportHandler _handler = nullptr;
        void* _handlerCtx = nullptr;

        ProductIds _prodIds;
        Stats _stats;
        int _lastError = SH2_OK;

        static const uint8_t SENSOR_IDS[];
        Track _tracks[NUM_SENSORS];

        static BNO086_Core* s_active;

        BNO086_Core(const BNO086_Core&) = delete;
        BNO086_Core& operator=(const BNO086_Core&) = delete;
};

#endif // __BNO086_CORE_H
