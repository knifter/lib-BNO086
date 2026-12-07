# lib-BNO086

Arduino driver for the CEVA **BNO086** (BNO08x family) 9-DOF IMU, built as a
thin C++ layer on top of **CEVA's own SH-2 sensor hub driver** (vendored in
[src/sh2](src/sh2/VENDORED.md), Apache-2.0). The protocol work (SHTP framing,
fragment reassembly, report decoding, commands) is the vendor's code; this
library adds the transport, data routing and supervision.

What it adds over the plain CEVA driver / the SparkFun library:

- **Every report is delivered.** Reports batched into one packet each update
  their own per-sensor slot and go through an optional report handler.
- **Reset recovery.** A hub reset (brownout, its own watchdog, our commands)
  is detected and the whole configuration (enabled sensors, calibration
  settings, reorientation) is re-applied automatically.
- **Watchdog** (optional): resets the hub when an enabled sensor stops reporting.
- **Diagnostics**: missed reports per sensor (SH-2 sequence numbers), the
  report interval the hub actually granted, SHTP error events, bus errors.
- **Bounded waits.** Configuration calls time out (1 s) instead of hanging
  when the hub does not answer (see the one patch in `src/sh2/VENDORED.md`).
- **Calibration control** for a fixed install: calibrate, save, lock the
  magnetometer calibration.

## Wiring

| BNO086 | Host | |
|---|---|---|
| SDA/SCL | I2C, ≤ 400 kHz | address 0x4B (SA0 high) or 0x4A |
| H_INTN | GPIO | **strongly recommended**: the BNO086 does not officially support I2C polling (datasheet rev 1.12); polled without data it returns empty packets. Without INT the library polls on every `service()`, waits a fixed `BNO086_CHUNK_GAP_US` (200 µs) before each follow-up chunk of a transfer, and timestamps are read times instead of INT edges |
| NRST | GPIO, optional | hardware reset; otherwise the SHTP soft reset is used |

## Usage

```cpp
#include <Wire.h>
#include <BNO086.h>

BNO086_I2C imu(Wire, BNO086_I2C_ADDRESS, INT_PIN, RST_PIN);   // pins optional

void setup()
{
    Wire.begin(SDA_PIN, SCL_PIN);       // the application starts the bus
    Wire.setClock(400000);

    if(!imu.begin())                    // blocking, ~0.3 s
    {
        // imu.lastError()
    };
    imu.enable(BNO086::ROTATION_VECTOR, 100000);    // interval in us (10 Hz)
    imu.enable(BNO086::GYROSCOPE, 100000);
    imu.setWatchdog(1000);
};

void loop()
{
    imu.service();                      // non-blocking; call often
    if(imu.updated(BNO086::ROTATION_VECTOR))        // new report since last check
    {
        float heading = imu.heading();              // rad, 0..2pi
        float pitch = imu.pitch();                  // rad
        float roll = imu.roll();                    // rad
        BNO086::Vector w = imu.gyro();              // rad/s
    };
};
```

### Layers

```
BNO086_I2C   the class to use: BNO086 with a built-in BNO086_I2CLink
 └─ BNO086   latest report per sensor -> getters
     └─ BNO086_Core  talks to the hub (through a BNO086_Link): configuration,
                     service(), reset recovery, watchdog, per-sensor statistics;
                     hands every report to processReport() and then onReport()
```

- **`BNO086_I2C`**: one object, same constructor arguments as the I2C link.
  `linkStats()` and `setChunkSize()` reach the built-in `BNO086_I2CLink`; the
  link itself stays private (its open/read/write belong to the core).
- **Simple getters** (`BNO086`): `heading()`, `yaw()`, `pitch()`, `roll()`,
  `quaternion()`, `headingAccuracy()`, `accel()`, `linearAccel()`, `gravity()`,
  `gyro()`, `mag()`, `vector(sensor)`, `accuracy(sensor)`. Each returns the
  latest value of its own sensor, so values of different sensors never mix;
  the Euler conversion runs once per new report. `updated(sensor)` tells
  whether a new report arrived since the last check.
- **Reports** (advanced): a report is one decoded SH-2 *input report* (sensor
  id, sequence, accuracy, values, hub timestamp). For every sample, e.g. for
  high-rate analysis, register a handler with `onReport()`: it is called for
  each report from within `service()`, after the library has processed it
  (statistics, watchdog, getter values), with the timestamp in microseconds
  (`report.timestamp`, host time base). Copy the data into your own buffer
  there; do not call methods that talk to the hub from the handler.
  `read()` / `latest()` give the full latest report of one sensor.
- **`BNO086_Core` alone** (`#include <BNO086_Core.h>` plus a separate
  `BNO086_I2CLink`) skips the value storage (~2 KB). A class derived from it
  can override `processReport()` for its own processing (e.g. wave analysis)
  with the same supervision. See the `RawVectors` example.

### Blocking

`begin()`, `enable()`, calibration, tare and the other configuration calls
wait for the hub (milliseconds; `begin()` about 0.3 s). Call them from
`setup()`. After a hub reset `service()` re-applies the configuration, which
blocks that one call for a few milliseconds per enabled sensor. The library
starts no threads.

## Frames

The BNO08x follows the Android convention: world frame East-North-Up.
`euler()` uses CEVA's decomposition (`src/sh2/euler.c`): with the device
**+Y axis forward** and **+Z up**:

- yaw: compass heading of +Y, **clockwise positive** (`heading()` wraps it to 0..2π)
- pitch: rotation about X, **+Y (bow) up positive**
- roll: rotation about Y, **+X (starboard) down positive**

That matches NMEA 2000 (PGN 127250/127257) for a Y-forward mounting. For any
other mounting use `setOrientation()` (re-applied after resets) or rotate the
quaternion yourself. Verify the signs on the hardware with the `Heading` example.

## Calibration

The hub calibrates continuously ("dynamic calibration data", DCD). Default
after reset: accelerometer and magnetometer calibration on, gyro off.
For a fixed installation:

1. `setCalibration(CAL_ACCEL | CAL_GYRO | CAL_MAG)`, move the unit through all
   orientations in a clean magnetic environment until `accuracy(MAGNETIC_FIELD) == 3`.
2. `saveCalibration()`
3. `setCalibration(CAL_ACCEL | CAL_GYRO)` and `setCalibrationAutoSave(false)`

The enable mask is not stored on the hub; the library re-applies the last
setting after every reset, so call `setCalibration()` once in `setup()`.
`clearCalibration()` wipes the DCD and resets the hub. See the `Calibrate` example.

## Examples

| Example | |
|---|---|
| [Heading](examples/Heading/src/main.cpp) | **simple getters**: heading / pitch / roll, gyro, accel, mag; frame check |
| [RawVectors](examples/RawVectors/src/main.cpp) | **`BNO086_Core` alone**: explicit `BNO086_I2CLink` + `onReport()`, no getters / value storage; CSV stream of raw + calibrated accel/gyro/mag and the rotation vector |
| [Calibrate](examples/Calibrate/src/main.cpp) | getters + calibration commands: serial-driven calibrate / save / lock workflow |
| [HighRate](examples/HighRate/src/main.cpp) | **reports**: 100 Hz into a ring buffer via `onReport()`, missed-report statistics; warns at compile time when built without `INT_PIN` |
| [ImuViewer](examples/ImuViewer/src/main.cpp) | **reports**: `@TAG,...` line stream for the bundled [imu_viewer](examples/ImuViewer/imu_viewer/README.md) tool ([protocol](examples/ImuViewer/imu-stream-protocol.md)), with calibration keys |

Each example is a PlatformIO project (ESP32-C3, USB-CDC) that links this library
via `symlink://../..`: `cd examples/Heading && pio run -t upload`. They use
`Serial.printf` (ESP32 and similar cores); adjust board and pins in the
example's `platformio.ini` / `main.cpp`. All examples default to
`INT_PIN = BNO086_NO_PIN`; set it if (and you should) connected.

## Notes

- One BNO086 per program: the CEVA driver keeps global state.
- Do not link this together with another library that also contains the CEVA
  sh2 files (e.g. SparkFun_BNO08x_Arduino_Library): duplicate symbols.
- RAM: ~2.5 KB in the CEVA driver (SHTP buffers sized in `src/sh2/sh2_hal.h`)
  plus ~2 KB for the sensor slots.
- `imu.linkStats().fragmentMismatch` counts continuation headers whose
  length did not match the SHTP spec; it should stay 0. Please report if not.

## License

Library code: MIT. `src/sh2`: Apache License 2.0, © CEVA, Inc. (see
`src/sh2/NOTICE.txt` and `src/sh2/LICENSE-2.0.txt`).
