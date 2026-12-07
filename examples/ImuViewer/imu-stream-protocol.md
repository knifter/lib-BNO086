# IMU debug stream protocol

Line format the BNO086 debug firmware prints over USB serial, and that
[tools/imu_viewer](../tools/imu_viewer/) reads. One line per SH-2 report.
Plain ASCII, `.` as the decimal separator, `\n` terminated (`\r\n` is accepted).

```
@<TAG>,<t_us>,<acc>,<v1>,<v2>,...
```

| Field  | Meaning |
|--------|---------|
| `@`    | Marks a data line. Any line **not** starting with `@` is free text (debug logging) and is shown in the viewer's console pane. |
| `TAG`  | Report type, see the table below. |
| `t_us` | Sensor timestamp in µs (`sh2_SensorValue_t::timestamp`, decimal). |
| `acc`  | Accuracy, `status & 3`: 0 = unreliable, 1 = low, 2 = medium, 3 = high. |
| `v…`   | Values, in the units the SH-2 driver reports them. |

## Tags

| Tag | SH-2 report | ID | Values | Units |
|-----|-------------|----|--------|-------|
| `A` | Accelerometer (incl. gravity) | 0x01 | `x,y,z` | m/s² |
| `L` | Linear acceleration | 0x04 | `x,y,z` | m/s² |
| `G` | Gravity | 0x06 | `x,y,z` | m/s² |
| `W` | Gyroscope, calibrated | 0x02 | `x,y,z` | rad/s |
| `M` | Magnetic field, calibrated | 0x03 | `x,y,z` | µT |
| `U` | Magnetic field, uncalibrated | 0x0F | `x,y,z,bx,by,bz` (field, then the hub's hard-iron bias estimate) | µT |
| `R` | Rotation vector (9-axis, magnetic north) | 0x05 | `i,j,k,real,acc_rad` (`acc_rad` = heading accuracy estimate) | –, rad |
| `Q` | Game rotation vector (6-axis, no magnetometer) | 0x08 | `i,j,k,real` | – |

Unknown tags are ignored, so new ones can be added freely. Every report is
optional; the viewer draws what it receives.

## Conventions

All vectors are in the **sensor frame** (the axes printed on the breakout).
The library uses the Android/ENU convention:

- Accelerometer and gravity report the *reaction* to gravity. Lying flat, Z up,
  they read about `(0, 0, +9.81)`. The physical gravity vector, pointing down,
  is the negative of that. (The viewer has a switch to flip this sign in case
  it turns out otherwise.)
- The rotation-vector quaternions rotate the sensor frame into the world frame,
  with world X = east, Y = (magnetic) north, Z = up. Magnetic north in sensor
  coordinates is therefore `Rᵀ·(0, 1, 0)`.
- Device +Y is the bow: heading 0 means +Y points to magnetic north, increasing
  clockwise.

## Rates and precision

About 20–50 Hz per report is plenty on the desk. Print vectors with `%.4f` and
quaternion parts with `%.6f`. Eight reports at 50 Hz come to roughly 20 kB/s,
which is no problem over USB-CDC.

## Example (firmware side)

```cpp
static void onImuReport(const BNO086::SensorReport& e, void*)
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
```

The handler runs inside `service()`. On USB-CDC, `Serial.printf` doesn't block
as long as `Serial.setTxTimeoutMs(0)` is set; for a desk tool that is fine.
