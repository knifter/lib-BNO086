# IMU viewer

A desk debug tool that shows the BNO085's raw sensor data next to its fusion
output, mainly for debugging the magnetometer calibration. It reads the line
protocol in [docs/imu-stream-protocol.md](../../docs/imu-stream-protocol.md)
from a serial port, from a built-in simulator, or from a recording.

## Run

```bash
cd tools/imu_viewer
uv sync                       # once: creates .venv here
uv run python -m imu_viewer
```

## Sources

- **Serial**: pick the ESP32's USB-CDC port and press Connect. Lines starting
  with `@` are data. Everything else (debug logging) goes to the console pane.
- **Simulator**: a fake sensor turning on a desk. It has adjustable hard iron,
  soft iron, a deliberately wrong hub bias estimate, a "stray magnet" toggle and
  a jolt button. Use it to get a feel for the views before real firmware exists.
- **Replay file**: plays back a file made with **Record stream**, at the
  original pace. Useful for comparing days.

## 3D tab

The view is drawn in a *levelled* frame:

- **−Z** is the gravity report's direction. It is never guessed. If there is no
  gravity report, the raw accelerometer is used instead, and the readout says so.
- **X′** is the sensor X axis projected onto the horizontal plane. The sensor
  stays put apart from tilting, and the field vectors rotate around it.
- The grid is the horizontal plane. The ring is 1 unit: 1 g for accelerations,
  and the **mag unit** (default 50 µT) for fields.

Each vector has its own switch in the side panel: sensor axes, raw accel,
gravity, linear accel (drawn from the gravity tip, closing the triangle with
raw accel), uncalibrated and calibrated field, each field's projection onto the
plane, the hub's hard-iron bias estimate, and fusion north. Fusion north is
taken from the rotation vector and drawn at unit length.

## 2D tab

The horizontal plane seen from above, in µT. Y′ is close to the bow (sensor +Y).

1. Pick a trace vector, press **Record trace**, and turn the sensor slowly
   through at least one full circle.
2. The uncalibrated field draws a circle that is offset by the hard iron and
   squashed into an ellipse by soft iron. The calibrated field should be centred
   on the origin. Fusion north is drawn scaled to |Bh cal|, so it overlays the
   calibrated trace.
3. Turn on **Fit ellipse** or **Fit circle** to get the centre, axes, axis ratio
   and rms residual of the selected trace. Compare the uncalibrated trace's
   centre with the bias estimate vector: they should match.
4. **Save CSV** stores each point with `t, x, y, z` plus the fusion, game-RV,
   uncal and cal headings at that moment. That's the raw material for a
   deviation table later. **Load CSV** overlays traces from other days.

## Readouts

- Headings from the fusion rotation vector, from the tilt-compensated
  calibrated and uncalibrated fields (each with Δ vs fusion), and from the game
  rotation vector.
- Field strength, horizontal strength and dip.
- How far fusion north sits out of the horizontal plane.
- Rate, accuracy status and count of every report.

## Conventions to verify on real data

- At rest, accel and gravity should read about **+9.81 on Z when lying flat**.
  If the drawn gravity points *up*, tick **Flip gravity sign** (and tell me, so
  the protocol doc gets fixed).
- The rotation vector is assumed to be ENU (Y = magnetic north). If fusion north
  sits a constant 90° or 180° away from the calibrated projection, this
  assumption is wrong.
