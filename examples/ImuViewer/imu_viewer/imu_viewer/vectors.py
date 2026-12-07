"""The drawable vectors: key, label, colour, default visibility, help text."""

from dataclasses import dataclass


@dataclass(frozen=True)
class VecDef:
    key: str
    label: str
    rgb: tuple[int, int, int]
    default: bool
    tip: str


VECTORS = [
    VecDef("axes", "Sensor XYZ axes", (230, 230, 230), True,
           "The sensor body axes (X red, Y green = bow, Z blue), drawn in the levelled frame."),
    VecDef("accel", "Accel (raw)", (255, 150, 30), True,
           "Accelerometer report, sign flipped so it points down at rest. Includes motion."),
    VecDef("gravity", "Gravity (fusion)", (245, 245, 245), True,
           "Gravity report, physical direction (down). Defines -Z of the view."),
    VecDef("linear", "Linear accel", (255, 80, 255), False,
           "Linear acceleration, drawn from the gravity tip: closes the triangle to raw accel."),
    VecDef("mag_uncal", "Mag uncalibrated", (40, 220, 230), True,
           "Uncalibrated magnetic field (hard iron NOT removed)."),
    VecDef("mag_uncal_proj", "Mag uncal → plane", (20, 150, 160), True,
           "Uncalibrated field projected onto the horizontal plane."),
    VecDef("mag_cal", "Mag calibrated", (255, 220, 40), True,
           "Calibrated magnetic field (hub's bias estimate removed)."),
    VecDef("mag_cal_proj", "Mag cal → plane", (180, 150, 20), True,
           "Calibrated field projected onto the horizontal plane."),
    VecDef("bias", "Hard-iron bias est.", (230, 90, 70), False,
           "The hub's current hard-iron bias estimate (from the uncalibrated report)."),
    VecDef("north", "Fusion north", (120, 255, 60), True,
           "Magnetic north according to the rotation vector (9-axis fusion), unit length."),
]

AXIS_RGB = [(255, 70, 70), (70, 230, 70), (90, 140, 255)]

BY_KEY = {v.key: v for v in VECTORS}
