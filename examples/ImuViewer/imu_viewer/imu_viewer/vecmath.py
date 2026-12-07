"""Rotations, the levelled display frame and derived quantities.

Frames
------
sensor  : the BNO085 body frame. All reports arrive in it. +Y = bow, +Z = up
          when lying flat (Android/ENU convention).
world   : ENU, X = east, Y = magnetic north, Z = up. The rotation-vector
          quaternions rotate sensor -> world.
display : the levelled frame the viewer draws in. Z' = up as measured by the
          gravity report (never guessed). X' = the sensor X axis projected onto
          the horizontal plane, Y' = Z' x X' (so the sensor Y / bow ends up
          close to +Y', pointing "up" on the 2D plot). Yaw is deliberately NOT
          taken from the fusion, so both the raw magnetic field and the fusion
          north are free to move.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

EX = np.array([1.0, 0.0, 0.0])
EY = np.array([0.0, 1.0, 0.0])
EZ = np.array([0.0, 0.0, 1.0])


def rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def quat_to_matrix(i: float, j: float, k: float, w: float) -> np.ndarray:
    """SH-2 quaternion (i, j, k, real) -> rotation matrix (sensor -> world)."""
    n = math.sqrt(i * i + j * j + k * k + w * w)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = i / n, j / n, k / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    """Rotation matrix -> (i, j, k, real)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


def heading_of(R: np.ndarray) -> float:
    """Heading of the sensor +Y (bow) for a sensor->world(ENU) rotation, 0..2pi."""
    bow = R @ EY
    return math.atan2(bow[0], bow[1]) % (2 * math.pi)


def level_frame(up_s: np.ndarray) -> np.ndarray | None:
    """Matrix M (rows = display axes in sensor coords) so that v_display = M @ v_sensor."""
    n = np.linalg.norm(up_s)
    if n < 1e-6:
        return None
    z = up_s / n
    x = EX - np.dot(EX, z) * z
    if np.linalg.norm(x) < 1e-3:            # sensor X points straight up/down
        x = EY - np.dot(EY, z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.vstack([x, y, z])


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def horiz_heading(bow_d: np.ndarray, m_d: np.ndarray) -> float | None:
    """Heading (0..2pi, clockwise from north) of the bow given the horizontal
    magnetic field, both in the display frame."""
    if math.hypot(m_d[0], m_d[1]) < 1e-6:
        return None
    cross = bow_d[0] * m_d[1] - bow_d[1] * m_d[0]
    dot = bow_d[0] * m_d[0] + bow_d[1] * m_d[1]
    return math.atan2(cross, dot) % (2 * math.pi)


def dip_of(m_d: np.ndarray) -> float:
    """Inclination in degrees, positive = field pointing below the horizon."""
    return math.degrees(math.atan2(-m_d[2], math.hypot(m_d[0], m_d[1])))


@dataclass
class Derived:
    """Everything the views draw, in the display frame."""
    ok: bool = False
    up_source: str = ""                     # "gravity" / "accel" / ""
    M: np.ndarray | None = None
    axes: np.ndarray | None = None          # columns: sensor X, Y, Z in display
    accel: np.ndarray | None = None         # physical sign (down at rest), m/s^2
    gravity: np.ndarray | None = None       # physical gravity (down), m/s^2
    linear: np.ndarray | None = None        # drawn from the tip of gravity
    mag_uncal: np.ndarray | None = None     # uT
    mag_cal: np.ndarray | None = None       # uT
    bias: np.ndarray | None = None          # uT, hub hard-iron estimate
    north: np.ndarray | None = None         # unit, fusion (rotation vector) magnetic north
    headings: dict[str, float | None] = field(default_factory=dict)   # degrees
    values: dict[str, float | None] = field(default_factory=dict)


def derive(state, flip_gravity: bool = False) -> Derived:
    d = Derived()
    G = state.get("G")
    A = state.get("A")
    sign = 1.0 if flip_gravity else -1.0    # report -> physical (down) vector

    up_report = None
    if G is not None:
        up_report, d.up_source = G, "gravity"
    elif A is not None:
        up_report, d.up_source = A, "accel"
    if up_report is None:
        return d
    up_s = -sign * up_report                # up = -(physical gravity)
    M = level_frame(up_s)
    if M is None:
        return d
    d.ok, d.M = True, M
    d.axes = M.copy()                       # M @ e_i = column i of M

    if A is not None:
        d.accel = M @ (sign * A)
    if G is not None:
        d.gravity = M @ (sign * G)
    L = state.get("L")
    if L is not None:
        d.linear = M @ (sign * L)

    U = state.get("U")
    if U is not None:
        d.mag_uncal = M @ U[0:3]
        d.bias = M @ U[3:6]
    Mc = state.get("M")
    if Mc is not None:
        d.mag_cal = M @ Mc

    bow = M @ EY
    h = d.headings
    v = d.values

    Rq = state.get("R")
    if Rq is not None:
        R = quat_to_matrix(*Rq[0:4])
        d.north = M @ (R.T @ EY)
        h["fusion"] = math.degrees(heading_of(R))
        v["north_tilt"] = math.degrees(math.asin(max(-1.0, min(1.0, d.north[2]))))
        v["rv_acc"] = math.degrees(Rq[4])
    Q = state.get("Q")
    if Q is not None:
        h["game"] = math.degrees(heading_of(quat_to_matrix(*Q[0:4])))

    for key, m in (("uncal", d.mag_uncal), ("cal", d.mag_cal)):
        if m is None:
            continue
        hh = horiz_heading(bow, m)
        h[key] = None if hh is None else math.degrees(hh)
        v["dip_" + key] = dip_of(m)
        v["B_" + key] = float(np.linalg.norm(m))
        v["Bh_" + key] = math.hypot(m[0], m[1])
    if d.bias is not None:
        v["bias"] = float(np.linalg.norm(d.bias))

    if A is not None:
        v["accel"] = float(np.linalg.norm(A))
    if G is not None:
        v["gravity"] = float(np.linalg.norm(G))
    # tilt of the sensor Z axis away from vertical
    v["tilt"] = math.degrees(math.acos(max(-1.0, min(1.0, M[2, 2]))))
    return d
