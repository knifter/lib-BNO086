"""Circle and ellipse fits for 2D magnetometer traces."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class CircleFit:
    cx: float
    cy: float
    r: float
    rms: float


@dataclass
class EllipseFit:
    cx: float
    cy: float
    a: float            # semi-major
    b: float            # semi-minor
    angle: float        # radians, major axis from +X
    rms: float          # radial residual vs the fitted ellipse, approx

    def curve(self, n: int = 200) -> tuple[np.ndarray, np.ndarray]:
        t = np.linspace(0, 2 * math.pi, n)
        c, s = math.cos(self.angle), math.sin(self.angle)
        x = self.a * np.cos(t)
        y = self.b * np.sin(t)
        return self.cx + c * x - s * y, self.cy + s * x + c * y


def fit_circle(x: np.ndarray, y: np.ndarray) -> CircleFit | None:
    """Algebraic (Kasa) least-squares circle."""
    if len(x) < 3:
        return None
    A = np.column_stack([x, y, np.ones_like(x)])
    b = x * x + y * y
    try:
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy = sol[0] / 2, sol[1] / 2
    r2 = sol[2] + cx * cx + cy * cy
    if r2 <= 0:
        return None
    r = math.sqrt(r2)
    res = np.hypot(x - cx, y - cy) - r
    return CircleFit(cx, cy, r, float(np.sqrt(np.mean(res * res))))


def fit_ellipse(x: np.ndarray, y: np.ndarray) -> EllipseFit | None:
    """Direct least-squares ellipse (Fitzgibbon, numerically stable form by
    Halir & Flusser). Needs points spread around most of the ellipse."""
    if len(x) < 6:
        return None
    # centre/scale for conditioning
    mx, my = float(np.mean(x)), float(np.mean(y))
    sc = float(np.std(np.concatenate([x - mx, y - my]))) or 1.0
    u, v = (x - mx) / sc, (y - my) / sc

    D1 = np.column_stack([u * u, u * v, v * v])
    D2 = np.column_stack([u, v, np.ones_like(u)])
    S1, S2, S3 = D1.T @ D1, D1.T @ D2, D2.T @ D2
    try:
        T = -np.linalg.solve(S3, S2.T)
    except np.linalg.LinAlgError:
        return None
    Mm = S1 + S2 @ T
    Mm = np.vstack([Mm[2] / 2, -Mm[1], Mm[0] / 2])
    try:
        _, vecs = np.linalg.eig(Mm)
    except np.linalg.LinAlgError:
        return None
    vecs = np.real(vecs)
    cond = 4 * vecs[0] * vecs[2] - vecs[1] ** 2
    idx = np.where(cond > 0)[0]
    if len(idx) == 0:
        return None
    a1 = vecs[:, idx[0]]
    A, B, C = a1
    Dd, E, F = T @ a1

    # conic A u^2 + B uv + C v^2 + D u + E v + F = 0 -> centre, axes, angle
    Q = np.array([[A, B / 2], [B / 2, C]])
    try:
        cu, cv = np.linalg.solve(2 * Q, [-Dd, -E])
    except np.linalg.LinAlgError:
        return None
    Fc = A * cu * cu + B * cu * cv + C * cv * cv + Dd * cu + E * cv + F
    lam, ev = np.linalg.eigh(Q)
    if np.any(lam * -Fc <= 0):
        return None
    axes = np.sqrt(-Fc / lam)                # semi-axis along each eigenvector
    i_major = int(np.argmax(axes))
    major_dir = ev[:, i_major]
    angle = math.atan2(major_dir[1], major_dir[0])
    if angle > math.pi / 2:
        angle -= math.pi
    elif angle <= -math.pi / 2:
        angle += math.pi

    fit = EllipseFit(
        cx=mx + sc * cu, cy=my + sc * cv,
        a=sc * float(axes[i_major]), b=sc * float(axes[1 - i_major]),
        angle=angle, rms=0.0)

    # residual: distance along the ray from the centre (good enough here)
    ca, sa = math.cos(-fit.angle), math.sin(-fit.angle)
    px, py = x - fit.cx, y - fit.cy
    lx, ly = ca * px - sa * py, sa * px + ca * py
    th = np.arctan2(ly, lx)
    re = fit.a * fit.b / np.sqrt((fit.b * np.cos(th)) ** 2 + (fit.a * np.sin(th)) ** 2)
    res = np.hypot(lx, ly) - re
    fit.rms = float(np.sqrt(np.mean(res * res)))
    return fit
