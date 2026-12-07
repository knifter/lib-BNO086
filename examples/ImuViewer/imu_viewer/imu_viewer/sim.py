"""Simulated BNO085 that emits the debug stream protocol.

Models just enough to exercise the viewer: a sensor turning slowly on a desk
with a small tilt wobble, Earth's field (NL: ~49 uT, dip ~67 deg), a
hard-iron offset and soft-iron squash on the raw magnetometer, a hub bias
estimate that is deliberately wrong by `bias_error`, a fusion heading that
follows the (wrongly) calibrated field slowly, and a drifting game rotation
vector.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

import numpy as np

from .vecmath import matrix_to_quat, rx, ry, rz


@dataclass
class SimParams:
    rate_hz: float = 50.0
    yaw_rate_dps: float = 12.0              # turn speed (0 = stand still)
    tilt_deg: float = 4.0                   # pitch/roll wobble amplitude
    field_uT: float = 49.0
    dip_deg: float = 67.0
    hard_iron: list[float] = field(default_factory=lambda: [14.0, -9.0, 6.0])
    soft_scale: list[float] = field(default_factory=lambda: [1.15, 0.88])   # x, y
    soft_angle_deg: float = 25.0
    bias_error: list[float] = field(default_factory=lambda: [5.0, 3.0, 0.0])
    mag_noise_uT: float = 0.25
    acc_noise: float = 0.03
    fusion_tau_s: float = 3.0               # how slowly fusion follows the mag
    grv_drift_dpm: float = 0.5              # game RV yaw drift, deg/minute
    magnet: bool = False                    # stray field "phone on the desk"
    magnet_uT: list[float] = field(default_factory=lambda: [25.0, 10.0, -5.0])
    jolt_until: float = 0.0                 # sim time until which a jolt is applied


class Simulator:
    def __init__(self, params: SimParams | None = None):
        self.p = params or SimParams()
        self.t = 0.0
        self.heading = 0.0                  # true heading, rad
        self.h_fus = 0.0
        self.grv_offset = math.radians(37.0)

    def jolt(self):
        self.p.jolt_until = self.t + 0.3

    def step(self) -> list[str]:
        p = self.p
        dt = 1.0 / p.rate_hz
        self.t += dt
        t = self.t

        hdot = math.radians(p.yaw_rate_dps)
        self.heading = (self.heading + hdot * dt) % (2 * math.pi)
        tilt = math.radians(p.tilt_deg)
        pitch = tilt * math.sin(0.7 * t)
        roll = tilt * math.sin(0.43 * t + 1.0)
        R = rz(-self.heading) @ rx(pitch) @ ry(roll)      # sensor -> world (ENU)

        dip = math.radians(p.dip_deg)
        B_w = p.field_uT * np.array([0.0, math.cos(dip), -math.sin(dip)])
        if p.magnet:
            B_w = B_w + np.array(p.magnet_uT)
        m_true = R.T @ B_w

        ca, sa = math.cos(math.radians(p.soft_angle_deg)), math.sin(math.radians(p.soft_angle_deg))
        Rs = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
        S = Rs @ np.diag([p.soft_scale[0], p.soft_scale[1], 1.0]) @ Rs.T
        hard = np.array(p.hard_iron)
        uncal = S @ m_true + hard + np.random.normal(0, p.mag_noise_uT, 3)
        bias_est = hard + np.array(p.bias_error)
        cal = uncal - bias_est

        # fusion: gyro-propagated heading, slowly pulled towards the tilt-
        # compensated heading of the calibrated field
        m_w = R @ cal                                  # true tilt known to the hub
        h_mag = math.atan2(m_w[0], m_w[1])             # angle of north seen from world Y
        h_mag = (-h_mag + self.heading) % (2 * math.pi)
        self.h_fus += hdot * dt
        err = (h_mag - self.h_fus + math.pi) % (2 * math.pi) - math.pi
        self.h_fus = (self.h_fus + err * dt / p.fusion_tau_s) % (2 * math.pi)
        R_fus = rz(-self.h_fus) @ rx(pitch) @ ry(roll)

        h_grv = self.heading + self.grv_offset + math.radians(p.grv_drift_dpm) * t / 60.0
        R_grv = rz(-h_grv) @ rx(pitch) @ ry(roll)

        g_rep = R.T @ np.array([0.0, 0.0, 9.80665])     # reaction: +Z when flat
        lin_w = np.zeros(3)
        if t < p.jolt_until:
            lin_w = np.array([3.0, 1.5, -1.0])
        lin = R.T @ lin_w + np.random.normal(0, p.acc_noise, 3)
        acc = g_rep + lin + np.random.normal(0, p.acc_noise, 3)
        gyro = R.T @ np.array([0.0, 0.0, -hdot]) + np.random.normal(0, 0.002, 3)

        mag_acc = 1 if p.magnet else 3
        tu = int(t * 1e6)

        def v3(tag, a, v):
            return f"@{tag},{tu},{a},{v[0]:.4f},{v[1]:.4f},{v[2]:.4f}"

        qi, qj, qk, qw = matrix_to_quat(R_fus)
        gi, gj, gk, gw = matrix_to_quat(R_grv)
        acc_rad = math.radians(2.5 if mag_acc == 3 else 25.0)
        return [
            v3("A", 3, acc),
            v3("L", 3, lin),
            v3("G", 3, g_rep),
            v3("W", 3, gyro),
            v3("M", mag_acc, cal),
            f"@U,{tu},{mag_acc},{uncal[0]:.4f},{uncal[1]:.4f},{uncal[2]:.4f},"
            f"{bias_est[0]:.4f},{bias_est[1]:.4f},{bias_est[2]:.4f}",
            f"@R,{tu},{mag_acc},{qi:.6f},{qj:.6f},{qk:.6f},{qw:.6f},{acc_rad:.4f}",
            f"@Q,{tu},3,{gi:.6f},{gj:.6f},{gk:.6f},{gw:.6f}",
        ] + ([f"[sim] t={t:.0f}s heading={math.degrees(self.heading):.1f}"]
             if random.random() < dt / 5.0 else [])
