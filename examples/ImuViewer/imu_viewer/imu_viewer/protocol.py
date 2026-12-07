"""Parser for the IMU debug stream (see docs/imu-stream-protocol.md)."""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

# tag -> (name, number of values)
TAGS = {
    "A": ("accel", 3),
    "L": ("linear", 3),
    "G": ("gravity", 3),
    "W": ("gyro", 3),
    "M": ("mag_cal", 3),
    "U": ("mag_uncal", 6),
    "R": ("rv", 5),
    "Q": ("grv", 4),
}


@dataclass
class Report:
    tag: str
    t_us: int
    acc: int
    values: np.ndarray
    host_t: float


def parse_line(line: str) -> Report | str | None:
    """Return a Report for a data line, the text for a free-text line, or
    None for a malformed / unknown data line."""
    line = line.strip()
    if not line:
        return ""
    if not line.startswith("@"):
        return line
    parts = line[1:].split(",")
    tag = parts[0]
    spec = TAGS.get(tag)
    if spec is None or len(parts) != 3 + spec[1]:
        return None
    try:
        t_us = int(parts[1])
        acc = int(parts[2])
        values = np.array([float(p) for p in parts[3:]], dtype=float)
    except ValueError:
        return None
    return Report(tag, t_us, acc, values, time.monotonic())


@dataclass
class Slot:
    """Latest value of one report type, plus a rate estimate."""
    values: np.ndarray | None = None
    acc: int = 0
    t_us: int = 0
    count: int = 0
    fresh: bool = False
    last_host_t: float = 0.0
    _rate_t0: float = 0.0
    _rate_n: int = 0
    rate_hz: float = 0.0

    def update(self, r: Report):
        self.values = r.values
        self.acc = r.acc
        self.t_us = r.t_us
        self.count += 1
        self.fresh = True
        self.last_host_t = r.host_t
        if self._rate_n == 0:
            self._rate_t0 = r.host_t
        self._rate_n += 1
        dt = r.host_t - self._rate_t0
        if dt >= 1.0:
            self.rate_hz = (self._rate_n - 1) / dt
            self._rate_t0 = r.host_t
            self._rate_n = 1


@dataclass
class ImuState:
    slots: dict[str, Slot] = field(default_factory=lambda: {t: Slot() for t in TAGS})
    errors: int = 0
    lines: int = 0

    def apply(self, r: Report):
        self.slots[r.tag].update(r)

    def get(self, tag: str) -> np.ndarray | None:
        return self.slots[tag].values

    def stale(self, tag: str, now: float, timeout: float = 1.0) -> bool:
        s = self.slots[tag]
        return s.values is None or (now - s.last_host_t) > timeout

    def reset(self):
        for s in self.slots.values():
            s.values = None
            s.count = 0
            s.rate_hz = 0.0
            s._rate_n = 0
        self.errors = 0
        self.lines = 0
