"""Line sources: serial port, simulator, replay of a recording.

Each source runs a thread that pushes raw text lines into `self.queue`. The
GUI drains the queue on a timer. Lines starting with '!' are status messages
from the source itself.
"""

from __future__ import annotations

import queue
import threading
import time

from .sim import SimParams, Simulator


class Source:
    name = "source"

    def __init__(self):
        self.queue: queue.Queue[str] = queue.Queue()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self):
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def _run(self):
        raise NotImplementedError


class SerialSource(Source):
    def __init__(self, port: str, baud: int = 115200):
        super().__init__()
        self.port, self.baud = port, baud
        self.name = f"serial {port}"
        self._ser = None

    def write(self, data: bytes) -> bool:
        """Send bytes to the device (e.g. a single-key ImuViewer command)."""
        ser = self._ser
        if ser is None:
            return False
        try:
            ser.write(data)
            return True
        except Exception as e:              # noqa: BLE001
            self.queue.put(f"!write failed: {e}")
            return False

    def _run(self):
        import serial                       # pyserial

        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.1)
        except Exception as e:              # noqa: BLE001
            self.queue.put(f"!cannot open {self.port}: {e}")
            return
        self._ser = ser
        self.queue.put(f"!opened {self.port}")
        buf = b""
        try:
            while not self._stop.is_set():
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                *lines, buf = buf.split(b"\n")
                for ln in lines:
                    self.queue.put(ln.decode("ascii", errors="replace").rstrip("\r"))
        except Exception as e:              # noqa: BLE001
            self.queue.put(f"!serial error: {e}")
        finally:
            self._ser = None
            ser.close()
            self.queue.put(f"!closed {self.port}")


class SimSource(Source):
    name = "simulator"

    def __init__(self, params: SimParams | None = None):
        super().__init__()
        self.sim = Simulator(params)

    def _run(self):
        period = 1.0 / self.sim.p.rate_hz
        nxt = time.perf_counter()
        while not self._stop.is_set():
            for ln in self.sim.step():
                self.queue.put(ln)
            nxt += period
            delay = nxt - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.perf_counter()


class ReplaySource(Source):
    """Plays back a file written by Recorder (`<seconds>\\t<line>` per line).
    Plain protocol files without the time column play at one line every
    2.5 ms (8 reports at 50 Hz)."""

    def __init__(self, path: str, speed: float = 1.0, loop: bool = False):
        super().__init__()
        self.path, self.speed, self.loop = path, speed, loop
        self.name = f"replay {path}"

    def _run(self):
        try:
            with open(self.path, encoding="ascii", errors="replace") as f:
                rows = f.read().splitlines()
        except OSError as e:
            self.queue.put(f"!cannot open {self.path}: {e}")
            return
        parsed = []
        for i, row in enumerate(rows):
            ts, sep, line = row.partition("\t")
            try:
                t = float(ts) if sep else i * 0.0025
            except ValueError:
                t, line = i * 0.0025, row
            parsed.append((t, line))
        if not parsed:
            self.queue.put("!replay file is empty")
            return
        self.queue.put(f"!replaying {self.path} ({len(parsed)} lines)")
        while not self._stop.is_set():
            t0_file = parsed[0][0]
            t0 = time.perf_counter()
            for t, line in parsed:
                if self._stop.is_set():
                    return
                delay = (t - t0_file) / self.speed - (time.perf_counter() - t0)
                if delay > 0:
                    time.sleep(delay)
                self.queue.put(line)
            if not self.loop:
                break
        self.queue.put("!replay finished")


class Recorder:
    """Writes every received line with a host timestamp, for ReplaySource."""

    def __init__(self, path: str):
        self.path = path
        self.f = open(path, "w", encoding="ascii", errors="replace", newline="\n")
        self.t0 = time.monotonic()
        self.lines = 0

    def write(self, line: str):
        self.f.write(f"{time.monotonic() - self.t0:.4f}\t{line}\n")
        self.lines += 1

    def close(self):
        self.f.close()
