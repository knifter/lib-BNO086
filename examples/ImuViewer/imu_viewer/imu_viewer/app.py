"""Main window."""

from __future__ import annotations

import os
import queue
import sys
import time

import pyqtgraph as pg
from PyQt6 import QtCore, QtGui, QtWidgets

from .protocol import ImuState, Report, TAGS, parse_line
from .sources import Recorder, ReplaySource, SerialSource, SimSource
from .vecmath import Derived, derive, wrap180
from .vectors import VECTORS
from .view2d import View2D
from .view3d import View3D

FRAME_MS = 33                   # GUI refresh (~30 Hz)
READOUT_MS = 200
ACC_NAMES = ["unrel", "low", "med", "high"]

SRC_SERIAL, SRC_SIM, SRC_REPLAY = "Serial", "Simulator", "Replay file"


def _fmt(v, f="{:7.1f}", unit=""):
    return "   —" if v is None else f.format(v) + unit


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("IMU viewer — BNO085 raw vs fusion")
        self.resize(1400, 860)

        self.state = ImuState()
        self.source = None
        self.recorder: Recorder | None = None
        self.derived = Derived()

        self._build_toolbar()
        self.tabs = QtWidgets.QTabWidget()
        self.view3d = View3D()
        self.view2d = View2D()
        self.tabs.addTab(self.view3d, "3D vectors")
        self.tabs.addTab(self.view2d, "2D plane / traces")
        self.setCentralWidget(self.tabs)
        self._build_side_dock()
        self._build_console_dock()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._frame)
        self.timer.start(FRAME_MS)
        self.readout_timer = QtCore.QTimer(self)
        self.readout_timer.timeout.connect(self._update_readouts)
        self.readout_timer.start(READOUT_MS)

        self._refresh_ports()
        self._on_source_kind()

    # ------------------------------------------------------------- toolbar
    def _build_toolbar(self):
        tb = self.addToolBar("main")
        tb.setMovable(False)
        self.cb_kind = QtWidgets.QComboBox()
        self.cb_kind.addItems([SRC_SERIAL, SRC_SIM, SRC_REPLAY])
        self.cb_kind.currentIndexChanged.connect(self._on_source_kind)
        tb.addWidget(QtWidgets.QLabel(" Source "))
        tb.addWidget(self.cb_kind)

        self.cb_port = QtWidgets.QComboBox()
        self.cb_port.setMinimumWidth(220)
        self.act_port = tb.addWidget(self.cb_port)
        self.bt_refresh = QtWidgets.QToolButton()
        self.bt_refresh.setText("↻")
        self.bt_refresh.setToolTip("Refresh serial ports")
        self.bt_refresh.clicked.connect(self._refresh_ports)
        self.act_refresh = tb.addWidget(self.bt_refresh)

        self.bt_connect = QtWidgets.QPushButton("Connect")
        self.bt_connect.setCheckable(True)
        self.bt_connect.toggled.connect(self._on_connect)
        tb.addWidget(self.bt_connect)
        tb.addSeparator()

        self.bt_rec = QtWidgets.QPushButton("● Record stream")
        self.bt_rec.setCheckable(True)
        self.bt_rec.setToolTip("Write every received line to a file for later replay")
        self.bt_rec.toggled.connect(self._on_record_stream)
        tb.addWidget(self.bt_rec)
        tb.addSeparator()

        self.ck_flip = QtWidgets.QCheckBox("Flip gravity sign")
        self.ck_flip.setToolTip("Use if the accel/gravity reports turn out to point DOWN at rest "
                                "(the protocol assumes they read +9.81 on Z when lying flat)")
        tb.addWidget(self.ck_flip)
        tb.addWidget(QtWidgets.QLabel("   mag unit "))
        self.sp_mag_unit = QtWidgets.QDoubleSpinBox()
        self.sp_mag_unit.setRange(5, 500)
        self.sp_mag_unit.setValue(50)
        self.sp_mag_unit.setSuffix(" µT")
        self.sp_mag_unit.setToolTip("Field strength drawn as 1 grid unit in the 3D view")
        tb.addWidget(self.sp_mag_unit)

        self.lb_status = QtWidgets.QLabel("")
        spacer = QtWidgets.QWidget()
        spacer.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding,
                             QtWidgets.QSizePolicy.Policy.Preferred)
        tb.addWidget(spacer)
        tb.addWidget(self.lb_status)

    def _refresh_ports(self):
        from serial.tools import list_ports

        cur = self.cb_port.currentData()
        self.cb_port.clear()
        for p in sorted(list_ports.comports(), key=lambda p: p.device):
            self.cb_port.addItem(f"{p.device}  {p.description}", p.device)
        if cur is not None:
            i = self.cb_port.findData(cur)
            if i >= 0:
                self.cb_port.setCurrentIndex(i)

    def _on_source_kind(self):
        serial = self.cb_kind.currentText() == SRC_SERIAL
        self.act_port.setVisible(serial)
        self.act_refresh.setVisible(serial)
        self.sim_box.setVisible(self.cb_kind.currentText() == SRC_SIM)

    def _on_connect(self, on: bool):
        if not on:
            self._stop_source()
            return
        kind = self.cb_kind.currentText()
        if kind == SRC_SERIAL:
            port = self.cb_port.currentData()
            if not port:
                self._console("!no serial port selected")
                self.bt_connect.setChecked(False)
                return
            src = SerialSource(port)
        elif kind == SRC_SIM:
            src = SimSource(self.sim_params)
        else:
            path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Replay recording", "",
                                                            "Recordings (*.txt *.log);;All files (*)")
            if not path:
                self.bt_connect.setChecked(False)
                return
            src = ReplaySource(path)
        self.state.reset()
        self.source = src
        src.start()
        self.cmd_box.setEnabled(isinstance(src, SerialSource))
        self.bt_connect.setText("Disconnect")
        self.cb_kind.setEnabled(False)

    def _stop_source(self):
        if self.source is not None:
            self.source.stop()
            self._drain()
            self.source = None
        self.cmd_box.setEnabled(False)
        self.view2d.stop_recording()
        self.bt_connect.blockSignals(True)
        self.bt_connect.setChecked(False)
        self.bt_connect.blockSignals(False)
        self.bt_connect.setText("Connect")
        self.cb_kind.setEnabled(True)

    def _on_record_stream(self, on: bool):
        if on:
            os.makedirs("recordings", exist_ok=True)
            default = os.path.join("recordings", time.strftime("imu_%Y%m%d_%H%M%S.txt"))
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Record stream to", default,
                                                            "Recordings (*.txt)")
            if not path:
                self.bt_rec.blockSignals(True)
                self.bt_rec.setChecked(False)
                self.bt_rec.blockSignals(False)
                return
            self.recorder = Recorder(path)
            self.bt_rec.setText("■ Stop recording")
            self._console(f"!recording to {path}")
        else:
            if self.recorder is not None:
                self._console(f"!recorded {self.recorder.lines} lines to {self.recorder.path}")
                self.recorder.close()
                self.recorder = None
            self.bt_rec.setText("● Record stream")

    # ---------------------------------------------------------- side dock
    def _build_side_dock(self):
        dock = QtWidgets.QDockWidget("Vectors & readouts", self)
        dock.setFeatures(QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetMovable)
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)

        box = QtWidgets.QGroupBox("Show")
        g = QtWidgets.QVBoxLayout(box)
        self.vis_checks: dict[str, QtWidgets.QCheckBox] = {}
        for vd in VECTORS:
            ck = QtWidgets.QCheckBox(vd.label)
            ck.setChecked(vd.default)
            ck.setToolTip(vd.tip)
            ck.setStyleSheet(f"QCheckBox {{ color: rgb{vd.rgb}; }}")
            g.addWidget(ck)
            self.vis_checks[vd.key] = ck
        v.addWidget(box)

        rbox = QtWidgets.QGroupBox("Readouts")
        rl = QtWidgets.QVBoxLayout(rbox)
        self.readout = QtWidgets.QLabel("")
        f = QtGui.QFont("Consolas")
        f.setStyleHint(QtGui.QFont.StyleHint.Monospace)
        self.readout.setFont(f)
        self.readout.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        rl.addWidget(self.readout)
        v.addWidget(rbox)

        self._build_cmd_box()
        v.addWidget(self.cmd_box)

        self._build_sim_box()
        v.addWidget(self.sim_box)
        v.addStretch(1)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(w)
        scroll.setMinimumWidth(330)
        dock.setWidget(scroll)
        self.addDockWidget(QtCore.Qt.DockWidgetArea.RightDockWidgetArea, dock)

    # Single-key commands understood by examples/ImuViewer
    HUB_COMMANDS = [
        ("a", "Calibrate all", "Enable dynamic calibration for accel + gyro + mag", False),
        ("s", "Save DCD", "Save the current calibration (DCD) to hub flash now", False),
        ("l", "Lock mag cal", "Mag calibration off, accel + gyro stay on, auto-save off", False),
        ("d", "Default cal", "Hub default calibration (accel + mag)", False),
        ("c", "Clear DCD + reset", "Erase the stored calibration and reset the hub", True),
        ("i", "Stats", "Print reset / recovery / missed-report statistics", False),
    ]

    def _build_cmd_box(self):
        box = QtWidgets.QGroupBox("Hub commands (ImuViewer)")
        g = QtWidgets.QGridLayout(box)
        for n, (key, label, tip, confirm) in enumerate(self.HUB_COMMANDS):
            b = QtWidgets.QPushButton(label)
            b.setToolTip(f"[{key}] {tip}")
            b.clicked.connect(lambda _=False, k=key, l=label, c=confirm: self._send_cmd(k, l, c))
            g.addWidget(b, n // 2, n % 2)
        hint = QtWidgets.QLabel("Typical: Calibrate all → turn/tumble in a clean spot → "
                                "Save DCD → Lock mag cal.")
        hint.setWordWrap(True)
        g.addWidget(hint, (len(self.HUB_COMMANDS) + 1) // 2, 0, 1, 2)
        box.setEnabled(False)
        self.cmd_box = box

    def _send_cmd(self, key: str, label: str, confirm: bool):
        src = self.source
        if not isinstance(src, SerialSource):
            return
        if confirm:
            r = QtWidgets.QMessageBox.question(self, label, f"{label}: are you sure?")
            if r != QtWidgets.QMessageBox.StandardButton.Yes:
                return
        if src.write(key.encode("ascii")):
            self._console(f"> {key}  ({label})")

    def _build_sim_box(self):
        from .sim import SimParams

        self.sim_params = SimParams()
        p = self.sim_params
        box = QtWidgets.QGroupBox("Simulator")
        form = QtWidgets.QFormLayout(box)

        def spin(val, lo, hi, step, suffix, setter):
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(lo, hi)
            s.setSingleStep(step)
            s.setValue(val)
            s.setSuffix(suffix)
            s.valueChanged.connect(setter)
            return s

        def set_list(lst, i):
            def f(val):
                lst[i] = val
            return f

        form.addRow("turn rate", spin(p.yaw_rate_dps, -90, 90, 1, " °/s",
                                      lambda x: setattr(p, "yaw_rate_dps", x)))
        form.addRow("tilt wobble", spin(p.tilt_deg, 0, 45, 1, " °",
                                        lambda x: setattr(p, "tilt_deg", x)))
        for i, ax in enumerate("xyz"):
            form.addRow(f"hard iron {ax}", spin(p.hard_iron[i], -100, 100, 1, " µT",
                                                set_list(p.hard_iron, i)))
        for i, ax in enumerate("xy"):
            form.addRow(f"soft iron scale {ax}", spin(p.soft_scale[i], 0.3, 2.0, 0.05, "",
                                                      set_list(p.soft_scale, i)))
        form.addRow("soft iron angle", spin(p.soft_angle_deg, -90, 90, 5, " °",
                                            lambda x: setattr(p, "soft_angle_deg", x)))
        for i, ax in enumerate("xyz"):
            form.addRow(f"bias est. error {ax}", spin(p.bias_error[i], -50, 50, 1, " µT",
                                                      set_list(p.bias_error, i)))
        ck = QtWidgets.QCheckBox("stray magnet nearby")
        ck.toggled.connect(lambda on: setattr(p, "magnet", on))
        form.addRow(ck)
        bj = QtWidgets.QPushButton("Jolt (linear accel)")
        bj.clicked.connect(self._sim_jolt)
        form.addRow(bj)
        self.sim_box = box

    def _sim_jolt(self):
        if isinstance(self.source, SimSource):
            self.source.sim.jolt()

    # ------------------------------------------------------------- console
    def _build_console_dock(self):
        dock = QtWidgets.QDockWidget("Console (non-data lines)", self)
        dock.setFeatures(QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetMovable
                         | QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetClosable)
        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(2000)
        f = QtGui.QFont("Consolas")
        f.setStyleHint(QtGui.QFont.StyleHint.Monospace)
        self.console.setFont(f)
        dock.setWidget(self.console)
        self.addDockWidget(QtCore.Qt.DockWidgetArea.BottomDockWidgetArea, dock)
        self.resizeDocks([dock], [130], QtCore.Qt.Orientation.Vertical)

    def _console(self, text: str):
        self.console.appendPlainText(text)

    # --------------------------------------------------------------- frame
    def _drain(self):
        src = self.source
        if src is None:
            return
        n = 0
        while n < 5000:
            try:
                line = src.queue.get_nowait()
            except queue.Empty:
                break
            n += 1
            if line.startswith("!"):
                self._console(line)
                continue
            if self.recorder is not None:
                self.recorder.write(line)
            r = parse_line(line)
            self.state.lines += 1
            if isinstance(r, Report):
                self.state.apply(r)
            elif r is None:
                self.state.errors += 1
            elif r:
                self._console(r)

    def _frame(self):
        self._drain()
        if self.source is not None and not self.source.running and self.source.queue.empty():
            self._stop_source()
        visible = {k: ck.isChecked() for k, ck in self.vis_checks.items()}
        self.derived = derive(self.state, self.ck_flip.isChecked())
        idx = self.tabs.currentIndex()
        if idx == 0:
            self.view3d.update_view(self.derived, visible, self.sp_mag_unit.value())
        # the 2D view also records traces, so keep it fed even when hidden
        self.view2d.update_view(self.derived, visible, self.state)

    def _update_readouts(self):
        d, st = self.derived, self.state
        h, v = d.headings, d.values
        now = time.monotonic()

        def diff(a, b):
            if h.get(a) is None or h.get(b) is None:
                return None
            return wrap180(h[a] - h[b])

        lines = [
            f"up from      {d.up_source or '—'}",
            "",
            "heading (magnetic, bow = sensor +Y)",
            f"  fusion RV   {_fmt(h.get('fusion'), unit='°')}",
            f"  mag cal     {_fmt(h.get('cal'), unit='°')}   Δ {_fmt(diff('cal', 'fusion'), '{:+6.1f}', '°')}",
            f"  mag uncal   {_fmt(h.get('uncal'), unit='°')}   Δ {_fmt(diff('uncal', 'fusion'), '{:+6.1f}', '°')}",
            f"  game RV     {_fmt(h.get('game'), unit='°')}   (arbitrary zero)",
            f"  RV accuracy {_fmt(v.get('rv_acc'), unit='°')}",
            f"  N out-of-plane {_fmt(v.get('north_tilt'), '{:+5.2f}', '°')}",
            "",
            "magnetic field        cal      uncal",
            f"  |B|  µT     {_fmt(v.get('B_cal'))}  {_fmt(v.get('B_uncal'))}",
            f"  |Bh| µT     {_fmt(v.get('Bh_cal'))}  {_fmt(v.get('Bh_uncal'))}",
            f"  dip  °      {_fmt(v.get('dip_cal'))}  {_fmt(v.get('dip_uncal'))}",
            f"  |bias| µT   {_fmt(v.get('bias'))}",
            "",
            f"|accel|   {_fmt(v.get('accel'), '{:6.3f}', ' m/s²')}",
            f"|gravity| {_fmt(v.get('gravity'), '{:6.3f}', ' m/s²')}",
            f"tilt      {_fmt(v.get('tilt'), unit='°')}",
            "",
            "report   rate    acc   count",
        ]
        for tag, (name, _) in TAGS.items():
            s = st.slots[tag]
            if s.count == 0:
                lines.append(f"  {tag} {name:9s}   —")
                continue
            stale = " stale" if st.stale(tag, now) else ""
            lines.append(f"  {tag} {name:9s} {s.rate_hz:5.1f}  {ACC_NAMES[s.acc & 3]:5s} {s.count:7d}{stale}")
        lines.append(f"lines {st.lines}   bad {st.errors}")
        self.readout.setText("\n".join(lines))

        src = self.source.name if self.source is not None else "disconnected"
        rec = f"   ● rec {self.recorder.lines}" if self.recorder is not None else ""
        self.lb_status.setText(f"{src}{rec}  ")

    def closeEvent(self, e: QtGui.QCloseEvent):
        self._stop_source()
        if self.recorder is not None:
            self.recorder.close()
        super().closeEvent(e)


def main():
    pg.setConfigOptions(antialias=True)
    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
