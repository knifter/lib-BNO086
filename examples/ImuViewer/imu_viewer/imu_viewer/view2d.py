"""2D view: the horizontal plane, seen from above, with traces and fits.

Coordinates are the levelled display frame in uT: X' right, Y' up (Y' is close
to the sensor +Y / bow, so the sensor stays put and the field rotates, like a
compass card under a lubber line).
"""

from __future__ import annotations

import csv
import math
import time
from dataclasses import dataclass, field

import numpy as np
import pyqtgraph as pg
from PyQt6 import QtCore, QtGui, QtWidgets

from .fit import fit_circle, fit_ellipse
from .vecmath import Derived
from .vectors import BY_KEY

TRACE_SOURCES = [
    ("mag_uncal", "Mag uncalibrated"),
    ("mag_cal", "Mag calibrated"),
    ("north", "Fusion north (× |Bh cal|)"),
    ("bias", "Hard-iron bias est."),
]
# which report count drives a new point for each trace source
SOURCE_TAG = {"mag_uncal": "U", "mag_cal": "M", "north": "R", "bias": "U"}

PALETTE = [(40, 220, 230), (255, 220, 40), (120, 255, 60), (255, 120, 200),
           (255, 150, 30), (160, 130, 255), (230, 90, 70), (220, 220, 220)]

CSV_FIELDS = ["t", "x", "y", "z", "h_fusion", "h_game", "h_uncal", "h_cal"]


@dataclass
class Trace:
    name: str
    source: str
    rgb: tuple[int, int, int]
    rows: list[list[float]] = field(default_factory=list)
    visible: bool = True
    scatter: pg.ScatterPlotItem | None = None
    fit_curve: pg.PlotDataItem | None = None
    fit_centre: pg.ScatterPlotItem | None = None

    def xy(self) -> tuple[np.ndarray, np.ndarray]:
        if not self.rows:
            return np.zeros(0), np.zeros(0)
        a = np.asarray(self.rows, float)
        return a[:, 1], a[:, 2]


def _nan(v):
    return float("nan") if v is None else float(v)


class View2D(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.traces: list[Trace] = []
        self.recording: Trace | None = None
        self._last_count: dict[str, int] = {}
        self._color_i = 0
        self._fit_dirty = True
        self._last_fit_t = 0.0

        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(0, 0, 0, 0)

        # --- plot --------------------------------------------------------
        self.plot = pg.PlotWidget()
        self.plot.setAspectLocked(True)
        self.plot.showGrid(x=True, y=True, alpha=0.25)
        self.plot.setLabel("bottom", "X′", units="µT")
        self.plot.setLabel("left", "Y′ (≈ bow)", units="µT")
        self.plot.setXRange(-60, 60)
        self.plot.setYRange(-60, 60)
        self.plot.addLine(x=0, pen=pg.mkPen((90, 95, 110)))
        self.plot.addLine(y=0, pen=pg.mkPen((90, 95, 110)))
        self.plot.addLegend(offset=(10, 10))
        h.addWidget(self.plot, 1)

        self.bow = self.plot.plot([0, 0], [0, 0], pen=pg.mkPen((200, 200, 200), width=1,
                                                              style=QtCore.Qt.PenStyle.DashLine),
                                  name="bow (sensor +Y)")
        self.live = {}
        for key in ("mag_uncal", "mag_cal", "north", "bias"):
            vd = BY_KEY[key]
            self.live[key] = self.plot.plot([0, 0], [0, 0], pen=pg.mkPen(vd.rgb, width=3),
                                            symbol=None, name=vd.label)
            self.live[key + "_tip"] = self.plot.plot([0], [0], pen=None, symbol="o",
                                                     symbolSize=9, symbolBrush=vd.rgb,
                                                     symbolPen=None)

        # --- side panel ----------------------------------------------------
        side = QtWidgets.QWidget()
        side.setFixedWidth(290)
        v = QtWidgets.QVBoxLayout(side)

        v.addWidget(QtWidgets.QLabel("<b>Trace</b> — drop a dot at a vector tip on every new "
                                     "report while you turn the sensor."))
        self.cb_source = QtWidgets.QComboBox()
        for key, label in TRACE_SOURCES:
            self.cb_source.addItem(label, key)
        v.addWidget(self.cb_source)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("min spacing"))
        self.sp_spacing = QtWidgets.QDoubleSpinBox()
        self.sp_spacing.setRange(0.0, 10.0)
        self.sp_spacing.setSingleStep(0.1)
        self.sp_spacing.setValue(0.3)
        self.sp_spacing.setSuffix(" µT")
        row.addWidget(self.sp_spacing)
        v.addLayout(row)

        self.bt_record = QtWidgets.QPushButton("● Record trace")
        self.bt_record.setCheckable(True)
        self.bt_record.toggled.connect(self._on_record)
        v.addWidget(self.bt_record)

        self.list = QtWidgets.QListWidget()
        self.list.itemChanged.connect(self._on_item_changed)
        self.list.currentRowChanged.connect(lambda _: self._mark_fit_dirty())
        v.addWidget(self.list, 1)

        grid = QtWidgets.QGridLayout()
        b_clear = QtWidgets.QPushButton("Clear points")
        b_clear.clicked.connect(self._clear_selected)
        b_del = QtWidgets.QPushButton("Delete")
        b_del.clicked.connect(self._delete_selected)
        b_save = QtWidgets.QPushButton("Save CSV…")
        b_save.clicked.connect(self._save_selected)
        b_load = QtWidgets.QPushButton("Load CSV…")
        b_load.clicked.connect(self._load)
        grid.addWidget(b_clear, 0, 0)
        grid.addWidget(b_del, 0, 1)
        grid.addWidget(b_save, 1, 0)
        grid.addWidget(b_load, 1, 1)
        v.addLayout(grid)

        self.ck_fit_circle = QtWidgets.QCheckBox("Fit circle")
        self.ck_fit_ellipse = QtWidgets.QCheckBox("Fit ellipse")
        self.ck_fit_ellipse.setChecked(True)
        self.ck_fit_circle.toggled.connect(self._mark_fit_dirty)
        self.ck_fit_ellipse.toggled.connect(self._mark_fit_dirty)
        frow = QtWidgets.QHBoxLayout()
        frow.addWidget(self.ck_fit_circle)
        frow.addWidget(self.ck_fit_ellipse)
        v.addLayout(frow)

        self.fit_label = QtWidgets.QLabel("")
        self.fit_label.setWordWrap(True)
        self.fit_label.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        f = QtGui.QFont("Consolas")
        f.setStyleHint(QtGui.QFont.StyleHint.Monospace)
        self.fit_label.setFont(f)
        v.addWidget(self.fit_label)
        h.addWidget(side)

    # ------------------------------------------------------------------ live
    def update_view(self, d: Derived, visible: dict[str, bool], state):
        bh_cal = d.values.get("Bh_cal") or d.values.get("Bh_uncal") or 20.0
        vecs = {
            "mag_uncal": d.mag_uncal,
            "mag_cal": d.mag_cal,
            "bias": d.bias,
            "north": None if d.north is None else d.north * bh_cal,
        }
        vis_key = {"mag_uncal": "mag_uncal_proj", "mag_cal": "mag_cal_proj",
                   "north": "north", "bias": "bias"}
        for key, vec in vecs.items():
            on = d.ok and vec is not None and visible.get(vis_key[key], False)
            line, tip = self.live[key], self.live[key + "_tip"]
            if on:
                line.setData([0, vec[0]], [0, vec[1]])
                tip.setData([vec[0]], [vec[1]])
            line.setVisible(on)
            tip.setVisible(on)
        if d.ok and visible.get("axes", False):
            b = d.axes[:, 1]
            n = math.hypot(b[0], b[1]) or 1.0
            r = 1.2 * max(bh_cal, 20.0)
            self.bow.setData([0, b[0] / n * r], [0, b[1] / n * r])
            self.bow.setVisible(True)
        else:
            self.bow.setVisible(False)

        if self.recording is not None and d.ok:
            self._record_point(d, vecs, state)

        now = time.monotonic()
        if self._fit_dirty and now - self._last_fit_t > 0.25:
            self._update_fits()
            self._last_fit_t = now

    def _record_point(self, d: Derived, vecs, state):
        tr = self.recording
        tag = SOURCE_TAG[tr.source]
        cnt = state.slots[tag].count
        if self._last_count.get(tr.name) == cnt:
            return
        self._last_count[tr.name] = cnt
        vec = vecs[tr.source]
        if vec is None:
            return
        if tr.rows:
            lx, ly = tr.rows[-1][1], tr.rows[-1][2]
            if math.hypot(vec[0] - lx, vec[1] - ly) < self.sp_spacing.value():
                return
        hd = d.headings
        tr.rows.append([time.time(), float(vec[0]), float(vec[1]), float(vec[2]),
                        _nan(hd.get("fusion")), _nan(hd.get("game")),
                        _nan(hd.get("uncal")), _nan(hd.get("cal"))])
        x, y = tr.xy()
        tr.scatter.setData(x, y)
        self._refresh_item(tr)
        self._fit_dirty = True

    # ---------------------------------------------------------------- traces
    def _next_color(self):
        c = PALETTE[self._color_i % len(PALETTE)]
        self._color_i += 1
        return c

    def _add_trace(self, tr: Trace):
        tr.scatter = pg.ScatterPlotItem(size=5, pen=None, brush=pg.mkBrush(*tr.rgb, 200))
        tr.fit_curve = pg.PlotDataItem(pen=pg.mkPen(tr.rgb, width=1.5, style=QtCore.Qt.PenStyle.DashLine))
        tr.fit_centre = pg.ScatterPlotItem(size=14, symbol="+", pen=pg.mkPen(tr.rgb, width=2), brush=None)
        for it in (tr.scatter, tr.fit_curve, tr.fit_centre):
            self.plot.addItem(it)
        x, y = tr.xy()
        tr.scatter.setData(x, y)
        self.traces.append(tr)
        item = QtWidgets.QListWidgetItem()
        item.setFlags(item.flags() | QtCore.Qt.ItemFlag.ItemIsUserCheckable)
        item.setCheckState(QtCore.Qt.CheckState.Checked)
        item.setForeground(QtGui.QColor(*tr.rgb))
        self.list.blockSignals(True)
        self.list.addItem(item)
        self.list.blockSignals(False)
        self._refresh_item(tr)
        self.list.setCurrentRow(self.list.count() - 1)
        self._fit_dirty = True

    def _refresh_item(self, tr: Trace):
        i = self.traces.index(tr)
        item = self.list.item(i)
        self.list.blockSignals(True)
        rec = " ●" if tr is self.recording else ""
        item.setText(f"{tr.name}  [{len(tr.rows)}]{rec}")
        self.list.blockSignals(False)

    def _on_record(self, on: bool):
        if on:
            key = self.cb_source.currentData()
            label = dict(TRACE_SOURCES)[key].split(" (")[0]
            tr = Trace(f"{label} {time.strftime('%H:%M:%S')}", key, self._next_color())
            self.recording = tr
            self._add_trace(tr)
            self.bt_record.setText("■ Stop recording")
            self.cb_source.setEnabled(False)
        else:
            tr, self.recording = self.recording, None
            if tr is not None:
                self._refresh_item(tr)
            self.bt_record.setText("● Record trace")
            self.cb_source.setEnabled(True)

    def _selected(self) -> Trace | None:
        i = self.list.currentRow()
        return self.traces[i] if 0 <= i < len(self.traces) else None

    def _on_item_changed(self, item):
        i = self.list.row(item)
        tr = self.traces[i]
        tr.visible = item.checkState() == QtCore.Qt.CheckState.Checked
        for it in (tr.scatter, tr.fit_curve, tr.fit_centre):
            it.setVisible(tr.visible)
        self._fit_dirty = True

    def _clear_selected(self):
        tr = self._selected()
        if tr is None:
            return
        tr.rows.clear()
        tr.scatter.setData([], [])
        self._refresh_item(tr)
        self._fit_dirty = True

    def _delete_selected(self):
        tr = self._selected()
        if tr is None:
            return
        if tr is self.recording:
            self.bt_record.setChecked(False)
        i = self.traces.index(tr)
        for it in (tr.scatter, tr.fit_curve, tr.fit_centre):
            self.plot.removeItem(it)
        self.traces.pop(i)
        self.list.takeItem(i)
        self._fit_dirty = True

    def _save_selected(self):
        tr = self._selected()
        if tr is None or not tr.rows:
            return
        safe = "".join(c if c.isalnum() else "_" for c in tr.name)
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save trace", f"{safe}.csv", "CSV (*.csv)")
        if not path:
            return
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["# source", tr.source])
            w.writerow(CSV_FIELDS)
            w.writerows(tr.rows)

    def _load(self):
        paths, _ = QtWidgets.QFileDialog.getOpenFileNames(self, "Load traces", "", "CSV (*.csv)")
        for path in paths:
            source, rows = "mag_uncal", []
            with open(path, newline="") as f:
                for r in csv.reader(f):
                    if not r:
                        continue
                    if r[0] == "# source":
                        source = r[1] if len(r) > 1 else source
                        continue
                    if r[0] == "t":
                        continue
                    try:
                        rows.append([float(c) for c in r])
                    except ValueError:
                        continue
            name = path.replace("\\", "/").rsplit("/", 1)[-1].rsplit(".", 1)[0]
            self._add_trace(Trace(name, source, self._next_color(), rows))

    # ------------------------------------------------------------------ fits
    def _mark_fit_dirty(self, *_):
        self._fit_dirty = True

    def _update_fits(self):
        self._fit_dirty = False
        sel = self._selected()
        text = ""
        for tr in self.traces:
            x, y = tr.xy()
            ef = fit_ellipse(x, y) if (self.ck_fit_ellipse.isChecked() and tr.visible) else None
            cf = fit_circle(x, y) if (self.ck_fit_circle.isChecked() and tr.visible) else None
            if ef is not None:
                cx, cy = ef.curve()
                tr.fit_curve.setData(cx, cy)
                tr.fit_centre.setData([ef.cx], [ef.cy])
            elif cf is not None:
                t = np.linspace(0, 2 * np.pi, 200)
                tr.fit_curve.setData(cf.cx + cf.r * np.cos(t), cf.cy + cf.r * np.sin(t))
                tr.fit_centre.setData([cf.cx], [cf.cy])
            else:
                tr.fit_curve.setData([], [])
                tr.fit_centre.setData([], [])
            if tr is sel:
                text = self._fit_text(tr, cf, ef)
        self.fit_label.setText(text)

    @staticmethod
    def _fit_text(tr: Trace, cf, ef) -> str:
        lines = [f"{tr.name}", f"points  {len(tr.rows)}"]
        if cf is not None:
            lines += ["circle",
                      f"  centre  {cf.cx:7.2f} {cf.cy:7.2f} µT",
                      f"  |c|     {math.hypot(cf.cx, cf.cy):7.2f} µT",
                      f"  radius  {cf.r:7.2f} µT",
                      f"  rms     {cf.rms:7.2f} µT"]
        if ef is not None:
            lines += ["ellipse",
                      f"  centre  {ef.cx:7.2f} {ef.cy:7.2f} µT",
                      f"  |c|     {math.hypot(ef.cx, ef.cy):7.2f} µT",
                      f"  a / b   {ef.a:7.2f} {ef.b:7.2f} µT",
                      f"  b/a     {ef.b / ef.a:7.3f}",
                      f"  angle   {math.degrees(ef.angle):7.1f}°",
                      f"  rms     {ef.rms:7.2f} µT"]
        if tr.rows:
            a = np.asarray(tr.rows, float)
            zs = a[:, 3]
            lines.append(f"z mean  {np.nanmean(zs):7.2f} µT")
        return "\n".join(lines)

    def stop_recording(self):
        if self.bt_record.isChecked():
            self.bt_record.setChecked(False)
