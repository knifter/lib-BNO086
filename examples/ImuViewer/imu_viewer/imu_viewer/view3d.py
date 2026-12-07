"""3D view: levelled frame with grid, sensor axes and all vectors."""

from __future__ import annotations

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from PyQt6 import QtWidgets

from .vecmath import Derived
from .vectors import AXIS_RGB, BY_KEY

G0 = 9.80665


def _rgba(rgb, a=1.0):
    return (rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, a)


class Arrow:
    def __init__(self, view: gl.GLViewWidget, rgb, width=3.0, label: str | None = None, tip=True):
        c = _rgba(rgb)
        self.line = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=c, width=width, antialias=True)
        view.addItem(self.line)
        self.tip = None
        if tip:
            self.tip = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=9, color=c, pxMode=True)
            view.addItem(self.tip)
        self.text = None
        if label:
            self.text = gl.GLTextItem(pos=np.zeros(3), text=label, color=pg.mkColor(rgb))
            view.addItem(self.text)
        self.set_visible(False)

    def set(self, a, b):
        a, b = np.asarray(a, float), np.asarray(b, float)
        self.line.setData(pos=np.vstack([a, b]))
        if self.tip is not None:
            self.tip.setData(pos=b.reshape(1, 3))
        if self.text is not None:
            self.text.setData(pos=b + 0.04 * (b - a) / (np.linalg.norm(b - a) + 1e-9))

    def set_visible(self, v: bool):
        self.line.setVisible(v)
        if self.tip is not None:
            self.tip.setVisible(v)
        if self.text is not None:
            self.text.setVisible(v)


class View3D(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.view = gl.GLViewWidget()
        self.view.setBackgroundColor((18, 20, 26))
        self.view.setCameraPosition(distance=4.0, elevation=22, azimuth=-70)
        self.view.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding,
                                QtWidgets.QSizePolicy.Policy.Expanding)
        lay.addWidget(self.view, 1)

        hint = QtWidgets.QLabel(
            "Levelled frame: −Z = gravity report, X′ = sensor X projected on the plane. "
            "1 grid unit (4 cells) = 1 g = mag unit µT. Drag to orbit, wheel to zoom.")
        hint.setWordWrap(True)
        hint.setSizePolicy(QtWidgets.QSizePolicy.Policy.Preferred,
                           QtWidgets.QSizePolicy.Policy.Maximum)
        lay.addWidget(hint, 0)

        grid = gl.GLGridItem()
        grid.setSize(4, 4)
        grid.setSpacing(0.25, 0.25)
        grid.setColor((90, 95, 110, 160))
        self.view.addItem(grid)

        t = np.linspace(0, 2 * np.pi, 120)
        ring = np.column_stack([np.cos(t), np.sin(t), np.zeros_like(t)])
        self.view.addItem(gl.GLLinePlotItem(pos=ring, color=(0.55, 0.6, 0.7, 0.6),
                                            width=1.0, antialias=True, mode="line_strip"))
        self.view.addItem(gl.GLTextItem(pos=(2.05, 0, 0), text="X′", color=pg.mkColor(150, 150, 170)))
        self.view.addItem(gl.GLTextItem(pos=(0, 2.05, 0), text="Y′", color=pg.mkColor(150, 150, 170)))
        self.view.addItem(gl.GLLinePlotItem(pos=np.array([[0, 0, -1.4], [0, 0, 1.4]]),
                                            color=(0.4, 0.42, 0.5, 0.5), width=1.0))

        self.axes = [Arrow(self.view, rgb, 2.5, label) for rgb, label in zip(AXIS_RGB, ("x", "y", "z"))]
        a = {}
        for key, label in (("accel", "acc"), ("gravity", "g"), ("linear", "lin"),
                           ("mag_uncal", "Bu"), ("mag_cal", "Bc"), ("bias", "bias"),
                           ("north", "N")):
            a[key] = Arrow(self.view, BY_KEY[key].rgb, 3.0, label)
        for key in ("mag_uncal_proj", "mag_cal_proj"):
            a[key] = Arrow(self.view, BY_KEY[key].rgb, 3.0, None)
            a[key + "_drop"] = Arrow(self.view, BY_KEY[key].rgb, 1.0, None, tip=False)
        self.arrows = a

    def update_view(self, d: Derived, visible: dict[str, bool], mag_unit: float):
        o = np.zeros(3)
        ms = 1.0 / mag_unit
        gs = 1.0 / G0

        show_axes = d.ok and visible.get("axes", False)
        for i, arr in enumerate(self.axes):
            if show_axes:
                arr.set(o, d.axes[:, i])
            arr.set_visible(show_axes)

        def put(key, vec, scale, start=None, vis_key=None):
            arr = self.arrows[key]
            on = d.ok and vec is not None and visible.get(vis_key or key, False)
            if on:
                s = o if start is None else start
                arr.set(s, s + vec * scale)
            arr.set_visible(on)
            return on

        put("accel", d.accel, gs)
        put("gravity", d.gravity, gs)
        put("linear", d.linear, gs, start=None if d.gravity is None else d.gravity * gs)
        put("mag_uncal", d.mag_uncal, ms)
        put("mag_cal", d.mag_cal, ms)
        put("bias", d.bias, ms)
        put("north", d.north, 1.0)
        for key, m in (("mag_uncal_proj", d.mag_uncal), ("mag_cal_proj", d.mag_cal)):
            p = None if m is None else np.array([m[0], m[1], 0.0])
            put(key, p, ms)
            drop = self.arrows[key + "_drop"]
            on = d.ok and m is not None and visible.get(key, False)
            if on:
                drop.set(m * ms, p * ms)
            drop.set_visible(on)
