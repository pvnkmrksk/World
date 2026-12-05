"""Built-in pyqtgraph Live Wing & Flight Strip Chart window.

Replaces the legacy ROS 1 ``rqt_plot`` external process with a zero-ROS native
Qt/pyqtgraph multi-channel rolling strip chart displaying:
  - Left Wing (rad), Right Wing (rad), WBAD (rad), WBAS (rad)
  - Fly Heading (deg), Ground Slip (deg)
  - Odor Packet Frequency (Hz)
"""

from __future__ import annotations

from collections import deque
from typing import Any, Deque

from GUI.qt_compat import QtCore, QtWidgets
import numpy as np
import pyqtgraph as pg


class WingStripChartWindow(QtWidgets.QDialog):
    """Rolling real-time kinematics and stimulus strip-chart dialog."""

    CHANNELS = (
        "leftWing",
        "rightWing",
        "wbad",
        "wbas",
        "heading",
        "slip",
        "packetFrequency",
    )

    def __init__(
        self,
        parent: QtWidgets.QWidget | None = None,
        max_samples: int = 600,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("MultiMoVR — Live Wing & Flight Strip Chart")
        self.resize(920, 660)
        self._paused: bool = False
        self._max_samples: int = max(50, int(max_samples))
        self._t0: float | None = None
        self._sample_counter: int = 0

        self._times: Deque[float] = deque(maxlen=self._max_samples)
        self._buffers: dict[str, Deque[float]] = {
            ch: deque(maxlen=self._max_samples) for ch in self.CHANNELS
        }

        self._build_ui()

    def _build_ui(self) -> None:
        root_layout = QtWidgets.QVBoxLayout(self)
        root_layout.setContentsMargins(10, 10, 10, 10)
        root_layout.setSpacing(8)

        # Top control & live readout bar
        ctrl_layout = QtWidgets.QHBoxLayout()
        ctrl_layout.setSpacing(10)

        self.summaryLabel = QtWidgets.QLabel(
            "Waiting for telemetry…  (L: 0.00 rad | R: 0.00 rad | WBAD: 0.00 rad | Odor: 0.0 Hz)"
        )
        self.summaryLabel.setStyleSheet(
            "background-color: #0f172a; color: #e2e8f0; padding: 6px 10px; "
            "border: 1px solid #334155; border-radius: 5px; font-family: monospace; font-weight: 600;"
        )
        ctrl_layout.addWidget(self.summaryLabel, 1)

        ctrl_layout.addWidget(QtWidgets.QLabel("History:"))
        self.historyCombo = QtWidgets.QComboBox()
        self.historyCombo.addItem("300 pts (~5s)", 300)
        self.historyCombo.addItem("600 pts (~10s)", 600)
        self.historyCombo.addItem("1800 pts (~30s)", 1800)
        self.historyCombo.setCurrentIndex(1)
        self.historyCombo.currentIndexChanged.connect(self._on_history_changed)
        ctrl_layout.addWidget(self.historyCombo)

        self.pauseCheck = QtWidgets.QCheckBox("Pause")
        self.pauseCheck.toggled.connect(self.set_paused)
        ctrl_layout.addWidget(self.pauseCheck)

        self.clearBtn = QtWidgets.QPushButton("Clear")
        self.clearBtn.clicked.connect(self.clear)
        ctrl_layout.addWidget(self.clearBtn)

        root_layout.addLayout(ctrl_layout)

        # 3-row linked pyqtgraph strip chart
        self.graphics = pg.GraphicsLayoutWidget()
        self.graphics.setBackground("#0b1120")
        root_layout.addWidget(self.graphics, 1)

        # Plot 1: Wing stroke kinematics (rad)
        self.wingPlot = self.graphics.addPlot(title="Wing Kinematics (rad)")
        self.wingPlot.showGrid(x=True, y=True, alpha=0.25)
        self.wingPlot.setLabel("left", "Angle", units="rad")
        self.wingPlot.addLegend(offset=(10, 8))
        self.wingPlot.addLine(y=0.0, pen=pg.mkPen("#475569", width=1, style=QtCore.Qt.PenStyle.DashLine))

        self.curves: dict[str, pg.PlotDataItem] = {}
        self.curves["leftWing"] = self.wingPlot.plot(
            pen=pg.mkPen("#38bdf8", width=2.0), name="Left Wing (rad)"
        )
        self.curves["rightWing"] = self.wingPlot.plot(
            pen=pg.mkPen("#f472b6", width=2.0), name="Right Wing (rad)"
        )
        self.curves["wbad"] = self.wingPlot.plot(
            pen=pg.mkPen("#f59e0b", width=2.4), name="WBAD L−R (rad)"
        )
        self.curves["wbas"] = self.wingPlot.plot(
            pen=pg.mkPen("#a78bfa", width=1.6), name="WBAS L+R (rad)"
        )

        # Plot 2: Heading & Slip (deg)
        self.graphics.nextRow()
        self.oriPlot = self.graphics.addPlot(title="Arena Orientation (deg)")
        self.oriPlot.showGrid(x=True, y=True, alpha=0.25)
        self.oriPlot.setLabel("left", "Angle", units="deg")
        self.oriPlot.setYRange(0.0, 360.0)
        self.oriPlot.addLegend(offset=(10, 8))
        self.oriPlot.setXLink(self.wingPlot)

        self.curves["heading"] = self.oriPlot.plot(
            pen=pg.mkPen("#fbbf24", width=2.0), name="Heading (deg)"
        )
        self.curves["slip"] = self.oriPlot.plot(
            pen=pg.mkPen("#34d399", width=1.8), name="Slip (deg)"
        )

        # Plot 3: Odor Packet Frequency (Hz)
        self.graphics.nextRow()
        self.odorPlot = self.graphics.addPlot(title="Odor Stimulus Packet Frequency (Hz)")
        self.odorPlot.showGrid(x=True, y=True, alpha=0.25)
        self.odorPlot.setLabel("left", "Freq", units="Hz")
        self.odorPlot.setLabel("bottom", "Elapsed Time", units="s")
        self.odorPlot.addLegend(offset=(10, 8))
        self.odorPlot.setXLink(self.wingPlot)

        self.curves["packetFrequency"] = self.odorPlot.plot(
            pen=pg.mkPen("#22c55e", width=2.0),
            fillLevel=0.0,
            brush=(34, 197, 94, 55),
            name="Odor Packet Freq (Hz)",
        )

    def _on_history_changed(self, _idx: int) -> None:
        new_max = int(self.historyCombo.currentData() or 600)
        self.set_max_samples(new_max)

    def set_max_samples(self, max_samples: int) -> None:
        self._max_samples = max(50, int(max_samples))
        self._times = deque(self._times, maxlen=self._max_samples)
        for ch in self.CHANNELS:
            self._buffers[ch] = deque(self._buffers[ch], maxlen=self._max_samples)
        self._refresh_curves()

    def is_paused(self) -> bool:
        return self._paused

    def set_paused(self, paused: bool) -> None:
        self._paused = bool(paused)
        if self.pauseCheck.isChecked() != self._paused:
            self.pauseCheck.setChecked(self._paused)

    def sample_count(self) -> int:
        return len(self._times)

    def clear(self) -> None:
        self._t0 = None
        self._sample_counter = 0
        self._times.clear()
        for buf in self._buffers.values():
            buf.clear()
        for curve in self.curves.values():
            curve.setData([], [])
        self.summaryLabel.setText(
            "Cleared  (L: 0.00 rad | R: 0.00 rad | WBAD: 0.00 rad | Odor: 0.0 Hz)"
        )

    def push_sample(self, pkt: dict[str, Any]) -> None:
        """Append a telemetry snapshot and refresh curves unless paused."""
        if self._paused:
            return

        ts_raw = pkt.get("timestamp")
        if isinstance(ts_raw, (int, float)) and ts_raw > 0:
            if self._t0 is None:
                self._t0 = float(ts_raw)
            rel_t = float(ts_raw) - self._t0
        else:
            if self._t0 is None:
                self._t0 = 0.0
            rel_t = self._sample_counter / 60.0
        self._sample_counter += 1

        wbad = float(pkt.get("wbad", 0.0) or 0.0)
        wbas = float(pkt.get("wbas", 0.0) or 0.0)
        left_w = pkt.get("leftWing")
        right_w = pkt.get("rightWing")
        if left_w is None or right_w is None:
            dc = float(pkt.get("DCoffset", 0.0) or 0.0)
            diff = wbad - dc
            left_val = 0.5 * (wbas + diff)
            right_val = 0.5 * (wbas - diff)
        else:
            left_val = float(left_w)
            right_val = float(right_w)

        p_ori = pkt.get("pOri", {})
        if isinstance(p_ori, dict):
            heading = float(p_ori.get("x", 0.0) or 0.0) % 360.0
        else:
            heading = float(getattr(p_ori, "x", 0.0) or 0.0) % 360.0

        slip = float(pkt.get("slip", 0.0) or 0.0) % 360.0
        pf = float(pkt.get("packetFrequency", 0.0) or 0.0)

        self._times.append(rel_t)
        self._buffers["leftWing"].append(left_val)
        self._buffers["rightWing"].append(right_val)
        self._buffers["wbad"].append(wbad)
        self._buffers["wbas"].append(wbas)
        self._buffers["heading"].append(heading)
        self._buffers["slip"].append(slip)
        self._buffers["packetFrequency"].append(pf)

        self.summaryLabel.setText(
            f"L: {left_val:+.3f} rad  |  R: {right_val:+.3f} rad  |  "
            f"WBAD: {wbad:+.3f} rad  |  WBAS: {wbas:+.3f} rad  |  "
            f"Heading: {heading:05.1f}°  |  Slip: {slip:05.1f}°  |  Odor: {pf:.2f} Hz"
        )

        if self.isVisible() or len(self._times) <= 5 or len(self._times) % 2 == 0:
            self._refresh_curves()

    def _refresh_curves(self) -> None:
        if not self._times:
            return
        t_arr = np.asarray(self._times, dtype=float)
        for ch, curve in self.curves.items():
            y_arr = np.asarray(self._buffers[ch], dtype=float)
            curve.setData(t_arr, y_arr)


__all__ = ["WingStripChartWindow"]
