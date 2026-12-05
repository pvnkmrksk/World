"""Modernized MultiMoVR Qt 6 / Qt 5 Main Application (`RhagMainWindow`).

Provides:
- Zero import-time side effects (no roscore, serial, or QApplication at import)
- Non-blocking localhost UDP JSON telemetry receiver (`multimovr.telemetry.v1`)
- Built-in Rekkefly launcher, settings dialog, and pyqtgraph strip-chart viewer
- Responsive 4-quadrant live trajectory plots, WBAD histogram, RangeSlider tail
  slicing, concentric 3-needle arena compass, and dual-valve odor LED indicator
- Clean QProcess lifecycle management for `main.py` and `rekkefly`
"""

from __future__ import annotations

import argparse
import ast
import copy
import fractions
import json
import socket
import sys
import time
from pathlib import Path
from typing import Any

from GUI.config_bridge import (
    ASSET_PATH_KEYS,
    DEFAULT_PARAMETERS,
    JSON_DEFAULT_PATH,
    JSON_DIR,
    JSON_VR_PATH,
    REPO_ROOT,
    TUPLIFY_KEYS,
    find_rekkefly_binary,
    get_rekkefly_config_dir,
    get_user_recent_path,
    load_parameters,
    normalize_asset_path,
    save_parameters,
)
from GUI.makeGUI import Ui_RhagGUI
from GUI.qt_compat import (
    QtCore,
    QtGui,
    QtWidgets,
    dialog_button,
    exec_app,
    exec_dialog,
    get_open_filename,
    get_save_filename,
    match_fixed_string,
)
from GUI.strip_chart import WingStripChartWindow
import numpy as np
import pyqtgraph as pg


DARK_SCIENTIFIC_QSS = """
QMainWindow, QDialog {
    background-color: #0b1120;
    color: #e2e8f0;
}
QWidget {
    color: #e2e8f0;
    font-size: 12px;
}
QFrame#modeToolbar, QFrame#bottomBar, QFrame#consoleDrawer {
    background-color: #111827;
    border: 1px solid #1f2937;
    border-radius: 7px;
}
QFrame#stateCard, QFrame#trajectoryContainer, QFrame#histFrame {
    background-color: #0f172a;
    border: 1px solid #263248;
    border-radius: 7px;
}
QLabel#brandLabel {
    color: #38bdf8;
    font-size: 15px;
    font-weight: 800;
    letter-spacing: 0.4px;
}
QLabel#subtitleLabel {
    color: #94a3b8;
    font-size: 11.5px;
    font-weight: 600;
}
QLabel#cardHeader {
    color: #38bdf8;
    font-size: 10.5px;
    font-weight: 700;
    letter-spacing: 0.6px;
}
QLabel#livePosition {
    color: #f8fafc;
    font-family: Menlo, Monaco, Consolas, monospace;
    font-size: 12px;
    font-weight: 700;
    background-color: #172033;
    border: 1px solid #334155;
    border-radius: 5px;
    padding: 4px 6px;
}
QLabel#liveState {
    color: #cbd5e1;
    font-family: Menlo, Monaco, Consolas, monospace;
    font-size: 11px;
    line-height: 1.3;
}
QTabWidget::pane {
    border: 1px solid #1f2937;
    border-radius: 6px;
    background-color: #0f172a;
}
QTabBar::tab {
    background-color: #111827;
    color: #94a3b8;
    border: 1px solid #1f2937;
    border-bottom: none;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
    padding: 6px 14px;
    margin-right: 3px;
    font-weight: 600;
}
QTabBar::tab:selected {
    background-color: #1e293b;
    color: #38bdf8;
    border-color: #334155;
}
QGroupBox {
    border: 1px solid #263248;
    border-radius: 6px;
    margin-top: 10px;
    padding-top: 10px;
    font-weight: 700;
    color: #cbd5e1;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 5px;
}
QGroupBox:disabled {
    color: #475569;
    border-color: #1e293b;
}
QLineEdit, QSpinBox, QDoubleSpinBox, QDateEdit, QComboBox, QPlainTextEdit {
    background-color: #172033;
    color: #f1f5f9;
    border: 1px solid #334155;
    border-radius: 4px;
    padding: 4px 7px;
}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {
    background-color: #0f172a;
    color: #475569;
    border-color: #1e293b;
}
QPushButton {
    background-color: #1e293b;
    color: #f1f5f9;
    border: 1px solid #3b4c6b;
    border-radius: 5px;
    padding: 5px 12px;
    font-weight: 600;
}
QPushButton:hover {
    background-color: #293850;
    border-color: #60a5fa;
}
QPushButton#startVRBtn {
    background-color: #059669;
    border-color: #34d399;
    color: #ffffff;
    font-weight: 800;
    padding: 6px 18px;
}
QPushButton#startVRBtn:hover {
    background-color: #10b981;
}
QPushButton#stopVRBtn {
    background-color: #991b1b;
    border-color: #f87171;
    color: #ffffff;
    font-weight: 700;
    padding: 6px 14px;
}
QPushButton#stopVRBtn:hover {
    background-color: #dc2626;
}
QPushButton#wbadBtn {
    background-color: #0369a1;
    border-color: #38bdf8;
    color: #ffffff;
    font-weight: 700;
}
QPushButton#wbadBtn:hover {
    background-color: #0284c7;
}
QCheckBox {
    spacing: 6px;
}
QStatusBar {
    background-color: #0b1120;
    color: #94a3b8;
}
"""


def parse_line_edit_value(text: str) -> Any:
    """Safely parse list/tuple literals (including fractions) without false triggers.

    Fixes the legacy ``if ('[' and ']') in text:`` bug which triggered on any
    string containing ``]`` or ``)``.
    """
    stripped = text.strip()
    if not stripped:
        return ""

    is_list = stripped.startswith("[") and stripped.endswith("]")
    is_tuple = stripped.startswith("(") and stripped.endswith(")")
    if not (is_list or is_tuple):
        return text

    if stripped in ("[]", "()"):
        return [] if is_list else ()

    # First try direct literal_eval (handles standard numbers, strings, nested literals)
    try:
        val = ast.literal_eval(stripped)
        if isinstance(val, (list, tuple)):
            return list(val) if is_list else tuple(val)
    except (ValueError, SyntaxError):
        pass

    # Support numeric fractions such as "[1/4, 1/2, 1, 4]" or "(1/2, 0, 0)"
    inner = stripped[1:-1].strip()
    parts = [p.strip() for p in inner.split(",") if p.strip()]
    parsed_items: list[Any] = []
    for part in parts:
        unquoted = part.strip("'\"")
        if "/" in unquoted and not any(c.isalpha() for c in unquoted):
            parsed_items.append(float(fractions.Fraction(unquoted)))
        else:
            parsed_items.append(ast.literal_eval(part))

    return parsed_items if is_list else tuple(parsed_items)


class UdpTelemetryReceiver:
    """Non-blocking localhost UDP JSON receiver for ``multimovr.telemetry.v1``."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5615) -> None:
        self.host = host
        self.requested_port = int(port)
        self.bound_port: int = 0
        self._sock: socket.socket | None = None
        self._last_sig: tuple[Any, Any] | None = None
        self.bind(self.host, self.requested_port)

    def bind(self, host: str, port: int) -> bool:
        self.close()
        self.host = host
        self.requested_port = int(port)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if port != 0 and hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        sock.setblocking(False)
        try:
            sock.bind((host, int(port)))
            self._sock = sock
            self.bound_port = int(sock.getsockname()[1])
            return True
        except OSError:
            sock.close()
            self._sock = None
            self.bound_port = 0
            return False

    def poll(self, max_packets: int = 512) -> list[dict[str, Any]]:
        if self._sock is None:
            return []
        packets: list[dict[str, Any]] = []
        for _ in range(max_packets):
            try:
                raw, _addr = self._sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError, OSError):
                break
            try:
                pkt = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if not isinstance(pkt, dict):
                continue
            sig = (pkt.get("seq"), pkt.get("timestamp"))
            if sig != (None, None) and sig == self._last_sig:
                continue
            if sig != (None, None):
                self._last_sig = sig
            packets.append(pkt)
        return packets

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
            self.bound_port = 0


class RekkeflySettingsDialog(QtWidgets.QDialog):
    """Cross-platform Rekkefly & Telemetry port configuration dialog (replaces gedit)."""

    def __init__(
        self,
        parent: QtWidgets.QWidget,
        params: dict[str, Any],
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("Rekkefly & Telemetry Settings")
        self.resize(500, 300)

        layout = QtWidgets.QVBoxLayout(self)
        form = QtWidgets.QFormLayout()
        form.setSpacing(10)

        bin_path = find_rekkefly_binary() or "Not found on PATH (install Rekkefly or set REKKEFLY_BIN)"
        self.binLabel = QtWidgets.QLabel(bin_path)
        self.binLabel.setWordWrap(True)
        form.addRow("Detected Binary:", self.binLabel)

        self.hostEdit = QtWidgets.QLineEdit(str(params.get("rekkeflyHost", "127.0.0.1")))
        form.addRow("Rekkefly Host:", self.hostEdit)

        self.udpSpin = QtWidgets.QSpinBox()
        self.udpSpin.setRange(1024, 65535)
        self.udpSpin.setValue(int(params.get("rekkeflyUdpPort", 5601)))
        form.addRow("Rekkefly UDP Target Port:", self.udpSpin)

        self.zmqSpin = QtWidgets.QSpinBox()
        self.zmqSpin.setRange(1024, 65535)
        self.zmqSpin.setValue(int(params.get("rekkeflyZmqPort", 9871)))
        form.addRow("Rekkefly ZMQ PUB Port:", self.zmqSpin)

        self.telemetrySpin = QtWidgets.QSpinBox()
        self.telemetrySpin.setRange(1024, 65535)
        self.telemetrySpin.setValue(int(params.get("telemetryPort", 5615)))
        form.addRow("World -> GUI Telemetry Port:", self.telemetrySpin)

        layout.addLayout(form)

        cfg_dir = get_rekkefly_config_dir()
        open_cfg_btn = QtWidgets.QPushButton(f"Open Rekkefly Config Folder ({cfg_dir})")
        open_cfg_btn.clicked.connect(lambda: self._open_config_folder(cfg_dir))
        layout.addWidget(open_cfg_btn)

        layout.addStretch(1)

        std = getattr(QtWidgets.QDialogButtonBox, "StandardButton", QtWidgets.QDialogButtonBox)
        btns = QtWidgets.QDialogButtonBox(std.Ok | std.Cancel)
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        layout.addWidget(btns)

    def _open_config_folder(self, cfg_dir: Path) -> None:
        target = cfg_dir if cfg_dir.exists() else cfg_dir.parent
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(target)))

    def values(self) -> dict[str, Any]:
        return {
            "rekkeflyHost": self.hostEdit.text().strip() or "127.0.0.1",
            "rekkeflyUdpPort": int(self.udpSpin.value()),
            "rekkeflyZmqPort": int(self.zmqSpin.value()),
            "telemetryPort": int(self.telemetrySpin.value()),
        }


class _CasePlotItems:
    """Pre-allocated pyqtgraph plot items for fast, flicker-free trajectory updates."""

    def __init__(self, plot_item: pg.PlotItem, title: str) -> None:
        self.plot = plot_item
        self.plot.setTitle(title, color="#cbd5e1", size="10pt")
        self.plot.showGrid(x=True, y=True, alpha=0.22)
        self.plot.getAxis("bottom").setPen(pg.mkPen("#475569"))
        self.plot.getAxis("left").setPen(pg.mkPen("#475569"))
        self.plot.getAxis("bottom").setTextPen(pg.mkPen("#94a3b8"))
        self.plot.getAxis("left").setTextPen(pg.mkPen("#94a3b8"))

        self.trail_curve = self.plot.plot(
            [], [], pen=pg.mkPen("#38bdf8", width=1.4)
        )
        self.base_scatter = pg.ScatterPlotItem(
            size=4.5, pen=pg.mkPen(None), brush=pg.mkBrush(96, 165, 250, 190)
        )
        self.odor_scatter = pg.ScatterPlotItem(
            size=6.0, pen=pg.mkPen("#dcfce7", width=0.6), brush=pg.mkBrush(34, 197, 94, 235)
        )
        self.head_beacon = pg.ScatterPlotItem(
            size=9.5, pen=pg.mkPen("#ffffff", width=1.4), brush=pg.mkBrush("#f59e0b")
        )
        self.plot.addItem(self.base_scatter)
        self.plot.addItem(self.odor_scatter)
        self.plot.addItem(self.head_beacon)

    def clear(self) -> None:
        self.trail_curve.setData([], [])
        self.base_scatter.setData([], [])
        self.odor_scatter.setData([], [])
        self.head_beacon.setData([], [])

    def render(self, pts: np.ndarray, low_pct: int, high_pct: int) -> None:
        """Render sliced trajectory ``pts`` of shape ``(N, 3)``: ``[x, y, odor_on]``."""
        n = int(pts.shape[0])
        if n == 0 or high_pct <= low_pct:
            self.clear()
            return

        i0 = max(0, min(n - 1, int(math.floor(n * (low_pct / 100.0)))))
        i1 = max(i0 + 1, min(n, int(math.ceil(n * (high_pct / 100.0)))))
        sliced = pts[i0:i1]
        if sliced.shape[0] == 0:
            self.clear()
            return

        xs = sliced[:, 0]
        ys = sliced[:, 1]
        odor_mask = sliced[:, 2] > 0.5

        self.trail_curve.setData(xs, ys)
        if np.any(~odor_mask):
            self.base_scatter.setData(xs[~odor_mask], ys[~odor_mask])
        else:
            self.base_scatter.setData([], [])

        if np.any(odor_mask):
            self.odor_scatter.setData(xs[odor_mask], ys[odor_mask])
        else:
            self.odor_scatter.setData([], [])

        self.head_beacon.setData([xs[-1]], [ys[-1]])


import math  # noqa: E402


class RhagMainWindow(QtWidgets.QMainWindow):
    """Main MultiMoVR control, preset management, and live telemetry window."""

    def __init__(
        self,
        *,
        telemetry_port: int | None = None,
        recent_path: Path | None = None,
        vr_json_path: Path | None = None,
        auto_load: bool = True,
    ) -> None:
        super().__init__()
        self.setStyleSheet(DARK_SCIENTIFIC_QSS)

        self.ui = Ui_RhagGUI()
        self.ui.setupUi(self)

        self.vr_json_path: Path = Path(vr_json_path) if vr_json_path else JSON_VR_PATH
        self.default_json_path: Path = JSON_DEFAULT_PATH
        self.recent_path: Path = Path(recent_path) if recent_path else get_user_recent_path()
        self.json_current: Path = self.recent_path

        self._extra_params: dict[str, Any] = copy.deepcopy(DEFAULT_PARAMETERS)
        if telemetry_port is not None:
            self._extra_params["telemetryPort"] = int(telemetry_port)

        self.vr_process: QtCore.QProcess | None = None
        self.rekkefly_process: QtCore.QProcess | None = None
        self.strip_chart = WingStripChartWindow(self)

        # Trajectory buffers: dynamic lists of (x, y, odor_active) — NO bogus (0,0) dot!
        self._case_points: dict[int, list[tuple[float, float, float]]] = {
            0: [],
            1: [],
            2: [],
            3: [],
        }
        self._replay_points: list[tuple[float, float, float]] = []
        self.wbad_vals: list[float] = []
        self.last_telemetry: dict[str, Any] | None = None
        self._last_telemetry_walltime: float = 0.0

        self._setup_plots()
        self._wire_actions()

        initial_port = (
            int(telemetry_port)
            if telemetry_port is not None
            else int(self._extra_params.get("telemetryPort", 5615))
        )
        self.telemetry_receiver = UdpTelemetryReceiver("127.0.0.1", initial_port)

        if auto_load:
            startup_file = (
                self.recent_path
                if self.recent_path.exists()
                else (self.vr_json_path if self.vr_json_path.exists() else self.default_json_path)
            )
            if startup_file.exists():
                self.loadSettings(startup_file, update_current_target=False)

        self._update_status_badge()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(16)  # ~60 Hz integer ms (Qt6 safe)

    @property
    def telemetry_port(self) -> int:
        if self.telemetry_receiver.bound_port > 0:
            return self.telemetry_receiver.bound_port
        return int(self._extra_params.get("telemetryPort", 5615))

    # ------------------------------------------------------------------
    # Plot Initialization
    # ------------------------------------------------------------------
    def _setup_plots(self) -> None:
        pg.setConfigOptions(antialias=True)

        # 2x2 Quadrant Trajectory Arena
        self.my_plot = pg.GraphicsLayoutWidget()
        self.my_plot.setBackground("#0b1120")
        self.ui.trajectoryLayout.addWidget(self.my_plot)

        p1 = self.my_plot.addPlot()
        p0 = self.my_plot.addPlot()
        self.my_plot.nextRow()
        p2 = self.my_plot.addPlot()
        p3 = self.my_plot.addPlot()

        for p in (p1, p2, p3):
            p.setXLink(p0)
            p.setYLink(p0)

        self.s0 = p0
        self.s1 = p1
        self.s2 = p2
        self.s3 = p3

        self._case_views: dict[int, _CasePlotItems] = {
            0: _CasePlotItems(p0, "Case 0  •  Quad I (NE)"),
            1: _CasePlotItems(p1, "Case 1  •  Quad II (NW)"),
            2: _CasePlotItems(p2, "Case 2  •  Quad III (SW)"),
            3: _CasePlotItems(p3, "Case 3  •  Quad IV (SE)"),
        }

        # Replay Trajectory Plot
        self.replay_plot = pg.GraphicsLayoutWidget()
        self.replay_plot.setBackground("#0b1120")
        self.ui.replayTrajectoryLayout.addWidget(self.replay_plot)
        self.r0 = self.replay_plot.addPlot()
        self._replay_view = _CasePlotItems(self.r0, "Replay Trajectory")

        # WBAD Histogram Plot
        self.my_hist = pg.PlotWidget()
        self.my_hist.setBackground("#0b1120")
        self.my_hist.setTitle("WBAD Distribution (L − R, rad)", color="#cbd5e1", size="9.5pt")
        self.my_hist.showGrid(x=True, y=True, alpha=0.22)
        self.my_hist.setXRange(-1.0, 1.0)
        self.ui.histog.addWidget(self.my_hist)

        self._hist_bins = np.linspace(-1.0, 1.0, 60)
        self._hist_curve = pg.PlotDataItem(
            stepMode="center",
            fillLevel=0,
            brush=(56, 189, 248, 95),
            pen=pg.mkPen("#38bdf8", width=1.4),
        )
        self._hist_mean_line = pg.InfiniteLine(
            pos=0.0,
            angle=90,
            pen=pg.mkPen("#f59e0b", width=2.0, style=QtCore.Qt.PenStyle.DashLine),
        )
        self._hist_mean_line.setVisible(False)
        self.my_hist.addItem(self._hist_curve)
        self.my_hist.addItem(self._hist_mean_line)

        self.resetView()

    # ------------------------------------------------------------------
    # Button & Action Wiring
    # ------------------------------------------------------------------
    def _wire_actions(self) -> None:
        ok_btn = dialog_button(self.ui.buttonBox, "Ok")
        if ok_btn:
            ok_btn.setText("Apply (VR.json)")
            ok_btn.clicked.connect(lambda: self.saveSettings(self.vr_json_path))

        cancel_btn = dialog_button(self.ui.buttonBox, "Cancel")
        if cancel_btn:
            cancel_btn.setText("Save && Close")
            cancel_btn.clicked.connect(self.saveClose)

        default_btn = dialog_button(self.ui.buttonBox, "RestoreDefaults")
        if default_btn:
            default_btn.clicked.connect(self.restoreDefaults)

        save_btn = dialog_button(self.ui.buttonBox, "Save")
        if save_btn:
            save_btn.clicked.connect(self.saveCurrent)

        save_as_btn = dialog_button(self.ui.buttonBox, "SaveAll")
        if save_as_btn:
            save_as_btn.setText("Save as…")
            save_as_btn.clicked.connect(self.openSave)

        load_btn = dialog_button(self.ui.buttonBox, "Open")
        if load_btn:
            load_btn.setText("Load…")
            load_btn.clicked.connect(self.openLoad)

        reset_btn = dialog_button(self.ui.buttonBox, "Reset")
        if reset_btn:
            reset_btn.clicked.connect(self.resetCurrent)

        # Toolbar selectors
        self.ui.trackerModeCombo.currentIndexChanged.connect(self._on_toolbar_mode_changed)
        self.ui.displayModeCombo.currentIndexChanged.connect(self._on_toolbar_mode_changed)

        # Console drawer
        self.ui.consoleToggleBtn.toggled.connect(self._toggle_console_drawer)
        self.ui.clearConsoleBtn.clicked.connect(self.ui.consoleOutput.clear)

        # Primary VR / Rekkefly / Plot controls
        self.ui.startVRBtn.clicked.connect(self.startVR)
        self.ui.stopVRBtn.clicked.connect(self.stopVR)
        self.ui.wbadBtn.clicked.connect(self.toggleRekkefly)
        self.ui.camParamBtn.clicked.connect(self.openRekkeflySettings)
        self.ui.rqtBtn.clicked.connect(self.openStripChart)
        self.ui.resetView.clicked.connect(lambda: self.resetView())
        self.ui.clearPlot.clicked.connect(self.clearPlot)
        self.ui.clearPlot_2.clicked.connect(self.clearPlot)
        self.ui.trajRange.rangeChanged.connect(lambda _lo, _hi: self._refresh_all_case_plots())
        self.ui.verticalSlider.valueChanged.connect(self._on_zoom_slider_changed)

        # File pickers
        models_dir = str(REPO_ROOT / "models")
        frames_dir = str(REPO_ROOT / "frames")
        bags_dir = str(REPO_ROOT / "bags")

        self.ui.frameRecordPathBtn.clicked.connect(
            lambda: self._pick_save_path(self.ui.frameRecordPath, frames_dir)
        )
        self.ui.replayPathBtn.clicked.connect(
            lambda: self._pick_open_path(self.ui.replayPath, bags_dir, relative=True)
        )

        file_bindings = [
            (self.ui.greenTexPathBtn, self.ui.greenTexPath),
            (self.ui.redTexPathBtn, self.ui.redTexPath),
            (self.ui.obj1PathBtn, self.ui.object1),
            (self.ui.obj2PathBtn, self.ui.object2),
            (self.ui.treeTexPathBtn, self.ui.treeTexPath),
            (self.ui.skyMapBtn, self.ui.skyMap),
            (self.ui.skyMapNullBtn, self.ui.skyMapNull),
            (self.ui.modelHeightMapBtn, self.ui.modelHeightMap),
            (self.ui.modelTextureMapBtn, self.ui.modelTextureMap),
            (self.ui.modelTextureMapNullBtn, self.ui.modelTextureMapNull),
            (self.ui.odourBtn1, self.ui.odour1),
            (self.ui.odourBtn2, self.ui.odour2),
            (self.ui.odourBtn3, self.ui.odour3),
            (self.ui.odourBtn4, self.ui.odour4),
            (self.ui.odour1MaskBtn, self.ui.odour1Mask),
            (self.ui.odour2MaskBtn, self.ui.odour2Mask),
            (self.ui.odour3MaskBtn, self.ui.odour3Mask),
            (self.ui.odour4MaskBtn, self.ui.odour4Mask),
            (self.ui.beepPathBtn, self.ui.beepPath),
        ]
        for btn, line_edit in file_bindings:
            btn.clicked.connect(
                lambda _checked=False, le=line_edit: self._pick_open_path(le, models_dir, relative=True)
            )

    def _toggle_console_drawer(self, checked: bool) -> None:
        self.ui.consoleDrawer.setVisible(checked)
        self.ui.consoleToggleBtn.setText("▼ Console Log" if checked else "▶ Console Log")

    def _append_console(self, prefix: str, text: str) -> None:
        for line in text.splitlines():
            if line.strip():
                self.ui.consoleOutput.appendPlainText(f"[{prefix}] {line}")

    def _on_toolbar_mode_changed(self, _idx: int = 0) -> None:
        self._extra_params["trackerMode"] = str(self.ui.trackerModeCombo.currentData() or "auto")
        self._extra_params["displayMode"] = str(self.ui.displayModeCombo.currentData() or "single")
        if self._extra_params["displayMode"] == "single":
            self.ui.humanDisplay.setChecked(True)
        elif self._extra_params["displayMode"] == "rig":
            self.ui.humanDisplay.setChecked(False)
        self._update_status_badge()

    def _on_zoom_slider_changed(self, _val: int) -> None:
        if self.ui.trackFly.isChecked() and self.last_telemetry is not None:
            p_pos = self.last_telemetry.get("pPos", {})
            cx = float(p_pos.get("x", 512.0)) if isinstance(p_pos, dict) else 512.0
            cy = float(p_pos.get("y", 512.0)) if isinstance(p_pos, dict) else 512.0
            off = 2.0 ** (0.05 * (-self.ui.verticalSlider.value()))
            self.resetView(cx=cx, cy=cy, off=off)

    def _pick_open_path(
        self, line_edit: QtWidgets.QLineEdit | None, start_dir: str, relative: bool = True
    ) -> str:
        start = start_dir if Path(start_dir).exists() else str(REPO_ROOT)
        fname = get_open_filename(self, "Open file", start)
        if not fname:
            return ""
        out = normalize_asset_path(fname, REPO_ROOT) if relative else fname
        if line_edit is not None:
            line_edit.setText(str(out))
        return str(out)

    def _pick_save_path(
        self, line_edit: QtWidgets.QLineEdit | None, start_dir: str
    ) -> str:
        start = start_dir if Path(start_dir).exists() else str(JSON_DIR)
        fname = get_save_filename(self, "Save file as", start)
        if not fname:
            return ""
        out = normalize_asset_path(fname, REPO_ROOT)
        if line_edit is not None:
            line_edit.setText(str(out))
        return str(out)

    # ------------------------------------------------------------------
    # Settings Serialization & Preset Persistence
    # ------------------------------------------------------------------
    def _is_internal_widget(self, name: str) -> bool:
        return not name or name.startswith("qt_") or name.startswith("_")

    def collectSettings(self) -> dict[str, Any]:
        """Collect all 128 canonical UI widgets + modern Rekkefly/display keys."""
        settings: dict[str, Any] = copy.deepcopy(self._extra_params)

        for item in self.findChildren(QtWidgets.QComboBox):
            name = item.objectName()
            if self._is_internal_widget(name):
                continue
            data = item.currentData()
            settings[name] = str(data) if data is not None else str(item.currentText())

        for cls in (QtWidgets.QCheckBox, QtWidgets.QRadioButton):
            for item in self.findChildren(cls):
                name = item.objectName()
                if self._is_internal_widget(name):
                    continue
                settings[name] = bool(item.isChecked())

        for item in self.findChildren(QtWidgets.QLineEdit):
            name = item.objectName()
            if self._is_internal_widget(name):
                continue
            raw_text = str(item.text())
            try:
                val = parse_line_edit_value(raw_text)
            except Exception as exc:
                self.ui.statusbar.showMessage(f"Invalid list/tuple in '{name}': {exc}")
                val = raw_text
            if name in ASSET_PATH_KEYS and isinstance(val, str):
                val = normalize_asset_path(val, REPO_ROOT)
            settings[name] = val

        for cls in (QtWidgets.QSlider, QtWidgets.QSpinBox):
            for item in self.findChildren(cls):
                name = item.objectName()
                if self._is_internal_widget(name):
                    continue
                settings[name] = int(item.value())

        for item in self.findChildren(QtWidgets.QDoubleSpinBox):
            name = item.objectName()
            if self._is_internal_widget(name):
                continue
            settings[name] = float(item.value())

        for item in self.findChildren(QtWidgets.QDateEdit):
            name = item.objectName()
            if self._is_internal_widget(name):
                continue
            settings[name] = str(item.date().toString("yyyy-MM-dd"))

        # Explicit toolbar modes
        settings["trackerMode"] = str(self.ui.trackerModeCombo.currentData() or "auto")
        settings["displayMode"] = str(self.ui.displayModeCombo.currentData() or "single")

        tuple_list: list[str] = []
        for k, v in settings.items():
            if isinstance(v, tuple):
                tuple_list.append(k)
        for k in TUPLIFY_KEYS:
            if k in settings and k not in tuple_list:
                tuple_list.append(k)
        settings["toTuplify"] = tuple_list
        return settings

    def saveSettings(self, path: str | Path) -> Path:
        target = Path(path)
        settings = self.collectSettings()
        saved = save_parameters(settings, target)
        display_p = normalize_asset_path(str(saved), REPO_ROOT)
        self.ui.statusbar.showMessage(f"Settings saved to {display_p}")
        return saved

    def saveCurrent(self) -> Path:
        """Save to active preset, guarding read-only ``default.json`` from overwrite."""
        target = self.json_current
        if target.resolve() == self.default_json_path.resolve():
            target = self.recent_path
            self.json_current = target
        return self.saveSettings(target)

    def restoreDefaults(self) -> None:
        """Load ``default.json`` without setting ``json_current`` to ``default.json``."""
        self.loadSettings(self.default_json_path, update_current_target=False)
        self.json_current = self.recent_path
        self.ui.statusbar.showMessage("Restored defaults (Save writes to user_recent.json)")

    def resetCurrent(self) -> None:
        target = self.json_current if self.json_current.exists() else self.default_json_path
        self.loadSettings(target, update_current_target=False)

    def loadSettings(
        self, path: str | Path, *, update_current_target: bool = True
    ) -> dict[str, Any]:
        """Load preset merged onto canonical defaults and sync all dependent GroupBoxes."""
        target = Path(path)
        if not target.exists():
            self.ui.statusbar.showMessage(f"Preset not found: {target}")
            return self._extra_params

        merged = load_parameters(target)
        self._extra_params = copy.deepcopy(merged)

        if update_current_target and target.resolve() != self.default_json_path.resolve():
            self.json_current = target

        for cls in (QtWidgets.QCheckBox, QtWidgets.QRadioButton):
            for item in self.findChildren(cls):
                name = item.objectName()
                if not self._is_internal_widget(name) and name in merged:
                    item.setChecked(bool(merged[name]))

        for item in self.findChildren(QtWidgets.QComboBox):
            name = item.objectName()
            if not self._is_internal_widget(name) and name in merged:
                idx = item.findText(str(merged[name]), match_fixed_string())
                if idx >= 0:
                    item.setCurrentIndex(idx)

        for item in self.findChildren(QtWidgets.QLineEdit):
            name = item.objectName()
            if not self._is_internal_widget(name) and name in merged:
                val = merged[name]
                item.setText(str(val))

        for cls in (QtWidgets.QSlider, QtWidgets.QSpinBox):
            for item in self.findChildren(cls):
                name = item.objectName()
                if not self._is_internal_widget(name) and name in merged:
                    try:
                        item.setValue(int(round(float(merged[name]))))
                    except (TypeError, ValueError):
                        pass

        for item in self.findChildren(QtWidgets.QDoubleSpinBox):
            name = item.objectName()
            if not self._is_internal_widget(name) and name in merged:
                try:
                    item.setValue(float(merged[name]))
                except (TypeError, ValueError):
                    pass

        for item in self.findChildren(QtWidgets.QDateEdit):
            name = item.objectName()
            if not self._is_internal_widget(name) and name in merged:
                qt_date = QtCore.QDate.fromString(str(merged[name]), "yyyy-MM-dd")
                if qt_date.isValid():
                    item.setDate(qt_date)

        # Sync toolbar combos without clobbering loaded humanDisplay checkbox
        t_idx = self.ui.trackerModeCombo.findData(str(merged.get("trackerMode", "auto")))
        if t_idx >= 0:
            self.ui.trackerModeCombo.blockSignals(True)
            self.ui.trackerModeCombo.setCurrentIndex(t_idx)
            self.ui.trackerModeCombo.blockSignals(False)

        d_idx = self.ui.displayModeCombo.findData(str(merged.get("displayMode", "single")))
        if d_idx >= 0:
            self.ui.displayModeCombo.blockSignals(True)
            self.ui.displayModeCombo.setCurrentIndex(d_idx)
            self.ui.displayModeCombo.blockSignals(False)

        self._sync_dependent_groups()
        self._update_status_badge()
        display_t = normalize_asset_path(str(target), REPO_ROOT)
        self.ui.statusbar.showMessage(f"Settings loaded from {display_t}")
        return merged

    def _sync_dependent_groups(self) -> None:
        """Deterministically align subgroup enabled states with their controlling checkboxes."""
        odour_on = self.ui.loadOdour.isChecked()
        self.ui.groupBox_3.setEnabled(odour_on)
        self.ui.groupBox_6.setEnabled(self.ui.useOdourMask.isChecked())

        wind_on = self.ui.loadWind.isChecked()
        self.ui.groupBox_10.setEnabled(wind_on)
        self.ui.windQuad.setEnabled(wind_on)
        self.ui.windSpeed.setEnabled(wind_on)
        self.ui.windQuadOpen.setEnabled(wind_on)
        self.ui.label_8.setEnabled(wind_on)
        self.ui.label_152.setEnabled(wind_on)
        self.ui.label_31.setEnabled(wind_on)

        self.ui.groupBox_7.setEnabled(self.ui.loadWorld.isChecked())
        self.ui.groupBox.setEnabled(self.ui.imposeStimulus.isChecked())

        replay_on = self.ui.replayWorld.isChecked()
        self.ui.frameRecord.setEnabled(replay_on)
        self.ui.groupBox_2.setEnabled(replay_on and self.ui.frameRecord.isChecked())

    def openLoad(self) -> None:
        fname = get_open_filename(
            self, "Load MultiMoVR Preset", str(JSON_DIR), "JSON Presets (*.json *);;All Files (*)"
        )
        if not fname:
            self.ui.statusbar.showMessage("Load canceled")
            return
        self.loadSettings(Path(fname), update_current_target=True)

    def openSave(self) -> None:
        fname = get_save_filename(
            self, "Save MultiMoVR Preset As", str(JSON_DIR), "JSON Presets (*.json);;All Files (*)"
        )
        if not fname:
            self.ui.statusbar.showMessage("Save canceled")
            return
        target = Path(fname)
        self.saveSettings(target)
        if target.resolve() != self.default_json_path.resolve():
            self.json_current = target

    def saveClose(self) -> None:
        self.saveSettings(self.recent_path)
        self.close()

    # ------------------------------------------------------------------
    # Process Launchers (VR Arena, Rekkefly, Settings, Strip Chart)
    # ------------------------------------------------------------------
    def startVR(self, _checked: bool = False, *, extra_args: list[str] | None = None) -> bool:
        """Auto-save ``VR.json`` and launch ``main.py`` cleanly via ``QProcess``."""
        if (
            self.vr_process is not None
            and self.vr_process.state() != QtCore.QProcess.ProcessState.NotRunning
        ):
            self.ui.statusbar.showMessage("VR Arena is already running")
            self.ui.tabWidget.setCurrentIndex(5)
            return False

        self.saveSettings(self.vr_json_path)

        tracker_mode = str(self.ui.trackerModeCombo.currentData() or "auto")
        display_mode = str(self.ui.displayModeCombo.currentData() or "single")
        telem_port = self.telemetry_port

        proc = QtCore.QProcess(self)
        proc.setWorkingDirectory(str(REPO_ROOT))
        args = [
            str(REPO_ROOT / "main.py"),
            "--config",
            str(self.vr_json_path),
            "--tracker",
            tracker_mode,
            "--display",
            display_mode,
            "--telemetry-port",
            str(telem_port),
        ]
        if extra_args:
            args.extend(extra_args)
        proc.readyReadStandardOutput.connect(
            lambda: self._append_console(
                "VR", bytes(proc.readAllStandardOutput()).decode("utf-8", errors="replace")
            )
        )
        proc.readyReadStandardError.connect(
            lambda: self._append_console(
                "VR-err", bytes(proc.readAllStandardError()).decode("utf-8", errors="replace")
            )
        )
        proc.finished.connect(self._on_vr_finished)

        self.vr_process = proc
        proc.start(sys.executable, args)
        self.ui.tabWidget.setCurrentIndex(5)
        self.ui.statusbar.showMessage(
            f"Launched VR Arena (tracker={tracker_mode}, display={display_mode}, telemetry=127.0.0.1:{telem_port})"
        )
        self._update_status_badge()
        return True

    def _on_vr_finished(self, exit_code: int, _status: Any) -> None:
        self._append_console("VR", f"Process exited with code {exit_code}")
        self.ui.statusbar.showMessage(f"VR Arena stopped (exit code {exit_code})")
        self._update_status_badge()

    def stopVR(self) -> None:
        """Gracefully terminate running VR ``QProcess`` without Linux serial hangs."""
        if (
            self.vr_process is None
            or self.vr_process.state() == QtCore.QProcess.ProcessState.NotRunning
        ):
            self.ui.statusbar.showMessage("VR Arena is not running")
            return

        proc = self.vr_process
        proc.terminate()
        QtCore.QTimer.singleShot(
            1500,
            lambda: proc.kill()
            if proc.state() != QtCore.QProcess.ProcessState.NotRunning
            else None,
        )
        self.ui.statusbar.showMessage("Stopping VR Arena…")

    def toggleRekkefly(self) -> bool:
        """Launch or stop Rekkefly wing tracker via ``QProcess`` without port collisions."""
        if (
            self.rekkefly_process is not None
            and self.rekkefly_process.state() != QtCore.QProcess.ProcessState.NotRunning
        ):
            proc = self.rekkefly_process
            proc.terminate()
            QtCore.QTimer.singleShot(
                1000,
                lambda: proc.kill()
                if proc.state() != QtCore.QProcess.ProcessState.NotRunning
                else None,
            )
            self.ui.wbadBtn.setText("Launch Rekkefly")
            self.ui.statusbar.showMessage("Stopping Rekkefly…")
            return False

        rekkefly_bin = find_rekkefly_binary()
        if not rekkefly_bin:
            self.ui.statusbar.showMessage(
                "Rekkefly binary not found — install Rekkefly or use Virtual Fly mode"
            )
            self._append_console(
                "Rekkefly",
                "Binary not found. Install from https://github.com/pvnkmrksk/rekkefly or set REKKEFLY_BIN.",
            )
            if not self.ui.consoleToggleBtn.isChecked():
                self.ui.consoleToggleBtn.setChecked(True)
            return False

        host = str(self._extra_params.get("rekkeflyHost", "127.0.0.1"))
        udp_port = int(self._extra_params.get("rekkeflyUdpPort", 5601))
        zmq_port = int(self._extra_params.get("rekkeflyZmqPort", 9871))

        args = [
            "--zmq-port",
            str(zmq_port),
            "--udp-target",
            f"{host}:{udp_port}",
        ]
        if self.ui.rekkeflyDemoCheck.isChecked():
            args.insert(0, "--demo")

        proc = QtCore.QProcess(self)
        proc.setWorkingDirectory(str(REPO_ROOT))
        proc.readyReadStandardOutput.connect(
            lambda: self._append_console(
                "Rekkefly", bytes(proc.readAllStandardOutput()).decode("utf-8", errors="replace")
            )
        )
        proc.readyReadStandardError.connect(
            lambda: self._append_console(
                "Rekkefly", bytes(proc.readAllStandardError()).decode("utf-8", errors="replace")
            )
        )
        proc.finished.connect(self._on_rekkefly_finished)

        self.rekkefly_process = proc
        proc.start(rekkefly_bin, args)
        self.ui.wbadBtn.setText("Stop Rekkefly")
        self.ui.statusbar.showMessage(
            f"Launched Rekkefly ({Path(rekkefly_bin).name} {' '.join(args)})"
        )
        self._update_status_badge()
        return True

    def _on_rekkefly_finished(self, exit_code: int, _status: Any) -> None:
        self.ui.wbadBtn.setText("Launch Rekkefly")
        self._append_console("Rekkefly", f"Exited with code {exit_code}")
        self._update_status_badge()

    def openRekkeflySettings(self) -> None:
        dlg = RekkeflySettingsDialog(self, self._extra_params)
        if exec_dialog(dlg):
            updated = dlg.values()
            old_telem = int(self._extra_params.get("telemetryPort", 5615))
            self._extra_params.update(updated)
            new_telem = int(updated["telemetryPort"])
            if new_telem != old_telem:
                self.telemetry_receiver.bind("127.0.0.1", new_telem)
            self.ui.statusbar.showMessage(
                f"Updated Rekkefly target {updated['rekkeflyHost']}:{updated['rekkeflyUdpPort']} "
                f"(ZMQ {updated['rekkeflyZmqPort']}, Telemetry {new_telem})"
            )

    def openStripChart(self) -> WingStripChartWindow:
        self.strip_chart.show()
        self.strip_chart.raise_()
        return self.strip_chart

    # ------------------------------------------------------------------
    # Live Telemetry Ingestion & Plotting
    # ------------------------------------------------------------------
    def _set_badge(self, text: str, bg: str, border: str, fg: str = "#f8fafc") -> None:
        self.ui.trackerStatusBadge.setText(text)
        self.ui.trackerStatusBadge.setStyleSheet(
            f"background-color: {bg}; color: {fg}; border: 1px solid {border}; "
            "border-radius: 11px; padding: 3px 11px; font-weight: 700; font-size: 11.5px;"
        )

    def _update_status_badge(self) -> None:
        now = time.monotonic()
        has_recent_stream = (
            self.last_telemetry is not None and (now - self._last_telemetry_walltime) < 2.5
        )
        if has_recent_stream and self.last_telemetry is not None:
            t_mode = str(self.last_telemetry.get("trackerMode") or self.ui.trackerModeCombo.currentData() or "auto")
            t_conn = bool(self.last_telemetry.get("trackerConnected", False))
            t_fps = float(self.last_telemetry.get("trackerFps", 0.0) or 0.0)
            if t_mode == "rekkefly" or (t_mode == "auto" and t_conn):
                fps_str = f" ({t_fps:.0f} fps)" if t_fps > 0 else ""
                self._set_badge(f"● Rekkefly: Connected{fps_str}", "#065f46", "#34d399", "#ecfdf5")
                return
            if t_mode == "virtual_fly":
                fps_str = f" ({t_fps:.0f} Hz)" if t_fps > 0 else ""
                self._set_badge(f"● Virtual Fly Active{fps_str}", "#78350f", "#f59e0b", "#fef3c7")
                return
            self._set_badge(f"● Telemetry Live ({t_mode})", "#0c4a6e", "#38bdf8", "#e0f2fe")
            return

        selected_mode = str(self.ui.trackerModeCombo.currentData() or "auto")
        if selected_mode == "virtual_fly":
            self._set_badge("● Virtual Fly Ready", "#451a03", "#d97706", "#fde68a")
        elif (
            self.rekkefly_process is not None
            and self.rekkefly_process.state() != QtCore.QProcess.ProcessState.NotRunning
        ):
            self._set_badge("● Rekkefly Running (Awaiting VR)", "#064e3b", "#10b981", "#d1fae5")
        else:
            self._set_badge(f"● Idle  •  UDP :{self.telemetry_port}", "#1e293b", "#334155", "#94a3b8")

    def tick(self) -> int:
        """Poll non-blocking UDP telemetry socket and update instruments & plots."""
        packets = self.telemetry_receiver.poll()
        for pkt in packets:
            self.ingest_telemetry(pkt, redraw=False)
        if packets:
            self._refresh_visuals_after_batch()
        elif self._last_telemetry_walltime > 0 and (time.monotonic() - self._last_telemetry_walltime) >= 2.5:
            self._update_status_badge()
        return len(packets)

    def ingest_telemetry(self, pkt: dict[str, Any], *, redraw: bool = True) -> None:
        """Ingest one ``multimovr.telemetry.v1`` dictionary into GUI buffers & instruments."""
        self.last_telemetry = pkt
        self._last_telemetry_walltime = time.monotonic()

        p_pos = pkt.get("pPos", {})
        px = float(p_pos.get("x", 0.0)) if isinstance(p_pos, dict) else float(getattr(p_pos, "x", 0.0))
        py = float(p_pos.get("y", 0.0)) if isinstance(p_pos, dict) else float(getattr(p_pos, "y", 0.0))
        pz = float(p_pos.get("z", 0.0)) if isinstance(p_pos, dict) else float(getattr(p_pos, "z", 0.0))

        p_ori = pkt.get("pOri", {})
        heading = float(p_ori.get("x", 0.0)) if isinstance(p_ori, dict) else float(getattr(p_ori, "x", 0.0))

        servo_raw = float(pkt.get("servoAngle", 0.0) or 0.0)
        slip = float(pkt.get("slip", 0.0) or 0.0)
        wbad = float(pkt.get("wbad", 0.0) or 0.0)
        wbas = float(pkt.get("wbas", 0.0) or 0.0)
        v1 = bool(pkt.get("valve1", 0))
        v2 = bool(pkt.get("valve2", 0))
        v3 = bool(pkt.get("valve3", 0))
        pf = float(pkt.get("packetFrequency", 0.0) or 0.0)
        odor_active = v1 or v2

        # Compasses & hidden legacy LCDs
        self.ui.arenaCompass.setAngles(servo_raw + 90.0, heading, slip)
        self.ui.compassServo_2.setValue(servo_raw + 90.0)
        self.ui.lcdServoAngle.display(servo_raw)
        self.ui.lcdHeadingAngle.display(heading % 360.0)
        self.ui.lcdSlipAngle.display(slip % 360.0)

        # Dual-valve Odor LEDs
        self.ui.odourLed.setState(odor_active, valve1=v1, valve2=v2, valve3=v3, freq_hz=pf)
        self.ui.replayOdourLed.setState(odor_active, valve1=v1, valve2=v2, valve3=v3, freq_hz=pf)

        # Live position & arena state text
        self.ui.livePosition.setText(f"({px:6.2f}, {py:6.2f}, {pz:4.2f})")
        case_idx = int(pkt.get("case", 0) or 0)
        trial_num = int(pkt.get("trial", 1) or 1)
        run_num = int(pkt.get("runNum", 1) or 1)
        dc_off = float(pkt.get("DCoffset", 0.0) or 0.0)
        is_flying = bool(pkt.get("isFlying", 1))
        g_speed = float(pkt.get("groundSpeed", 0.0) or 0.0)
        gain = float(pkt.get("gain", 0.0) or 0.0)
        h_ctrl = bool(pkt.get("headingControl", 0))
        s_ctrl = bool(pkt.get("speedControl", 0))
        speed = float(pkt.get("speed", 0.0) or 0.0)
        p_dur = float(pkt.get("packetDuration", 0.0) or 0.0)

        self.ui.liveState.setText(
            f"Trial / Run : {trial_num} / {run_num}\n"
            f"Active Case : {case_idx}  (Quad {int(pkt.get('quadrant', case_idx + 1))})\n"
            f"Flying      : {'YES' if is_flying else 'PAUSED'}\n"
            f"Closed Loop : H={'ON' if h_ctrl else 'off'}  S={'ON' if s_ctrl else 'off'}\n"
            f"Gain        : {gain:.2f}\n"
            f"WBAD / WBAS : {wbad:+.3f} / {wbas:+.2f} rad\n"
            f"DC Offset   : {dc_off:+.3f} rad\n"
            f"Air / Gnd v : {speed:.2f} / {g_speed:.2f} m/s\n"
            f"Odor Packet : {pf:.2f} Hz ({p_dur * 1000:.0f} ms)\n"
            f"Valves 1/2/3: {int(v1)} / {int(v2)} / {int(v3)}"
        )

        # Push to Strip Chart
        self.strip_chart.push_sample(pkt)

        # Record into 4-quadrant & WBAD buffers unless Pause is checked
        if not self.ui.pausePlot.isChecked():
            clamped_case = case_idx if case_idx in self._case_points else (case_idx % 4)
            pt_tuple = (px, py, 1.0 if odor_active else 0.0)
            self._case_points[clamped_case].append(pt_tuple)
            if clamped_case in (1, 2):
                self._replay_points.append(pt_tuple)
            self.wbad_vals.append(wbad)

            if redraw:
                self._refresh_visuals_after_batch(active_cases={clamped_case})
        else:
            self._update_status_badge()

    def _refresh_visuals_after_batch(self, active_cases: set[int] | None = None) -> None:
        low_pct, high_pct = self.ui.trajRange.values()
        cases_to_draw = active_cases if active_cases is not None else {0, 1, 2, 3}
        for cid in cases_to_draw:
            arr = (
                np.asarray(self._case_points[cid], dtype=float)
                if self._case_points[cid]
                else np.empty((0, 3), dtype=float)
            )
            self._case_views[cid].render(arr, low_pct, high_pct)

        rep_arr = (
            np.asarray(self._replay_points, dtype=float)
            if self._replay_points
            else np.empty((0, 3), dtype=float)
        )
        self._replay_view.render(rep_arr, low_pct, high_pct)

        if self.wbad_vals:
            vals_np = np.asarray(self.wbad_vals, dtype=float)
            counts, edges = np.histogram(vals_np, bins=self._hist_bins)
            self._hist_curve.setData(edges, counts)
            self._hist_mean_line.setPos(float(np.mean(vals_np)))
            self._hist_mean_line.setVisible(True)

        if self.ui.trackFly.isChecked() and self.last_telemetry is not None:
            p_pos = self.last_telemetry.get("pPos", {})
            cx = float(p_pos.get("x", 512.0)) if isinstance(p_pos, dict) else 512.0
            cy = float(p_pos.get("y", 512.0)) if isinstance(p_pos, dict) else 512.0
            off = 2.0 ** (0.05 * (-self.ui.verticalSlider.value()))
            self.resetView(cx=cx, cy=cy, off=off)

        self._update_status_badge()

    def _refresh_all_case_plots(self) -> None:
        self._refresh_visuals_after_batch(active_cases={0, 1, 2, 3})

    def resetView(self, cx: float = 513.0, cy: float = 513.0, off: float = 20.0) -> None:
        for plot_widget in (self.s0, self.s1, self.s2, self.s3, self.r0):
            plot_widget.setRange(
                xRange=(cx - off, cx + off),
                yRange=(cy - off, cy + off),
                padding=0.02,
            )

    def clearPlot(self) -> None:
        """Clear ALL quadrant trajectory plots (s0..s3), replay plot (r0), and WBAD histogram."""
        for cid in self._case_points:
            self._case_points[cid].clear()
            self._case_views[cid].clear()
        self._replay_points.clear()
        self._replay_view.clear()
        self.wbad_vals.clear()
        self._hist_curve.setData([], [])
        self._hist_mean_line.setVisible(False)
        self.strip_chart.clear()
        self.ui.statusbar.showMessage("Cleared all trajectory and WBAD plots")

    def case_point_count(self, case_id: int) -> int:
        return len(self._case_points.get(case_id, []))

    # ------------------------------------------------------------------
    # Clean Shutdown
    # ------------------------------------------------------------------
    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        self.timer.stop()
        self.telemetry_receiver.close()
        for proc in (self.vr_process, self.rekkefly_process):
            if proc is not None and proc.state() != QtCore.QProcess.ProcessState.NotRunning:
                proc.terminate()
                if not proc.waitForFinished(800):
                    proc.kill()
                    proc.waitForFinished(300)
        self.strip_chart.close()
        super().closeEvent(event)


def build_gui_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="multimovr-gui",
        description="MultiMoVR Qt 6 Control & Live Telemetry Studio (World + Rekkefly)",
    )
    parser.add_argument(
        "-c",
        "--config",
        default=None,
        help="Optional preset path in GUI/jsonFiles/ to load on startup",
    )
    parser.add_argument(
        "--telemetry-port",
        type=int,
        default=None,
        help="Override localhost UDP telemetry port (default: 5615)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """Launch the MultiMoVR Qt 6 / Qt 5 control & live telemetry application."""
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    # Strip leading program name if caller passed full sys.argv
    if raw_argv and Path(raw_argv[0]).name in (
        "GUI.py",
        "GUI_caller.py",
        "app.py",
        "multimovr-gui",
        "world-gui",
    ):
        raw_argv = raw_argv[1:]

    parser = build_gui_arg_parser()
    parsed, qt_rest = parser.parse_known_args(raw_argv)

    app = QtWidgets.QApplication.instance()
    owns_app = app is None
    if app is None:
        app = QtWidgets.QApplication([sys.argv[0], *qt_rest])
    app.setApplicationName("MultiMoVR")

    win = RhagMainWindow(telemetry_port=parsed.telemetry_port)
    if parsed.config:
        win.loadSettings(Path(parsed.config))
    win.show()
    if owns_app:
        return exec_app(app)  # type: ignore[arg-type]
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
