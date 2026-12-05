"""Modernized Qt 6 / Qt 5 UI definition for MultiMoVR (``Ui_RhagGUI``).

Preserves all 128 canonical parameter widget ``objectName`` identifiers and button
hooks from ``GUI/makeGUI.ui`` while replacing dead PyQt4/Qwt5/KDE4 C++ plugins
with pure-Python ``QPainter`` instruments and responsive layouts that scale
cleanly without overlapping or clipped labels.
"""

from __future__ import annotations

from GUI.qt_compat import QtCore, QtWidgets
from GUI.widgets import CompassWidget, ConcentricArenaCompass, LedIndicator, RangeSlider


def _make_spin(
    parent: QtWidgets.QWidget,
    name: str,
    minimum: int = 0,
    maximum: int = 9999,
    value: int = 0,
    step: int = 1,
) -> QtWidgets.QSpinBox:
    w = QtWidgets.QSpinBox(parent)
    w.setObjectName(name)
    w.setRange(minimum, maximum)
    if step > 0:
        w.setSingleStep(step)
    w.setValue(value)
    return w


def _make_dspin(
    parent: QtWidgets.QWidget,
    name: str,
    minimum: float = 0.0,
    maximum: float = 9999.0,
    decimals: int = 2,
    step: float = 0.1,
    value: float = 0.0,
) -> QtWidgets.QDoubleSpinBox:
    w = QtWidgets.QDoubleSpinBox(parent)
    w.setObjectName(name)
    w.setDecimals(decimals)
    w.setRange(minimum, maximum)
    w.setSingleStep(step)
    w.setValue(value)
    return w


def _make_line(
    parent: QtWidgets.QWidget,
    name: str,
    text: str = "",
    tooltip: str = "",
) -> QtWidgets.QLineEdit:
    w = QtWidgets.QLineEdit(parent)
    w.setObjectName(name)
    if text:
        w.setText(text)
    if tooltip:
        w.setToolTip(tooltip)
    return w


def _make_check(
    parent: QtWidgets.QWidget,
    name: str,
    label: str,
    checked: bool = False,
) -> QtWidgets.QCheckBox:
    w = QtWidgets.QCheckBox(label, parent)
    w.setObjectName(name)
    w.setChecked(checked)
    return w


def _make_btn(
    parent: QtWidgets.QWidget,
    name: str,
    label: str,
) -> QtWidgets.QPushButton:
    w = QtWidgets.QPushButton(label, parent)
    w.setObjectName(name)
    return w


class Ui_RhagGUI:
    """Responsive Qt 6 / Qt 5 UI builder for MultiMoVR."""

    def setupUi(self, RhagGUI: QtWidgets.QMainWindow) -> None:
        RhagGUI.setObjectName("RhagGUI")
        RhagGUI.resize(1280, 900)
        RhagGUI.setMinimumSize(1060, 760)
        RhagGUI.setWindowTitle("MultiMoVR — Multimodal Virtual Reality Control & Telemetry")

        self.centralwidget = QtWidgets.QWidget(RhagGUI)
        self.centralwidget.setObjectName("centralwidget")
        self.rootLayout = QtWidgets.QVBoxLayout(self.centralwidget)
        self.rootLayout.setContentsMargins(10, 8, 10, 8)
        self.rootLayout.setSpacing(8)

        # ------------------------------------------------------------------
        # 1. Top Mode & Rekkefly Control Toolbar
        # ------------------------------------------------------------------
        self.modeToolbar = QtWidgets.QFrame(self.centralwidget)
        self.modeToolbar.setObjectName("modeToolbar")
        tb_layout = QtWidgets.QHBoxLayout(self.modeToolbar)
        tb_layout.setContentsMargins(12, 7, 12, 7)
        tb_layout.setSpacing(12)

        self.brandLabel = QtWidgets.QLabel("MultiMoVR")
        self.brandLabel.setObjectName("brandLabel")
        tb_layout.addWidget(self.brandLabel)

        self.subtitleLabel = QtWidgets.QLabel("3D Insect VR  •  Rekkefly Ready")
        self.subtitleLabel.setObjectName("subtitleLabel")
        tb_layout.addWidget(self.subtitleLabel)

        tb_layout.addSpacing(8)

        tb_layout.addWidget(QtWidgets.QLabel("Tracker:"))
        self.trackerModeCombo = QtWidgets.QComboBox(self.modeToolbar)
        self.trackerModeCombo.setObjectName("_toolbar_trackerMode")
        self.trackerModeCombo.addItem("Auto (Rekkefly / Keyboard)", "auto")
        self.trackerModeCombo.addItem("Rekkefly Live", "rekkefly")
        self.trackerModeCombo.addItem("Virtual Fly (Autonomous Closed-Loop Demo)", "virtual_fly")
        self.trackerModeCombo.addItem("Keyboard / Mouse Only", "simulated")
        self.trackerModeCombo.addItem("Legacy ROS 1 (Kinefly)", "ros_kinefly")
        self.trackerModeCombo.setMinimumWidth(225)
        tb_layout.addWidget(self.trackerModeCombo)

        tb_layout.addWidget(QtWidgets.QLabel("Display:"))
        self.displayModeCombo = QtWidgets.QComboBox(self.modeToolbar)
        self.displayModeCombo.setObjectName("_toolbar_displayMode")
        self.displayModeCombo.addItem("Single Screen (1280×720)", "single")
        self.displayModeCombo.addItem("Panoramic 3-Cam Preview", "panoramic")
        self.displayModeCombo.addItem("3-Monitor Rig (4320×2560)", "rig")
        self.displayModeCombo.setMinimumWidth(185)
        tb_layout.addWidget(self.displayModeCombo)

        self.rekkeflyDemoCheck = QtWidgets.QCheckBox("--demo Fly", self.modeToolbar)
        self.rekkeflyDemoCheck.setObjectName("_toolbar_rekkeflyDemo")
        self.rekkeflyDemoCheck.setChecked(True)
        self.rekkeflyDemoCheck.setToolTip(
            "When checked, 'Launch Rekkefly' passes --demo to run Rekkefly's "
            "synthetic flapping fly without requiring a physical camera."
        )
        tb_layout.addWidget(self.rekkeflyDemoCheck)

        tb_layout.addStretch(1)

        self.trackerStatusBadge = QtWidgets.QLabel("● Idle (Waiting for Telemetry)")
        self.trackerStatusBadge.setObjectName("trackerStatusBadge")
        tb_layout.addWidget(self.trackerStatusBadge)

        self.rootLayout.addWidget(self.modeToolbar)

        # ------------------------------------------------------------------
        # 2. Main Tab Widget (6 canonical tabs)
        # ------------------------------------------------------------------
        self.tabWidget = QtWidgets.QTabWidget(self.centralwidget)
        self.tabWidget.setObjectName("tabWidget")

        self._build_general_tab()
        self._build_world_tab()
        self._build_impose_tab()
        self._build_record_tab()
        self._build_replay_tab()
        self._build_live_tab()

        self.rootLayout.addWidget(self.tabWidget, 1)

        # ------------------------------------------------------------------
        # 3. Collapsible VR & Rekkefly Console Log Panel
        # ------------------------------------------------------------------
        self.consoleDrawer = QtWidgets.QFrame(self.centralwidget)
        self.consoleDrawer.setObjectName("consoleDrawer")
        console_layout = QtWidgets.QVBoxLayout(self.consoleDrawer)
        console_layout.setContentsMargins(8, 6, 8, 6)
        console_layout.setSpacing(4)

        console_hdr = QtWidgets.QHBoxLayout()
        console_hdr.addWidget(QtWidgets.QLabel("Process Console Log (main.py / rekkefly)"))
        console_hdr.addStretch(1)
        self.clearConsoleBtn = QtWidgets.QPushButton("Clear Log", self.consoleDrawer)
        self.clearConsoleBtn.setObjectName("_toolbar_clearConsole")
        console_hdr.addWidget(self.clearConsoleBtn)
        console_layout.addLayout(console_hdr)

        self.consoleOutput = QtWidgets.QPlainTextEdit(self.consoleDrawer)
        self.consoleOutput.setObjectName("consoleOutput")
        self.consoleOutput.setReadOnly(True)
        self.consoleOutput.setMaximumBlockCount(1000)
        self.consoleOutput.setFixedHeight(120)
        console_layout.addWidget(self.consoleOutput)
        self.consoleDrawer.setVisible(False)
        self.rootLayout.addWidget(self.consoleDrawer)

        # ------------------------------------------------------------------
        # 4. Bottom Preset & Process Launch Bar
        # ------------------------------------------------------------------
        self.bottomBar = QtWidgets.QFrame(self.centralwidget)
        self.bottomBar.setObjectName("bottomBar")
        bottom_vbox = QtWidgets.QVBoxLayout(self.bottomBar)
        bottom_vbox.setContentsMargins(10, 6, 10, 6)
        bottom_vbox.setSpacing(6)

        row_presets = QtWidgets.QHBoxLayout()
        row_presets.setSpacing(8)

        self.buttonBox = QtWidgets.QDialogButtonBox(self.bottomBar)
        self.buttonBox.setObjectName("buttonBox")
        std = getattr(QtWidgets.QDialogButtonBox, "StandardButton", QtWidgets.QDialogButtonBox)
        self.buttonBox.setStandardButtons(
            std.Cancel
            | std.Ok
            | std.Open
            | std.Reset
            | std.RestoreDefaults
            | std.Save
            | std.SaveAll
        )
        row_presets.addWidget(self.buttonBox)
        row_presets.addStretch(1)

        self.consoleToggleBtn = QtWidgets.QPushButton("▶ Console Log", self.bottomBar)
        self.consoleToggleBtn.setObjectName("_toolbar_consoleToggle")
        self.consoleToggleBtn.setCheckable(True)
        row_presets.addWidget(self.consoleToggleBtn)

        bottom_vbox.addLayout(row_presets)

        row_actions = QtWidgets.QHBoxLayout()
        row_actions.setSpacing(10)

        self.rqtBtn = _make_btn(self.bottomBar, "rqtBtn", "Live Wing Plot")
        self.camParamBtn = _make_btn(self.bottomBar, "camParamBtn", "Rekkefly Settings")
        self.wbadBtn = _make_btn(self.bottomBar, "wbadBtn", "Launch Rekkefly")
        self.stopVRBtn = _make_btn(self.bottomBar, "stopVRBtn", "STOP VR")
        self.startVRBtn = _make_btn(self.bottomBar, "startVRBtn", "START VR")
        self.startVRBtn.setDefault(True)

        row_actions.addWidget(self.rqtBtn)
        row_actions.addWidget(self.camParamBtn)
        row_actions.addWidget(self.wbadBtn)
        row_actions.addStretch(1)
        row_actions.addWidget(self.stopVRBtn)
        row_actions.addWidget(self.startVRBtn)

        bottom_vbox.addLayout(row_actions)
        self.rootLayout.addWidget(self.bottomBar)

        RhagGUI.setCentralWidget(self.centralwidget)
        self.menubar = QtWidgets.QMenuBar(RhagGUI)
        self.menubar.setObjectName("menubar")
        RhagGUI.setMenuBar(self.menubar)

        self.statusbar = QtWidgets.QStatusBar(RhagGUI)
        self.statusbar.setObjectName("statusbar")
        RhagGUI.setStatusBar(self.statusbar)

        self._wire_signals()

        # Default active tabs: Live -> Live Arena
        self.tabWidget.setCurrentIndex(5)
        self.tabWidget1.setCurrentIndex(0)
        self.tabWidget_4.setCurrentIndex(0)
        self.tabWidget_2.setCurrentIndex(0)

    # ------------------------------------------------------------------
    # Tab 0: General (Odour / pf / Wind)
    # ------------------------------------------------------------------
    def _build_general_tab(self) -> None:
        self.tab = QtWidgets.QWidget()
        self.tab.setObjectName("tab")
        vbox = QtWidgets.QVBoxLayout(self.tab)
        vbox.setContentsMargins(12, 12, 12, 12)
        vbox.setSpacing(10)

        top_grid = QtWidgets.QGridLayout()
        top_grid.setSpacing(10)

        self.loadOdour = _make_check(self.tab, "loadOdour", "Odour")
        self.loadWind = _make_check(self.tab, "loadWind", "Wind")
        self.loadTrajectory = _make_check(self.tab, "loadTrajectory", "Plot Trajectory")

        self.loadingString = _make_line(
            self.tab,
            "loadingString",
            "01",
            "Experiment selector: '00'/'01'/'10'/'11'/'ang' (lr), 'circ', 'gain', 'maze', 'pf'",
        )
        self.gain = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal, self.tab)
        self.gain.setObjectName("gain")
        self.gain.setRange(0, 64)
        self.gain.setValue(8)

        self.lcdGain = QtWidgets.QLCDNumber(self.tab)
        self.lcdGain.setObjectName("lcdGain")
        self.lcdGain.setDigitCount(2)
        self.lcdGain.display(8)

        self.fps = _make_spin(self.tab, "fps", 1, 999, 165)
        self.maxSpeed = _make_dspin(self.tab, "maxSpeed", 0.0, 999.0, 2, 0.1, 1.0)

        top_grid.addWidget(self.loadOdour, 0, 0)
        top_grid.addWidget(QtWidgets.QLabel("Loading String:"), 0, 1)
        top_grid.addWidget(self.loadingString, 0, 2)
        top_grid.addWidget(QtWidgets.QLabel("FPS:"), 0, 3)
        top_grid.addWidget(self.fps, 0, 4)

        top_grid.addWidget(self.loadWind, 1, 0)
        top_grid.addWidget(QtWidgets.QLabel("Closed-Loop Gain:"), 1, 1)
        gain_row = QtWidgets.QHBoxLayout()
        gain_row.addWidget(self.gain, 1)
        gain_row.addWidget(self.lcdGain)
        top_grid.addLayout(gain_row, 1, 2)
        top_grid.addWidget(QtWidgets.QLabel("Max Speed (m/s):"), 1, 3)
        top_grid.addWidget(self.maxSpeed, 1, 4)

        top_grid.addWidget(self.loadTrajectory, 2, 0)
        vbox.addLayout(top_grid)

        self.tabWidget1 = QtWidgets.QTabWidget(self.tab)
        self.tabWidget1.setObjectName("tabWidget1")

        # Sub-tab: Odour
        self.tabWidgetPage1 = QtWidgets.QWidget()
        self.tabWidgetPage1.setObjectName("tabWidgetPage1")
        odour_vbox = QtWidgets.QVBoxLayout(self.tabWidgetPage1)

        self.groupBox_3 = QtWidgets.QGroupBox("Control Odour", self.tabWidgetPage1)
        self.groupBox_3.setObjectName("groupBox_3")
        og = QtWidgets.QGridLayout(self.groupBox_3)
        og.setSpacing(8)

        self.plotOdourQuad = _make_check(self.groupBox_3, "plotOdourQuad", "Plot odourQuad")
        self.useValve1 = _make_check(self.groupBox_3, "useValve1", "Use valve 1")
        self.useValve2 = _make_check(self.groupBox_3, "useValve2", "Use valve 2")
        og.addWidget(self.plotOdourQuad, 0, 0)
        og.addWidget(self.useValve1, 0, 1)
        og.addWidget(self.useValve2, 0, 2)

        self.odourQuad = _make_line(self.groupBox_3, "odourQuad", "[0, 'c', 0, 'c']", "4-item list e.g. [0, 'c', 0, 'c']")
        self.packetDur = _make_dspin(self.groupBox_3, "packetDur", 0.0, 10.0, 3, 0.01, 0.048)
        og.addWidget(QtWidgets.QLabel("odourQuad:"), 1, 0)
        og.addWidget(self.odourQuad, 1, 1)
        og.addWidget(QtWidgets.QLabel("packetDur (s):"), 1, 2)
        og.addWidget(self.packetDur, 1, 3)

        self.odour2 = _make_line(self.groupBox_3, "odour2")
        self.odourBtn2 = _make_btn(self.groupBox_3, "odourBtn2", "Select odour 2")
        self.odour1 = _make_line(self.groupBox_3, "odour1")
        self.odourBtn1 = _make_btn(self.groupBox_3, "odourBtn1", "Select odour 1")
        og.addWidget(self.odour2, 2, 0)
        og.addWidget(self.odourBtn2, 2, 1)
        og.addWidget(self.odour1, 2, 2)
        og.addWidget(self.odourBtn1, 2, 3)

        self.odour3 = _make_line(self.groupBox_3, "odour3")
        self.odourBtn3 = _make_btn(self.groupBox_3, "odourBtn3", "Select odour 3")
        self.odour4 = _make_line(self.groupBox_3, "odour4")
        self.odourBtn4 = _make_btn(self.groupBox_3, "odourBtn4", "Select odour 4")
        og.addWidget(self.odour3, 3, 0)
        og.addWidget(self.odourBtn3, 3, 1)
        og.addWidget(self.odour4, 3, 2)
        og.addWidget(self.odourBtn4, 3, 3)

        self.beepPath = _make_line(self.groupBox_3, "beepPath")
        self.beepPathBtn = _make_btn(self.groupBox_3, "beepPathBtn", "Select Beep sound")
        og.addWidget(self.beepPath, 4, 0, 1, 3)
        og.addWidget(self.beepPathBtn, 4, 3)

        self.useOdourMask = _make_check(self.groupBox_3, "useOdourMask", "Use Odour Masks")
        og.addWidget(self.useOdourMask, 5, 0, 1, 2)

        self.groupBox_6 = QtWidgets.QGroupBox("Odour Masks", self.groupBox_3)
        self.groupBox_6.setObjectName("groupBox_6")
        self.groupBox_6.setEnabled(False)
        mg = QtWidgets.QGridLayout(self.groupBox_6)
        self.odour2Mask = _make_line(self.groupBox_6, "odour2Mask")
        self.odour2MaskBtn = _make_btn(self.groupBox_6, "odour2MaskBtn", "Select odour 2 Mask")
        self.odour1Mask = _make_line(self.groupBox_6, "odour1Mask")
        self.odour1MaskBtn = _make_btn(self.groupBox_6, "odour1MaskBtn", "Select odour 1 Mask")
        self.odour3Mask = _make_line(self.groupBox_6, "odour3Mask")
        self.odour3MaskBtn = _make_btn(self.groupBox_6, "odour3MaskBtn", "Select odour 3 Mask")
        self.odour4Mask = _make_line(self.groupBox_6, "odour4Mask")
        self.odour4MaskBtn = _make_btn(self.groupBox_6, "odour4MaskBtn", "Select odour 4 Mask")
        mg.addWidget(self.odour2Mask, 0, 0)
        mg.addWidget(self.odour2MaskBtn, 0, 1)
        mg.addWidget(self.odour1Mask, 0, 2)
        mg.addWidget(self.odour1MaskBtn, 0, 3)
        mg.addWidget(self.odour3Mask, 1, 0)
        mg.addWidget(self.odour3MaskBtn, 1, 1)
        mg.addWidget(self.odour4Mask, 1, 2)
        mg.addWidget(self.odour4MaskBtn, 1, 3)

        og.addWidget(self.groupBox_6, 6, 0, 1, 4)
        odour_vbox.addWidget(self.groupBox_3)
        odour_vbox.addStretch(1)
        self.tabWidget1.addTab(self.tabWidgetPage1, "Odour")

        # Sub-tab: pf
        self.tab_5 = QtWidgets.QWidget()
        self.tab_5.setObjectName("tab_5")
        pf_vbox = QtWidgets.QVBoxLayout(self.tab_5)
        self.groupBox_11 = QtWidgets.QGroupBox("Packet Frequency Assay", self.tab_5)
        self.groupBox_11.setObjectName("groupBox_11")
        pfg = QtWidgets.QGridLayout(self.groupBox_11)
        self.pfStimList = _make_line(self.groupBox_11, "pfStimList", "[16, 4, 1, 0.25]")
        self.pfPreStim = _make_spin(self.groupBox_11, "pfPreStim", 0, 999, 0)
        self.pfPreStimDur = _make_dspin(self.groupBox_11, "pfPreStimDur", 0.0, 999.0, 2, 1.0, 5.0)
        self.pfStimDur = _make_dspin(self.groupBox_11, "pfStimDur", 0.0, 9999.0, 2, 0.5, 5.0)
        self.pfPostStim = _make_spin(self.groupBox_11, "pfPostStim", 0, 999, 0)
        self.pfPostStimDur = _make_dspin(self.groupBox_11, "pfPostStimDur", 0.0, 999.0, 2, 1.0, 5.0)
        self.pfNReps = _make_spin(self.groupBox_11, "pfNReps", 0, 999, 14)
        self.pfMode = QtWidgets.QComboBox(self.groupBox_11)
        self.pfMode.setObjectName("pfMode")
        self.pfMode.addItem("ordered")
        self.pfMode.addItem("randomRep")
        self.pfGenTimeSeries = _make_check(self.groupBox_11, "pfGenTimeSeries", "genTimeSeries", True)

        for row_idx, (w, lbl) in enumerate([
            (self.pfStimList, "pfStimList"),
            (self.pfPreStim, "pfPreStim"),
            (self.pfPreStimDur, "pfPreStimDur (s)"),
            (self.pfStimDur, "pfStimDur (s)"),
            (self.pfPostStim, "pfPostStim"),
            (self.pfPostStimDur, "pfPostStimDur (s)"),
            (self.pfNReps, "nReps"),
            (self.pfMode, "mode"),
        ]):
            pfg.addWidget(w, row_idx, 0)
            pfg.addWidget(QtWidgets.QLabel(lbl), row_idx, 1)
        pfg.addWidget(self.pfGenTimeSeries, 8, 0, 1, 2)
        pf_vbox.addWidget(self.groupBox_11)
        pf_vbox.addStretch(1)
        self.tabWidget1.addTab(self.tab_5, "pf")

        # Sub-tab: Wind
        self.tabWidgetPage2 = QtWidgets.QWidget()
        self.tabWidgetPage2.setObjectName("tabWidgetPage2")
        wind_vbox = QtWidgets.QVBoxLayout(self.tabWidgetPage2)
        self.groupBox_10 = QtWidgets.QGroupBox("Control Wind", self.tabWidgetPage2)
        self.groupBox_10.setObjectName("groupBox_10")
        self.groupBox_10.setEnabled(False)
        wg = QtWidgets.QGridLayout(self.groupBox_10)
        self.windQuad = _make_line(self.groupBox_10, "windQuad", "[-3, -3, -2, -2]")
        self.windSpeed = _make_dspin(self.groupBox_10, "windSpeed", 0.0, 99.0, 2, 0.05, 0.2)
        self.windQuadOpen = _make_line(self.groupBox_10, "windQuadOpen", "[90, 90, 90, 90]")
        self.label_8 = QtWidgets.QLabel("windQuad")
        self.label_152 = QtWidgets.QLabel("windSpeed (m/s)")
        self.label_31 = QtWidgets.QLabel("windQuadOpen (deg)")
        wg.addWidget(self.windQuad, 0, 0)
        wg.addWidget(self.label_8, 0, 1)
        wg.addWidget(self.windSpeed, 1, 0)
        wg.addWidget(self.label_152, 1, 1)
        wg.addWidget(self.windQuadOpen, 2, 0)
        wg.addWidget(self.label_31, 2, 1)
        wind_vbox.addWidget(self.groupBox_10)
        wind_vbox.addStretch(1)
        self.tabWidget1.addTab(self.tabWidgetPage2, "Wind")

        vbox.addWidget(self.tabWidget1, 1)
        self.tabWidget.addTab(self.tab, "General")

    # ------------------------------------------------------------------
    # Tab 1: World (Player / Objects / Advanced)
    # ------------------------------------------------------------------
    def _build_world_tab(self) -> None:
        self.tab_7 = QtWidgets.QWidget()
        self.tab_7.setObjectName("tab_7")
        vbox = QtWidgets.QVBoxLayout(self.tab_7)
        vbox.setContentsMargins(12, 12, 12, 12)
        vbox.setSpacing(10)

        top_checks = QtWidgets.QGridLayout()
        self.loadWorld = _make_check(self.tab_7, "loadWorld", "load world", True)
        self.generateWorld = _make_check(self.tab_7, "generateWorld", "generate world", True)
        self.quad = _make_check(self.tab_7, "quad", "quad")
        self.lockFps = _make_check(self.tab_7, "lockFps", "lockFps", True)
        self.resetObject = _make_check(self.tab_7, "resetObject", "resetObject")
        self.loadNullModels = _make_check(self.tab_7, "loadNullModels", "loadNullModels")
        self.loadNullGrass = _make_check(self.tab_7, "loadNullGrass", "loadNullGrass")
        self.loadNullSky = _make_check(self.tab_7, "loadNullSky", "loadNullSky")

        top_checks.addWidget(self.loadWorld, 0, 0)
        top_checks.addWidget(self.generateWorld, 0, 1)
        top_checks.addWidget(self.quad, 0, 2)
        top_checks.addWidget(self.lockFps, 0, 3)
        top_checks.addWidget(self.resetObject, 0, 4)
        top_checks.addWidget(self.loadNullModels, 1, 0)
        top_checks.addWidget(self.loadNullGrass, 1, 1)
        top_checks.addWidget(self.loadNullSky, 1, 2)
        vbox.addLayout(top_checks)

        self.tabWidget_4 = QtWidgets.QTabWidget(self.tab_7)
        self.tabWidget_4.setObjectName("tabWidget_4")

        # Sub-tab: Player
        self.tab_11 = QtWidgets.QWidget()
        self.tab_11.setObjectName("tab_11")
        p_vbox = QtWidgets.QVBoxLayout(self.tab_11)
        self.groupBox_4 = QtWidgets.QGroupBox("Player & Flight Kinematics", self.tab_11)
        self.groupBox_4.setObjectName("groupBox_4")
        pg = QtWidgets.QGridLayout(self.groupBox_4)
        self.DCoffset = _make_dspin(self.groupBox_4, "DCoffset", -99.99, 99.99, 3, 0.001, 0.0)
        self.maxBoutDur = _make_spin(self.groupBox_4, "maxBoutDur", -9999, 99999, 30)
        self.maxDistance = _make_spin(self.groupBox_4, "maxDistance", 0, 99999, 9999)
        self.playerInitPos = _make_line(self.groupBox_4, "playerInitPos", "(513, 510, 1)")
        self.playerInitH = _make_spin(self.groupBox_4, "playerInitH", 0, 360, 0)
        self.camFOV = _make_line(self.groupBox_4, "camFOV", "(120, 40)")
        self.camHpr = _make_line(self.groupBox_4, "camHpr", "(0, 0, 0)")
        self.minWbas = _make_dspin(self.groupBox_4, "minWbas", -99.99, 99.99, 3, 0.1, 1.5)
        self.maxWbas = _make_dspin(self.groupBox_4, "maxWbas", -99.99, 99.99, 3, 0.1, 3.0)
        self.minFlightSpeed = _make_dspin(self.groupBox_4, "minFlightSpeed", -99.99, 99.99, 3, 0.05, 0.2)
        self.maxFlightSpeed = _make_dspin(self.groupBox_4, "maxFlightSpeed", -99.99, 99.99, 3, 0.05, 1.5)

        player_fields = [
            (self.DCoffset, "DCoffset (rad)"),
            (self.maxBoutDur, "maxBoutDur (s)"),
            (self.maxDistance, "maxDistance"),
            (self.playerInitPos, "playerInitPos (x, y, z)"),
            (self.playerInitH, "playerInitH (deg)"),
            (self.camFOV, "camFOV (h, v)"),
            (self.camHpr, "camHpr (h, p, r)"),
            (self.minWbas, "minWbas"),
            (self.maxWbas, "maxWbas"),
            (self.minFlightSpeed, "minFlightSpeed (m/s)"),
            (self.maxFlightSpeed, "maxFlightSpeed (m/s)"),
        ]
        for idx, (widget, lbl) in enumerate(player_fields):
            r, c = divmod(idx, 2)
            pg.addWidget(widget, r, c * 2)
            pg.addWidget(QtWidgets.QLabel(lbl), r, c * 2 + 1)
        p_vbox.addWidget(self.groupBox_4)
        p_vbox.addStretch(1)
        self.tabWidget_4.addTab(self.tab_11, "Player")

        # Sub-tab: Objects
        self.tabWidget_4Page1 = QtWidgets.QWidget()
        self.tabWidget_4Page1.setObjectName("tabWidget_4Page1")
        obj_vbox = QtWidgets.QVBoxLayout(self.tabWidget_4Page1)
        self.groupBox_7 = QtWidgets.QGroupBox("3D World Models & Geometry", self.tabWidget_4Page1)
        self.groupBox_7.setObjectName("groupBox_7")
        obg = QtWidgets.QGridLayout(self.groupBox_7)
        obg.setSpacing(6)

        self.object1 = _make_line(self.groupBox_7, "object1")
        self.obj1PathBtn = _make_btn(self.groupBox_7, "obj1PathBtn", "object 1")
        self.obj1Scale = _make_dspin(self.groupBox_7, "obj1Scale", 0.0, 999.0, 2, 0.5, 4.0)
        self.obj1Z = _make_dspin(self.groupBox_7, "obj1Z", -100.0, 100.0, 2, 0.5, 5.0)

        self.object2 = _make_line(self.groupBox_7, "object2")
        self.obj2PathBtn = _make_btn(self.groupBox_7, "obj2PathBtn", "object 2")
        self.obj2Scale = _make_dspin(self.groupBox_7, "obj2Scale", 0.0, 999.0, 2, 0.5, 4.0)
        self.obj2Z = _make_dspin(self.groupBox_7, "obj2Z", -100.0, 100.0, 2, 0.5, 5.0)

        self.modelTextureMap = _make_line(self.groupBox_7, "modelTextureMap")
        self.modelTextureMapBtn = _make_btn(self.groupBox_7, "modelTextureMapBtn", "modelTextureMap")
        self.worldSize = _make_spin(self.groupBox_7, "worldSize", 1, 9999, 1025)
        self.randPos = _make_check(self.groupBox_7, "randPos", "randPos")

        self.skyMap = _make_line(self.groupBox_7, "skyMap")
        self.skyMapBtn = _make_btn(self.groupBox_7, "skyMapBtn", "skyMap")
        self.modelSizeSuffix = _make_line(self.groupBox_7, "modelSizeSuffix", "1025")
        self.numObj = _make_spin(self.groupBox_7, "numObj", 0, 999, 4)

        self.modelTextureMapNull = _make_line(self.groupBox_7, "modelTextureMapNull")
        self.modelTextureMapNullBtn = _make_btn(self.groupBox_7, "modelTextureMapNullBtn", "modelTextureMapNull")
        self.bboxDist = _make_dspin(self.groupBox_7, "bboxDist", 0.0, 999.0, 2, 0.5, 1.0)

        self.skyMapNull = _make_line(self.groupBox_7, "skyMapNull")
        self.skyMapNullBtn = _make_btn(self.groupBox_7, "skyMapNullBtn", "skyMapNull")
        self.origin = _make_line(self.groupBox_7, "origin", "(0, 0, 0)")
        self.origin.setEnabled(False)

        self.redTexPath = _make_line(self.groupBox_7, "redTexPath")
        self.redTexPathBtn = _make_btn(self.groupBox_7, "redTexPathBtn", "redTexPath")
        self.posL = _make_line(self.groupBox_7, "posL", "(510, 516, 0)")
        self.radius = _make_dspin(self.groupBox_7, "radius", 0.0, 9999.0, 2, 0.5, 6.0)

        self.treeTexPath = _make_line(self.groupBox_7, "treeTexPath")
        self.treeTexPathBtn = _make_btn(self.groupBox_7, "treeTexPathBtn", "treeTexPath")
        self.posR = _make_line(self.groupBox_7, "posR", "(516, 516, 0)")
        self.phi = _make_dspin(self.groupBox_7, "phi", 0.0, 360.0, 2, 1.0, 0.0)

        self.greenTexPath = _make_line(self.groupBox_7, "greenTexPath")
        self.greenTexPathBtn = _make_btn(self.groupBox_7, "greenTexPathBtn", "greenTexPath")
        self.modelHeightMap = _make_line(self.groupBox_7, "modelHeightMap")
        self.modelHeightMapBtn = _make_btn(self.groupBox_7, "modelHeightMapBtn", "modelHeightMap")

        obg.addWidget(self.object1, 0, 0); obg.addWidget(self.obj1PathBtn, 0, 1)
        obg.addWidget(self.obj1Scale, 0, 2); obg.addWidget(QtWidgets.QLabel("obj1Scale"), 0, 3)
        obg.addWidget(self.obj1Z, 0, 4); obg.addWidget(QtWidgets.QLabel("obj1Z"), 0, 5)

        obg.addWidget(self.object2, 1, 0); obg.addWidget(self.obj2PathBtn, 1, 1)
        obg.addWidget(self.obj2Scale, 1, 2); obg.addWidget(QtWidgets.QLabel("obj2Scale"), 1, 3)
        obg.addWidget(self.obj2Z, 1, 4); obg.addWidget(QtWidgets.QLabel("obj2Z"), 1, 5)

        obg.addWidget(self.modelTextureMap, 2, 0); obg.addWidget(self.modelTextureMapBtn, 2, 1)
        obg.addWidget(self.worldSize, 2, 2); obg.addWidget(QtWidgets.QLabel("worldSize"), 2, 3)
        obg.addWidget(self.randPos, 2, 4)

        obg.addWidget(self.skyMap, 3, 0); obg.addWidget(self.skyMapBtn, 3, 1)
        obg.addWidget(self.modelSizeSuffix, 3, 2); obg.addWidget(QtWidgets.QLabel("modelSizeSuffix"), 3, 3)
        obg.addWidget(self.numObj, 3, 4); obg.addWidget(QtWidgets.QLabel("numObj"), 3, 5)

        obg.addWidget(self.modelTextureMapNull, 4, 0); obg.addWidget(self.modelTextureMapNullBtn, 4, 1)
        obg.addWidget(self.bboxDist, 4, 2); obg.addWidget(QtWidgets.QLabel("bboxDist"), 4, 3)

        obg.addWidget(self.skyMapNull, 5, 0); obg.addWidget(self.skyMapNullBtn, 5, 1)
        obg.addWidget(self.origin, 5, 2); obg.addWidget(QtWidgets.QLabel("origin"), 5, 3)

        obg.addWidget(self.redTexPath, 6, 0); obg.addWidget(self.redTexPathBtn, 6, 1)
        obg.addWidget(self.posL, 6, 2); obg.addWidget(QtWidgets.QLabel("posL"), 6, 3)
        obg.addWidget(self.radius, 6, 4); obg.addWidget(QtWidgets.QLabel("radius"), 6, 5)

        obg.addWidget(self.treeTexPath, 7, 0); obg.addWidget(self.treeTexPathBtn, 7, 1)
        obg.addWidget(self.posR, 7, 2); obg.addWidget(QtWidgets.QLabel("posR"), 7, 3)
        obg.addWidget(self.phi, 7, 4); obg.addWidget(QtWidgets.QLabel("phi"), 7, 5)

        obg.addWidget(self.greenTexPath, 8, 0); obg.addWidget(self.greenTexPathBtn, 8, 1)
        obg.addWidget(self.modelHeightMap, 8, 2); obg.addWidget(self.modelHeightMapBtn, 8, 3)

        obj_vbox.addWidget(self.groupBox_7)
        obj_vbox.addStretch(1)
        self.tabWidget_4.addTab(self.tabWidget_4Page1, "Objects")

        # Sub-tab: Advanced
        self.tab_15 = QtWidgets.QWidget()
        self.tab_15.setObjectName("tab_15")
        adv_vbox = QtWidgets.QVBoxLayout(self.tab_15)
        self.groupBox_8 = QtWidgets.QGroupBox("Advanced & Window Parameters", self.tab_15)
        self.groupBox_8.setObjectName("groupBox_8")
        ag = QtWidgets.QGridLayout(self.groupBox_8)

        self.DCoffsetIncrement = _make_dspin(self.groupBox_8, "DCoffsetIncrement", -99.99, 99.99, 3, 0.001, 0.001)
        self.frameNum = _make_spin(self.groupBox_8, "frameNum", 0, 999999, 0)
        self.speedIncrement = _make_dspin(self.groupBox_8, "speedIncrement", 0.0, 999.0, 2, 0.01, 0.05)
        self.speed = _make_dspin(self.groupBox_8, "speed", -99.0, 999.0, 2, 0.1, 0.0)
        self.gainIncrement = _make_dspin(self.groupBox_8, "gainIncrement", 0.0, 999.0, 2, 0.01, 0.02)
        self.wbad = _make_spin(self.groupBox_8, "wbad", -999, 999, 0)
        self.wbas = _make_spin(self.groupBox_8, "wbas", -999, 999, 0)
        self.humanDisplay = _make_check(self.groupBox_8, "humanDisplay", "humanDisplay")
        self.trajectoryUpdateInterval = _make_spin(self.groupBox_8, "trajectoryUpdateInterval", 0, 9999, 30)
        self.mouseMode = _make_check(self.groupBox_8, "mouseMode", "mouseMode")
        self.windowWidth = _make_spin(self.groupBox_8, "windowWidth", 100, 9999, 4320)
        self.windowHeight = _make_spin(self.groupBox_8, "windowHeight", 100, 9999, 2560)

        ag.addWidget(self.DCoffsetIncrement, 0, 0); ag.addWidget(QtWidgets.QLabel("DCoffset Incr."), 0, 1)
        ag.addWidget(self.frameNum, 0, 2); ag.addWidget(QtWidgets.QLabel("frameNum"), 0, 3)
        ag.addWidget(self.speedIncrement, 1, 0); ag.addWidget(QtWidgets.QLabel("speedIncrement"), 1, 1)
        ag.addWidget(self.speed, 1, 2); ag.addWidget(QtWidgets.QLabel("speed"), 1, 3)
        ag.addWidget(self.gainIncrement, 2, 0); ag.addWidget(QtWidgets.QLabel("gainIncrement"), 2, 1)
        ag.addWidget(self.wbad, 2, 2); ag.addWidget(QtWidgets.QLabel("wbad"), 2, 3)
        ag.addWidget(self.wbas, 3, 2); ag.addWidget(QtWidgets.QLabel("wbas"), 3, 3)
        ag.addWidget(self.humanDisplay, 4, 0)
        ag.addWidget(self.trajectoryUpdateInterval, 4, 2); ag.addWidget(QtWidgets.QLabel("trajectoryUpdateInterval"), 4, 3)
        ag.addWidget(self.mouseMode, 5, 0)
        ag.addWidget(self.windowWidth, 5, 2); ag.addWidget(QtWidgets.QLabel("windowWidth"), 5, 3)
        ag.addWidget(self.windowHeight, 6, 2); ag.addWidget(QtWidgets.QLabel("windowHeight"), 6, 3)

        adv_vbox.addWidget(self.groupBox_8)
        adv_vbox.addStretch(1)
        self.tabWidget_4.addTab(self.tab_15, "Advanced")

        vbox.addWidget(self.tabWidget_4, 1)
        self.tabWidget.addTab(self.tab_7, "World")

    # ------------------------------------------------------------------
    # Tab 2: Impose Stimulus
    # ------------------------------------------------------------------
    def _build_impose_tab(self) -> None:
        self.tab_64 = QtWidgets.QWidget()
        self.tab_64.setObjectName("tab_64")
        vbox = QtWidgets.QVBoxLayout(self.tab_64)
        vbox.setContentsMargins(12, 12, 12, 12)
        vbox.setSpacing(10)

        self.imposeStimulus = _make_check(self.tab_64, "imposeStimulus", "Impose stimulus")
        vbox.addWidget(self.imposeStimulus)

        self.groupBox = QtWidgets.QGroupBox("Impose parameters", self.tab_64)
        self.groupBox.setObjectName("groupBox")
        self.groupBox.setEnabled(False)
        ig = QtWidgets.QGridLayout(self.groupBox)

        self.durList = _make_line(self.groupBox, "durList", "[5, 5, 5, 5, 5, 5]")
        self.nSteps = _make_spin(self.groupBox, "nSteps", 0, 999, 5)
        self.gpMode = _make_check(self.groupBox, "gpMode", "gpMode", True)
        self.headingRate = _make_line(self.groupBox, "headingRate", "[0.25, 0.5, 1, 2, 4, 8]")
        self.nReps = _make_spin(self.groupBox, "nReps", 0, 999, 20)
        self.stepMode = _make_check(self.groupBox, "stepMode", "stepMode", True)
        self.intraTrial = _make_spin(self.groupBox, "intraTrial", 0, 999, 3)
        self.startHeading = _make_dspin(self.groupBox, "startHeading", -360.0, 360.0, 1, 0.1, 2.1)
        self.durListGen = _make_check(self.groupBox, "durListGen", "durListGen")
        self.interTrial = _make_spin(self.groupBox, "interTrial", 0, 999, 3)
        self.area = _make_spin(self.groupBox, "area", 0, 9999, 8)
        self.headingListGen = _make_check(self.groupBox, "headingListGen", "headingListGen")
        self.startDur = _make_spin(self.groupBox, "startDur", 0, 999, 12)
        self.areaMode = _make_check(self.groupBox, "areaMode", "areaMode", True)
        self.stopDur = _make_spin(self.groupBox, "stopDur", 0, 999, 2)
        self.signFlip = _make_check(self.groupBox, "signFlip", "signFlip", True)
        self.stepDur = _make_spin(self.groupBox, "stepDur", -99, 999, -1)
        self.orderFlip = _make_check(self.groupBox, "orderFlip", "orderFlip", True)
        self.factorDur = _make_dspin(self.groupBox, "factorDur", 0.0, 99.0, 2, 0.05, 0.65)

        ig.addWidget(self.durList, 0, 0); ig.addWidget(QtWidgets.QLabel("durList"), 0, 1)
        ig.addWidget(self.nSteps, 0, 2); ig.addWidget(QtWidgets.QLabel("nSteps"), 0, 3)
        ig.addWidget(self.gpMode, 0, 4)
        ig.addWidget(self.headingRate, 1, 0); ig.addWidget(QtWidgets.QLabel("headingRate"), 1, 1)
        ig.addWidget(self.nReps, 1, 2); ig.addWidget(QtWidgets.QLabel("nReps"), 1, 3)
        ig.addWidget(self.stepMode, 1, 4)
        ig.addWidget(self.intraTrial, 2, 0); ig.addWidget(QtWidgets.QLabel("intraTrial"), 2, 1)
        ig.addWidget(self.startHeading, 2, 2); ig.addWidget(QtWidgets.QLabel("startHeading"), 2, 3)
        ig.addWidget(self.durListGen, 2, 4)
        ig.addWidget(self.interTrial, 3, 0); ig.addWidget(QtWidgets.QLabel("interTrial"), 3, 1)
        ig.addWidget(self.area, 3, 2); ig.addWidget(QtWidgets.QLabel("area"), 3, 3)
        ig.addWidget(self.headingListGen, 3, 4)
        ig.addWidget(self.startDur, 4, 0); ig.addWidget(QtWidgets.QLabel("startDur"), 4, 1)
        ig.addWidget(self.areaMode, 4, 4)
        ig.addWidget(self.stopDur, 5, 0); ig.addWidget(QtWidgets.QLabel("stopDur"), 5, 1)
        ig.addWidget(self.signFlip, 5, 4)
        ig.addWidget(self.stepDur, 6, 0); ig.addWidget(QtWidgets.QLabel("stepDur"), 6, 1)
        ig.addWidget(self.orderFlip, 6, 4)
        ig.addWidget(self.factorDur, 7, 0); ig.addWidget(QtWidgets.QLabel("factorDur"), 7, 1)

        vbox.addWidget(self.groupBox)
        vbox.addStretch(1)
        self.tabWidget.addTab(self.tab_64, "Impose Stimulus")

    # ------------------------------------------------------------------
    # Tab 3: Record
    # ------------------------------------------------------------------
    def _build_record_tab(self) -> None:
        self.tab_3 = QtWidgets.QWidget()
        self.tab_3.setObjectName("tab_3")
        vbox = QtWidgets.QVBoxLayout(self.tab_3)
        vbox.setContentsMargins(12, 12, 12, 12)

        self.groupBox_9 = QtWidgets.QGroupBox("Session Metadata & Recording", self.tab_3)
        self.groupBox_9.setObjectName("groupBox_9")
        rg = QtWidgets.QGridLayout(self.groupBox_9)

        self.bagFullTopics = _make_line(self.groupBox_9, "bagFullTopics")
        self.bagTrajTopics = _make_line(self.groupBox_9, "bagTrajTopics")
        self.race = QtWidgets.QComboBox(self.groupBox_9)
        self.race.setObjectName("race")
        self.race.addItems(["apple", "hawthorn", "unknown"])
        self.emergence = QtWidgets.QDateEdit(self.groupBox_9)
        self.emergence.setObjectName("emergence")
        self.emergence.setDisplayFormat("yyyy-MM-dd")
        self.emergence.setCalendarPopup(True)
        self.boutNum = _make_spin(self.groupBox_9, "boutNum", 0, 9999, 1)
        self.fly = _make_line(self.groupBox_9, "fly")
        self.metaExpData = _make_line(self.groupBox_9, "metaExpData")

        for idx, (w, lbl) in enumerate([
            (self.bagFullTopics, "bagFullTopics"),
            (self.bagTrajTopics, "bagTrajTopics"),
            (self.race, "Race"),
            (self.emergence, "Emergence"),
            (self.boutNum, "boutNum"),
            (self.fly, "fly"),
            (self.metaExpData, "metaExpData"),
        ]):
            rg.addWidget(w, idx, 0)
            rg.addWidget(QtWidgets.QLabel(lbl), idx, 1)

        vbox.addWidget(self.groupBox_9)
        vbox.addStretch(1)
        self.tabWidget.addTab(self.tab_3, "Record")

    # ------------------------------------------------------------------
    # Tab 4: Replay
    # ------------------------------------------------------------------
    def _build_replay_tab(self) -> None:
        self.tab_10 = QtWidgets.QWidget()
        self.tab_10.setObjectName("tab_10")
        vbox = QtWidgets.QVBoxLayout(self.tab_10)
        vbox.setContentsMargins(12, 12, 12, 12)
        vbox.setSpacing(10)

        top_row = QtWidgets.QHBoxLayout()
        self.replayWorld = _make_check(self.tab_10, "replayWorld", "replay world")
        self.frameRecord = _make_check(self.tab_10, "frameRecord", "frameRecord")
        self.frameRecord.setEnabled(False)
        self.replayPath = _make_line(self.tab_10, "replayPath")
        self.replayPathBtn = _make_btn(self.tab_10, "replayPathBtn", "Select replay file")

        top_row.addWidget(self.replayWorld)
        top_row.addWidget(self.frameRecord)
        top_row.addWidget(self.replayPath, 1)
        top_row.addWidget(self.replayPathBtn)
        vbox.addLayout(top_row)

        self.groupBox_2 = QtWidgets.QGroupBox("Recording Options", self.tab_10)
        self.groupBox_2.setObjectName("groupBox_2")
        self.groupBox_2.setEnabled(False)
        rpg = QtWidgets.QGridLayout(self.groupBox_2)

        self.captureScale = _make_dspin(self.groupBox_2, "captureScale", 0.1, 99.0, 2, 0.5, 1.0)
        self.playbackIncrement = _make_spin(self.groupBox_2, "playbackIncrement", -999, 999, 1)
        self.captureStart = _make_spin(self.groupBox_2, "captureStart", 0, 999999999, 0)
        self.recordDur = _make_dspin(self.groupBox_2, "recordDur", 0.0, 9999999.0, 3, 1.0, 10.0)
        self.frameRecordPath = _make_line(self.groupBox_2, "frameRecordPath")
        self.frameRecordPathBtn = _make_btn(self.groupBox_2, "frameRecordPathBtn", "record Path")
        self.recordFps = _make_spin(self.groupBox_2, "recordFps", 1, 200, 30)

        rpg.addWidget(self.captureScale, 0, 0); rpg.addWidget(QtWidgets.QLabel("capture Downscale"), 0, 1)
        rpg.addWidget(self.playbackIncrement, 0, 2); rpg.addWidget(QtWidgets.QLabel("playback increment"), 0, 3)
        rpg.addWidget(self.captureStart, 1, 0); rpg.addWidget(QtWidgets.QLabel("capture start"), 1, 1)
        rpg.addWidget(self.recordDur, 1, 2); rpg.addWidget(QtWidgets.QLabel("record duration (s)"), 1, 3)
        rpg.addWidget(self.frameRecordPath, 2, 0); rpg.addWidget(self.frameRecordPathBtn, 2, 1)
        rpg.addWidget(self.recordFps, 2, 2); rpg.addWidget(QtWidgets.QLabel("record fps"), 2, 3)

        vbox.addWidget(self.groupBox_2)
        vbox.addStretch(1)
        self.tabWidget.addTab(self.tab_10, "Replay")

    # ------------------------------------------------------------------
    # Tab 5: Live (Live Arena + Replay View)
    # ------------------------------------------------------------------
    def _build_live_tab(self) -> None:
        self.tab_6 = QtWidgets.QWidget()
        self.tab_6.setObjectName("tab_6")
        live_outer = QtWidgets.QVBoxLayout(self.tab_6)
        live_outer.setContentsMargins(6, 6, 6, 6)
        live_outer.setSpacing(6)

        self.tabWidget_2 = QtWidgets.QTabWidget(self.tab_6)
        self.tabWidget_2.setObjectName("tabWidget_2")

        # Sub-tab 0: Live Arena (2x2 trajectories + RangeSlider + Concentric Compass + WBAD Histogram)
        self.tab_2 = QtWidgets.QWidget()
        self.tab_2.setObjectName("tab_2")
        arena_hbox = QtWidgets.QHBoxLayout(self.tab_2)
        arena_hbox.setContentsMargins(8, 8, 8, 8)
        arena_hbox.setSpacing(12)

        # Left column: 2x2 Quadrant Trajectory Plot + RangeSlider + Plot Controls
        left_col = QtWidgets.QVBoxLayout()
        left_col.setSpacing(6)

        self.trajectoryContainer = QtWidgets.QFrame(self.tab_2)
        self.trajectoryContainer.setObjectName("trajectoryContainer")
        self.trajectoryLayout = QtWidgets.QGridLayout(self.trajectoryContainer)
        self.trajectoryLayout.setContentsMargins(0, 0, 0, 0)
        left_col.addWidget(self.trajectoryContainer, 1)

        self.trajRange = RangeSlider(self.tab_2, 0, 100)
        self.trajRange.setObjectName("_live_trajRange")
        left_col.addWidget(self.trajRange)

        plot_ctrl_row = QtWidgets.QHBoxLayout()
        plot_ctrl_row.setSpacing(10)
        self.resetView = _make_btn(self.tab_2, "resetView", "Reset View")
        self.clearPlot = _make_btn(self.tab_2, "clearPlot", "Clear Plot")
        self.pausePlot = _make_check(self.tab_2, "pausePlot", "Pause")
        self.trackFly = _make_check(self.tab_2, "trackFly", "Track Fly")
        self.verticalSlider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal, self.tab_2)
        self.verticalSlider.setObjectName("verticalSlider")
        self.verticalSlider.setRange(-60, 40)
        self.verticalSlider.setSingleStep(2)
        self.verticalSlider.setValue(-18)
        self.verticalSlider.setMinimumWidth(120)

        plot_ctrl_row.addWidget(self.resetView)
        plot_ctrl_row.addWidget(self.clearPlot)
        plot_ctrl_row.addWidget(self.pausePlot)
        plot_ctrl_row.addWidget(self.trackFly)
        plot_ctrl_row.addWidget(QtWidgets.QLabel("Zoom:"))
        plot_ctrl_row.addWidget(self.verticalSlider, 1)
        left_col.addLayout(plot_ctrl_row)

        arena_hbox.addLayout(left_col, 58)

        # Right column: Odor LED + Concentric Compass & Telemetry State + WBAD Histogram
        right_col = QtWidgets.QVBoxLayout()
        right_col.setSpacing(8)

        self.odourLed = LedIndicator(self.tab_2, label="ODOR DELIVERY")
        self.odourLed.setObjectName("odourLed")
        right_col.addWidget(self.odourLed)

        mid_hbox = QtWidgets.QHBoxLayout()
        mid_hbox.setSpacing(10)

        self.arenaCompass = ConcentricArenaCompass(self.tab_2)
        self.arenaCompass.setObjectName("arenaCompass")
        # Expose legacy compass & LCD attributes backed by ConcentricArenaCompass
        self.compassServo = self.arenaCompass.servo_proxy
        self.compassHeading = self.arenaCompass.heading_proxy
        self.compassSlip = self.arenaCompass.slip_proxy

        self.lcdServoAngle = QtWidgets.QLCDNumber(self.tab_2)
        self.lcdServoAngle.setObjectName("lcdServoAngle")
        self.lcdServoAngle.setVisible(False)
        self.lcdHeadingAngle = QtWidgets.QLCDNumber(self.tab_2)
        self.lcdHeadingAngle.setObjectName("lcdHeadingAngle")
        self.lcdHeadingAngle.setVisible(False)
        self.lcdSlipAngle = QtWidgets.QLCDNumber(self.tab_2)
        self.lcdSlipAngle.setObjectName("lcdSlipAngle")
        self.lcdSlipAngle.setVisible(False)

        mid_hbox.addWidget(self.arenaCompass, 56)

        state_card = QtWidgets.QFrame(self.tab_2)
        state_card.setObjectName("stateCard")
        sc_vbox = QtWidgets.QVBoxLayout(state_card)
        sc_vbox.setContentsMargins(10, 8, 10, 8)
        sc_vbox.setSpacing(4)

        pos_hdr = QtWidgets.QLabel("FLY POSITION (m)")
        pos_hdr.setObjectName("cardHeader")
        self.livePosition = QtWidgets.QLabel("(513.0, 510.0, 1.0)")
        self.livePosition.setObjectName("livePosition")

        state_hdr = QtWidgets.QLabel("ARENA TELEMETRY")
        state_hdr.setObjectName("cardHeader")
        self.liveState = QtWidgets.QLabel("Waiting for stream…")
        self.liveState.setObjectName("liveState")
        self.liveState.setAlignment(
            QtCore.Qt.AlignmentFlag.AlignTop | QtCore.Qt.AlignmentFlag.AlignLeft
        )

        sc_vbox.addWidget(pos_hdr)
        sc_vbox.addWidget(self.livePosition)
        sc_vbox.addSpacing(4)
        sc_vbox.addWidget(state_hdr)
        sc_vbox.addWidget(self.liveState, 1)
        mid_hbox.addWidget(state_card, 44)

        right_col.addLayout(mid_hbox, 58)

        hist_frame = QtWidgets.QFrame(self.tab_2)
        hist_frame.setObjectName("histFrame")
        self.histog = QtWidgets.QGridLayout(hist_frame)
        self.histog.setContentsMargins(0, 0, 0, 0)
        right_col.addWidget(hist_frame, 42)

        arena_hbox.addLayout(right_col, 42)
        self.tabWidget_2.addTab(self.tab_2, "Live Arena")

        # Sub-tab 1: Replay View
        self.tab_8 = QtWidgets.QWidget()
        self.tab_8.setObjectName("tab_8")
        rep_vbox = QtWidgets.QVBoxLayout(self.tab_8)
        rep_vbox.setContentsMargins(8, 8, 8, 8)
        rep_vbox.setSpacing(8)

        self.replayOdourLed = LedIndicator(self.tab_8, label="REPLAY ODOR")
        self.replayOdourLed.setObjectName("replayOdourLed")
        rep_vbox.addWidget(self.replayOdourLed)

        rep_hbox = QtWidgets.QHBoxLayout()
        rep_plot_container = QtWidgets.QFrame(self.tab_8)
        self.replayTrajectoryLayout = QtWidgets.QGridLayout(rep_plot_container)
        self.replayTrajectoryLayout.setContentsMargins(0, 0, 0, 0)
        rep_hbox.addWidget(rep_plot_container, 7)

        rep_right = QtWidgets.QVBoxLayout()
        self.compassServo_2 = CompassWidget(self.tab_8, label="Replay Servo", accent_color="#38bdf8")
        self.compassServo_2.setObjectName("compassServo_2")
        self.clearPlot_2 = _make_btn(self.tab_8, "clearPlot_2", "Clear Plot")
        rep_right.addWidget(self.compassServo_2, 1)
        rep_right.addWidget(self.clearPlot_2)
        rep_hbox.addLayout(rep_right, 3)

        rep_vbox.addLayout(rep_hbox, 1)
        self.tabWidget_2.addTab(self.tab_8, "Replay View")

        live_outer.addWidget(self.tabWidget_2, 1)
        self.tabWidget.addTab(self.tab_6, "Live")

    # ------------------------------------------------------------------
    # Signal Connections (toggled(bool) so programmatic setChecked syncs!)
    # ------------------------------------------------------------------
    def _wire_signals(self) -> None:
        self.replayWorld.toggled.connect(self.frameRecord.setEnabled)
        self.replayWorld.toggled.connect(
            lambda checked: self.groupBox_2.setEnabled(checked and self.frameRecord.isChecked())
        )
        self.frameRecord.toggled.connect(
            lambda checked: self.groupBox_2.setEnabled(checked and self.replayWorld.isChecked())
        )
        self.imposeStimulus.toggled.connect(self.groupBox.setEnabled)
        self.loadOdour.toggled.connect(self.groupBox_3.setEnabled)
        self.useOdourMask.toggled.connect(self.groupBox_6.setEnabled)
        self.loadWind.toggled.connect(self.groupBox_10.setEnabled)
        self.loadWind.toggled.connect(self.windQuad.setEnabled)
        self.loadWind.toggled.connect(self.windSpeed.setEnabled)
        self.loadWind.toggled.connect(self.windQuadOpen.setEnabled)
        self.loadWind.toggled.connect(self.label_8.setEnabled)
        self.loadWind.toggled.connect(self.label_152.setEnabled)
        self.loadWind.toggled.connect(self.label_31.setEnabled)
        self.loadWorld.toggled.connect(self.groupBox_7.setEnabled)
        self.gain.valueChanged.connect(self.lcdGain.display)

        # User click convenience shortcuts (not on programmatic toggled!)
        self.loadNullModels.clicked.connect(self.loadNullGrass.setChecked)
        self.loadNullModels.clicked.connect(self.loadNullSky.setChecked)


__all__ = ["Ui_RhagGUI"]
