"""Headless Qt automated test suite for the modernized MultiMoVR GUI."""

from __future__ import annotations

import json
import math
import socket
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from GUI.app import RhagMainWindow, parse_line_edit_value
from GUI.config_bridge import (
    DEFAULT_PARAMETERS,
    JSON_DEFAULT_PATH,
    JSON_DIR,
    JSON_VR_PATH,
    REPO_ROOT,
    TUPLIFY_KEYS,
    load_parameters,
    normalize_asset_path,
)
from GUI.qt_compat import QtWidgets
from GUI.widgets import CompassWidget, ConcentricArenaCompass, LedIndicator, RangeSlider


@pytest.fixture(scope="session")
def qapp() -> QtWidgets.QApplication:
    app = QtWidgets.QApplication.instance()
    if app is None:
        app = QtWidgets.QApplication(["pytest-multimovr-gui"])
    return app  # type: ignore[return-value]


@pytest.fixture()
def gui_win(qapp: QtWidgets.QApplication, tmp_path: Path) -> RhagMainWindow:
    win = RhagMainWindow(
        telemetry_port=0,
        recent_path=tmp_path / "user_recent.json",
        vr_json_path=tmp_path / "VR.json",
        auto_load=True,
    )
    yield win
    win.close()


def test_import_entrypoints_have_zero_side_effects() -> None:
    """Importing GUI, GUI_caller, and config_bridge must not load Qt or spawn processes."""
    code = (
        "import sys; "
        "import GUI; "
        "from GUI_caller import jsonVR; "
        "assert jsonVR.endswith('GUI/jsonFiles/VR.json'); "
        "qt_loaded = [m for m in sys.modules if m.startswith(('PySide6', 'PyQt6', 'PyQt5'))]; "
        "assert not qt_loaded, f'Unexpected Qt import on module load: {qt_loaded}'"
    )
    res = subprocess.run(
        [sys.executable, "-B", "-c", code],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f"Subprocess failed: {res.stderr}\n{res.stdout}"


def test_makegui_ui_xml_clean_and_all_128_widgets_present(gui_win: RhagMainWindow) -> None:
    """Verify makeGUI.ui has zero extinct Qwt/KLed widgets, uses toggled(bool), and matches UI."""
    ui_path = REPO_ROOT / "GUI" / "makeGUI.ui"
    raw_xml = ui_path.read_text(encoding="utf-8")
    assert "QwtCompass" not in raw_xml
    assert "QwtDial" not in raw_xml
    assert "KLed" not in raw_xml
    assert "qwt_compass.h" not in raw_xml
    assert "kled.h" not in raw_xml

    tree = ET.parse(ui_path)
    root = tree.getroot()

    # Verify all setEnabled(bool) connections use toggled(bool) instead of clicked(bool)
    for conn in root.findall(".//connection"):
        slot_txt = (conn.findtext("slot") or "").strip()
        sig_txt = (conn.findtext("signal") or "").strip()
        if slot_txt == "setEnabled(bool)":
            assert sig_txt == "toggled(bool)", f"Found non-toggled setEnabled connection: {ET.tostring(conn)}"

    input_classes = {
        "QCheckBox": QtWidgets.QCheckBox,
        "QLineEdit": QtWidgets.QLineEdit,
        "QSlider": QtWidgets.QSlider,
        "QSpinBox": QtWidgets.QSpinBox,
        "QDoubleSpinBox": QtWidgets.QDoubleSpinBox,
        "QDateEdit": QtWidgets.QDateEdit,
        "QComboBox": QtWidgets.QComboBox,
    }
    expected_widgets: dict[str, type] = {}
    for w in root.iter("widget"):
        cls_name = w.attrib.get("class", "")
        obj_name = w.attrib.get("name", "")
        if cls_name in input_classes and obj_name:
            expected_widgets[obj_name] = input_classes[cls_name]

    assert len(expected_widgets) == 128
    for obj_name, qt_cls in expected_widgets.items():
        found = gui_win.findChild(qt_cls, obj_name)
        assert found is not None, f"Missing canonical widget {obj_name!r} ({qt_cls.__name__})"


def test_line_edit_parser_fixes_legacy_bracket_bug_and_fractions() -> None:
    """Freeform text with ')' or ']' must not crash; lists, tuples, and fractions parse cleanly."""
    assert parse_line_edit_value("colony (wild) [note]") == "colony (wild) [note]"
    assert parse_line_edit_value("apple (2020)") == "apple (2020)"
    assert parse_line_edit_value("[0, 'c', 0, 'c']") == [0, "c", 0, "c"]
    assert parse_line_edit_value("[1/4, 1/2, 1, 4]") == [0.25, 0.5, 1.0, 4.0]
    assert parse_line_edit_value("(513, 510, 1)") == (513, 510, 1)
    assert parse_line_edit_value("[]") == []
    assert parse_line_edit_value("()") == ()


def test_normalize_asset_path_handles_legacy_linux_paths_and_preserves_ros_topics() -> None:
    assert (
        normalize_asset_path("/home/rhagoletis/catkin/src/World/models/sounds/beep.wav")
        == "models/sounds/beep.wav"
    )
    assert (
        normalize_asset_path("/home/transire/catkin/src/world/models/BarkBrown.tga")
        == "models/BarkBrown.tga"
    )
    assert (
        normalize_asset_path("/home/rhagoletis/3D_Models/flower/Flower_hp.egg")
        == "models/3D_Models/flower/Flower_hp.egg"
    )
    topics = "/kinefly/flystate /trajectory "
    assert normalize_asset_path(topics) == topics


def test_all_presets_sanitized_load_and_roundtrip_with_groupbox_sync(
    gui_win: RhagMainWindow, tmp_path: Path
) -> None:
    """Load every preset in GUI/jsonFiles/, verify groupBox toggled sync, and round-trip save."""
    preset_files = sorted(
        p for p in JSON_DIR.rglob("*") if p.is_file() and p.name != "user_recent.json"
    )
    assert len(preset_files) >= 27  # 24 original + 3 companion .json files

    for extless in ("ang", "leftTreeOdour", "odour", "slow"):
        assert (JSON_DIR / extless).is_file()
        assert (JSON_DIR / f"{extless}.json").is_file()

    for idx, preset in enumerate(preset_files):
        raw_text = preset.read_text(encoding="utf-8")
        assert "/home/rhagoletis" not in raw_text, f"Unsanitized path in {preset}"
        assert "/home/transire" not in raw_text, f"Unsanitized path in {preset}"
        assert "/media/rhagoletis" not in raw_text, f"Unsanitized media path in {preset}"

        loaded = gui_win.loadSettings(preset)
        ui = gui_win.ui

        # Verify deterministic GroupBox enabled sync after programmatic loadSettings
        assert ui.groupBox_3.isEnabled() == ui.loadOdour.isChecked(), f"Odour group desync on {preset.name}"
        assert ui.groupBox_6.isEnabled() == ui.useOdourMask.isChecked(), f"Mask group desync on {preset.name}"
        assert ui.groupBox_10.isEnabled() == ui.loadWind.isChecked(), f"Wind group desync on {preset.name}"
        assert ui.groupBox_7.isEnabled() == ui.loadWorld.isChecked(), f"World group desync on {preset.name}"
        assert ui.groupBox.isEnabled() == ui.imposeStimulus.isChecked(), f"Impose group desync on {preset.name}"
        assert ui.frameRecord.isEnabled() == ui.replayWorld.isChecked(), f"frameRecord desync on {preset.name}"
        assert ui.groupBox_2.isEnabled() == (
            ui.replayWorld.isChecked() and ui.frameRecord.isChecked()
        ), f"Replay options desync on {preset.name}"

        # Round-trip save & reload
        out_file = tmp_path / f"roundtrip_{idx}.json"
        gui_win.saveSettings(out_file)
        reloaded = load_parameters(out_file)

        for tkey in TUPLIFY_KEYS:
            assert isinstance(reloaded[tkey], tuple), f"{tkey} not restored as tuple on {preset.name}"
        assert reloaded["loadingString"] == str(loaded["loadingString"])
        assert reloaded["trackerMode"] in ("auto", "rekkefly", "virtual_fly", "simulated", "ros_kinefly")
        assert reloaded["displayMode"] in ("single", "panoramic", "rig")


def test_restore_defaults_never_overwrites_default_json(
    gui_win: RhagMainWindow, tmp_path: Path
) -> None:
    """Clicking RestoreDefaults then Save must write to user_recent.json, never default.json."""
    before_bytes = JSON_DEFAULT_PATH.read_bytes()
    gui_win.restoreDefaults()
    gui_win.ui.fly.setText("test_fly_999")
    saved_target = gui_win.saveCurrent()

    assert saved_target == tmp_path / "user_recent.json"
    assert saved_target.is_file()
    assert JSON_DEFAULT_PATH.read_bytes() == before_bytes


def test_custom_widgets_standalone_painting_and_api(qapp: QtWidgets.QApplication) -> None:
    """Exercise CompassWidget, ConcentricArenaCompass, LedIndicator, and RangeSlider."""
    cw = CompassWidget(label="Wind")
    cw.resize(180, 180)
    cw.setOrigin(270)
    cw.setValue(135.0)
    assert cw.value() == pytest.approx(135.0)
    pix1 = cw.grab()
    assert not pix1.isNull()

    ac = ConcentricArenaCompass()
    ac.resize(280, 300)
    ac.setAngles(180.0, 45.0, 310.0)
    assert ac.angles() == pytest.approx((180.0, 45.0, 310.0))
    ac.servo_proxy.setValue(210.0)
    assert ac.servoAngle == pytest.approx(210.0)
    pix2 = ac.grab()
    assert not pix2.isNull()

    led = LedIndicator()
    led.resize(300, 28)
    assert not led.isOn()
    led.setState(True, valve1=False, valve2=True, freq_hz=4.0)
    assert led.isOn()
    assert "Valve 2: ON" in led.toolTip()
    led.off()
    assert not led.isOn()
    assert not led.grab().isNull()

    rs = RangeSlider(None, 0, 100)
    rs.resize(400, 30)
    rs.setValues(20, 80)
    assert rs.values() == (20, 80)
    assert not rs.grab().isNull()


def test_live_udp_telemetry_4_quadrants_strip_chart_slicing_and_clear(
    gui_win: RhagMainWindow,
) -> None:
    """Stream 160 closed-loop telemetry packets over localhost UDP and verify all live widgets."""
    # Startup must have zero bogus (0, 0) points
    for cid in range(4):
        assert gui_win.case_point_count(cid) == 0
    assert len(gui_win.wbad_vals) == 0

    gui_win.ui.pausePlot.setChecked(False)
    strip = gui_win.openStripChart()
    assert strip.sample_count() == 0

    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    port = gui_win.telemetry_port
    assert port > 0

    rng = np.random.default_rng(42)
    base_ts = 1700000000.0
    seq = 0

    try:
        for case_id in range(4):
            cx, cy = 513.0, 513.0
            angle_offset = case_id * (math.pi / 2.0) + 0.35
            for step in range(40):
                seq += 1
                t = base_ts + seq / 60.0
                dist = 0.35 * step
                wiggle = 1.4 * math.sin(step * 0.32 + case_id)
                x = cx + dist * math.cos(angle_offset) - wiggle * math.sin(angle_offset)
                y = cy + dist * math.sin(angle_offset) + wiggle * math.cos(angle_offset)
                heading = (math.degrees(angle_offset) - 90.0 + wiggle * 6.0) % 360.0
                slip = (heading + 8.5) % 360.0
                wbad = float(rng.normal(0.04, 0.16))
                left_w = 1.12 + 0.5 * wbad
                right_w = 1.12 - 0.5 * wbad
                valve2 = 1 if (step % 5 in (1, 2)) else 0

                pkt: dict[str, Any] = {
                    "schema": "multimovr.telemetry.v1",
                    "seq": seq,
                    "timestamp": t,
                    "pPos": {"x": x, "y": y, "z": 1.3},
                    "pOri": {"x": heading, "y": 0.0, "z": 0.0},
                    "wbad": wbad,
                    "wbas": left_w + right_w,
                    "leftWing": left_w,
                    "rightWing": right_w,
                    "speed": 0.85,
                    "gain": 16.0,
                    "headingControl": 1,
                    "speedControl": 1,
                    "slip": slip,
                    "groundSpeed": 0.92,
                    "trial": case_id + 1,
                    "runNum": 1,
                    "case": case_id,
                    "caseU": case_id,
                    "servoAngle": 90 + case_id * 15,
                    "valve1": 0,
                    "valve2": valve2,
                    "valve3": 0,
                    "quadrant": case_id + 1,
                    "boutFrame": step,
                    "DCoffset": 0.0,
                    "packetFrequency": 4.0 if valve2 else 0.0,
                    "packetDuration": 0.048,
                    "imposeResponse": 0.0,
                    "reset": 0,
                    "isFlying": 1,
                    "trackerMode": "rekkefly",
                    "trackerConnected": True,
                    "trackerFps": 165.0,
                }
                payload = json.dumps(pkt).encode("utf-8")
                sender.sendto(payload, ("127.0.0.1", port))
                # Send duplicate of every 20th packet to verify deduplication
                if seq % 20 == 0:
                    sender.sendto(payload, ("127.0.0.1", port))
            time.sleep(0.005)
            gui_win.tick()
    finally:
        sender.close()

    # Drain any remaining datagrams
    gui_win.tick()

    for cid in range(4):
        assert gui_win.case_point_count(cid) == 40
    assert len(gui_win._replay_points) == 80  # cases 1 and 2
    assert len(gui_win.wbad_vals) == 160
    assert strip.sample_count() == 160

    # Verify Rekkefly connected status pill
    assert "Rekkefly: Connected (165 fps)" in gui_win.ui.trackerStatusBadge.text()

    # Verify ConcentricArenaCompass updated to last packet (case 3, servoAngle=135 -> 225)
    assert gui_win.ui.arenaCompass.servoAngle == pytest.approx(225.0)
    assert gui_win.ui.compassServo_2.value() == pytest.approx(225.0)

    # Verify Valve 2 triggers odourLed ON even when valve1 == 0
    gui_win.ingest_telemetry(
        {
            **gui_win.last_telemetry,  # type: ignore[dict-item]
            "seq": 999,
            "timestamp": base_ts + 20.0,
            "valve1": 0,
            "valve2": 1,
            "packetFrequency": 8.0,
        }
    )
    assert gui_win.ui.odourLed.isOn()
    assert gui_win.ui.replayOdourLed.isOn()

    # Verify RangeSlider slices rendered curve data to [25% .. 75%]
    gui_win.ui.trajRange.setValues(25, 75)
    xs_sliced, _ys_sliced = gui_win._case_views[0].trail_curve.getData()
    assert xs_sliced is not None and 19 <= len(xs_sliced) <= 21

    # Verify StripChart pause ignores incoming samples
    before_pause_count = strip.sample_count()
    strip.set_paused(True)
    gui_win.ingest_telemetry(
        {
            **gui_win.last_telemetry,  # type: ignore[dict-item]
            "seq": 1000,
            "timestamp": base_ts + 21.0,
        }
    )
    assert strip.sample_count() == before_pause_count
    strip.set_paused(False)

    # Verify clearPlot clears ALL 4 quadrant plots, replay plot, WBAD histogram, and strip chart
    gui_win.clearPlot()
    for cid in range(4):
        assert gui_win.case_point_count(cid) == 0
        xs_empty, _ = gui_win._case_views[cid].trail_curve.getData()
        assert xs_empty is None or len(xs_empty) == 0
    rep_xs, _ = gui_win._replay_view.trail_curve.getData()
    assert rep_xs is None or len(rep_xs) == 0
    hist_x, _ = gui_win._hist_curve.getData()
    assert hist_x is None or len(hist_x) == 0
    assert not gui_win._hist_mean_line.isVisible()
    assert strip.sample_count() == 0


def test_start_vr_autosaves_vr_json_before_spawning_qprocess(
    gui_win: RhagMainWindow, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """startVR must save current UI state to VR.json before starting QProcess."""
    captured_calls: list[tuple[str, list[str]]] = []

    def fake_start(self_proc: Any, program: str, arguments: list[str]) -> None:
        captured_calls.append((program, list(arguments)))

    monkeypatch.setattr("GUI.qt_compat.QtCore.QProcess.start", fake_start)

    gui_win.ui.fly.setText("hawthorn_posterity_01")
    idx = gui_win.ui.trackerModeCombo.findData("virtual_fly")
    gui_win.ui.trackerModeCombo.setCurrentIndex(idx)

    vr_path = tmp_path / "VR.json"
    assert not vr_path.exists()

    launched = gui_win.startVR()
    assert launched is True
    assert vr_path.is_file()

    saved = json.loads(vr_path.read_text(encoding="utf-8"))
    assert saved["fly"] == "hawthorn_posterity_01"
    assert saved["trackerMode"] == "virtual_fly"

    assert len(captured_calls) == 1
    prog, args = captured_calls[0]
    assert prog == sys.executable
    assert "--config" in args
    assert str(vr_path) in args
    assert "--tracker" in args and "virtual_fly" in args
    assert "--telemetry-port" in args
