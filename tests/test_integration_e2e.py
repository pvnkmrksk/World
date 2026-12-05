"""End-to-end integration tests across the merged MultiMoVR stack (GUI + Panda3D + Rekkefly + CLIs)."""

from __future__ import annotations

import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from GUI.app import RhagMainWindow
from GUI.config_bridge import (
    DEFAULT_PARAMETERS as BRIDGE_DEFAULTS,
    REPO_ROOT,
    find_rekkefly_binary,
    load_parameters as bridge_load,
)
from GUI.qt_compat import QtCore, QtWidgets
from classes.backends.telemetry import TELEMETRY_SCHEMA
from helping import config as core_config


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _venv_script(name: str) -> Path:
    bin_dir = Path(sys.prefix) / ("Scripts" if os.name == "nt" else "bin")
    suffix = ".exe" if os.name == "nt" else ""
    candidate = bin_dir / f"{name}{suffix}"
    if candidate.is_file():
        return candidate
    fallback = REPO_ROOT / ".venv" / ("Scripts" if os.name == "nt" else "bin") / f"{name}{suffix}"
    return fallback


@pytest.fixture(scope="module")
def qapp() -> QtWidgets.QApplication:
    app = QtWidgets.QApplication.instance()
    if app is None:
        app = QtWidgets.QApplication(["pytest-multimovr-e2e"])
    return app  # type: ignore[return-value]


def test_config_bridge_delegates_cleanly_to_helping_config() -> None:
    """Verify GUI.config_bridge and helping.config share identical paths and v2 defaults."""
    assert core_config.REPO_ROOT == REPO_ROOT
    assert BRIDGE_DEFAULTS["rekkeflyUdpPort"] == core_config.DEFAULT_PARAMETERS["rekkeflyUdpPort"] == 5601
    assert BRIDGE_DEFAULTS["rekkeflyZmqPort"] == core_config.DEFAULT_PARAMETERS["rekkeflyZmqPort"] == 9871
    assert BRIDGE_DEFAULTS["telemetryPort"] == core_config.DEFAULT_PARAMETERS["telemetryPort"] == 5615
    assert BRIDGE_DEFAULTS["pausePlot"] is False
    assert bridge_load is core_config.load_parameters


@pytest.mark.parametrize(
    "cli_name",
    [
        "multimovr",
        "world-vr",
        "multimovr-gui",
        "world-gui",
        "multimovr-turn",
        "multimovr-valve",
        "multimovr-flow",
    ],
)
def test_all_console_script_entrypoints_help_exit_zero(cli_name: str) -> None:
    """Every installed console script in .venv/bin/ must support --help and exit 0 cleanly."""
    exe = _venv_script(cli_name)
    assert exe.is_file(), f"Expected console script {exe} to be installed"
    env = os.environ.copy()
    env["QT_QPA_PLATFORM"] = "offscreen"
    res = subprocess.run(
        [str(exe), "--help"],
        cwd=str(REPO_ROOT),
        env=env,
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    assert res.returncode == 0, f"{cli_name} --help failed:\nSTDERR: {res.stderr}\nSTDOUT: {res.stdout}"
    assert "usage:" in res.stdout.lower()


@pytest.mark.parametrize("script_name", ["main.py", "GUI.py", "GUI_caller.py"])
def test_legacy_script_entrypoints_help_exit_zero(script_name: str) -> None:
    """Direct python execution of main.py, GUI.py, and GUI_caller.py --help must exit 0."""
    env = os.environ.copy()
    env["QT_QPA_PLATFORM"] = "offscreen"
    res = subprocess.run(
        [sys.executable, str(REPO_ROOT / script_name), "--help"],
        cwd=str(REPO_ROOT),
        env=env,
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    assert res.returncode == 0, f"{script_name} --help failed:\n{res.stderr}"
    assert "usage:" in res.stdout.lower()


def test_gui_qprocess_launches_panda3d_and_ingests_live_udp_telemetry(
    qapp: QtWidgets.QApplication, tmp_path: Path
) -> None:
    """RhagMainWindow launches real Panda3D main.py via QProcess and plots live UDP telemetry."""
    win = RhagMainWindow(
        telemetry_port=0,
        recent_path=tmp_path / "user_recent.json",
        vr_json_path=tmp_path / "VR.json",
        auto_load=True,
    )
    try:
        assert win.telemetry_port > 0
        win.ui.pausePlot.setChecked(False)

        t_idx = win.ui.trackerModeCombo.findData("virtual_fly")
        assert t_idx >= 0
        win.ui.trackerModeCombo.setCurrentIndex(t_idx)

        d_idx = win.ui.displayModeCombo.findData("single")
        assert d_idx >= 0
        win.ui.displayModeCombo.setCurrentIndex(d_idx)

        strip = win.openStripChart()

        launched = win.startVR(extra_args=["--headless", "--no-hardware", "--frames", "30"])
        assert launched is True
        assert win.vr_process is not None
        assert (tmp_path / "VR.json").is_file()

        deadline = time.monotonic() + 45.0
        while (
            win.vr_process.state() != QtCore.QProcess.ProcessState.NotRunning
            and time.monotonic() < deadline
        ):
            qapp.processEvents()
            win.tick()
            time.sleep(0.02)

        # Final drain after child exit
        for _ in range(5):
            qapp.processEvents()
            win.tick()
            time.sleep(0.01)

        assert win.vr_process.state() == QtCore.QProcess.ProcessState.NotRunning, (
            "Panda3D child process did not finish within timeout"
        )
        console_log = win.ui.consoleOutput.toPlainText()
        assert win.vr_process.exitStatus() == QtCore.QProcess.ExitStatus.NormalExit, console_log
        assert win.vr_process.exitCode() == 0, f"Child main.py failed:\n{console_log}"

        # Verify live telemetry schema and Virtual Fly payload
        assert win.last_telemetry is not None, f"No UDP telemetry received!\n{console_log}"
        assert win.last_telemetry.get("schema") == TELEMETRY_SCHEMA
        assert win.last_telemetry.get("trackerMode") == "virtual_fly"

        # Verify 4-quadrant live trajectory plots received points and rendered curves
        total_points = sum(win.case_point_count(cid) for cid in range(4))
        assert total_points >= 15, f"Expected >=15 trajectory points, got {total_points}"

        non_empty_cases = []
        for cid in range(4):
            xs, ys = win._case_views[cid].trail_curve.getData()
            if xs is not None and len(xs) > 0:
                assert ys is not None and len(ys) == len(xs)
                non_empty_cases.append(cid)
        assert len(non_empty_cases) >= 1

        # Verify live WBAD histogram and strip chart updated
        assert len(win.wbad_vals) >= 15
        _edges, counts = win._hist_curve.getData()
        assert counts is not None and int(np.sum(counts)) >= 15
        assert win._hist_mean_line.isVisible()
        assert strip.sample_count() >= 15

        # Verify compasses and live readout text updated
        servo_deg, heading_deg, slip_deg = win.ui.arenaCompass.angles()
        assert 0.0 <= servo_deg <= 360.0
        assert 0.0 <= (heading_deg % 360.0) <= 360.0
        assert 0.0 <= (slip_deg % 360.0) <= 360.0
        assert "(" in win.ui.livePosition.text() and "," in win.ui.livePosition.text()
    finally:
        win.close()


def test_quickstart_experiment_lr_and_rekkefly_e2e(
    qapp: QtWidgets.QApplication, tmp_path: Path
) -> None:
    """Verify '--experiment lr' CLI alias and full Rekkefly -> Panda3D -> Qt6 GUI triad."""
    multimovr_exe = _venv_script("multimovr")
    res = subprocess.run(
        [
            str(multimovr_exe),
            "--headless",
            "--no-hardware",
            "--tracker",
            "virtual_fly",
            "--display",
            "panoramic",
            "--experiment",
            "lr",
            "--no-telemetry",
            "--frames",
            "15",
        ],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=45,
        check=False,
    )
    assert res.returncode == 0, f"multimovr --experiment lr failed:\n{res.stderr}"

    rekkefly_bin = find_rekkefly_binary()
    if rekkefly_bin is None:
        return

    # Full 3-process closed-loop test: Rekkefly (--demo) -> Panda3D World -> Qt6 GUI
    rf_udp = _free_udp_port()
    rf_zmq = _free_tcp_port()
    rf_proc = subprocess.Popen(
        [
            rekkefly_bin,
            "--demo",
            "--headless",
            "--udp-target",
            f"127.0.0.1:{rf_udp}",
            "--zmq-port",
            str(rf_zmq),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    win = RhagMainWindow(
        telemetry_port=0,
        recent_path=tmp_path / "rf_recent.json",
        vr_json_path=tmp_path / "rf_VR.json",
        auto_load=True,
    )
    try:
        win._extra_params["rekkeflyUdpPort"] = rf_udp
        win._extra_params["rekkeflyZmqPort"] = rf_zmq
        t_idx = win.ui.trackerModeCombo.findData("rekkefly")
        win.ui.trackerModeCombo.setCurrentIndex(t_idx)

        launched = win.startVR(
            extra_args=[
                "--headless",
                "--no-hardware",
                "--rekkefly-udp-port",
                str(rf_udp),
                "--rekkefly-zmq-port",
                str(rf_zmq),
                "--frames",
                "30",
            ]
        )
        assert launched is True
        assert win.vr_process is not None

        deadline = time.monotonic() + 45.0
        while (
            win.vr_process.state() != QtCore.QProcess.ProcessState.NotRunning
            and time.monotonic() < deadline
        ):
            qapp.processEvents()
            win.tick()
            time.sleep(0.02)

        for _ in range(5):
            qapp.processEvents()
            win.tick()
            time.sleep(0.01)

        assert win.vr_process.exitCode() == 0
        assert win.last_telemetry is not None
        assert win.last_telemetry.get("trackerMode") == "rekkefly"
        assert win.last_telemetry.get("trackerConnected") is True
        assert "Rekkefly: Connected" in win.ui.trackerStatusBadge.text()
    finally:
        win.close()
        rf_proc.terminate()
        try:
            rf_proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            rf_proc.kill()
