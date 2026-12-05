"""Comprehensive test suite for MultiMoVR configuration, backends, assets, CLI, and 5 VR paradigms."""

from __future__ import annotations

import importlib
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from classes.backends.hardware import (
    HardwareManager,
    SerialConnectionPool,
    VirtualSerialPort,
    encode_arduino_packet,
)
from classes.backends.recorder import SessionRecorder, load_replay_recording
from classes.backends.telemetry import TELEMETRY_SCHEMA, TelemetryPublisher, TelemetryReceiver
from classes.fieldGen import FieldGen
from classes.stimulus import NextPreStimStartException, NextStimStartException, Stimulus
from classes.valveHandler import ValveHandler
from helping import config, depickleMe, flowVel, helper
import turn
import valve


def test_zero_side_effect_imports() -> None:
    """Importing core modules must not spawn processes, require ROS, or open windows."""
    for mod_name in (
        "helping.config",
        "helping.helper",
        "helping.params",
        "helping.libsOnly",
        "helping.importHelper",
        "helping.flowVel",
        "helping.depickleMe",
        "classes.backends",
        "classes.assets",
        "classes.myApp",
        "classes.cli",
        "main",
        "turn",
        "valve",
        "boxGen",
    ):
        mod = importlib.import_module(mod_name)
        assert mod is not None


def test_config_contract_and_path_normalization(tmp_path: Path) -> None:
    """Verify shared contract keys and legacy Linux path normalization."""
    required_modern = {
        "trackerMode",
        "rekkeflyHost",
        "rekkeflyUdpPort",
        "rekkeflyZmqPort",
        "telemetryPort",
        "telemetryEnabled",
        "displayMode",
        "showHud",
        "hardwareMode",
    }
    assert required_modern.issubset(config.DEFAULT_PARAMETERS.keys())
    assert len(config.DEFAULT_PARAMETERS) >= 137

    assert (
        config.normalize_asset_path("/home/rhagoletis/catkin/src/World/models/sounds/beep.wav")
        == "models/sounds/beep.wav"
    )
    assert (
        config.normalize_asset_path("/home/transire/catkin/src/world/models/BarkBrown.tga")
        == "models/BarkBrown.tga"
    )
    assert (
        config.normalize_asset_path("/home/rhagoletis/3D_Models/flower/Flower_hp.egg")
        == "models/3D_Models/flower/Flower_hp.egg"
    )

    # Load all 24 presets in GUI/jsonFiles/ without errors or missing keys
    preset_files = [p for p in config.JSON_DIR.rglob("*") if p.is_file()]
    assert len(preset_files) >= 24
    for preset in preset_files:
        params = config.load_parameters(preset)
        assert isinstance(params["playerInitPos"], tuple)
        assert len(params["posL"]) == 3
        assert len(params["posR"]) == 3
        assert not str(params["beepPath"]).startswith("/home/")

    # Round-trip save & load
    out_json = tmp_path / "roundtrip.json"
    sample = config.load_parameters(config.JSON_DEFAULT_PATH)
    sample["fly"] = "test_fly_99"
    config.save_parameters(sample, out_json)
    reloaded = config.load_parameters(out_json)
    assert reloaded["fly"] == "test_fly_99"
    assert isinstance(reloaded["camFOV"], tuple)


def test_fieldgen_and_stimulus_numpy2_compat() -> None:
    """Verify FieldGen integer slicing/np.pad and Stimulus state transitions."""
    fg = FieldGen()
    wf = fg.windField(width=65, height=65, wq=[-1, 0, 180, 270])
    assert wf.shape == (65, 65)

    pkt = fg.odourPacket(
        width=12, height=12, velocity=1.5, packetFrequency=4.0, packetDuration=0.05, scale=5
    )
    assert pkt.shape == (60, 60)
    assert pkt.dtype == bool

    oq_list = [0, "c", "s", "p"]
    params = config.load_parameters()
    of = fg.odourQuadField(w=129, h=129, oq=oq_list, plot=False, parameters=params)
    assert of.shape == (131, 131)
    # Caller's list must NOT be mutated into ndarrays
    assert oq_list == [0, "c", "s", "p"]

    stim_no_ts = Stimulus(stimList=[1, 2], genTimeSeries=False)
    assert stim_no_ts.nextStimFrame() is None

    stim_ts = Stimulus(
        stimList=[2.0, 8.0],
        nReps=1,
        preStimDur=0.05,
        stimDur=0.05,
        postStimDur=0.05,
        fps=60,
        genTimeSeries=True,
    )
    with pytest.raises(NextPreStimStartException):
        stim_ts.nextStimFrame()

    saw_stim_start = False
    for _ in range(30):
        try:
            stim_ts.nextStimFrame()
        except NextStimStartException:
            saw_stim_start = True
            break
    assert saw_stim_start


def test_hardware_binary_protocol_and_clis(tmp_path: Path) -> None:
    """Verify 3-byte [0xFF, casePort, state] framing, compression, and hardware CLIs."""
    SerialConnectionPool.close_all()
    assert encode_arduino_packet(97, 1) == b"\xff\x61\x01"
    assert encode_arduino_packet(1, 100) == b"\xff\x01\x64"

    vh = ValveHandler(casePort=97, compression=True, hardware_mode="disabled")
    assert isinstance(vh.serPort, VirtualSerialPort)
    vh.move(1)
    vh.move(1)  # Suppressed by compression
    vh.move(0)
    assert vh.serPort.packets == [(255, 97, 1), (255, 97, 0)]

    mgr = HardwareManager(hardware_mode="disabled")
    assert not mgr.is_physical
    mgr.valve1.move(1)
    mgr.shutdown_safe()

    assert turn.main(["--no-hardware", "--angle", "90"]) == 0
    assert valve.main(["--no-hardware", "--valve", "1", "--state", "1"]) == 0
    assert flowVel.main(["--wanted-velocity", "0.3"]) == 0

    meta_json = tmp_path / "meta.json"
    config.save_parameters({"fly": "apple42"}, meta_json)
    assert depickleMe.main([str(meta_json)]) == 0


def test_telemetry_and_recorder_roundtrip(tmp_path: Path) -> None:
    """Verify localhost UDP telemetry pub/sub and SessionRecorder CSV + replay loading."""
    rx = TelemetryReceiver(host="127.0.0.1", port=0)
    pub = TelemetryPublisher(host="127.0.0.1", port=rx.port, enabled=True, ros_enabled=False)

    params = config.load_parameters()
    rec = SessionRecorder(params, base_dir=tmp_path, run_tag="unit")
    run_dir = rec.start()

    try:
        for i in range(5):
            pkt = pub.build_packet(
                p_pos=(513.0 + i * 0.2, 510.0 + i * 0.5, 1.3),
                p_ori=(-12.5 * i, 0.0, 0.0),
                wbad=0.12,
                wbas=2.24,
                left_wing=1.18,
                right_wing=1.06,
                speed=1.0,
                gain=16.0,
                heading_control=1,
                case=i % 4,
                valve1=i % 2,
                reset=(i == 2),
                tracker_mode="virtual_fly",
                tracker_connected=True,
                tracker_fps=165.0,
            )
            pub.publish_packet(pkt)
            rec.record_frame(pkt, o1_pos=(510.0, 516.0, 0.0), o2_pos=(516.0, 516.0, 0.0))

        received = rx.poll_all()
        assert len(received) == 5
        last = received[-1]
        assert last["schema"] == TELEMETRY_SCHEMA
        assert last["seq"] == 5
        assert last["trackerConnected"] is True
        assert abs(last["wbad"] - 0.12) < 1e-6
    finally:
        rec.stop()
        pub.close()
        rx.close()

    assert (run_dir / "trajectory.csv").is_file()
    assert (run_dir / "metadata.json").is_file()

    merged_params, df, df_pos_hpr = load_replay_recording(run_dir)
    assert merged_params["replayWorld"] is True
    assert len(df) == 5
    assert df_pos_hpr.shape == (5, 6)
    assert abs(float(df.iloc[4]["trajectory__pPos_y"]) - 512.0) < 1e-6


@pytest.mark.parametrize(
    "experiment_code,display_mode",
    [
        ("11", "single"),
        ("ang", "panoramic"),
        ("circ", "single"),
        ("gain", "single"),
        ("maze", "single"),
        ("pf", "single"),
    ],
)
def test_headless_panda3d_all_five_experiments(
    tmp_path: Path, experiment_code: str, display_mode: str
) -> None:
    """Run headless Panda3D for 18 frames across all 5 behavioral paradigms + panoramic mode."""
    rx = TelemetryReceiver(host="127.0.0.1", port=0)
    shot_path = tmp_path / f"arena_{experiment_code}_{display_mode}.png"
    try:
        cmd = [
            sys.executable,
            str(config.REPO_ROOT / "main.py"),
            "--headless",
            "--no-hardware",
            "--tracker",
            "virtual_fly",
            "--experiment",
            experiment_code,
            "--display",
            display_mode,
            "--telemetry-port",
            str(rx.port),
            "--frames",
            "18",
            "--screenshot",
            str(shot_path),
        ]
        proc = subprocess.run(
            cmd,
            cwd=str(config.REPO_ROOT),
            capture_output=True,
            text=True,
            timeout=45,
            check=False,
        )
        assert proc.returncode == 0, f"STDERR:\n{proc.stderr}\nSTDOUT:\n{proc.stdout}"
        assert shot_path.is_file(), f"Missing screenshot {shot_path}"

        with Image.open(shot_path) as img:
            arr = np.asarray(img)
        assert arr.ndim == 3 and arr.shape[0] >= 240 and arr.shape[1] >= 320
        assert float(arr.std()) > 5.0, "Rendered screenshot appears blank"

        packets = rx.poll_all()
        assert len(packets) >= 10
        assert packets[-1]["trackerMode"] == "virtual_fly"
    finally:
        rx.close()


def test_headless_replay_mode_end_to_end(tmp_path: Path) -> None:
    """Verify --replay steps through a recorded session headlessly without errors."""
    params = config.load_parameters()
    rec = SessionRecorder(params, base_dir=tmp_path, run_tag="replay_e2e")
    run_dir = rec.start()
    pub = TelemetryPublisher(enabled=False)
    for i in range(12):
        pkt = pub.build_packet(
            p_pos=(513.0, 510.0 + i * 0.3, 1.3),
            p_ori=(float(i), 0.0, 0.0),
            speed=1.0,
            gain=16.0,
            reset=(i == 5),
        )
        rec.record_frame(pkt)
    rec.stop()

    cmd = [
        sys.executable,
        str(config.REPO_ROOT / "main.py"),
        "--headless",
        "--no-hardware",
        "--no-telemetry",
        "--replay",
        str(run_dir),
        "--frames",
        "10",
    ]
    proc = subprocess.run(cmd, cwd=str(config.REPO_ROOT), capture_output=True, text=True, timeout=45)
    assert proc.returncode == 0, f"Replay failed:\n{proc.stderr}"
