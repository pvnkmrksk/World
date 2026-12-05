"""Tests for Rekkefly UDP JSON, pure-Python ZMTP 3.0 ZMQ SUB, VirtualFly, and live Rekkefly CLI."""

from __future__ import annotations

import json
import socket
import subprocess
import time

import pytest

from classes.backends.tracker import VirtualFlyModel, WingTracker
from helping.config import find_rekkefly_binary


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def test_rekkefly_udp_json_and_null_preservation() -> None:
    """Verify Rekkefly schema_version=1 UDP JSON parsing and null-angle hold."""
    tracker = WingTracker(
        mode="rekkefly",
        host="127.0.0.1",
        udp_port=0,
        zmq_port=0,
        dc_offset=0.05,
        enable_zmq=False,
    )
    tracker.start()
    assert tracker.udp_port > 0

    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        msg1 = {
            "schema_version": 1,
            "instance": "camera-a",
            "sequence": 101,
            "timestamp_ns": 1_700_000_000_000_000_000,
            "capture_fps": 187.0,
            "left": {"enabled": True, "angle_rad": 1.25, "angles_rad": [1.25]},
            "right": {"enabled": True, "angle_rad": 0.95, "angles_rad": [0.95]},
            "head": {"enabled": True, "angle_rad": 0.02},
            "abdomen": {"enabled": True, "angle_rad": -0.04},
        }
        sender.sendto(json.dumps(msg1).encode("utf-8"), ("127.0.0.1", tracker.udp_port))
        time.sleep(0.02)

        s1 = tracker.poll(dc_offset=0.05)
        assert s1.connected is True
        assert s1.source == "rekkefly_udp"
        assert s1.seq == 101
        assert pytest.approx(s1.left_rad, abs=1e-6) == 1.25
        assert pytest.approx(s1.right_rad, abs=1e-6) == 0.95
        assert pytest.approx(s1.wbad, abs=1e-6) == (1.25 - 0.95) + 0.05
        assert pytest.approx(s1.wbas, abs=1e-6) == 2.20
        assert pytest.approx(s1.fps, abs=1e-3) == 187.0

        # Send a dropped frame where right wing angle_rad is null -> must hold 0.95!
        msg2 = {
            "schema_version": 1,
            "sequence": 102,
            "capture_fps": 187.0,
            "left": {"enabled": True, "angle_rad": 1.30},
            "right": {"enabled": True, "angle_rad": None},
        }
        sender.sendto(json.dumps(msg2).encode("utf-8"), ("127.0.0.1", tracker.udp_port))
        time.sleep(0.02)

        s2 = tracker.poll(dc_offset=0.05)
        assert s2.seq == 102
        assert pytest.approx(s2.left_rad, abs=1e-6) == 1.30
        assert pytest.approx(s2.right_rad, abs=1e-6) == 0.95
        assert pytest.approx(s2.wbad, abs=1e-6) == (1.30 - 0.95) + 0.05
    finally:
        sender.close()
        tracker.close()


def test_pure_python_zmtp3_sub_against_pyzmq_pub() -> None:
    """Verify pure-Python stdlib ZmtpSubClient handshakes and receives from real libzmq PUB."""
    zmq = pytest.importorskip("zmq")
    port = _free_tcp_port()

    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.LINGER, 0)
    pub.bind(f"tcp://127.0.0.1:{port}")

    tracker = WingTracker(
        mode="rekkefly",
        host="127.0.0.1",
        udp_port=0,  # Disable UDP so ZMQ path is exercised directly
        zmq_port=port,
        dc_offset=-0.02,
        enable_udp=False,
        enable_zmq=True,
        force_pure_zmtp=True,
    )
    tracker.start()

    try:
        deadline = time.monotonic() + 3.0
        sample = tracker.poll(dc_offset=-0.02)
        frame_no = 1
        while time.monotonic() < deadline:
            payload = {
                "timestamp_unix": time.time(),
                "x": 1.18,
                "y": 0.92,
                "yaw": 0.26,
                "pitch": 0.0,
                "roll": 0.0,
                "z": 0.0,
                "frame_number": frame_no,
            }
            pub.send_string(json.dumps(payload))
            frame_no += 1
            time.sleep(0.03)
            sample = tracker.poll(dc_offset=-0.02)
            if sample.connected and sample.source == "rekkefly_zmq":
                break

        assert sample.connected is True
        assert sample.source == "rekkefly_zmq"
        assert pytest.approx(sample.left_rad, abs=1e-6) == 1.18
        assert pytest.approx(sample.right_rad, abs=1e-6) == 0.92
        assert pytest.approx(sample.wbad, abs=1e-6) == (1.18 - 0.92) - 0.02
    finally:
        tracker.close()
        pub.close(0)
        ctx.term()


def test_virtual_fly_closed_loop_steering_sign() -> None:
    """Verify VirtualFlyModel steers toward right/left 3D objects with correct WBAD sign."""
    fly_r = VirtualFlyModel(seed=7)
    fly_l = VirtualFlyModel(seed=7)

    # Player at (500, 500) facing H=0 (+Y). Object at (+6, +10) is to the RIGHT -> needs wbad > 0
    wbad_right_vals = []
    wbad_left_vals = []
    for _ in range(80):
        lr_r = fly_r.step(0.006, (500.0, 500.0, 1.0), 0.0, [(506.0, 510.0, 0.0)])
        lr_l = fly_l.step(0.006, (500.0, 500.0, 1.0), 0.0, [(494.0, 510.0, 0.0)])
        wbad_right_vals.append(lr_r[0] - lr_r[1])
        wbad_left_vals.append(lr_l[0] - lr_l[1])

    assert float(sum(wbad_right_vals) / len(wbad_right_vals)) > 0.03
    assert float(sum(wbad_left_vals) / len(wbad_left_vals)) < -0.03


def test_live_rekkefly_binary_demo_headless() -> None:
    """Spawn the real installed Rekkefly Rust binary (--demo --headless) and verify live tracking."""
    rekkefly_bin = find_rekkefly_binary()
    if rekkefly_bin is None:
        pytest.skip("Rekkefly binary not installed on this machine")

    udp_port = _free_udp_port()
    zmq_port = _free_tcp_port()

    # Verify both UDP reception AND pure-Python ZMTP 3.0 ZMQ reception from live Rekkefly!
    udp_tracker = WingTracker(
        mode="rekkefly",
        host="127.0.0.1",
        udp_port=udp_port,
        zmq_port=0,
        enable_zmq=False,
    )
    zmq_tracker = WingTracker(
        mode="rekkefly",
        host="127.0.0.1",
        udp_port=0,
        zmq_port=zmq_port,
        enable_udp=False,
        enable_zmq=True,
        force_pure_zmtp=True,
    )
    udp_tracker.start()
    zmq_tracker.start()

    proc = subprocess.Popen(
        [
            rekkefly_bin,
            "--demo",
            "--headless",
            "--udp-target",
            f"127.0.0.1:{udp_port}",
            "--zmq-port",
            str(zmq_port),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        deadline = time.monotonic() + 6.0
        got_udp = False
        got_zmq = False
        while time.monotonic() < deadline and not (got_udp and got_zmq):
            s_u = udp_tracker.poll()
            s_z = zmq_tracker.poll()
            if s_u.connected and s_u.source == "rekkefly_udp" and s_u.wbas > 0.0:
                got_udp = True
            if s_z.connected and s_z.source == "rekkefly_zmq" and s_z.seq > 0:
                got_zmq = True
            time.sleep(0.04)

        assert got_udp, "Did not receive live UDP frames from Rekkefly --demo --headless"
        assert got_zmq, "Did not receive live ZMQ frames via pure-Python ZMTP 3.0 from Rekkefly"
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        udp_tracker.close()
        zmq_tracker.close()
