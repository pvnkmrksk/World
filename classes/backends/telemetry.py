"""ROS-free localhost UDP JSON telemetry bus between World (Panda3D) and the Qt GUI."""

from __future__ import annotations

import json
import socket
import time
from typing import Any, Sequence

TELEMETRY_SCHEMA = "multimovr.telemetry.v1"


class TelemetryPublisher:
    """Publishes per-frame simulation telemetry over localhost UDP JSON (and optional ROS 1)."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 5615,
        enabled: bool = True,
        ros_enabled: bool = False,
    ):
        self.host = host or "127.0.0.1"
        self.port = int(port)
        self.enabled = bool(enabled) and self.port > 0
        self.seq: int = 0
        self._sock: socket.socket | None = None
        self._ros_pub: Any = None
        self._rospy: Any = None
        self._msg_cls: Any = None

        if self.enabled:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setblocking(False)

        if ros_enabled:
            self._init_ros_publisher()

    def _init_ros_publisher(self) -> None:
        try:
            import rospy  # type: ignore
            from World.msg import MsgTrajectory  # type: ignore

            if not rospy.core.is_initialized():
                rospy.init_node("world", anonymous=True, disable_signals=True)
            # Created ONCE here, fixing legacy 165 Hz per-frame Publisher creation leak
            self._ros_pub = rospy.Publisher("trajectory", MsgTrajectory, queue_size=600)
            self._rospy = rospy
            self._msg_cls = MsgTrajectory
        except Exception:
            self._ros_pub = None

    def build_packet(
        self,
        *,
        p_pos: Sequence[float] = (0.0, 0.0, 0.0),
        p_ori: Sequence[float] = (0.0, 0.0, 0.0),
        wbad: float = 0.0,
        wbas: float = 0.0,
        left_wing: float = 0.0,
        right_wing: float = 0.0,
        speed: float = 0.0,
        gain: float = 0.0,
        heading_control: int = 0,
        speed_control: int = 0,
        slip: float = 0.0,
        ground_speed: float = 0.0,
        trial: int = 1,
        run_num: int = 1,
        case: int = 0,
        case_u: int = 0,
        servo_angle: float = 90.0,
        valve1: int = 0,
        valve2: int = 0,
        valve3: int = 0,
        quadrant: int = 1,
        bout_frame: int = 0,
        dc_offset: float = 0.0,
        packet_frequency: float = 0.0,
        packet_duration: float = 0.0,
        impose_response: float = 0.0,
        reset: bool | int = False,
        is_flying: bool | int = True,
        tracker_mode: str = "auto",
        tracker_connected: bool = False,
        tracker_fps: float = 0.0,
    ) -> dict[str, Any]:
        self.seq += 1
        return {
            "schema": TELEMETRY_SCHEMA,
            "seq": self.seq,
            "timestamp": time.time(),
            "pPos": {
                "x": float(p_pos[0]),
                "y": float(p_pos[1]),
                "z": float(p_pos[2]),
            },
            "pOri": {
                "x": float(p_ori[0]),
                "y": float(p_ori[1]),
                "z": float(p_ori[2]),
            },
            "wbad": float(wbad),
            "wbas": float(wbas),
            "leftWing": float(left_wing),
            "rightWing": float(right_wing),
            "speed": float(speed),
            "gain": float(gain),
            "headingControl": int(heading_control),
            "speedControl": int(speed_control),
            "slip": float(slip),
            "groundSpeed": float(ground_speed),
            "trial": int(trial),
            "runNum": int(run_num),
            "case": int(case),
            "caseU": int(case_u),
            "servoAngle": int(round(float(servo_angle))),
            "valve1": int(valve1),
            "valve2": int(valve2),
            "valve3": int(valve3),
            "quadrant": int(quadrant),
            "boutFrame": int(bout_frame),
            "DCoffset": float(dc_offset),
            "packetFrequency": float(packet_frequency),
            "packetDuration": float(packet_duration),
            "imposeResponse": float(impose_response),
            "reset": int(bool(reset)),
            "isFlying": int(bool(is_flying)),
            "trackerMode": str(tracker_mode),
            "trackerConnected": bool(tracker_connected),
            "trackerFps": float(tracker_fps),
        }

    def publish_packet(self, packet: dict[str, Any]) -> None:
        if self.enabled and self._sock is not None:
            try:
                raw = json.dumps(packet, separators=(",", ":")).encode("utf-8")
                self._sock.sendto(raw, (self.host, self.port))
            except OSError:
                pass

        if self._ros_pub is not None and self._msg_cls is not None and self._rospy is not None:
            try:
                msg = self._msg_cls()
                msg.header.stamp = self._rospy.Time.now()
                msg.pPos.x = packet["pPos"]["x"]
                msg.pPos.y = packet["pPos"]["y"]
                msg.pPos.z = packet["pPos"]["z"]
                msg.pOri.x = packet["pOri"]["x"]
                msg.pOri.y = packet["pOri"]["y"]
                msg.pOri.z = packet["pOri"]["z"]
                msg.wbad = packet["wbad"]
                msg.wbas = packet["wbas"]
                msg.speed = packet["speed"]
                msg.gain = packet["gain"]
                msg.headingControl = packet["headingControl"]
                msg.speedControl = packet["speedControl"]
                msg.slip = packet["slip"]
                msg.groundSpeed = packet["groundSpeed"]
                msg.trial = packet["trial"]
                msg.runNum = packet["runNum"]
                msg.case = packet["case"]
                msg.caseU = packet["caseU"]
                msg.servoAngle = packet["servoAngle"]
                msg.valve1 = packet["valve1"]
                msg.valve2 = packet["valve2"]
                msg.valve3 = packet["valve3"]
                msg.quadrant = packet["quadrant"]
                msg.boutFrame = packet["boutFrame"]
                msg.DCoffset = packet["DCoffset"]
                msg.packetFrequency = packet["packetFrequency"]
                msg.packetDuration = packet["packetDuration"]
                msg.imposeResponse = packet["imposeResponse"]
                msg.reset = packet["reset"]
                msg.isFlying = packet["isFlying"]
                self._ros_pub.publish(msg)
            except Exception:
                pass

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._ros_pub is not None:
            try:
                self._ros_pub.unregister()
            except Exception:
                pass
            self._ros_pub = None


class TelemetryReceiver:
    """Non-blocking UDP telemetry subscriber used by the GUI and tests."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5615):
        self.host = host or "127.0.0.1"
        self.port = int(port)
        self._last_seq: int = -1
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        self._sock.setblocking(False)
        self._sock.bind((self.host, self.port))
        if self.port == 0:
            self.port = self._sock.getsockname()[1]

    def poll_all(self, max_packets: int = 512) -> list[dict[str, Any]]:
        packets: list[dict[str, Any]] = []
        for _ in range(max_packets):
            try:
                raw, _addr = self._sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError, OSError):
                break
            try:
                data = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if not isinstance(data, dict) or data.get("schema") != TELEMETRY_SCHEMA:
                continue
            seq = int(data.get("seq", 0))
            if seq <= self._last_seq and seq != 1:
                continue
            self._last_seq = seq
            packets.append(data)
        return packets

    def poll_latest(self) -> dict[str, Any] | None:
        batch = self.poll_all()
        return batch[-1] if batch else None

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass
