"""Pluggable wing-beat tracking backends for MultiMoVR (Rekkefly, Virtual Fly, Simulated, ROS 1).

Supports:
- ``"auto"`` / ``"rekkefly"``: Concurrent non-blocking Rekkefly UDP JSON listener
  (default ``127.0.0.1:5601``) + ZeroMQ SUB client (default ``tcp://127.0.0.1:9871``)
  using ``pyzmq`` when installed OR a built-in pure-Python stdlib ZMTP 3.0 NULL-handshake
  ``SUB`` client compatible with Rekkefly's native Rust publisher and ``libzmq``.
- ``"simulated"``: Keyboard flight + mouse steering (``mouseMode``).
- ``"virtual_fly"``: Biologically grounded autonomous tethered Dipteran closed-loop flight
  simulator (baseline ~1.1 rad wing stroke, Ornstein-Uhlenbeck wingbeat noise, 3D visual
  object fixation within 24 m reactive space, and upwind odor-plume surge/casting).
- ``"ros_kinefly"``: Optional lazy-imported legacy ROS 1 ``/kinefly/flystate`` subscriber.
"""

from __future__ import annotations

import json
import math
import random
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Any, Sequence


ZMTP_MORE = 0x01
ZMTP_LONG = 0x02
ZMTP_COMMAND = 0x04


@dataclass
class TrackerSample:
    left_rad: float = 0.0
    right_rad: float = 0.0
    wbad: float = 0.0
    wbas: float = 0.0
    seq: int = 0
    timestamp: float = 0.0
    connected: bool = False
    source: str = "idle"
    fps: float = 0.0
    head_rad: float | None = None
    abdomen_rad: float | None = None


def _recv_exact(sock: socket.socket, count: int) -> bytes:
    buf = bytearray()
    while len(buf) < count:
        chunk = sock.recv(count - len(buf))
        if not chunk:
            raise ConnectionError("Peer closed ZMTP stream")
        buf.extend(chunk)
    return bytes(buf)


def _write_zmtp_frame(sock: socket.socket, flags: int, body: bytes, v3: bool = True) -> None:
    if not v3:
        length = len(body) + 1
        if length < 255:
            header = bytes([length, flags])
        else:
            header = b"\xff" + struct.pack(">Q", length) + bytes([flags])
        sock.sendall(header + body)
        return

    if len(body) < 256:
        header = bytes([flags & ~ZMTP_LONG, len(body)])
    else:
        header = bytes([flags | ZMTP_LONG]) + struct.pack(">Q", len(body))
    sock.sendall(header + body)


def _read_zmtp_frame(sock: socket.socket, v3: bool = True, max_size: int = 1_048_576) -> tuple[int, bytes]:
    first = _recv_exact(sock, 1)[0]
    if not v3:
        size = struct.unpack(">Q", _recv_exact(sock, 8))[0] if first == 0xFF else first
        if size < 1 or size > max_size:
            raise ValueError(f"Invalid ZMTP 1.0 frame length: {size}")
        flags = _recv_exact(sock, 1)[0]
        return flags, _recv_exact(sock, size - 1)

    if first & ZMTP_LONG:
        size = struct.unpack(">Q", _recv_exact(sock, 8))[0]
        flags = first
    else:
        size = _recv_exact(sock, 1)[0]
        flags = first

    if size > max_size:
        raise ValueError(f"ZMTP frame exceeds max_size ({size} > {max_size})")
    body = _recv_exact(sock, size) if size > 0 else b""
    return flags, body


class ZmtpSubClient:
    """Pure-Python stdlib ZMTP 3.0 (with 2.0 fallback) ZeroMQ SUB socket client."""

    def __init__(self, host: str = "127.0.0.1", port: int = 9871, topic: bytes = b"", timeout: float = 1.5):
        self.host = host
        self.port = int(port)
        self.topic = topic
        self.timeout = timeout
        self._sock: socket.socket | None = None
        self._is_v3: bool = True

    def connect(self) -> None:
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass

        # 10-byte ZMTP signature + major revision 3
        sock.sendall(b"\xff\x00\x00\x00\x00\x00\x00\x00\x01\x7f\x03")
        peer_sig = _recv_exact(sock, 10)
        if peer_sig[0] != 0xFF or (peer_sig[9] & 0x01) == 0:
            sock.close()
            raise ConnectionError("Invalid ZMTP signature from publisher")

        peer_major = _recv_exact(sock, 1)[0]
        if peer_major >= 3:
            self._is_v3 = True
            # 53 bytes: minor(0) + mechanism("NULL" + 16 zeros) + as_server(0) + 31 zeros
            greeting_rest = bytearray(53)
            greeting_rest[1:5] = b"NULL"
            sock.sendall(bytes(greeting_rest))

            theirs = _recv_exact(sock, 53)
            if theirs[1:5] != b"NULL":
                sock.close()
                raise ConnectionError(f"Unsupported ZMTP mechanism: {theirs[1:21]!r}")

            # Exchange READY commands
            ready_payload = b"\x05READY\x0bSocket-Type\x00\x00\x00\x03SUB"
            _write_zmtp_frame(sock, ZMTP_COMMAND, ready_payload, v3=True)
            flags, cmd_body = _read_zmtp_frame(sock, v3=True)
            if not (flags & ZMTP_COMMAND) or not cmd_body.startswith(b"\x05READY"):
                sock.close()
                raise ConnectionError("Expected ZMTP 3.0 READY command from PUB peer")

            # Subscribe to topic (0x01 + topic bytes)
            _write_zmtp_frame(sock, 0, b"\x01" + self.topic, v3=True)
        else:
            # ZMTP 2.0 (major 1 or 2)
            self._is_v3 = peer_major >= 1
            sock.sendall(b"\x02")  # SUB socket type
            _recv_exact(sock, 1)   # PUB socket type
            _write_zmtp_frame(sock, 0, b"", v3=self._is_v3)
            _read_zmtp_frame(sock, v3=self._is_v3)
            _write_zmtp_frame(sock, 0, b"\x01" + self.topic, v3=self._is_v3)

        sock.settimeout(0.25)
        self._sock = sock

    def recv_message(self) -> bytes | None:
        """Read one logical ZMQ message, returning None on socket timeout."""
        if self._sock is None:
            raise ConnectionError("ZmtpSubClient is not connected")
        try:
            parts: list[bytes] = []
            while True:
                flags, body = _read_zmtp_frame(self._sock, v3=self._is_v3)
                if flags & ZMTP_COMMAND:
                    if body.startswith(b"\x04PING"):
                        pong = b"\x04PONG" + body[7:]
                        _write_zmtp_frame(self._sock, ZMTP_COMMAND, pong, v3=self._is_v3)
                    continue
                parts.append(body)
                if not (flags & ZMTP_MORE):
                    break
            return parts[-1] if parts else b""
        except socket.timeout:
            return None

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None


class VirtualFlyModel:
    """Biologically grounded tethered Dipteran closed-loop flight model for standalone VR."""

    def __init__(self, seed: int | None = None):
        self._rng = random.Random(seed)
        self.base_stroke_rad: float = 1.12
        self._ou_left: float = 0.0
        self._ou_right: float = 0.0
        self._phase: float = 0.0
        self._last_odor_time: float = -999.0
        self._sim_time: float = 0.0

    def step(
        self,
        dt: float,
        player_pos: Sequence[float] = (513.0, 510.0, 1.3),
        player_heading_deg: float = 0.0,
        object_positions: Sequence[Sequence[float] | None] | None = None,
        odor_active: bool = False,
        wind_dir_deg: float | None = None,
    ) -> tuple[float, float]:
        dt = max(1e-4, min(0.1, float(dt)))
        self._sim_time += dt
        self._phase += dt * 2.0 * math.pi * 1.35  # ~1.35 Hz casting rhythm

        # Ornstein-Uhlenbeck wingbeat fluctuations
        tau = 0.16
        sigma = 0.038
        decay = math.exp(-dt / tau)
        noise_scale = sigma * math.sqrt(max(0.0, 1.0 - decay * decay))
        self._ou_left = self._ou_left * decay + self._rng.gauss(0.0, noise_scale)
        self._ou_right = self._ou_right * decay + self._rng.gauss(0.0, noise_scale)

        if odor_active:
            self._last_odor_time = self._sim_time

        desired_heading_deg: float | None = None
        steering_strength: float = 0.0

        # 1. Visual object fixation within ~28 m reactive distance (Kaushik et al., PNAS 2020)
        if object_positions:
            px, py = float(player_pos[0]), float(player_pos[1])
            best_dist = float("inf")
            for pos in object_positions:
                if pos is None:
                    continue
                dx = float(pos[0]) - px
                dy = float(pos[1]) - py
                dist = math.hypot(dx, dy)
                if 0.35 < dist < 35.0 and dist < best_dist:
                    best_dist = dist
                    # Panda3D heading H=0 faces +Y; +H rotates CCW toward -X
                    desired_heading_deg = math.degrees(math.atan2(-dx, dy))
                    steering_strength = 0.22

        # 2. Multimodal upwind surge + crosswind plume-edge casting
        if odor_active and wind_dir_deg is not None and wind_dir_deg >= 0:
            upwind_h = (float(wind_dir_deg) + 180.0) % 360.0
            if desired_heading_deg is None:
                desired_heading_deg = upwind_h
                steering_strength = 0.24
            else:
                # Blend visual fixation and upwind anemotaxis
                desired_heading_deg = desired_heading_deg
                steering_strength = 0.26
        elif (self._sim_time - self._last_odor_time) < 3.0 and wind_dir_deg is not None and wind_dir_deg >= 0:
            # Crosswind casting upon losing intermittent odor packets
            upwind_h = (float(wind_dir_deg) + 180.0) % 360.0
            desired_heading_deg = upwind_h + 45.0 * math.sin(self._phase)
            steering_strength = 0.18

        asym = 0.0
        if desired_heading_deg is not None:
            # Heading error in [-180, +180]: negative means target is to the right (CW)
            h_err = ((desired_heading_deg - float(player_heading_deg) + 180.0) % 360.0) - 180.0
            # Since H_new = H - wbad * gain, positive wbad (L > R) turns CW (decreases H)
            asym = max(-0.28, min(0.28, -steering_strength * math.sin(math.radians(h_err))))
        else:
            # Gentle exploratory meandering
            asym = 0.04 * math.sin(0.45 * self._sim_time)

        thrust_boost = 0.16 if odor_active else 0.04 * math.sin(0.8 * self._sim_time)
        stroke = self.base_stroke_rad + thrust_boost
        left_rad = max(0.2, stroke + 0.5 * asym + self._ou_left)
        right_rad = max(0.2, stroke - 0.5 * asym + self._ou_right)
        return left_rad, right_rad


class WingTracker:
    """Unified non-blocking wing-beat amplitude tracker for MultiMoVR."""

    VALID_MODES = ("auto", "rekkefly", "simulated", "virtual_fly", "ros_kinefly")

    def __init__(
        self,
        mode: str = "auto",
        host: str = "127.0.0.1",
        udp_port: int = 5601,
        zmq_port: int = 9871,
        dc_offset: float = 0.0,
        *,
        enable_udp: bool = True,
        enable_zmq: bool = True,
        force_pure_zmtp: bool = False,
        seed: int | None = 42,
    ):
        mode_norm = (mode or "auto").strip().lower()
        self.mode = mode_norm if mode_norm in self.VALID_MODES else "auto"
        self.host = host or "127.0.0.1"
        self.udp_port = int(udp_port)
        self.zmq_port = int(zmq_port)
        self.dc_offset = float(dc_offset)
        self.enable_udp = bool(enable_udp)
        self.enable_zmq = bool(enable_zmq)
        self.force_pure_zmtp = bool(force_pure_zmtp)

        self._lock = threading.Lock()
        self._running = False
        self._left_rad: float = 0.0
        self._right_rad: float = 0.0
        self._head_rad: float | None = None
        self._abdomen_rad: float | None = None
        self._seq: int = 0
        self._fps: float = 0.0
        self._source: str = "idle"
        self._last_udp_mono: float = 0.0
        self._last_zmq_mono: float = 0.0
        self._last_ros_mono: float = 0.0
        self._prev_arrival_mono: float = 0.0

        self._udp_sock: socket.socket | None = None
        self._zmq_thread: threading.Thread | None = None
        self._ros_sub: Any = None
        self._virtual_fly = VirtualFlyModel(seed=seed)

    def start(self) -> None:
        if self._running:
            return
        self._running = True

        if self.mode in ("auto", "rekkefly"):
            if self.enable_udp and self.udp_port >= 0:
                self._open_udp_socket()
            if self.enable_zmq and self.zmq_port > 0:
                self._zmq_thread = threading.Thread(
                    target=self._zmq_loop, name="RekkeflyZmqSub", daemon=True
                )
                self._zmq_thread.start()
        elif self.mode == "ros_kinefly":
            self._start_ros_subscriber()

    def _open_udp_socket(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        sock.setblocking(False)
        try:
            bind_host = "127.0.0.1" if self.host in ("127.0.0.1", "localhost") else "0.0.0.0"
            sock.bind((bind_host, self.udp_port))
            self._udp_sock = sock
            if self.udp_port == 0:
                self.udp_port = sock.getsockname()[1]
        except OSError:
            sock.close()
            self._udp_sock = None

    def _record_arrival_fps(self, now_mono: float, reported_fps: float | None = None) -> None:
        if reported_fps is not None and reported_fps > 0:
            self._fps = float(reported_fps)
        elif self._prev_arrival_mono > 0:
            dt = now_mono - self._prev_arrival_mono
            if 1e-4 < dt < 2.0:
                inst = 1.0 / dt
                self._fps = inst if self._fps <= 0 else (0.85 * self._fps + 0.15 * inst)
        self._prev_arrival_mono = now_mono

    @staticmethod
    def _extract_part_angle(part: Any) -> float | None:
        if not isinstance(part, dict):
            return None
        if not part.get("enabled", True):
            return None
        ang = part.get("angle_rad")
        if ang is not None:
            return float(ang)
        angles = part.get("angles_rad")
        if isinstance(angles, list) and len(angles) > 0 and angles[0] is not None:
            return float(angles[0])
        return None

    def _drain_udp(self) -> None:
        sock = self._udp_sock
        if sock is None:
            return
        latest_raw: bytes | None = None
        packets_drained = 0
        while packets_drained < 256:
            try:
                data, _addr = sock.recvfrom(65535)
                latest_raw = data
                packets_drained += 1
            except (BlockingIOError, InterruptedError, OSError):
                break

        if latest_raw is None:
            return

        try:
            msg = json.loads(latest_raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if not isinstance(msg, dict):
            return

        now_mono = time.monotonic()
        l_ang = self._extract_part_angle(msg.get("left"))
        r_ang = self._extract_part_angle(msg.get("right"))
        h_ang = self._extract_part_angle(msg.get("head"))
        a_ang = self._extract_part_angle(msg.get("abdomen"))

        # Also support flat/simplified JSON test datagrams {"x": ..., "y": ...}
        if l_ang is None and "x" in msg and msg["x"] is not None:
            l_ang = float(msg["x"])
        if r_ang is None and "y" in msg and msg["y"] is not None:
            r_ang = float(msg["y"])

        with self._lock:
            # Preserve previous valid angle when UDP reports null on a dropped frame
            if l_ang is not None:
                self._left_rad = l_ang
            if r_ang is not None:
                self._right_rad = r_ang
            if h_ang is not None:
                self._head_rad = h_ang
            if a_ang is not None:
                self._abdomen_rad = a_ang
            self._seq = int(msg.get("sequence", msg.get("frame_number", self._seq + 1)))
            self._last_udp_mono = now_mono
            self._source = "rekkefly_udp"
            cap_fps = msg.get("capture_fps")
            self._record_arrival_fps(now_mono, float(cap_fps) if cap_fps else None)

    def _apply_zmq_payload(self, raw: bytes) -> None:
        if not raw:
            return
        try:
            msg = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if not isinstance(msg, dict):
            return

        now_mono = time.monotonic()
        with self._lock:
            # Prefer UDP when active on the same rig so null-preservation & extra metadata win
            if (now_mono - self._last_udp_mono) < 0.25:
                return
            if "x" in msg and msg["x"] is not None:
                self._left_rad = float(msg["x"])
            if "y" in msg and msg["y"] is not None:
                self._right_rad = float(msg["y"])
            self._seq = int(msg.get("frame_number", self._seq + 1))
            self._last_zmq_mono = now_mono
            self._source = "rekkefly_zmq"
            self._record_arrival_fps(now_mono)

    def _zmq_loop(self) -> None:
        use_pyzmq = False
        zmq_mod = None
        if not self.force_pure_zmtp:
            try:
                import zmq as zmq_mod  # type: ignore
                use_pyzmq = True
            except ImportError:
                use_pyzmq = False

        if use_pyzmq and zmq_mod is not None:
            ctx = zmq_mod.Context()
            sock = ctx.socket(zmq_mod.SUB)
            sock.setsockopt(zmq_mod.SUBSCRIBE, b"")
            sock.setsockopt(zmq_mod.RCVTIMEO, 200)
            sock.setsockopt(zmq_mod.LINGER, 0)
            endpoint = f"tcp://{self.host}:{self.zmq_port}"
            try:
                sock.connect(endpoint)
                while self._running:
                    try:
                        latest = sock.recv()
                        while True:
                            try:
                                latest = sock.recv(zmq_mod.NOBLOCK)
                            except zmq_mod.Again:
                                break
                        self._apply_zmq_payload(latest)
                    except zmq_mod.Again:
                        continue
                    except Exception:
                        time.sleep(0.25)
            finally:
                sock.close(0)
                ctx.term()
            return

        # Pure-Python stdlib ZMTP 3.0 SUB loop with quiet reconnect
        backoff = 0.2
        while self._running:
            client = ZmtpSubClient(self.host, self.zmq_port, topic=b"", timeout=1.0)
            try:
                client.connect()
                backoff = 0.2
                while self._running:
                    raw = client.recv_message()
                    if raw is not None:
                        self._apply_zmq_payload(raw)
            except (OSError, ConnectionError, ValueError):
                time.sleep(backoff)
                backoff = min(1.0, backoff * 1.7)
            finally:
                client.close()

    def _start_ros_subscriber(self) -> None:
        try:
            import rospy  # type: ignore
            from World.msg import MsgFlystate  # type: ignore

            if not rospy.core.is_initialized():
                rospy.init_node("world", anonymous=True, disable_signals=True)
            self._ros_sub = rospy.Subscriber("/kinefly/flystate", MsgFlystate, self._ros_callback)
        except Exception as exc:
            print(f"[WingTracker] Legacy ROS Kinefly unavailable ({exc}); staying idle.")

    def _ros_callback(self, data: Any) -> None:
        left_angles = getattr(getattr(data, "left", None), "angles", None)
        right_angles = getattr(getattr(data, "right", None), "angles", None)
        if not left_angles or not right_angles:
            return
        now_mono = time.monotonic()
        with self._lock:
            self._left_rad = float(left_angles[0])
            self._right_rad = float(right_angles[0])
            self._seq += 1
            self._last_ros_mono = now_mono
            self._source = "ros_kinefly"
            self._record_arrival_fps(now_mono)

    def poll(
        self,
        *,
        dc_offset: float | None = None,
        dt: float = 1.0 / 165.0,
        mouse_x: float | None = None,
        player_pos: Sequence[float] = (513.0, 510.0, 1.3),
        player_heading_deg: float = 0.0,
        object_positions: Sequence[Sequence[float] | None] | None = None,
        odor_active: bool = False,
        wind_dir_deg: float | None = None,
    ) -> TrackerSample:
        """Fetch the freshest wing angles and compute WBAD / WBAS in radians."""
        if dc_offset is not None:
            self.dc_offset = float(dc_offset)

        if self.mode in ("auto", "rekkefly"):
            self._drain_udp()

        now_mono = time.monotonic()
        now_wall = time.time()

        if self.mode == "virtual_fly":
            l_rad, r_rad = self._virtual_fly.step(
                dt=dt,
                player_pos=player_pos,
                player_heading_deg=player_heading_deg,
                object_positions=object_positions,
                odor_active=odor_active,
                wind_dir_deg=wind_dir_deg,
            )
            with self._lock:
                self._left_rad = l_rad
                self._right_rad = r_rad
                self._seq += 1
                seq = self._seq
            fps = 1.0 / dt if dt > 0 else 165.0
            return TrackerSample(
                left_rad=l_rad,
                right_rad=r_rad,
                wbad=(l_rad - r_rad) + self.dc_offset,
                wbas=l_rad + r_rad,
                seq=seq,
                timestamp=now_wall,
                connected=True,
                source="virtual_fly",
                fps=fps,
            )

        if self.mode == "simulated" or (
            self.mode == "auto"
            and max(self._last_udp_mono, self._last_zmq_mono) == 0.0
            and mouse_x is not None
        ):
            if mouse_x is not None:
                clamped = max(-0.5, min(0.5, float(mouse_x) * 0.5))
                l_rad = 1.0 + 0.5 * clamped
                r_rad = 1.0 - 0.5 * clamped
            else:
                l_rad = 0.0
                r_rad = 0.0
            with self._lock:
                self._left_rad = l_rad
                self._right_rad = r_rad
                self._seq += 1
                seq = self._seq
            return TrackerSample(
                left_rad=l_rad,
                right_rad=r_rad,
                wbad=(l_rad - r_rad) + self.dc_offset,
                wbas=l_rad + r_rad,
                seq=seq,
                timestamp=now_wall,
                connected=mouse_x is not None,
                source="mouse" if mouse_x is not None else "simulated",
                fps=1.0 / dt if (mouse_x is not None and dt > 0) else 0.0,
            )

        with self._lock:
            last_live = max(self._last_udp_mono, self._last_zmq_mono, self._last_ros_mono)
            connected = last_live > 0.0 and (now_mono - last_live) < 1.0
            l_rad = self._left_rad if connected else 0.0
            r_rad = self._right_rad if connected else 0.0
            wbad = ((l_rad - r_rad) + self.dc_offset) if connected else 0.0
            wbas = (l_rad + r_rad) if connected else 0.0
            return TrackerSample(
                left_rad=l_rad,
                right_rad=r_rad,
                wbad=wbad,
                wbas=wbas,
                seq=self._seq,
                timestamp=now_wall,
                connected=connected,
                source=self._source if connected else "idle",
                fps=self._fps if connected else 0.0,
                head_rad=self._head_rad,
                abdomen_rad=self._abdomen_rad,
            )

    def close(self) -> None:
        self._running = False
        if self._udp_sock is not None:
            try:
                self._udp_sock.close()
            except OSError:
                pass
            self._udp_sock = None
        if self._zmq_thread is not None and self._zmq_thread.is_alive():
            self._zmq_thread.join(timeout=0.6)
        self._zmq_thread = None
        if self._ros_sub is not None:
            try:
                self._ros_sub.unregister()
            except Exception:
                pass
            self._ros_sub = None
