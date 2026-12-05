"""Cross-platform Arduino serial discovery, shared port pool, and virtual hardware fallback."""

from __future__ import annotations

import os
import threading
from typing import Any

import serial
from serial.tools import list_ports

ARDUINO_VIDS = {0x2341, 0x2A03, 0x1B4F, 0x1A86, 0x0403, 0x10C4}


def encode_arduino_packet(case_port: int, state: int | float) -> bytes:
    """Encode a 3-byte [0xFF, case_port, state] command matching step2servoControl.ino."""
    return bytes([255, int(case_port) & 0xFF, int(state) & 0xFF])


class VirtualSerialPort:
    """In-memory mock serial port used when hardware is unplugged or disabled."""

    is_virtual: bool = True

    def __init__(self, name: str = "virtual://arduino", baudrate: int = 115200):
        self.port = name
        self.baudrate = int(baudrate)
        self.is_open = True
        self.buffer = bytearray()
        self.packets: list[tuple[int, int, int]] = []
        self.last_state_by_case: dict[int, int] = {}
        self._lock = threading.Lock()

    def write(self, data: bytes | bytearray) -> int:
        if not isinstance(data, (bytes, bytearray)):
            raise TypeError(f"Serial.write requires bytes, got {type(data).__name__}")
        with self._lock:
            self.buffer.extend(data)
            while len(self.buffer) >= 3:
                if self.buffer[0] != 255:
                    self.buffer.pop(0)
                    continue
                start, case_port, pos = self.buffer[0], self.buffer[1], self.buffer[2]
                del self.buffer[:3]
                self.packets.append((start, case_port, pos))
                self.last_state_by_case[case_port] = pos
        return len(data)

    def read(self, size: int = 1) -> bytes:
        return b"\x00" * size

    def reset_input_buffer(self) -> None:
        pass

    def reset_output_buffer(self) -> None:
        with self._lock:
            self.buffer.clear()

    def close(self) -> None:
        self.is_open = False


def discover_serial_port(ser_port: str | None = None) -> str | None:
    """Cross-platform serial port discovery across macOS, Linux, and Windows."""
    if isinstance(ser_port, str):
        cleaned = ser_port.strip()
        if cleaned and cleaned not in ("ACM", "USB", "auto"):
            if os.name != "nt" and not os.path.exists(cleaned):
                return None
            return cleaned
    else:
        cleaned = ""

    ports = list(list_ports.comports())
    if not ports:
        return None

    prefer_usb = cleaned == "USB"
    scored: list[tuple[int, str]] = []
    for info in ports:
        dev = info.device or ""
        desc = (info.description or "").lower()
        mfg = (info.manufacturer or "").lower()
        dev_low = dev.lower()

        # Skip Bluetooth / debug virtual ports on macOS
        if "bluetooth" in dev_low or "debug-console" in dev_low or "wlan" in dev_low:
            continue

        score = 0
        if info.vid in ARDUINO_VIDS:
            score += 20
        if "arduino" in desc or "arduino" in mfg or "ustepper" in desc:
            score += 25
        if prefer_usb:
            if "ttyusb" in dev_low or "usbserial" in dev_low:
                score += 15
            elif "usbmodem" in dev_low or "ttyacm" in dev_low:
                score += 10
        else:
            if "ttyacm" in dev_low or "usbmodem" in dev_low:
                score += 15
            elif "ttyusb" in dev_low or "usbserial" in dev_low:
                score += 10
        if dev_low.startswith("com"):
            score += 5

        if score > 0:
            scored.append((score, dev))

    if not scored:
        return None
    scored.sort(key=lambda item: item[0], reverse=True)
    return scored[0][1]


class _SharedSerialWrapper:
    """Thread-safe shared serial connection so multiple ValveHandlers don't lock the same port."""

    is_virtual: bool = False

    def __init__(self, raw_serial: serial.Serial):
        self._serial = raw_serial
        self._lock = threading.Lock()
        self.port = raw_serial.port
        self.baudrate = raw_serial.baudrate

    @property
    def is_open(self) -> bool:
        return bool(self._serial.is_open)

    def write(self, data: bytes | bytearray) -> int:
        with self._lock:
            return int(self._serial.write(data))

    def read(self, size: int = 1) -> bytes:
        with self._lock:
            return bytes(self._serial.read(size))

    def close(self) -> None:
        SerialConnectionPool.close_port(self.port)


class SerialConnectionPool:
    """Process-wide pool preventing exclusive port-lock errors across valves & stepper."""

    _lock = threading.Lock()
    _open_ports: dict[str, _SharedSerialWrapper] = {}
    _virtual_ports: dict[str, VirtualSerialPort] = {}

    @classmethod
    def acquire(
        cls,
        ser_port: str | None = None,
        baud: int = 115200,
        hardware_mode: str = "auto",
    ) -> _SharedSerialWrapper | VirtualSerialPort:
        mode = (hardware_mode or "auto").strip().lower()
        if mode == "disabled":
            return cls._get_virtual(ser_port or "disabled", baud)

        resolved = discover_serial_port(ser_port)
        if resolved is None:
            return cls._get_virtual(ser_port or "unplugged", baud)

        with cls._lock:
            existing = cls._open_ports.get(resolved)
            if existing is not None and existing.is_open:
                return existing
            try:
                raw = serial.Serial(resolved, baudrate=int(baud), timeout=0.05, write_timeout=0.05)
                wrapped = _SharedSerialWrapper(raw)
                cls._open_ports[resolved] = wrapped
                return wrapped
            except (serial.SerialException, OSError):
                return cls._get_virtual(resolved, baud)

    @classmethod
    def _get_virtual(cls, key: str, baud: int) -> VirtualSerialPort:
        with cls._lock:
            virt = cls._virtual_ports.get(key)
            if virt is None or not virt.is_open:
                virt = VirtualSerialPort(name=f"virtual://{key}", baudrate=baud)
                cls._virtual_ports[key] = virt
            return virt

    @classmethod
    def close_port(cls, port: str | None) -> None:
        if not port:
            return
        with cls._lock:
            wrapper = cls._open_ports.pop(port, None)
            if wrapper is not None:
                try:
                    wrapper._serial.close()
                except Exception:
                    pass

    @classmethod
    def close_all(cls) -> None:
        with cls._lock:
            for wrapper in cls._open_ports.values():
                try:
                    wrapper._serial.close()
                except Exception:
                    pass
            cls._open_ports.clear()
            for virt in cls._virtual_ports.values():
                virt.close()
            cls._virtual_ports.clear()


class HardwareManager:
    """High-level manager for MultiMoVR's 3 odor solenoid valves and 16-capillary wind stepper."""

    def __init__(
        self,
        baud: int = 115200,
        ser_port: str | None = "USB",
        hardware_mode: str = "auto",
    ):
        from classes.valveHandler import ValveHandler

        self.baud = int(baud)
        self.ser_port = ser_port
        self.hardware_mode = hardware_mode

        self.valve1 = ValveHandler(casePort=97, baud=self.baud, hardware_mode=hardware_mode)
        self.valve2 = ValveHandler(casePort=98, baud=self.baud, hardware_mode=hardware_mode)
        self.valve3 = ValveHandler(casePort=99, baud=self.baud, hardware_mode=hardware_mode)
        self.servo1 = ValveHandler(
            casePort=1, baud=self.baud, serPort=ser_port, hardware_mode=hardware_mode
        )

    @property
    def is_physical(self) -> bool:
        return not getattr(self.servo1.serPort, "is_virtual", True)

    def shutdown_safe(self) -> None:
        """Close all odor valves cleanly on exit without hanging when unplugged."""
        for valve in (self.valve1, self.valve2, self.valve3):
            try:
                valve.move(0)
            except Exception:
                pass
        SerialConnectionPool.close_all()
