"""Cross-platform Arduino serial port wrapper (backwards-compatible with legacy GetArduino)."""

from __future__ import annotations

from classes.backends.hardware import SerialConnectionPool, discover_serial_port


class GetArduino:
    """Discovers and acquires a shared or virtual Arduino serial port."""

    def __init__(self, baud: int = 115200, serPort: str | None = None, hardware_mode: str = "auto"):
        self.baud = int(baud)
        self.requested_port = serPort
        self.ser = SerialConnectionPool.acquire(
            ser_port=serPort, baud=self.baud, hardware_mode=hardware_mode
        )

    @staticmethod
    def get_serial_port(serPort: str | None = None) -> str | None:
        return discover_serial_port(serPort)
