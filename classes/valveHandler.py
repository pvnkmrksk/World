"""Arduino valve & stepper controller speaking the 3-byte [255, casePort, state] protocol."""

from __future__ import annotations

from classes.backends.hardware import encode_arduino_packet
from classes.getArduino import GetArduino


class ValveHandler(GetArduino):
    def __init__(
        self,
        casePort: int,
        baud: int = 115200,
        compression: bool = True,
        serPort: str | None = None,
        hardware_mode: str = "auto",
    ):
        super().__init__(baud=baud, serPort=serPort, hardware_mode=hardware_mode)
        self.serPort = self.ser
        self.casePort = int(casePort)
        self.compression = bool(compression)
        self.statePrev: int | float | None = None
        self.state: int = 0
        self.printFlag: bool = True

    def move(self, state: int | float, casePort: int | None = None) -> None:
        """Send [0xFF, casePort, int(state) & 0xFF] to the Arduino or virtual port."""
        target_case = self.casePort if casePort is None else int(casePort)
        int_state = int(state)

        if self.serPort is not None and self.serPort != 1:
            if (not self.compression) or (int_state != self.statePrev):
                try:
                    packet = encode_arduino_packet(target_case, int_state)
                    self.serPort.write(packet)
                    self.printFlag = True
                except Exception as exc:
                    if self.printFlag:
                        print(f"[ValveHandler] Serial write error on case {target_case}: {exc}")
                        self.printFlag = False
            self.statePrev = int_state
            self.state = int_state
