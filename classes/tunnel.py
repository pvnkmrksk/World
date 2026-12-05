"""Closed-loop / open-loop 16-capillary wind tunnel and pulsed odor valve controllers."""

from __future__ import annotations

from typing import Any

import numpy as np


class WindTunnel:
    """Computes wind-delivery stepper angle relative to virtual wind direction & fly heading."""

    def __init__(
        self,
        servo: Any,
        player: Any,
        stepAngle: float = 1.8,
        suction: bool = False,
        windowSize: int = 1,
    ):
        self.servo = servo
        self.player = player
        self.stepAngle = float(stepAngle)
        self.suction = bool(suction)
        self.window = np.zeros(max(1, int(windowSize)), dtype=float)
        self.servoAngle: int = 90

    def update(self, windDir: float, openLoop: bool) -> int:
        self.window = np.roll(self.window, 1)
        self.window[0] = float(self.player.getH())
        head = float(self.window.mean())

        if not openLoop:
            if self.suction:
                self.servoAngle = int((90.0 - head + float(windDir) - 180.0) % 360.0)
            else:
                self.servoAngle = int((-180.0 - head + float(windDir)) % 360.0)
        else:
            if self.suction:
                self.servoAngle = 90
            else:
                self.servoAngle = int((float(windDir) - 180.0) % 360.0)

        self.servoAngle = int(self.servoAngle % 360)
        self.servo.move(self.servoAngle / self.stepAngle)
        return self.servoAngle


class OdourTunnel:
    """Queries spatial odor frequency & mask maps and drives temporal solenoid valve pulses."""

    def __init__(
        self,
        odourField: np.ndarray | None,
        player: Any,
        parameters: dict[str, Any],
        odourMask: np.ndarray | None = None,
        phase: int = 0,
    ):
        self.of = odourField
        self.om = odourMask
        self.mask = True
        self.player = player
        self.parameters = parameters
        self.phase = int(phase)
        self.fps = max(1, int(self.parameters.get("fps", 165)))
        self.frameDur = 1.0 / self.fps
        self.pf: float = 0.0

    def update(self, packetDur: float, pf: float | None = None, overRidePf: bool = False) -> int:
        if overRidePf:
            self.pf = float(pf or 0.0)
        elif self.of is not None:
            x = int(self.player.getX())
            y = int(self.player.getY())
            if 0 <= x < self.of.shape[0] and 0 <= y < self.of.shape[1]:
                self.pf = float(self.of[x, y])
            else:
                self.pf = 0.0

            if self.om is not None:
                if 0 <= x < self.om.shape[0] and 0 <= y < self.om.shape[1]:
                    mask_val = self.om[x, y]
                    if np.ndim(mask_val) > 0:
                        mask_val = float(np.mean(mask_val))
                    if not (bool(mask_val) and self.pf > 0.0):
                        self.pf = 0.0
                else:
                    self.pf = 0.0
        else:
            self.pf = 0.0

        fps = max(1, int(self.parameters.get("fps", self.fps)))
        if self.pf > 0.0:
            tau = int((1.0 / self.pf) * fps)
            if tau <= 0:
                state = 1 if packetDur > 0 else 0
            else:
                state = 1 if (self.phase % tau) < (fps * float(packetDur)) else 0
        else:
            state = 0

        self.phase += 1
        return state
