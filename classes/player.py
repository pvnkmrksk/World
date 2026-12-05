"""Player pose reset and target bounding-box arrival checks."""

from __future__ import annotations

from datetime import datetime
from typing import Any, Sequence


class Player:
    """Manages the virtual insect's position, heading resets, and target hitboxes."""

    def __init__(self, showbase: Any):
        self.sb = showbase

    def resetPos(self, newPos: Sequence[float], initH: float | None = None) -> None:
        params = getattr(self.sb, "parameters", {})
        heading = float(params.get("playerInitH", 0.0) if initH is None else initH)

        self.sb.player.setPos(tuple(newPos))
        self.sb.player.setH(heading)

        self.sb.decayTime = 165
        self.sb.speedMemory = self.sb.speed
        self.sb.closedMemory = self.sb.keyMap["closed"]
        self.sb.lastResetTime = datetime.now()
        self.sb.boutFrame = 0
        self.sb.reset = True

    def reachedDestination(
        self,
        target: Sequence[float] | None,
        distance: float | None = None,
    ) -> bool:
        """Return True if the player's (x, y) position lies within the target square hitbox."""
        if target is None:
            return False
        params = getattr(self.sb, "parameters", {})
        dist = float(params.get("bboxDist", 1.0) if distance is None else distance)
        try:
            tx, ty = float(target[0]), float(target[1])
            x, y, _z = self.sb.player.getPos()
            return (tx - dist) < x < (tx + dist) and (ty - dist) < y < (ty + dist)
        except (TypeError, IndexError, AttributeError):
            return False
