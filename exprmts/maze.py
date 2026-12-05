"""Multi-object clutter/forest maze assay."""

from __future__ import annotations

import copy
from typing import Any

import numpy as np

from classes.experiment import Experiment


class Maze(Experiment):
    def __init__(
        self,
        showbase: Any,
        parameters: dict[str, Any],
        objPath1: str | None = None,
        objScale1: float | None = None,
        loadingString: str | None = None,
    ):
        super().__init__(showbase, parameters)
        path1 = str(parameters["object1"] if objPath1 is None else objPath1)
        scale1 = float(parameters["obj1Scale"] if objScale1 is None else objScale1)

        self.createTerrain()
        self.createSky()
        self.obj1 = self.getObjects(path1, scale1)
        self.setObjects(self.obj1)

    def setObjects(self, *objects: Any) -> None:
        temp_pos_list: list[tuple[float, float, float]] = []
        player_pos = self.parameters["playerInitPos"]
        rng = np.random.RandomState(0)
        spread = 50.0
        num_obj = max(1, int(self.parameters["numObj"]))
        offsets = (rng.rand(num_obj, 2) - 0.5) * spread

        for i in range(num_obj):
            x = float(player_pos[0]) + float(offsets[i, 0])
            y = float(player_pos[1]) + float(offsets[i, 1])
            z = float(self.parameters["obj1Z"])
            pos = (x, y, z)
            self.objectPosition = [pos]
            clone = objects[0].copyTo(self.sb.render) if hasattr(objects[0], "copyTo") else copy.copy(objects[0])
            self.tempObj = clone
            super().setObjects(self.tempObj)
            temp_pos_list.append(pos)

        self.parameters["mazePos"] = temp_pos_list
        self.objectPosition = list(temp_pos_list)
