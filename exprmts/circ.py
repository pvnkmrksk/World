"""Circular visual assay: places an object around a circle of radius R plus 1 null control."""

from __future__ import annotations

import math
from typing import Any

from classes.experiment import Experiment
from helping import helper


class Circ(Experiment):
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

        self.idxArr = helper.randIndexArray(
            int(parameters["numObj"]) + 1, bool(parameters["randPos"])
        )
        self.createTerrain()
        self.createSky()
        self.obj1 = self.getObjects(path1, scale1)
        self.setObjects(self.obj1)

    def setObjects(self, *objects: Any) -> None:
        self.case, self.trial, self.runNum = self.generateCase(
            self.trial, self.runNum, addArrNum=1
        )

        if self.case == int(max(self.idxArr)):  # Negative control (empty arena)
            self.removeObj(objects)
            self.objectPosition = [None]
        else:
            radius = float(self.parameters["radius"])
            num_obj = max(1, int(self.parameters["numObj"]))
            theta = 360.0 / num_obj
            phi = float(self.parameters["phi"])
            player_pos = self.parameters["playerInitPos"]

            x = float(player_pos[0]) + math.sin(math.radians(theta * self.case + phi)) * radius
            y = float(player_pos[1]) + math.cos(math.radians(theta * self.case + phi)) * radius
            z = float(self.parameters["obj1Z"])
            self.objectPosition = [(x, y, z)]

        super().setObjects(objects[0])

    def resetPosition(self) -> tuple[float, ...] | None:
        res = super().resetPosition()
        self.setObjects(self.obj1)
        return res

    def startExperiment(self) -> None:
        super().startExperiment()
        self.idxArr = helper.randIndexArray(
            int(self.parameters["numObj"]) + 1, bool(self.parameters["randPos"])
        )
        self.setObjects(self.obj1)

    def retryRun(self, newList: bool = False) -> None:
        if newList:
            self.idxArr = helper.randIndexArray(
                int(self.parameters["numObj"]) + 1, bool(self.parameters["randPos"])
            )
        super().retryRun()
        self.setObjects(self.obj1)
