"""Closed-loop gain sweep assay: steps feedback gain across [1, 2, 4, 8, 16, 32]."""

from __future__ import annotations

from typing import Any

from classes.experiment import Experiment
from classes.stimulus import Stimulus


class Gain(Experiment):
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

        self.stimGain = Stimulus(stimList=[1, 2, 4, 8, 16, 32])
        self.sb.gain = float(self.stimGain.stimList[self.trial - 1])

        self.createTerrain()
        self.createSky()
        self.obj1 = self.getObjects(path1, scale1)
        self.obj1.setShaderAuto()
        p_init = parameters["playerInitPos"]
        self.objectPosition = [
            (
                float(p_init[0]),
                float(p_init[1]) + float(parameters["radius"]),
                float(parameters["obj1Z"]),
            )
        ]
        self.setObjects(self.obj1)

    def resetPosition(self) -> tuple[float, ...] | None:
        res = super().resetPosition()
        try:
            self.sb.gain = float(self.stimGain.stimList[self.trial - 1])
        except IndexError:
            self.sb.stopBag()
            self.sb.gain = float(self.parameters["gain"])
        return res

    def startExperiment(self) -> None:
        super().startExperiment()
        self.sb.gain = float(self.stimGain.stimList[0])
