"""Temporal odor packet-frequency (PF) sweep assay."""

from __future__ import annotations

from typing import Any

from classes.experiment import Experiment
from classes.stimulus import NextPreStimStartException, NextStimStartException, Stimulus


class Pf(Experiment):
    def __init__(
        self,
        showbase: Any,
        parameters: dict[str, Any],
        objPath1: str | None = None,
        objScale1: float | None = None,
        loadingString: str | None = None,
    ):
        super().__init__(showbase, parameters)
        self.createTerrain()
        self.createSky()
        self.stimulus = Stimulus(
            stimList=parameters["pfStimList"],
            nReps=int(parameters["pfNReps"]),
            preStimDur=float(parameters["pfPreStimDur"]),
            stimDur=float(parameters["pfStimDur"]),
            postStim=float(parameters.get("pfPostStim", 0.0)),
            postStimDur=float(parameters.get("pfPostStimDur", 60.0)),
            fps=int(parameters["fps"]),
            genTimeSeries=bool(parameters["pfGenTimeSeries"]),
            mode=str(parameters["pfMode"]),
        )
        self.loadOdour = True
        self.sb.overRidePf = True
        if parameters.get("useOdourMask", False):
            self.initField()

    def frameUpdateTask(self) -> None:
        if self.isFlying:
            try:
                self.sb.pf = self.stimulus.nextStimFrame()
            except IndexError:
                self.resetPosition()
            except NextStimStartException:
                self.sb.odour1.phase = 0
                self.sb.odour2.phase = 0
            except NextPreStimStartException:
                super().resetPosition()
        else:
            self.sb.pf = 0.0

    def startExperiment(self) -> None:
        self.sb.keyMap["closed"] = 1
        self.resetPosition()
        self.runNum = 1
        self.trial = 1
        self.prevStimState = -1
        self.sb.reset = False
        self.sb.decayTime = -1

    def resetPosition(self) -> tuple[float, ...] | None:
        res = super().resetPosition()
        self.runNum += 1
        self.stimulus.currentIndex = 0
        self.stimulus.currentFrame = 0
        self.stimulus.tsg()
        self.case = self.stimulus.currentIndex
        if self.parameters.get("useOdourMask", False):
            self.updateOdourField()
        return res

    def retryPosition(self) -> tuple[float, ...]:
        self.stimChange()
        self.stimulus.repeatCurrentStim()
        return self.newPos

    def prevStim(self) -> None:
        self.stimChange()
        self.stimulus.previousStim()

    def nextStim(self) -> None:
        self.stimChange()
        self.stimulus.nextStim()

    def currStim(self) -> None:
        self.retryPosition()

    def stimChange(self) -> None:
        super().resetPosition()
        self.trial -= 1
        self.sb.maxBoutDur = 0
        self.case = self.stimulus.currentIndex
