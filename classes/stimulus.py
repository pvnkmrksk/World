"""Temporal stimulus sequence & trial-phase generator for MultiMoVR."""

from __future__ import annotations

from typing import Sequence

import numpy as np
import pandas as pd


class NextStimStartException(Exception):
    pass


class NextPreStimStartException(Exception):
    pass


class Stimulus:
    def __init__(
        self,
        stimList: Sequence[float] = (1, 2, 3, 4),
        nReps: int = 1,
        mode: str = "ordered",
        genTimeSeries: bool = False,
        preStim: float = 0,
        preStimDur: float = 0,
        stimDur: float = 1,
        postStim: float = 0,
        postStimDur: float = 10,
        fps: int = 165,
    ):
        self.stimList = self.stimListGen(np.asarray(stimList, dtype=float), int(nReps), mode)
        self.preStim = float(preStim)
        self.stimDur = float(stimDur)
        self.preStimDur = float(preStimDur)
        self.postStim = float(postStim)
        self.postStimDur = float(postStimDur)
        self.fps = int(fps)
        self.genTimeSeries = bool(genTimeSeries)

        self.currentIndex: int = 0
        self.currentFrame: int = 0
        self.stimState: float = -1.0
        self.prevStimState: float | None = None
        self.timeSeries: np.ndarray | None = None
        self.timeSeriesState: np.ndarray | None = None
        self.tsg()

    def stimDfGen(self) -> pd.DataFrame:
        self.stimDf = pd.DataFrame(columns=["trial", "stimList", "timeSeries"])
        return self.stimDf

    def tsg(self) -> None:
        self.timeSeries, self.timeSeriesState = self.timeSeriesGen(
            self.preStim,
            self.currentStim(),
            self.preStimDur,
            self.stimDur,
            self.postStim,
            self.postStimDur,
            self.fps,
            self.genTimeSeries,
        )

    def stimListGen(self, stimList: np.ndarray, nReps: int, mode: str) -> np.ndarray:
        base = np.array(stimList, copy=True)
        if mode == "randomRep":
            chunks = []
            for _ in range(max(1, nReps)):
                shuffled = np.array(base, copy=True)
                np.random.shuffle(shuffled)
                chunks.append(shuffled)
            return np.concatenate(chunks) if chunks else base
        return np.tile(base, max(1, nReps))

    def timeSeriesGen(
        self,
        preStim: float,
        stim: float,
        preStimDur: float,
        stimDur: float,
        postStim: float,
        postStimDur: float,
        fps: int,
        genTimeSeries: bool,
    ) -> tuple[np.ndarray | None, np.ndarray | None]:
        if not genTimeSeries:
            return None, None

        self.currentFrame = 0
        ps = np.tile(preStim, int(preStimDur * fps))
        # Brief 55 ms double-whammy onset pulse preserved from original protocol
        ps_whammy = np.append(ps, np.tile(20.0, int(fps * 0.055)))
        ts = np.append(ps_whammy, np.tile(stim, int(stimDur * fps)))
        ts = np.append(ts, np.tile(postStim, int(postStimDur * fps)))

        ts_state = np.concatenate(
            [
                np.tile(-1.0, len(ps_whammy)),
                np.tile(float(stim), int(stimDur * fps)),
                np.tile(-2.0, int(postStimDur * fps)),
            ]
        )
        return ts, ts_state

    def nextStim(self) -> float:
        self.currentIndex += 1
        self.tsg()
        return self.currentStim()

    def currentStim(self) -> float:
        return float(self.stimList[self.currentIndex])

    def previousStim(self) -> float | None:
        self.currentIndex = max(0, self.currentIndex - 1)
        try:
            self.tsg()
        except IndexError:
            return None
        return self.currentStim()

    def repeatCurrentStim(self) -> float:
        self.tsg()
        return self.currentStim()

    def restartStim(self) -> float:
        self.currentIndex = 0
        self.tsg()
        return self.currentStim()

    def nextStimFrame(self) -> float | None:
        if not self.genTimeSeries or self.timeSeries is None or self.timeSeriesState is None:
            return None

        try:
            cf = float(self.timeSeries[self.currentFrame])
            self.stimState = float(self.timeSeriesState[self.currentFrame])

            if self.prevStimState != -1.0 and self.stimState == -1.0:
                self.prevStimState = self.stimState
                self.currentFrame += 1
                raise NextPreStimStartException

            if self.prevStimState == -1.0 and self.stimState != -1.0:
                self.prevStimState = self.stimState
                self.currentFrame += 1
                raise NextStimStartException

            self.prevStimState = self.stimState
            self.currentFrame += 1
        except IndexError:
            self.nextStim()
            cf = float(self.timeSeries[self.currentFrame])

        return cf
