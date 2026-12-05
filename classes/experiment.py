"""Base behavioral experiment state machine (objects, trials, wind & odor quadrants)."""

from __future__ import annotations

from typing import Any

import numpy as np

from classes.environment import Object, Sky, Terrain
from classes.fieldGen import FieldGen, _load_field_image
from classes.player import Player
from helping import helper


class Experiment:
    """Base class inherited by all MultiMoVR behavioral paradigms (Lr, Circ, Gain, Maze, Pf)."""

    def __init__(self, showbase: Any, parameters: dict[str, Any]):
        self.sb = showbase
        self.parameters = parameters
        self.obj = Object(showbase)
        self.terrain = Terrain(showbase)
        self.sky = Sky(showbase)
        self.player = Player(showbase)
        self.objectPosition: list[tuple[float, float, float] | None] = [None, None]
        self.world: Any = None
        self.newPos = tuple(parameters["playerInitPos"])
        self.trial: int = 1
        self.tempObjUse: bool = False
        self.tempObj: Any = None
        self.runNum: int = 1
        self.case: int = 0
        self.isFlying: bool = True
        self.replay: bool = bool(parameters.get("replayWorld", False))
        self.loadOdour: bool = False
        self.idxArr: np.ndarray = np.arange(max(1, int(parameters.get("numObj", 4))))
        self.of: np.ndarray | None = None
        self.ofCase: dict[int, np.ndarray] | None = None
        self.omCase: dict[int, np.ndarray] | None = None
        self.wf: np.ndarray | None = None
        self.wfCase: dict[int, np.ndarray] | None = None

    def getObjects(self, objPath: str, objScale: float) -> Any:
        return self.obj.getObjects(objPath, objScale)

    def setObjects(self, *objects: Any) -> None:
        for idx, obj in enumerate(objects):
            pos = self.objectPosition[idx] if idx < len(self.objectPosition) else None
            self.obj.moveObjects(position=pos, obj=obj)
        self.updateObjPos(objects)

    def createTerrain(self) -> None:
        self.world = self.terrain.initTerrain()

    def createSky(self) -> None:
        self.sky.createSky()

    def resetPosition(self) -> tuple[float, ...] | None:
        if not self.replay:
            self.player.resetPos(self.newPos)
            self.trial += 1
            return self.newPos
        return None

    def retryPosition(self) -> tuple[float, ...]:
        self.player.resetPos(self.newPos)
        self.sb.boutFrame = 0
        return self.newPos

    def retryRun(self, newList: bool = False) -> None:
        self.trial = 1
        self.player.resetPos(self.newPos)

    def reachedDestination(self) -> bool:
        for pos in self.objectPosition:
            if self.player.reachedDestination(pos):
                return True
        return False

    def updateObjPos(self, objects: tuple[Any, ...]) -> None:
        while len(self.objectPosition) < len(objects):
            self.objectPosition.append(None)
        for idx, item in enumerate(objects):
            if item is None:
                self.objectPosition[idx] = None
            else:
                try:
                    p = item.getPos()
                    self.objectPosition[idx] = (float(p[0]), float(p[1]), float(p[2]))
                except AttributeError:
                    self.objectPosition[idx] = None

    def removeObj(self, objects: tuple[Any, ...]) -> None:
        if self.tempObjUse:
            try:
                if self.tempObj is not None:
                    self.tempObj.removeNode()
            except AttributeError:
                pass
            self.tempObjUse = False

        for item in objects:
            if item is not None:
                try:
                    item.detachNode()
                except AttributeError:
                    pass

    def startExperiment(self) -> None:
        self.trial = 1
        self.runNum = 1
        self.player.resetPos(self.newPos)

    def badFly(self) -> None:
        self.isFlying = False
        self.sb.maxBoutDur = 0

    def goodFly(self) -> None:
        self.isFlying = True
        self.sb.maxBoutDur = self.parameters["maxBoutDur"]
        self.retryPosition()

    def generateCase(self, trial: int, runNum: int, addArrNum: int = 0) -> tuple[int, int, int]:
        if not self.replay:
            try:
                case = int(self.idxArr[trial - 1])
                return case, trial, runNum
            except IndexError:
                trial = 1
                runNum += 1
                count = int(self.parameters.get("numObj", 4)) + addArrNum
                self.idxArr = helper.randIndexArray(count, bool(self.parameters.get("randPos", False)))
                case = int(self.idxArr[trial - 1])
                return case, trial, runNum
        return int(self.case), int(self.trial), int(self.runNum)

    def frameUpdateTask(self) -> None:
        pass

    def prevStim(self) -> None:
        pass

    def nextStim(self) -> None:
        pass

    def currStim(self) -> None:
        pass

    def initField(self) -> None:
        mfg = FieldGen()
        world_size = int(self.parameters.get("worldSize", 1025))
        x_o = max(1, world_size - 1)
        y_o = max(1, world_size - 1)

        if self.parameters.get("loadOdour", False):
            self.of = mfg.odourQuadField(
                world_size * 2,
                world_size * 2,
                oq=self.parameters.get("odourQuad", [0, "c", 0, "c"]),
                plot=bool(self.parameters.get("plotOdourQuad", False)),
                parameters=self.parameters,
            )
            self.ofCase = {
                0: self.of[x_o : 2 * x_o, y_o : 2 * y_o],
                1: self.of[0:x_o, y_o : 2 * y_o],
                2: self.of[0:x_o, 0:y_o],
                3: self.of[x_o : 2 * x_o, 0:y_o],
            }

            if self.parameters.get("useOdourMask", False):
                self.omCase = {
                    idx: np.rot90(
                        _load_field_image(
                            self.parameters.get(f"odour{idx + 1}Mask", ""),
                            target_shape=(x_o, y_o),
                        ),
                        3,
                    )
                    for idx in range(4)
                }
                self.sb.omCase = self.omCase
        else:
            self.of = None
            self.omCase = None
            self.ofCase = None

        if self.parameters.get("loadWind", False):
            self.wf = mfg.windField(
                world_size * 2,
                world_size * 2,
                wq=self.parameters.get("windQuad", [-3, -3, -2, -2]),
                plot=bool(self.parameters.get("plotOdourQuad", False)),
                wqo=self.parameters.get("windQuadOpen", [90, 90, 90, 90]),
            )
            self.wfCase = {
                0: self.wf[x_o : 2 * x_o, y_o : 2 * y_o],
                1: self.wf[0:x_o, y_o : 2 * y_o],
                2: self.wf[0:x_o, 0:y_o],
                3: self.wf[x_o : 2 * x_o, 0:y_o],
            }
        else:
            self.wf = None
            self.wfCase = None

    def updateOdourField(self) -> None:
        if self.parameters.get("loadOdour", False) and self.ofCase is not None:
            case_key = int(self.case) % 4
            if hasattr(self.sb, "odour1"):
                self.sb.odour1.of = self.ofCase[case_key]
            if hasattr(self.sb, "odour2"):
                self.sb.odour2.of = self.ofCase[case_key]
            if self.parameters.get("useOdourMask", False) and self.omCase is not None:
                if hasattr(self.sb, "odour1"):
                    self.sb.odour1.om = self.omCase[case_key]
                if hasattr(self.sb, "odour2"):
                    self.sb.odour2.om = self.omCase[case_key]

    def updateWindField(self) -> None:
        if self.parameters.get("loadWind", False) and self.wfCase is not None:
            case_key = int(self.case) % 4
            self.sb.windField = self.wfCase[case_key]
