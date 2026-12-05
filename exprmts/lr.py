"""Left-Right 2-choice, visual parallax ('ang'), and 4-quadrant multimodal wind/odor assay."""

from __future__ import annotations

import copy
from typing import Any

from panda3d.core import CullFaceAttrib

from classes.experiment import Experiment
from helping import helper


class Lr(Experiment):
    def __init__(
        self,
        showbase: Any,
        parameters: dict[str, Any],
        objPath1: str | None = None,
        objPath2: str | None = None,
        objScale1: float | None = None,
        objScale2: float | None = None,
        loadingString: str | None = None,
    ):
        super().__init__(showbase, parameters)
        path1 = str(parameters["object1"] if objPath1 is None else objPath1)
        path2 = str(parameters["object2"] if objPath2 is None else objPath2)
        scale1 = float(parameters["obj1Scale"] if objScale1 is None else objScale1)
        scale2 = float(parameters["obj2Scale"] if objScale2 is None else objScale2)
        ls = str(parameters["loadingString"] if loadingString is None else loadingString).strip()
        if ls.lower() == "lr":
            ls = "11"

        n_cases = max(1, len(parameters.get("odourQuad", [0, "c", 0, "c"])))
        self.idxArr = helper.randIndexArray(n_cases, bool(parameters["randPos"]))
        self.createTerrain()
        self.createSky()
        self.loadingString = ls

        if ls == "ang":
            self.obj1 = self.getObjects(path1, scale1)
            self.obj2 = self.getObjects(path2, scale2)
        else:
            self.obj1 = self.getObjects(path1, scale1) if ls[0] == "1" else None
            self.obj2 = self.getObjects(path2, scale2) if ls[1] == "1" else None

        self.initField()
        self.setObjects(self.obj1, self.obj2)

    def setObjects(self, *objects: Any) -> None:
        self.case, self.trial, self.runNum = self.generateCase(self.trial, self.runNum)
        pos_l = tuple(self.parameters["posL"])
        pos_r = tuple(self.parameters["posR"])
        self.pos1 = (float(pos_l[0]), float(pos_l[1]), float(pos_l[2]) if len(pos_l) > 2 else 0.0)
        self.pos2 = (float(pos_r[0]), float(pos_r[1]), float(pos_r[2]) if len(pos_r) > 2 else 0.0)

        self.removeObj(objects)
        self.tempObjUse = True

        if self.loadingString != "ang":
            self.objectPosition = [self.pos1, self.pos2]
            if self.case == 0:
                self.tempObj = self.mirrorFlip(objects[0])
                super().setObjects(objects[0], self.tempObj)
            elif self.case == 1:
                self.tempObj = self.mirrorFlip(objects[0])
                super().setObjects(objects[1], self.tempObj)
            elif self.case == 2:
                self.tempObj = self.mirrorFlip(objects[1])
                super().setObjects(objects[0], self.tempObj)
            elif self.case == 3:
                self.tempObj = self.mirrorFlip(objects[1])
                super().setObjects(objects[1], self.tempObj)
            else:
                self.tempObj = self.mirrorFlip(objects[1])
                super().setObjects(objects[0], self.tempObj)
        else:
            start_pos = self.parameters["playerInitPos"]
            pos1_flip = self.angPosFlip(self.pos1, start_pos)
            pos2_flip = self.angPosFlip(self.pos2, start_pos)

            if self.case == 0:
                self.objectPosition = [self.pos1, pos1_flip]
                self.tempObj = self.mirrorFlip(objects[0])
                super().setObjects(objects[0], self.tempObj)
            elif self.case == 1:
                self.objectPosition = [pos2_flip, pos1_flip]
                self.tempObj = self.mirrorFlip(objects[0])
                super().setObjects(objects[1], self.tempObj)
            elif self.case == 2:
                self.objectPosition = [self.pos1, self.pos2]
                self.tempObj = self.mirrorFlip(objects[1])
                super().setObjects(objects[0], self.tempObj)
            else:
                self.objectPosition = [pos2_flip, self.pos2]
                self.tempObj = self.mirrorFlip(objects[1])
                super().setObjects(objects[1], self.tempObj)

    @staticmethod
    def angPosFlip(pos: tuple[float, float, float], start: Any) -> tuple[float, float, float]:
        xoff = float(pos[0]) - float(start[0])
        return (float(pos[0]) - 2.0 * xoff, float(pos[1]), float(pos[2]))

    @staticmethod
    def mirrorFlip(obj: Any) -> Any:
        if obj is None:
            return None
        # copyTo creates an independent Panda3D scene-graph node copy so scaling/detaching is clean
        temp_obj = obj.copyTo(obj.getParent()) if hasattr(obj, "copyTo") and not obj.getParent().isEmpty() else copy.copy(obj)
        try:
            sc = obj.getScale()
            temp_obj.setScale(-1.0 * float(sc[0]), float(sc[1]), float(sc[2]))
            temp_obj.setAttrib(CullFaceAttrib.makeReverse())
        except AttributeError:
            pass
        return temp_obj

    def resetPosition(self) -> tuple[float, ...] | None:
        res = super().resetPosition()
        self.setObjects(self.obj1, self.obj2)
        self.updateOdourField()
        self.updateWindField()
        return res

    def startExperiment(self) -> None:
        super().startExperiment()
        n_cases = max(1, len(self.parameters.get("odourQuad", [0, "c", 0, "c"])))
        self.idxArr = helper.randIndexArray(n_cases, bool(self.parameters["randPos"]))
        self.setObjects(self.obj1, self.obj2)

    def retryRun(self, newList: bool = False) -> None:
        if newList:
            n_cases = max(1, len(self.parameters.get("odourQuad", [0, "c", 0, "c"])))
            self.idxArr = helper.randIndexArray(n_cases, bool(self.parameters["randPos"]))
        super().retryRun()
        self.setObjects(self.obj1, self.obj2)
