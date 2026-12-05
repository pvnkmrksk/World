"""Backwards-compatible import hub with zero ROS, Qt, or hardware side effects."""

from __future__ import annotations

from helping.libsOnly import *  # noqa: F401,F403
from helping import helper
from helping.config import load_parameters

from direct.gui.OnscreenImage import OnscreenImage
from direct.gui.OnscreenText import OnscreenText
from direct.showbase.ShowBase import ShowBase
from direct.task import Task
from panda3d.core import (
    AmbientLight,
    Camera,
    ClockObject,
    CompassEffect,
    DirectionalLight,
    Fog,
    NodePath,
    PerspectiveLens,
    Shader,
    TextNode,
    TextureStage,
    Vec3,
    Vec4,
    WindowProperties,
    loadPrcFileData,
)


class ParamCache:
    """Preserves replay/recording overrides while loading archived run parameters."""

    def __init__(self, parameters: dict):
        self.parameters = parameters
        self.paramDump()

    def paramDump(self) -> None:
        self.replay = self.parameters.get("replayWorld", False)
        self.scale = self.parameters.get("captureScale", 1.0)
        self.start = self.parameters.get("captureStart", 0)
        self.increment = self.parameters.get("playbackIncrement", 1)
        self.record = self.parameters.get("frameRecord", False)
        self.recordPath = self.parameters.get("frameRecordPath", "frames/session/frame")

    def paramLoad(self, parameters: dict) -> dict:
        parameters["frameRecord"] = self.record
        parameters["replayWorld"] = self.replay
        parameters["captureScale"] = self.scale
        parameters["captureStart"] = self.start
        parameters["playbackIncrement"] = self.increment
        parameters["frameRecordPath"] = self.recordPath
        return parameters
