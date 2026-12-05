#!/usr/bin/env python3
"""MultiMoVR 3D Panda3D simulation core (MyApp) — modernized for Python 3 & Rekkefly."""

from __future__ import annotations

import math
import random
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np
from direct.gui.OnscreenText import OnscreenText
from direct.showbase.ShowBase import ShowBase
from direct.task import Task
from panda3d.core import (
    Camera,
    ClockObject,
    Filename,
    NodePath,
    PerspectiveLens,
    TextNode,
    Vec3,
    WindowProperties,
    loadPrcFileData,
)

from classes.assets import AssetResolver, safe_cache_bam_path
from classes.backends.hardware import HardwareManager
from classes.backends.telemetry import TelemetryPublisher
from classes.backends.tracker import TrackerSample, WingTracker
from classes.bagControl import BagControl
from classes.exceptionHandlers import ExceptionHandlers
from classes.fieldGen import FieldGen
from classes.tunnel import OdourTunnel, WindTunnel
from helping import helper
from helping.config import load_parameters


def resolve_experiment_class(loading_string: str) -> tuple[type, str]:
    """Return ``(ExperimentSubclass, canonical_mode)`` for ``loading_string``."""
    ls = str(loading_string).strip()
    if ls == "circ":
        from exprmts.circ import Circ

        return Circ, "circ"
    if (helper.isInt(ls) and len(ls) == 2) or ls in ("ang", "lr", "LR"):
        from exprmts.lr import Lr

        return Lr, "lr"
    if ls == "gain":
        from exprmts.gain import Gain

        return Gain, "gain"
    if ls == "maze":
        from exprmts.maze import Maze

        return Maze, "maze"
    if ls == "pf":
        from exprmts.pf import Pf

        return Pf, "pf"
    raise ValueError(f"Unknown experiment loadingString: {loading_string!r}")


# Backwards-compatible lazy helper object (zero side effects on import!)
e = ExceptionHandlers({})


class MyApp(ShowBase):
    """MultiMoVR 3D virtual reality arena engine."""

    def __init__(
        self,
        parameters: dict[str, Any] | None = None,
        *,
        headless: bool = False,
        max_frames: int | None = None,
        screenshot_path: str | Path | None = None,
    ):
        self.headless = bool(headless)
        self.max_frames = int(max_frames) if max_frames is not None else None
        self.screenshot_path = Path(screenshot_path) if screenshot_path is not None else None
        self._cleaned_up = False

        raw_params = dict(parameters) if parameters is not None else load_parameters()
        for item in raw_params.get("toTuplify", []):
            if item in raw_params and isinstance(raw_params[item], list):
                raw_params[item] = tuple(raw_params[item])

        self.parameters = raw_params
        self.exception_handler = ExceptionHandlers(self.parameters)

        self.df = None
        self.dfPosHpr = None
        if self.parameters.get("replayWorld", False):
            self.parameters, self.df, self.dfPosHpr = self.exception_handler.exceptionReplay()

        exp_cls, self.ls_mode = resolve_experiment_class(str(self.parameters["loadingString"]))

        # Determine display mode & ergonomic window dimensions before ShowBase.__init__
        display_mode = str(self.parameters.get("displayMode", "single")).strip().lower()
        if self.parameters.get("humanDisplay", False) and display_mode == "rig":
            display_mode = "single"
        if display_mode not in ("single", "panoramic", "rig"):
            display_mode = "single"
        self.display_mode = display_mode

        if not self.parameters.get("replayWorld", False):
            self.parameters["captureScale"] = 1.0
        cap_scale = max(0.1, float(self.parameters.get("captureScale", 1.0)))

        cfg_w = int(self.parameters.get("windowWidth", 1280))
        cfg_h = int(self.parameters.get("windowHeight", 720))
        if self.display_mode == "single" and cfg_w > 2560:
            win_w, win_h = 1280, 720
        elif self.display_mode == "panoramic" and cfg_w > 2560:
            win_w, win_h = 1536, 512
        else:
            win_w = max(320, int(cfg_w / cap_scale))
            win_h = max(240, int(cfg_h / cap_scale))

        if self.headless:
            loadPrcFileData("", "window-type offscreen")
            loadPrcFileData("", "framebuffer-hardware #f")
            loadPrcFileData("", "aux-display p3headlessgl")
            loadPrcFileData("", "aux-display p3tinydisplay")
            loadPrcFileData("", "audio-library-name null")
        loadPrcFileData("", f"win-size {win_w} {win_h}")
        loadPrcFileData("", "want-pstats false")
        loadPrcFileData("", "notify-level-util error")
        loadPrcFileData("", "notify-level-gobj error")

        super().__init__()

        self.asset_resolver = AssetResolver(self)
        if not self.headless:
            show_fps_meter = not bool(self.parameters.get("frameRecord", False))
            self.setFrameRateMeter(show_fps_meter)

        self.initParams()
        self.ex = exp_cls(self, self.parameters, loadingString=self.parameters["loadingString"])

        self.initInput()
        self.initOutput()
        self.initSky()
        self.initHardware()
        self.initFeedback()
        self.initHud()
        self.ex.updateOdourField()

        # In autonomous virtual_fly mode, engage closed-loop heading + cruising speed automatically
        if self.tracker.mode == "virtual_fly" and not self.parameters.get("replayWorld", False):
            self.keyMap["closed"] = 1
            self.closedMemory = 1
            if self.speed == 0.0:
                self.speed = max(0.5, float(self.parameters.get("maxSpeed", 1.0)))
                self.speedMemory = self.speed
            self.decayTime = -1

        self.taskMgr.add(self.updateTask, "update")

    def initParams(self) -> None:
        p = self.parameters
        if p.get("lockFps", True) and not self.headless:
            self.fpsLimit(float(p.get("fps", 165)))

        if p.get("frameRecord", False) and not self.headless:
            rec_path = Path(p.get("frameRecordPath", "frames/session/frame"))
            rec_path.parent.mkdir(parents=True, exist_ok=True)
            self.record(
                pth=str(rec_path),
                dur=float(p.get("recordDur", 10.0)),
                fps=int(p.get("recordFps", 30)),
            )

        offset = ((int(p["worldSize"]) - 1) / 2.0) + 1.0
        p["offset"] = offset
        init_pos = tuple(p["playerInitPos"])
        p["initPosList"] = [
            (init_pos[0] + offset, init_pos[1] + offset, init_pos[2]),
            (init_pos[0], init_pos[1] + offset, init_pos[2]),
            init_pos,
            (init_pos[0] + offset, init_pos[1], init_pos[2]),
        ]

        self.gain: float = float(p["gain"])
        self.servoAngle: int = 90
        ser_port = str(p.get("serPort") or "USB").strip()
        p["serPort"] = ser_port if ser_port else None

        self.quadrantIndex: int = 2
        self.valve1State: int = 0
        self.valve2State: int = 0
        self.valve3State: int = 0
        self.trial: int = 1
        self.reset: bool = False
        self.bagRecordingState: bool = False
        self.decayTime: int = -1
        self.maxBoutDur: float = float(p["maxBoutDur"])
        self.boutFrame: int = 0
        self.lastResetTime: datetime = datetime.now()
        self.replayFrame: int = int(p.get("captureStart", 0))
        self.frame: int = 0
        self.wbad: float = 0.0
        self.wbas: float = 0.0
        self.leftWing: float = 0.0
        self.rightWing: float = 0.0
        self.lastTrackerSample = TrackerSample()

        self.quadSet: set[int] = set(range(0, 4))
        self.quadSetCopy: set[int] = self.quadSet.copy()
        self.packetDur: float = float(p["packetDur"])
        self.headingMod: float = 0.0
        self.headingResponseMod: float = 0.0

        self.stim: float = 0.0
        self.prevStim: float = 0.0
        self.imposedCurrentH: float = 0.0
        self.prevH: float = float(p["playerInitH"])
        self.currentImposeResponse: float = 0.0
        self.prevImposeResponse: float = 0.0
        self.compensation: float = 0.0
        self.bin: int = 60
        self.imposeResponseArr = np.zeros(self.bin, dtype=float)

        self.phase: int = 0
        self.valve1Port: int = 97
        self.valve2Port: int = 98
        self.speed: float = float(p.get("speed", 0.0))
        self.speedMemory: float = self.speed
        self.closedMemory: int = 0
        self.slip: float = 0.0
        self.groundSpeed: float = 0.0

        self.pf: float | None = None
        self.overRidePf: bool = False
        self.openSlip: bool = True
        self.openWind: bool = True
        self.openServo: bool = True

        self.patchx = self.patchy = self.patchl = self.patchw = 0.5
        self.patchIncrement: float = 0.001
        self.windDir: float = 90.0
        self.windSpeed: float = float(p.get("windSpeed", 0.3))

        self.prevPos = Vec3(float(init_pos[0]), float(init_pos[1]), float(init_pos[2]))
        if self.ls_mode == "pf":
            self.maxBoutDur = 0.0

    def initInput(self) -> None:
        self.keyboardSetup()

        if self.parameters.get("replayWorld", False) and self.df is not None:
            self.replayKeyboardSetup()
            self.replayResetList = list(np.where(self.df["trajectory__reset"] == 1)[0])
            self.replayCurrentStim = 0
            self.replayX = 1
            self.replayPause = False

        if self.parameters.get("imposeStimulus", False):
            self.stimList = self.imposeStimulusListGen()
            self.parameters["stimList"] = self.stimList
        else:
            self.stimList = None

    def initOutput(self) -> None:
        if self.parameters.get("loadWorld", True):
            self.playerLoader()

    def initSky(self) -> None:
        self.cameraLeft: NodePath | None = None
        self.cameraCenter: NodePath | None = None
        self.cameraRight: NodePath | None = None

        if self.display_mode in ("panoramic", "rig"):
            self.initDisplayRegion()
            if self.ex.sky.skysphere is not None and self.cameraCenter is not None:
                self.ex.sky.skysphere.reparentTo(self.cameraCenter)
        else:
            # Single-screen human display mode: configure primary camera cleanly
            if self.camLens is not None:
                self.camLens.setFov(95, 62)
                self.camLens.setNear(0.05)
                self.camLens.setFar(max(1000.0, float(self.parameters.get("maxDistance", 9999))))
            if self.ex.sky.skysphere is not None and self.camera is not None:
                self.ex.sky.skysphere.reparentTo(self.camera)

        if self.win is not None and hasattr(self.win, "requestProperties"):
            try:
                props = WindowProperties()
                props.setTitle(f"MultiMoVR — {self.parameters.get('loadingString', 'VR')}")
                self.win.requestProperties(props)
            except Exception:
                pass

    def initHardware(self) -> None:
        hw_mode = str(self.parameters.get("hardwareMode", "auto"))
        self.baud = 115200
        self.hw_manager = HardwareManager(
            baud=self.baud,
            ser_port=self.parameters.get("serPort"),
            hardware_mode=hw_mode,
        )
        self.valve1 = self.hw_manager.valve1
        self.valve2 = self.hw_manager.valve2
        self.valve3 = self.hw_manager.valve3
        self.servo1 = self.hw_manager.servo1

        if self.hw_manager.is_physical:
            time.sleep(1.5)
        self.servo1.move(90)

        my_field_gen = FieldGen()
        self.windField = my_field_gen.windField(
            width=int(self.parameters["worldSize"]),
            height=int(self.parameters["worldSize"]),
            wq=self.parameters.get("windQuad", [-3, -3, -2, -2]),
            wqo=self.parameters.get("windQuadOpen", [90, 90, 90, 90]),
        )
        self.windTunnel = WindTunnel(self.servo1, self.player)

        self.beep = self.asset_resolver.load_beep_sfx(str(self.parameters.get("beepPath", "models/sounds/beep.wav")))
        self.beep.setLoop(True)
        self.beep.play()
        self.beep.setVolume(0.0)

        self.ex.updateWindField()
        self.odourField = self.ex.of
        self.odour1 = OdourTunnel(odourField=self.odourField, player=self.player, parameters=self.parameters)
        self.odour2 = OdourTunnel(odourField=self.odourField, player=self.player, parameters=self.parameters)

    def initFeedback(self) -> None:
        p = self.parameters
        tracker_mode = str(p.get("trackerMode", "auto"))
        self.tracker = WingTracker(
            mode=tracker_mode,
            host=str(p.get("rekkeflyHost", "127.0.0.1")),
            udp_port=int(p.get("rekkeflyUdpPort", 5601)),
            zmq_port=int(p.get("rekkeflyZmqPort", 9871)),
            dc_offset=float(p.get("DCoffset", 0.0)),
        )
        self.tracker.start()

        self.telemetry = TelemetryPublisher(
            host="127.0.0.1",
            port=int(p.get("telemetryPort", 5615)),
            enabled=bool(p.get("telemetryEnabled", True)),
            ros_enabled=(tracker_mode == "ros_kinefly"),
        )

    def initHud(self) -> None:
        self.hud_visible: bool = bool(self.parameters.get("showHud", True))
        self.hud_text: OnscreenText | None = None
        top_left = getattr(self, "a2dTopLeft", None)
        if top_left is not None:
            parent_np = top_left
            hud_pos = (0.05, -0.08)
        elif self.aspect2d is not None:
            parent_np = self.aspect2d
            aspect = float(self.getAspectRatio() or 1.777)
            hud_pos = (-max(1.0, aspect) + 0.05, 0.90)
        else:
            parent_np = None
            hud_pos = (-1.68, 0.90)

        if parent_np is not None:
            self.hud_text = OnscreenText(
                text="",
                pos=hud_pos,
                scale=0.040,
                fg=(0.94, 0.97, 0.95, 0.95),
                bg=(0.06, 0.10, 0.12, 0.62),
                align=TextNode.ALeft,
                mayChange=True,
                parent=parent_np,
            )
            if not self.hud_visible:
                self.hud_text.hide()

    def toggleHud(self) -> None:
        self.hud_visible = not self.hud_visible
        if self.hud_text is not None:
            if self.hud_visible:
                self.hud_text.show()
            else:
                self.hud_text.hide()

    def updateHud(self) -> None:
        if not self.hud_visible or self.hud_text is None:
            return
        pos = self.player.getPos()
        hpr = self.player.getHpr()
        closed_lbl = "CLOSED" if self.keyMap["closed"] else "OPEN"
        rec_lbl = " [REC]" if self.bagRecordingState else ""
        trk = self.lastTrackerSample
        trk_lbl = f"{trk.source} ({trk.fps:.0f} Hz)" if trk.connected else f"{self.tracker.mode} (idle)"
        odor_on = "ON" if (self.valve1State or self.valve2State) else "off"
        txt = (
            f"MultiMoVR [{self.parameters.get('loadingString')}] {closed_lbl}{rec_lbl}  |  Tracker: {trk_lbl}\n"
            f"Pos: ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.2f}) m   Heading: {hpr[0]:.1f} deg   "
            f"Speed: {self.speed:.2f} m/s   Gain: {self.gain:.1f}\n"
            f"WBAD: {self.wbad:+.3f} rad   WBAS: {self.wbas:.2f} rad   "
            f"Wind: {self.servoAngle:3d} deg   Odor: {odor_on} ({self.odour1.pf:.2f} Hz)   "
            f"Run {self.ex.runNum} Trial {self.ex.trial} Case {self.ex.case}"
        )
        self.hud_text.setText(txt)

    def replayKeyboardSetup(self) -> None:
        self.replayKeyMap = {
            "pause": 0,
            "play": 0,
            "prevStim": 0,
            "nextStim": 0,
            "prevFrame": 0,
            "nextFrame": 0,
            "stepBack1x": 0,
            "stepFwd1x": 0,
            "stepBack4x": 0,
            "stepFwd4x": 0,
            "stepBack16x": 0,
            "stepFwd16x": 0,
            "x-up": 0,
            "x-down": 0,
        }
        self.accept("p", self.replaySetKey, ["play", 1])
        self.accept("o", self.replaySetKey, ["pause", 1])
        self.accept("b", self.replaySetKey, ["prevStim", 1])
        self.accept("n", self.replaySetKey, ["nextStim", 1])
        self.accept("[", self.replaySetKey, ["prevFrame", 1])
        self.accept("]", self.replaySetKey, ["nextFrame", 1])
        self.accept("q", self.replaySetKey, ["stepBack16x", 1])
        self.accept("w", self.replaySetKey, ["stepFwd16x", 1])
        self.accept("a", self.replaySetKey, ["stepBack4x", 1])
        self.accept("s", self.replaySetKey, ["stepFwd4x", 1])
        self.accept("z", self.replaySetKey, ["stepBack1x", 1])
        self.accept("x", self.replaySetKey, ["stepFwd1x", 1])
        self.accept("r", self.replaySetKey, ["x-down", 1])
        self.accept("r-up", self.replaySetKey, ["x-down", 0])
        self.accept("t", self.replaySetKey, ["x-up", 1])
        self.accept("t-up", self.replaySetKey, ["x-up", 0])

    def keyboardSetup(self) -> None:
        self.keyMap = {
            "left": 0,
            "right": 0,
            "climb": 0,
            "fall": 0,
            "accelerate": 0,
            "decelerate": 0,
            "accelerateWind": 0,
            "decelerateWind": 0,
            "handBrake": 0,
            "strafeL": 0,
            "strafeR": 0,
            "closed": 0,
            "thrust": 0,
            "gain-up": 0,
            "gain-down": 0,
            "lrGain-up": 0,
            "lrGain-down": 0,
            "init": 0,
            "packetDur-up": 0,
            "packetDur-down": 0,
            "newTopSpeed": 0,
            "clf": 0,
            "saveFig": 0,
            "startBag": 0,
            "stopBag": 0,
            "a-down": 0,
            "a-up": 0,
            "b-down": 0,
            "b-up": 0,
            "c-down": 0,
            "c-up": 0,
            "d-down": 0,
            "d-up": 0,
            "resetPos": 0,
            "human": 0,
            "hRight": 0,
            "DCoffset-up": 0,
            "DCoffset-down": 0,
            "valve1-on": 0,
            "valve1-off": 0,
            "valve2-on": 0,
            "valve2-off": 0,
            "startEx": 0,
            "fullSpeed": 0,
            "badFly": 0,
            "goodFly": 0,
            "prevStim": 0,
            "nextStim": 0,
            "currStim": 0,
            "resetArduino": 0,
        }

        self.accept("escape", self.winClose)
        self.accept("tab", self.toggleHud)
        self.accept("shift-h", self.toggleHud)

        self.accept("q", self.setKey, ["climb", 1])
        self.accept("q-up", self.setKey, ["climb", 0])
        self.accept("a", self.setKey, ["fall", 1])
        self.accept("a-up", self.setKey, ["fall", 0])
        self.accept("arrow_left", self.setKey, ["left", 1])
        self.accept("arrow_left-up", self.setKey, ["left", 0])
        self.accept("arrow_right", self.setKey, ["right", 1])
        self.accept("arrow_right-up", self.setKey, ["right", 0])
        self.accept("arrow_down", self.setKey, ["decelerate", 1])
        self.accept("arrow_down-up", self.setKey, ["decelerate", 0])
        self.accept("arrow_up", self.setKey, ["accelerate", 1])
        self.accept("arrow_up-up", self.setKey, ["accelerate", 0])

        self.accept("control-arrow_down", self.setKey, ["decelerateWind", 1])
        self.accept("control-arrow_down-up", self.setKey, ["decelerateWind", 0])
        self.accept("control-arrow_up", self.setKey, ["accelerateWind", 1])
        self.accept("control-arrow_up-up", self.setKey, ["accelerateWind", 0])

        self.accept("o", self.setKey, ["closed", 0])
        self.accept("p", self.setKey, ["closed", 1])
        self.accept("k", self.setKey, ["thrust", 0])
        self.accept("l", self.setKey, ["thrust", 1])
        self.accept("r", self.setKey, ["strafeL", 1])
        self.accept("r-up", self.setKey, ["strafeL", 0])
        self.accept("t", self.setKey, ["strafeR", 1])
        self.accept("t-up", self.setKey, ["strafeR", 0])

        self.accept("s", self.setKey, ["handBrake", 1])
        self.accept("s-up", self.setKey, ["handBrake", 0])
        self.accept("i", self.setKey, ["init", 1])
        self.accept("i-up", self.setKey, ["init", 0])
        self.accept("u", self.setKey, ["gain-up", 1])
        self.accept("u-up", self.setKey, ["gain-up", 0])
        self.accept("y", self.setKey, ["gain-down", 1])
        self.accept("y-up", self.setKey, ["gain-down", 0])
        self.accept("[", self.setKey, ["packetDur-down", 1])
        self.accept("[-up", self.setKey, ["packetDur-down", 0])
        self.accept("]", self.setKey, ["packetDur-up", 1])
        self.accept("]-up", self.setKey, ["packetDur-up", 0])
        self.accept("w", self.setKey, ["saveFig", 1])
        self.accept("w-up", self.setKey, ["saveFig", 0])
        self.accept("e-up", self.setKey, ["startBag", 1])
        self.accept("d-up", self.setKey, ["stopBag", 1])
        self.accept("0-up", self.setKey, ["resetPos", 1])

        self.accept("1", self.setKey, ["a-down", 1])
        self.accept("1-up", self.setKey, ["a-down", 0])
        self.accept("2", self.setKey, ["a-up", 1])
        self.accept("2-up", self.setKey, ["a-up", 0])
        self.accept("3", self.setKey, ["b-down", 1])
        self.accept("3-up", self.setKey, ["b-down", 0])
        self.accept("4", self.setKey, ["b-up", 1])
        self.accept("4-up", self.setKey, ["b-up", 0])

        self.accept("5", self.setKey, ["c-down", 5])
        self.accept("5-up", self.setKey, ["c-down", 0])
        self.accept("6", self.setKey, ["c-up", 5])
        self.accept("6-up", self.setKey, ["c-up", 0])
        self.accept("7", self.setKey, ["d-down", 5])
        self.accept("7-up", self.setKey, ["d-down", 0])
        self.accept("8", self.setKey, ["d-up", 5])
        self.accept("8-up", self.setKey, ["d-up", 0])

        self.accept("h", self.setKey, ["DCoffset-down", 1])
        self.accept("h-up", self.setKey, ["DCoffset-down", 0])
        self.accept("j", self.setKey, ["DCoffset-up", 1])
        self.accept("j-up", self.setKey, ["DCoffset-up", 0])
        self.accept("v", self.setKey, ["valve2-on", 1])
        self.accept("v-up", self.setKey, ["valve2-on", 0])
        self.accept("c", self.setKey, ["valve2-off", 1])
        self.accept("c-up", self.setKey, ["valve2-off", 0])
        self.accept("x", self.setKey, ["valve1-on", 1])
        self.accept("x-up", self.setKey, ["valve1-on", 0])
        self.accept("z", self.setKey, ["valve1-off", 1])
        self.accept("z-up", self.setKey, ["valve1-off", 0])

        self.accept("f12-up", self.setKey, ["startEx", 1])
        self.accept("f1-up", self.setKey, ["fullSpeed", 1])
        self.accept("f5-up", self.setKey, ["badFly", 1])
        self.accept("f6-up", self.setKey, ["goodFly", 1])
        self.accept("f9-up", self.setKey, ["prevStim", 1])
        self.accept("f10-up", self.setKey, ["nextStim", 1])
        self.accept("f11-up", self.setKey, ["currStim", 1])
        self.accept("f3-up", self.setKey, ["resetArduino", 1])

        self.disableMouse()

    def setKey(self, key: str, value: int | float) -> None:
        self.keyMap[key] = value

    def replaySetKey(self, key: str, value: int | float) -> None:
        self.replayKeyMap[key] = value

    def cleanup(self) -> None:
        """Idempotent shutdown of recorders, valves, tracker sockets, and telemetry."""
        if self._cleaned_up:
            return
        self._cleaned_up = True

        if self.bagRecordingState:
            self.stopBag()
        if hasattr(self, "beep") and self.beep is not None:
            try:
                self.beep.stop()
            except Exception:
                pass
        if hasattr(self, "hw_manager") and self.hw_manager is not None:
            self.hw_manager.shutdown_safe()
        if hasattr(self, "tracker") and self.tracker is not None:
            self.tracker.close()
        if hasattr(self, "telemetry") and self.telemetry is not None:
            self.telemetry.close()

    def winClose(self) -> None:
        self.cleanup()
        self.userExit()

    def capture_screenshot(self, path: str | Path) -> bool:
        if self.win is None:
            return False
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        self.graphicsEngine.renderFrame()
        return bool(self.win.saveScreenshot(Filename.fromOsSpecific(str(target))))

    def playerLoader(self) -> None:
        self.player = NodePath("player")
        self.player.setPos(self.ex.world, tuple(self.parameters["playerInitPos"]))
        self.player.setH(self.ex.world, float(self.parameters["playerInitH"]))

        self.windNode = NodePath("wind")
        self.windNode.setPos(self.ex.world, self.player.getPos())
        self.windNode.setH(self.ex.world, 0.0)

    def initDisplayRegion(self) -> None:
        """Create 3 side-by-side 120-deg camera regions spanning 360 deg horizontal FOV."""
        dr = self.camNode.getDisplayRegion(0)
        dr.setActive(False)

        lens = PerspectiveLens(120, 140)
        lens.setFov(120, 140)
        lens.setNear(0.05)
        lens.setFar(max(1000.0, float(self.parameters.get("maxDistance", 9999))))

        display_left = self.win.makeDisplayRegion(0.0, 1.0 / 3.0, 0.0, 1.0)
        cam_l = Camera("Lcam")
        cam_l.setLens(lens)
        self.cameraLeft = self.render.attachNewNode(cam_l)
        display_left.setCamera(self.cameraLeft)

        display_center = self.win.makeDisplayRegion(1.0 / 3.0, 2.0 / 3.0, 0.0, 1.0)
        cam_c = Camera("Ccam")
        cam_c.setLens(lens)
        self.cameraCenter = self.render.attachNewNode(cam_c)
        display_center.setCamera(self.cameraCenter)

        display_right = self.win.makeDisplayRegion(2.0 / 3.0, 1.0, 0.0, 1.0)
        cam_r = Camera("Rcam")
        cam_r.setLens(lens)
        self.cameraRight = self.render.attachNewNode(cam_r)
        display_right.setCamera(self.cameraRight)

        cam_hpr = tuple(self.parameters["camHpr"])
        for cam in (self.cameraLeft, self.cameraCenter, self.cameraRight):
            cam.setPos(self.player, 0, 0, 0)
            cam.setHpr(self.player, cam_hpr)

    def userOverOdour(self) -> None:
        if self.keyMap["valve1-on"] != 0:
            self.valve1State = 1
        if self.keyMap["valve1-off"] != 0:
            self.valve1State = 0
        if self.keyMap["valve2-on"] != 0:
            self.valve2State = 1
        if self.keyMap["valve2-off"] != 0:
            self.valve2State = 0

    def _current_mouse_x(self) -> float | None:
        if not self.parameters.get("mouseMode", False):
            return None
        mw = getattr(self, "mouseWatcherNode", None)
        if mw is not None and mw.hasMouse():
            return float(mw.getMouseX())
        return None

    def _build_telemetry_packet(self) -> dict[str, Any]:
        pos = self.player.getPos()
        ori = self.player.getHpr()
        pf_state = float(getattr(getattr(self.ex, "stimulus", None), "stimState", 0.0))

        if self.parameters.get("imposeStimulus", False):
            self.currentImposeResponse = -(float(self.player.getH()) - self.prevH - self.stim)
            self.prevH = float(self.player.getH())
            self.imposedCurrentH += self.stim
            if self.prevStim == 0.0 and self.stim != 0.0:
                self.prevImposeResponse = 0.0
            self.prevImposeResponse += self.currentImposeResponse
            self.compensation = self.stim - self.currentImposeResponse
            self.prevStim = self.stim

        trk = self.lastTrackerSample
        return self.telemetry.build_packet(
            p_pos=(float(pos[0]), float(pos[1]), float(pos[2])),
            p_ori=(float(ori[0]), float(ori[1]), float(ori[2])),
            wbad=self.wbad,
            wbas=self.wbas,
            left_wing=self.leftWing,
            right_wing=self.rightWing,
            speed=self.speed,
            gain=self.gain,
            heading_control=int(self.keyMap["closed"]),
            speed_control=int(self.keyMap["thrust"]),
            slip=self.slip,
            ground_speed=self.groundSpeed,
            trial=int(self.ex.trial),
            run_num=int(self.ex.runNum),
            case=int(self.ex.case),
            case_u=0,
            servo_angle=self.servoAngle,
            valve1=self.valve1State,
            valve2=self.valve2State,
            valve3=self.valve3State,
            quadrant=int(self.quadrantIndex + 1),
            bout_frame=int(self.boutFrame),
            dc_offset=float(self.parameters["DCoffset"]),
            packet_frequency=float(self.odour1.pf),
            packet_duration=float(self.packetDur),
            impose_response=float(self.currentImposeResponse),
            reset=self.reset,
            is_flying=bool(self.ex.isFlying),
            tracker_mode=self.tracker.mode,
            tracker_connected=trk.connected,
            tracker_fps=trk.fps,
        )

    def updateTask(self, task: Any) -> int:
        p = self.parameters
        fps = max(1.0, float(p.get("fps", 165)))

        if not p.get("replayWorld", False):
            # Poll wing tracker (Rekkefly UDP/ZMQ, VirtualFly, Mouse/Simulated, or ROS)
            pos_now = self.player.getPos()
            sample = self.tracker.poll(
                dc_offset=float(p["DCoffset"]),
                dt=1.0 / fps,
                mouse_x=self._current_mouse_x(),
                player_pos=(float(pos_now[0]), float(pos_now[1]), float(pos_now[2])),
                player_heading_deg=float(self.player.getH()),
                object_positions=self.ex.objectPosition,
                odor_active=bool(self.valve1State or self.valve2State),
                wind_dir_deg=self.windDir,
            )
            self.lastTrackerSample = sample
            self.wbad = sample.wbad
            self.wbas = sample.wbas
            self.leftWing = sample.left_rad
            self.rightWing = sample.right_rad

            self.keyHandler()
            self.bagControl()
            self.updatePlayer()
            self.ex.frameUpdateTask()

            x, y, _z = self.player.getPos()
            ix, iy = int(x), int(y)
            if 0 <= ix < self.windField.shape[0] and 0 <= iy < self.windField.shape[1]:
                self.windDir = float(self.windField[ix, iy])

            wind_quad = p.get("windQuad", [-3, -3, -2, -2])
            wind_open = p.get("windQuadOpen", [90, 90, 90, 90])
            case_idx = int(self.ex.case) % max(1, len(wind_quad))
            open_idx = int(self.ex.case) % max(1, len(wind_open))

            if p.get("loadWind", False):
                wq_val = wind_quad[case_idx]
                if wq_val >= 0:
                    self.openSlip = False
                    self.openWind = False
                elif wq_val == -1:
                    self.openSlip = False
                    self.openWind = True
                elif wq_val == -2:
                    self.openSlip = True
                    self.openWind = False
                else:
                    self.openSlip = True
                    self.openWind = True

                if self.openWind:
                    self.windDir = float(wind_open[open_idx])
                    self.openServo = True
                elif self.openSlip:
                    self.windDir = float(wind_open[open_idx])
                    self.openServo = False
                else:
                    self.openServo = False
            else:
                self.windDir = float(wind_open[open_idx])
                self.openServo = True
                self.openWind = True
                self.openSlip = True

            self.servoAngle = self.windTunnel.update(self.windDir, openLoop=self.openServo)

            if p.get("loadOdour", False) or self.ex.loadOdour:
                if p.get("useValve1", True):
                    self.valve1State = self.odour1.update(
                        self.packetDur, pf=self.pf, overRidePf=self.overRidePf
                    )
                if p.get("useValve2", False):
                    self.valve2State = self.odour2.update(
                        self.packetDur, pf=self.pf, overRidePf=self.overRidePf
                    )

            self.userOverOdour()
            self.valve1.move(self.valve1State)
            self.valve2.move(self.valve2State)
            self.beep.setVolume(float(max(self.valve1State, self.valve2State)))

        else:
            # Replay archived trajectory dataframe using Pandas 2.x .iloc
            self.replayKeyHandler()
            assert self.df is not None and self.dfPosHpr is not None
            n_rows = len(self.dfPosHpr)
            if n_rows > 0:
                self.replayFrame = max(0, min(self.replayFrame, n_rows - 1))
                poshpr = self.dfPosHpr.iloc[self.replayFrame].to_numpy(dtype=float)
                dfnow = self.df.iloc[self.replayFrame]

                self.player.setPosHpr(tuple(poshpr[0:3]), tuple(poshpr[3:6]))
                self.reset = bool(dfnow["trajectory__reset"])
                self.speed = float(dfnow["trajectory__speed"])
                self.gain = float(dfnow["trajectory__gain"])
                self.wbad = float(dfnow["trajectory__wbad"])
                self.wbas = float(dfnow["trajectory__wbas"])
                p["wbad"] = self.wbad
                p["wbas"] = self.wbas

                self.ex.trial = int(dfnow["trajectory__trial"])
                self.ex.runNum = int(dfnow["trajectory__runNum"])
                self.ex.case = int(dfnow["trajectory__case"])
                self.servoAngle = int(dfnow["trajectory__servoAngle"])
                self.valve1State = int(dfnow["trajectory__valve1"])
                self.valve2State = int(dfnow["trajectory__valve2"])
                self.valve3State = int(dfnow["trajectory__valve3"])
                self.quadrantIndex = int(dfnow["trajectory__quadrant"]) - 1
                self.ex.isFlying = bool(dfnow["trajectory__isFlying"])
                p["DCoffset"] = float(dfnow["trajectory__DCoffset"])
                self.odour1.pf = float(dfnow["trajectory__packetFrequency"])
                self.beep.setVolume(float(max(self.valve1State, self.valve2State)))

                if self.reset:
                    self.replayReset()
                if not self.replayPause and self.replayFrame < n_rows - 1:
                    self.replayFrame = min(
                        n_rows - 1, self.replayFrame + int(p.get("playbackIncrement", 1))
                    )
            self.frame += 1

        self.updateCamera()

        displacement = self.player.getPos() - self.prevPos
        self.prevPos = self.player.getPos()
        raw_slip = float(np.rad2deg(np.arctan2(float(displacement[1]), float(displacement[0]))))
        self.slip = float((((raw_slip + 180.0) % 360.0) - 180.0 - 90.0) % 360.0)
        self.groundSpeed = float(math.sqrt(displacement.lengthSquared()) * fps)

        packet = self._build_telemetry_packet()
        self.telemetry.publish_packet(packet)

        if self.bagRecordingState and hasattr(self, "trajBagger"):
            o1 = self.ex.objectPosition[0] if len(self.ex.objectPosition) > 0 else None
            o2 = self.ex.objectPosition[1] if len(self.ex.objectPosition) > 1 else None
            pf_st = float(getattr(getattr(self.ex, "stimulus", None), "stimState", 0.0))
            self.trajBagger.record_frame(packet, o1_pos=o1, o2_pos=o2, impose=self.stim, pf_stim_state=pf_st)

        self.updateHud()
        self.reset = False

        if self.max_frames is not None and self.frame >= self.max_frames:
            if self.screenshot_path is not None:
                self.capture_screenshot(self.screenshot_path)
                self.screenshot_path = None
            self.cleanup()
            self.taskMgr.stop()
            return Task.done

        return Task.cont

    def replayReset(self) -> None:
        if self.df is None:
            return
        row = self.df.iloc[self.replayFrame]
        self.ex.case = int(row["trajectory__case"])
        self.ex.trial = int(row["trajectory__trial"])
        self.ex.runNum = int(row["trajectory__runNum"])
        self.ex.resetPosition()
        if self.replayResetList:
            diff = self.replayFrame - np.asarray(self.replayResetList)
            self.replayCurrentStim = int(np.argmin(diff * ((diff > 0) * 1)) - 1)

    def updatePlayer(self) -> None:
        p = self.parameters
        fps = max(1.0, float(p.get("fps", 165)))
        climb_factor = 0.008
        bank_factor = 1.0
        p["wbad"] = self.wbad
        p["wbas"] = self.wbas

        if self.decayTime > 82:
            self.speed = 0.0
            self.keyMap["closed"] = 0
        elif 0 < self.decayTime <= 82:
            self.keyMap["closed"] = self.closedMemory
        elif self.decayTime == 0:
            self.speed = self.speedMemory
        self.decayTime -= 1

        if p.get("imposeStimulus", False) and self.stimList is not None:
            if self.frame < len(self.stimList):
                self.stim = float(self.stimList[self.frame])
            else:
                p["imposeStimulus"] = False
                self.stim = 0.0

        # Closed-loop heading law: H_deg <- H_deg - wbad_rad * gain
        if self.keyMap["closed"] != 0:
            self.player.setH(float(self.player.getH()) - float(p["wbad"]) * self.gain)

        # Closed-loop speed/thrust law (guarded against zero denominator)
        if self.keyMap["thrust"] != 0:
            min_wbas = float(p.get("minWbas", 1.5))
            max_wbas = float(p.get("maxWbas", 3.0))
            min_spd = float(p.get("minFlightSpeed", 0.2))
            max_spd = float(p.get("maxFlightSpeed", 1.5))
            denom = max_wbas - min_wbas
            if abs(denom) > 1e-6:
                ratio = (float(p["wbas"]) - min_wbas) / denom
                self.speed = min_spd + max(0.0, min(1.5, ratio)) * (max_spd - min_spd)
            else:
                self.speed = max_spd

        if self.keyMap["left"] != 0:
            self.player.setH(float(self.player.getH()) + bank_factor)
        elif self.keyMap["right"] != 0:
            self.player.setH(float(self.player.getH()) - bank_factor)

        if self.keyMap["strafeL"] != 0:
            right = self.player.getNetTransform().getMat().getRow3(0)
            right.setZ(0)
            right.normalize()
            self.player.setPos(self.player.getPos() - right * (self.speed / fps))

        if self.keyMap["strafeR"] != 0:
            right = self.player.getNetTransform().getMat().getRow3(0)
            right.setZ(0)
            right.normalize()
            self.player.setPos(self.player.getPos() + right * (self.speed / fps))

        if self.keyMap["climb"] != 0:
            self.player.setZ(float(self.player.getZ()) + climb_factor)
        elif self.keyMap["fall"] != 0:
            self.player.setZ(float(self.player.getZ()) - climb_factor)

        spd_inc = float(p.get("speedIncrement", 0.05))
        if self.keyMap["accelerate"] != 0:
            self.speed += spd_inc
        elif self.keyMap["decelerate"] != 0:
            self.speed -= spd_inc

        if self.keyMap["accelerateWind"] != 0:
            self.windSpeed += spd_inc
            self.keyMap["accelerateWind"] = 0
        elif self.keyMap["decelerateWind"] != 0:
            self.windSpeed -= spd_inc
            self.keyMap["decelerateWind"] = 0

        if self.keyMap["handBrake"] != 0:
            self.speed = 0.0

        if not self.openSlip:
            self.windNode.setPos(self.player.getPos())
            self.windNode.setH(float(self.windDir) + 90.0)
            self.player.setY(self.windNode, self.windSpeed / fps)

        self.player.setY(self.player, self.speed / fps)

        gain_inc = float(p.get("gainIncrement", 0.02))
        if self.keyMap["gain-up"] != 0:
            self.gain += gain_inc
        elif self.keyMap["gain-down"] != 0:
            self.gain -= gain_inc

        if self.keyMap["lrGain-down"] != 0:
            p["lrGain"] = float(p.get("lrGain", 1.0)) - gain_inc

        dc_inc = float(p.get("DCoffsetIncrement", 0.001))
        if self.keyMap["DCoffset-up"] != 0:
            p["DCoffset"] = float(p["DCoffset"]) + dc_inc
        if self.keyMap["DCoffset-down"] != 0:
            p["DCoffset"] = float(p["DCoffset"]) - dc_inc

        max_dist = float(p.get("maxDistance", 9999))
        if float(self.player.getZ()) > max_dist:
            self.player.setZ(max_dist)
        elif float(self.player.getZ()) < 0.0:
            self.player.setZ(0.0)

        world_size = float(p.get("worldSize", 1025))
        px, py = float(self.player.getX()), float(self.player.getY())
        if px < 0.0 or px > world_size or py < 0.0 or py > world_size:
            if p.get("quad", False):
                self.ex.resetPosition()
            else:
                self.player.setX(max(0.0, min(world_size, px)))
                self.player.setY(max(0.0, min(world_size, py)))

        if p.get("resetObject", False) and self.ex.reachedDestination():
            self.ex.resetPosition()

        if p.get("imposeStimulus", False):
            self.player.setH(float(self.player.getH()) + self.stim)
        else:
            self.tooLongBoutReset()

        self.frame += 1

    def replayKeyHandler(self) -> None:
        if self.replayKeyMap["pause"] == 1:
            self.replayPause = True
            self.replayKeyMap["pause"] = 0
        elif self.replayKeyMap["play"] == 1:
            self.replayPause = False
            self.replayKeyMap["play"] = 0

        if self.replayKeyMap["prevStim"] != 0:
            self.replayCurrentStim = max(0, self.replayCurrentStim - 1)
            if self.replayCurrentStim < len(self.replayResetList):
                self.replayFrame = self.replayResetList[self.replayCurrentStim] + 1
                self.replayReset()
            self.replayKeyMap["prevStim"] = 0
        elif self.replayKeyMap["nextStim"] != 0:
            self.replayCurrentStim += 1
            if self.replayCurrentStim < len(self.replayResetList):
                self.replayFrame = self.replayResetList[self.replayCurrentStim] + 1
                self.replayReset()
            self.replayKeyMap["nextStim"] = 0

        if self.replayKeyMap["prevFrame"] != 0:
            self.replayFrame = max(0, self.replayFrame - 1)
            self.replayKeyMap["prevFrame"] = 0
        elif self.replayKeyMap["nextFrame"] != 0:
            self.replayFrame += 1
            self.replayKeyMap["nextFrame"] = 0

        if self.replayKeyMap["stepBack1x"] != 0:
            self.replayFrame = max(0, self.replayFrame - 1 * self.replayX)
            self.replayKeyMap["stepBack1x"] = 0
        elif self.replayKeyMap["stepFwd1x"] != 0:
            self.replayFrame += 1 * self.replayX
            self.replayKeyMap["stepFwd1x"] = 0

        if self.replayKeyMap["stepBack4x"] != 0:
            self.replayFrame = max(0, self.replayFrame - 4 * self.replayX)
            self.replayKeyMap["stepBack4x"] = 0
        elif self.replayKeyMap["stepFwd4x"] != 0:
            self.replayFrame += 4 * self.replayX
            self.replayKeyMap["stepFwd4x"] = 0

        if self.replayKeyMap["stepBack16x"] != 0:
            self.replayFrame = max(0, self.replayFrame - 16 * self.replayX)
            self.replayKeyMap["stepBack16x"] = 0  # Fixed bug: previously reset stepBack1x
        elif self.replayKeyMap["stepFwd16x"] != 0:
            self.replayFrame += 16 * self.replayX
            self.replayKeyMap["stepFwd16x"] = 0

    def keyHandler(self) -> None:
        p = self.parameters
        dc_inc = float(p.get("DCoffsetIncrement", 0.001))

        if self.keyMap["packetDur-down"] != 0:
            self.packetDur = max(0.001, self.packetDur - 0.0001)
        if self.keyMap["packetDur-up"] != 0:
            self.packetDur += 0.0001

        if self.keyMap["resetPos"] != 0:
            self.ex.resetPosition()
            self.keyMap["resetPos"] = 0

        if self.keyMap["a-up"] != 0:
            p["minWbas"] = float(p["minWbas"]) + dc_inc
        if self.keyMap["a-down"] != 0:
            p["minWbas"] = float(p["minWbas"]) - dc_inc
        if self.keyMap["b-up"] != 0:
            p["maxWbas"] = float(p["maxWbas"]) + dc_inc
        if self.keyMap["b-down"] != 0:
            p["maxWbas"] = float(p["maxWbas"]) - dc_inc
        if self.keyMap["c-up"] != 0:
            p["minFlightSpeed"] = float(p["minFlightSpeed"]) + dc_inc
        if self.keyMap["c-down"] != 0:
            p["minFlightSpeed"] = float(p["minFlightSpeed"]) - dc_inc
        if self.keyMap["d-up"] != 0:
            p["maxFlightSpeed"] = float(p["maxFlightSpeed"]) + dc_inc
        if self.keyMap["d-down"] != 0:
            p["maxFlightSpeed"] = float(p["maxFlightSpeed"]) - dc_inc

        if self.keyMap["startEx"] != 0:
            self.ex.runNum = 1
            self.ex.trial = 1
            self.speed = 0.0
            self.startBag()
            self.setFullSpeed()
            self.ex.startExperiment()
            self.keyMap["startEx"] = 0

        if self.keyMap["badFly"] != 0:
            self.ex.badFly()
            self.keyMap["badFly"] = 0
        if self.keyMap["goodFly"] != 0:
            self.ex.goodFly()
            self.keyMap["goodFly"] = 0
        if self.keyMap["prevStim"] != 0:
            self.ex.prevStim()
            self.keyMap["prevStim"] = 0
        if self.keyMap["nextStim"] != 0:
            self.ex.nextStim()
            self.keyMap["nextStim"] = 0
        if self.keyMap["currStim"] != 0:
            self.ex.currStim()
            self.keyMap["currStim"] = 0

        if self.keyMap["fullSpeed"] != 0:
            self.setFullSpeed()
            self.keyMap["fullSpeed"] = 0

        if self.keyMap["resetArduino"] != 0:
            self.ex.badFly()
            try:
                self.servo1.serPort.close()
            except Exception:
                pass
            from classes.valveHandler import ValveHandler

            self.servo1 = ValveHandler(
                casePort=1,
                baud=self.baud,
                serPort=p.get("serPort"),
                hardware_mode=str(p.get("hardwareMode", "auto")),
            )
            self.windTunnel = WindTunnel(self.servo1, self.player)
            self.keyMap["resetArduino"] = 0
            self.ex.goodFly()

    def setFullSpeed(self) -> None:
        self.speed = float(self.parameters["maxSpeed"])

    def imposeStimulusListGen(self) -> np.ndarray:
        p = self.parameters
        fps = float(p.get("fps", 165))

        if not p.get("stepMode", True):
            p["nSteps"] = np.log10(float(p["stopDur"]) / float(p["startDur"])) / np.log10(
                float(p["factorDur"])
            )
        else:
            p["nSteps"] = int(p["nSteps"]) - 1

        if not p.get("areaMode", True):
            p["area"] = float(p["startHeading"]) * float(p["startDur"])

        if p.get("durListGen", False):
            if p.get("gpMode", True):
                p["durList"] = np.array(
                    [float(p["startDur"]) * (float(p["factorDur"]) ** x) for x in range(int(p["nSteps"]) + 1)]
                )
            else:
                p["durList"] = np.array(
                    range(int(p["startDur"]), int(p["stopDur"]), int(p["stepDur"]))
                )

        dur_list = np.asarray(p["durList"], dtype=float)
        if p.get("headingListGen", False):
            p["headingRate"] = float(p["area"]) / dur_list
        heading_rate = np.asarray(p["headingRate"], dtype=float)

        ts = np.zeros(int(float(p["interTrial"]) * fps), dtype=float)
        intra = np.zeros(int(float(p["intraTrial"]) * fps), dtype=float)

        for idx, dur in enumerate(dur_list):
            rate = float(heading_rate[idx % len(heading_rate)])
            ts = np.concatenate([ts, rate * np.ones(int(dur * fps)), intra])
            if p.get("signFlip", True):
                ts = np.concatenate([ts, -rate * np.ones(int(dur * fps)), intra])

        ts = np.concatenate([ts, np.zeros(int(float(p["interTrial"]) * fps))])
        if p.get("orderFlip", True):
            ts = np.concatenate([ts, np.flipud(ts)])
        ts = np.tile(ts, max(1, int(p.get("nReps", 1))))
        p["timeSeries"] = ts
        return ts

    def tooLongBoutReset(self) -> None:
        if self.maxBoutDur == 0:
            return
        if self.boutFrame > self.maxBoutDur * float(self.parameters["fps"]):
            self.ex.resetPosition()
        else:
            self.boutFrame += 1

    def randChoice(self) -> None:
        self.quadrantIndex = random.choice(list(self.quadSet))
        self.quadSet.remove(self.quadrantIndex)

    def randIndex(self) -> None:
        if not self.quadSet:
            self.quadSet = self.quadSetCopy.copy()
        self.randChoice()

    def updateCamera(self) -> None:
        cam_hpr = tuple(self.parameters["camHpr"])
        if (
            self.display_mode in ("panoramic", "rig")
            and self.cameraLeft is not None
            and self.cameraCenter is not None
            and self.cameraRight is not None
        ):
            hfov = float(self.parameters["camFOV"][0])
            self.cameraLeft.setPos(self.player, 0, 0, 0)
            self.cameraLeft.setHpr(self.player, (hfov, cam_hpr[1], cam_hpr[2]))

            self.cameraCenter.setPos(self.player, 0, 0, 0)
            self.cameraCenter.setHpr(self.player, (0.0, cam_hpr[1], cam_hpr[2]))

            self.cameraRight.setPos(self.player, 0, 0, 0)
            self.cameraRight.setHpr(self.player, (-hfov, cam_hpr[1], cam_hpr[2]))
        elif self.camera is not None:
            # Single-screen display mode: fixed legacy AttributeError on cameraLeft
            self.camera.setPos(self.player, 0, 0, 0)
            self.camera.setHpr(self.player, cam_hpr)

    def bagControl(self) -> None:
        if self.keyMap["startBag"] == 1:
            self.startBag()
            self.keyMap["startBag"] = 0
        elif self.keyMap["stopBag"] != 0:
            self.stopBag()
            self.keyMap["stopBag"] = 0

    def startBag(self) -> None:
        use_ros = self.tracker.mode == "ros_kinefly"
        self.trajBagger = BagControl(
            self,
            "traj",
            str(self.parameters.get("bagTrajTopics", "")),
            parameters=self.parameters,
            use_rosbag=use_ros,
        )
        self.frame = 0
        self.bagRecordingState = True

    def stopBag(self) -> None:
        if hasattr(self, "trajBagger") and self.trajBagger is not None:
            self.trajBagger.stopbag()
        self.bagRecordingState = False

    def record(self, dur: float, fps: int, pth: str = "frames/movie") -> None:
        self.movie(namePrefix=pth, duration=dur, fps=fps, format="jpg", sd=7)

    def fpsLimit(self, fps: float) -> None:
        global_clock = ClockObject.getGlobalClock()
        global_clock.setMode(ClockObject.MLimited)
        global_clock.setFrameRate(float(fps))
