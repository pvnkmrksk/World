"""Lifecycle, replay loading, and safe hardware cleanup helpers (zero import-time side effects)."""

from __future__ import annotations

from typing import Any

import pandas as pd
import psutil

from classes.backends.hardware import SerialConnectionPool
from classes.backends.recorder import load_replay_recording
from classes.valveHandler import ValveHandler
from helping.config import load_parameters


class ExceptionHandlers:
    def __init__(self, parameters: dict[str, Any] | None = None):
        self.parameters = dict(parameters) if parameters is not None else load_parameters()
        # NOTE: Never auto-spawn roscore or Kinefly on init!

    def exceptionGUI(self, path: str | None = None) -> dict[str, Any]:
        self.parameters = load_parameters(path)
        return self.parameters

    def exceptionReplay(self) -> tuple[dict[str, Any], pd.DataFrame, pd.DataFrame]:
        """Load archived session dataframe and merge replay parameters cleanly."""
        replay_path = self.parameters.get("replayPath", "")
        self.parameters, df, df_pos_hpr = load_replay_recording(replay_path, self.parameters)
        return self.parameters, df, df_pos_hpr

    def exceptionROS(self) -> bool:
        """Optional check whether a ROS 1 master is reachable (never spawns roscore/Kinefly)."""
        try:
            import rostopic  # type: ignore

            rostopic.get_topic_class("/rosout")
            return True
        except Exception:
            return False

    def exceptionFinally(self, hardware_mode: str | None = None) -> None:
        """Close any child realTimePlotter process and shut off odor valves safely."""
        target_cmd = ["python", "realTimePlotter.py"]
        for proc in psutil.process_iter(["cmdline"]):
            try:
                cmdline = proc.info.get("cmdline")
                if cmdline == target_cmd:
                    proc.terminate()
            except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                continue

        mode = hardware_mode or str(self.parameters.get("hardwareMode", "auto"))
        if mode != "disabled":
            try:
                baud = 115200
                for port_case in (97, 98, 99):
                    v = ValveHandler(casePort=port_case, baud=baud, hardware_mode=mode)
                    v.move(0)
            except Exception:
                pass
        SerialConnectionPool.close_all()
