"""Portable ROS-free session recording (CSV + JSON metadata) and multi-format replay loader."""

from __future__ import annotations

import csv
import json
import subprocess
from datetime import datetime
from pathlib import Path
from typing import Any

import pandas as pd

from helping.config import REPO_ROOT, normalize_asset_path
from helping.helper import depickler, pickler

TRAJECTORY_CSV_COLUMNS: tuple[str, ...] = (
    "timestamp",
    "seq",
    "trajectory__pPos_x",
    "trajectory__pPos_y",
    "trajectory__pPos_z",
    "trajectory__pOri_x",
    "trajectory__pOri_y",
    "trajectory__pOri_z",
    "trajectory__wbad",
    "trajectory__wbas",
    "trajectory__leftWing",
    "trajectory__rightWing",
    "trajectory__speed",
    "trajectory__gain",
    "trajectory__headingControl",
    "trajectory__speedControl",
    "trajectory__slip",
    "trajectory__groundSpeed",
    "trajectory__trial",
    "trajectory__runNum",
    "trajectory__case",
    "trajectory__caseU",
    "trajectory__servoAngle",
    "trajectory__valve1",
    "trajectory__valve2",
    "trajectory__valve3",
    "trajectory__quadrant",
    "trajectory__boutFrame",
    "trajectory__DCoffset",
    "trajectory__packetFrequency",
    "trajectory__packetDuration",
    "trajectory__impose",
    "trajectory__imposeResponse",
    "trajectory__pfStimState",
    "trajectory__o1Pos_x",
    "trajectory__o1Pos_y",
    "trajectory__o1Pos_z",
    "trajectory__o2Pos_x",
    "trajectory__o2Pos_y",
    "trajectory__o2Pos_z",
    "trajectory__reset",
    "trajectory__isFlying",
)


def _json_default(obj: Any) -> Any:
    if isinstance(obj, Path):
        return obj.as_posix()
    if isinstance(obj, tuple):
        return list(obj)
    if hasattr(obj, "tolist"):
        return obj.tolist()
    if hasattr(obj, "item"):
        return obj.item()
    return str(obj)


def _git_head_sha(cwd: Path = REPO_ROOT) -> str:
    try:
        proc = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=str(cwd),
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
        return proc.stdout.strip() if proc.returncode == 0 else "unknown"
    except Exception:
        return "unknown"


class SessionRecorder:
    """Writes portable per-frame ``trajectory.csv`` + ``metadata.json`` session logs."""

    def __init__(
        self,
        parameters: dict[str, Any],
        base_dir: str | Path | None = None,
        run_tag: str = "session",
    ):
        self.parameters = dict(parameters)
        self.base_dir = Path(base_dir) if base_dir is not None else (REPO_ROOT / "recordings")
        self.run_tag = run_tag
        self.run_dir: Path | None = None
        self.csv_path: Path | None = None
        self.metadata_path: Path | None = None
        self._csv_file: Any = None
        self._writer: csv.DictWriter | None = None
        self.frame_count: int = 0
        self.active: bool = False

    def start(self) -> Path:
        if self.active and self.run_dir is not None:
            return self.run_dir

        now = datetime.now()
        date_folder = self.base_dir / now.strftime("%Y_%m_%d")
        ts = now.strftime("%Y-%m-%d__%H-%M-%S")
        fly = str(self.parameters.get("fly") or "fly").strip() or "fly"
        ls = str(self.parameters.get("loadingString") or "exp").strip()

        tags = [ls]
        if self.parameters.get("loadOdour"):
            tags.append("odour")
        if self.parameters.get("loadWind"):
            tags.append("wind")
        if self.parameters.get("imposeStimulus"):
            tags.append("impose")
        mode_str = "_".join(tags)
        gain = self.parameters.get("gain", 0)
        speed = self.parameters.get("maxSpeed", 0)

        folder_name = f"{ts}_{fly}_{mode_str}_gain{gain}_speed{speed}_{self.run_tag}"
        self.run_dir = date_folder / folder_name
        self.run_dir.mkdir(parents=True, exist_ok=True)

        self.csv_path = self.run_dir / "trajectory.csv"
        self.metadata_path = self.run_dir / "metadata.json"

        metadata_payload = {
            "schema": "multimovr.recording.v2",
            "created_at": now.isoformat(),
            "git_commit": _git_head_sha(),
            "parameters": self.parameters,
        }
        with self.metadata_path.open("w", encoding="utf-8") as mf:
            json.dump(metadata_payload, mf, indent=2, sort_keys=True, default=_json_default)
            mf.write("\n")

        pickler(metadata_payload, self.run_dir / "metadata.pickle")

        self._csv_file = self.csv_path.open("w", encoding="utf-8", newline="")
        self._writer = csv.DictWriter(
            self._csv_file, fieldnames=list(TRAJECTORY_CSV_COLUMNS), extrasaction="ignore"
        )
        self._writer.writeheader()
        self.frame_count = 0
        self.active = True
        return self.run_dir

    def record_frame(
        self,
        telemetry_packet: dict[str, Any],
        *,
        o1_pos: tuple[float, float, float] | None = None,
        o2_pos: tuple[float, float, float] | None = None,
        impose: float = 0.0,
        pf_stim_state: float = 0.0,
    ) -> None:
        if not self.active or self._writer is None:
            return

        p_pos = telemetry_packet.get("pPos", {})
        p_ori = telemetry_packet.get("pOri", {})
        row = {
            "timestamp": telemetry_packet.get("timestamp", 0.0),
            "seq": telemetry_packet.get("seq", self.frame_count + 1),
            "trajectory__pPos_x": p_pos.get("x", 0.0),
            "trajectory__pPos_y": p_pos.get("y", 0.0),
            "trajectory__pPos_z": p_pos.get("z", 0.0),
            "trajectory__pOri_x": p_ori.get("x", 0.0),
            "trajectory__pOri_y": p_ori.get("y", 0.0),
            "trajectory__pOri_z": p_ori.get("z", 0.0),
            "trajectory__wbad": telemetry_packet.get("wbad", 0.0),
            "trajectory__wbas": telemetry_packet.get("wbas", 0.0),
            "trajectory__leftWing": telemetry_packet.get("leftWing", 0.0),
            "trajectory__rightWing": telemetry_packet.get("rightWing", 0.0),
            "trajectory__speed": telemetry_packet.get("speed", 0.0),
            "trajectory__gain": telemetry_packet.get("gain", 0.0),
            "trajectory__headingControl": telemetry_packet.get("headingControl", 0),
            "trajectory__speedControl": telemetry_packet.get("speedControl", 0),
            "trajectory__slip": telemetry_packet.get("slip", 0.0),
            "trajectory__groundSpeed": telemetry_packet.get("groundSpeed", 0.0),
            "trajectory__trial": telemetry_packet.get("trial", 1),
            "trajectory__runNum": telemetry_packet.get("runNum", 1),
            "trajectory__case": telemetry_packet.get("case", 0),
            "trajectory__caseU": telemetry_packet.get("caseU", 0),
            "trajectory__servoAngle": telemetry_packet.get("servoAngle", 90),
            "trajectory__valve1": telemetry_packet.get("valve1", 0),
            "trajectory__valve2": telemetry_packet.get("valve2", 0),
            "trajectory__valve3": telemetry_packet.get("valve3", 0),
            "trajectory__quadrant": telemetry_packet.get("quadrant", 1),
            "trajectory__boutFrame": telemetry_packet.get("boutFrame", 0),
            "trajectory__DCoffset": telemetry_packet.get("DCoffset", 0.0),
            "trajectory__packetFrequency": telemetry_packet.get("packetFrequency", 0.0),
            "trajectory__packetDuration": telemetry_packet.get("packetDuration", 0.0),
            "trajectory__impose": float(impose),
            "trajectory__imposeResponse": telemetry_packet.get("imposeResponse", 0.0),
            "trajectory__pfStimState": float(pf_stim_state),
            "trajectory__o1Pos_x": o1_pos[0] if o1_pos is not None else "",
            "trajectory__o1Pos_y": o1_pos[1] if o1_pos is not None else "",
            "trajectory__o1Pos_z": o1_pos[2] if o1_pos is not None else "",
            "trajectory__o2Pos_x": o2_pos[0] if o2_pos is not None else "",
            "trajectory__o2Pos_y": o2_pos[1] if o2_pos is not None else "",
            "trajectory__o2Pos_z": o2_pos[2] if o2_pos is not None else "",
            "trajectory__reset": telemetry_packet.get("reset", 0),
            "trajectory__isFlying": telemetry_packet.get("isFlying", 1),
        }
        self._writer.writerow(row)
        self.frame_count += 1
        if self.frame_count % 165 == 0 and self._csv_file is not None:
            self._csv_file.flush()

    def stop(self) -> Path | None:
        if self._csv_file is not None:
            try:
                self._csv_file.flush()
                self._csv_file.close()
            except OSError:
                pass
            self._csv_file = None
        self._writer = None
        self.active = False
        return self.run_dir


def _ensure_replay_columns(df: pd.DataFrame) -> pd.DataFrame:
    """Normalize short or legacy column names into canonical ``trajectory__*`` columns."""
    alias_map = {
        "x": "trajectory__pPos_x",
        "y": "trajectory__pPos_y",
        "z": "trajectory__pPos_z",
        "h": "trajectory__pOri_x",
        "p": "trajectory__pOri_y",
        "r": "trajectory__pOri_z",
        "trajectory__position_x": "trajectory__pPos_x",
        "trajectory__position_y": "trajectory__pPos_y",
        "trajectory__position_z": "trajectory__pPos_z",
        "trajectory__orientation_x": "trajectory__pOri_x",
        "trajectory__orientation_y": "trajectory__pOri_y",
        "trajectory__orientation_z": "trajectory__pOri_z",
    }
    for src, dst in alias_map.items():
        if dst not in df.columns and src in df.columns:
            df[dst] = df[src]

    defaults: dict[str, Any] = {
        "trajectory__pPos_x": 513.0,
        "trajectory__pPos_y": 510.0,
        "trajectory__pPos_z": 1.3,
        "trajectory__pOri_x": 0.0,
        "trajectory__pOri_y": 0.0,
        "trajectory__pOri_z": 0.0,
        "trajectory__reset": 0,
        "trajectory__speed": 0.0,
        "trajectory__gain": 16.0,
        "trajectory__wbad": 0.0,
        "trajectory__wbas": 0.0,
        "trajectory__trial": 1,
        "trajectory__runNum": 1,
        "trajectory__case": 0,
        "trajectory__servoAngle": 90,
        "trajectory__valve1": 0,
        "trajectory__valve2": 0,
        "trajectory__valve3": 0,
        "trajectory__quadrant": 1,
        "trajectory__isFlying": 1,
        "trajectory__DCoffset": 0.0,
        "trajectory__packetFrequency": 0.0,
    }
    for col, val in defaults.items():
        if col not in df.columns:
            df[col] = val

    return df.reset_index(drop=True)


def load_replay_recording(
    replay_path: str | Path,
    current_parameters: dict[str, Any] | None = None,
) -> tuple[dict[str, Any], pd.DataFrame, pd.DataFrame]:
    """Load a MultiMoVR session from a directory, ``.csv``, ``.jsonl``, ``.pickle``, or ``.h5``."""
    from helping.config import DEFAULT_PARAMETERS

    p = Path(replay_path)
    if not p.exists():
        rel_candidate = REPO_ROOT / normalize_asset_path(str(replay_path))
        if rel_candidate.exists():
            p = rel_candidate
        else:
            raise FileNotFoundError(f"Replay recording not found: {replay_path}")

    meta_params: dict[str, Any] = {}

    if p.is_dir():
        meta_file = p / "metadata.json"
        if meta_file.is_file():
            with meta_file.open("r", encoding="utf-8") as f:
                meta_obj = json.load(f)
            meta_params = meta_obj.get("parameters", meta_obj)
        csv_file = p / "trajectory.csv"
        jsonl_file = p / "trajectory.jsonl"
        if csv_file.is_file():
            df = pd.read_csv(csv_file)
        elif jsonl_file.is_file():
            df = pd.read_json(jsonl_file, lines=True)
        else:
            raise FileNotFoundError(f"No trajectory.csv or trajectory.jsonl inside {p}")
    else:
        ext = p.suffix.lower()
        if ext == ".csv":
            df = pd.read_csv(p)
            sibling_meta = p.parent / "metadata.json"
            if sibling_meta.is_file():
                with sibling_meta.open("r", encoding="utf-8") as f:
                    meta_obj = json.load(f)
                meta_params = meta_obj.get("parameters", meta_obj)
        elif ext in (".jsonl", ".ndjson"):
            df = pd.read_json(p, lines=True)
        elif ext in (".pickle", ".pkl"):
            raw = depickler(p)
            if isinstance(raw, pd.DataFrame):
                df = raw
            elif isinstance(raw, dict) and "df" in raw:
                df = raw["df"]
                meta = raw.get("metadata", {})
                if isinstance(meta, dict):
                    meta_params = meta.get("parameters", meta.get("metadata", meta))
            else:
                raise ValueError(f"Unsupported pickle structure in {p}")
        elif ext in (".h5", ".hdf5"):
            df = pd.read_hdf(p)
        else:
            raise ValueError(f"Unsupported replay file format: {p}")

    df = _ensure_replay_columns(df)
    df_pos_hpr = df.loc[
        :,
        [
            "trajectory__pPos_x",
            "trajectory__pPos_y",
            "trajectory__pPos_z",
            "trajectory__pOri_x",
            "trajectory__pOri_y",
            "trajectory__pOri_z",
        ],
    ]

    merged: dict[str, Any] = dict(DEFAULT_PARAMETERS)
    if current_parameters:
        merged.update(current_parameters)
    if isinstance(meta_params, dict) and meta_params:
        # Preserve current replay/window/display overrides on top of archived trial params
        preserved_keys = (
            "replayWorld",
            "replayPath",
            "captureScale",
            "captureStart",
            "playbackIncrement",
            "frameRecord",
            "frameRecordPath",
            "recordDur",
            "recordFps",
            "displayMode",
            "humanDisplay",
            "windowWidth",
            "windowHeight",
            "telemetryPort",
            "telemetryEnabled",
            "hardwareMode",
            "trackerMode",
        )
        saved_overrides = {k: merged[k] for k in preserved_keys if k in merged}
        merged.update(meta_params)
        merged.update(saved_overrides)

    merged["replayWorld"] = True
    for item in merged.get("toTuplify", []):
        if item in merged and isinstance(merged[item], list):
            merged[item] = tuple(merged[item])

    return merged, df, df_pos_hpr
