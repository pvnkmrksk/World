"""Shared, dependency-free configuration and path utilities for MultiMoVR (World).

IMPORTANT: This module intentionally has ZERO Qt, Panda3D, pyserial, or ROS imports
so both the simulation core and the GUI can import it without side effects.
"""

from __future__ import annotations

import copy
import json
import os
import re
import shutil
from pathlib import Path
from typing import Any

REPO_ROOT: Path = Path(__file__).resolve().parent.parent
JSON_DIR: Path = REPO_ROOT / "GUI" / "jsonFiles"
JSON_VR_PATH: Path = JSON_DIR / "VR.json"
JSON_DEFAULT_PATH: Path = JSON_DIR / "default.json"

ASSET_PATH_KEYS: tuple[str, ...] = (
    "object1",
    "object2",
    "modelTextureMap",
    "modelTextureMapNull",
    "modelHeightMap",
    "skyMap",
    "skyMapNull",
    "beepPath",
    "greenTexPath",
    "redTexPath",
    "treeTexPath",
    "spherePath",
    "treePath",
    "odour1",
    "odour2",
    "odour3",
    "odour4",
    "odour1Mask",
    "odour2Mask",
    "odour3Mask",
    "odour4Mask",
    "frameRecordPath",
    "replayPath",
)

# Canonical 128 GUI parameters + legacy preset keys + modernized v2 keys
DEFAULT_PARAMETERS: dict[str, Any] = {
    "DCoffset": 0.0,
    "DCoffsetIncrement": 0.001,
    "area": 8,
    "areaMode": True,
    "bagFullTopics": "/rhag_camera/image_raw/compressed /kinefly/image_output /servo_camera/image_raw/compressed /kinefly/flystate /trajectory  ",
    "bagTrajTopics": "/kinefly/flystate /trajectory ",
    "bboxDist": 1.0,
    "beepPath": "models/sounds/beep.wav",
    "boutNum": 1,
    "camFOV": [120, 40],
    "camHpr": [0, 0, 0],
    "captureScale": 1.0,
    "captureStart": 0,
    "durList": [6, 6, 6, 6, 6, 6],
    "durListGen": False,
    "emergence": "2020-05-18",
    "factorDur": 0.65,
    "fly": "apple01",
    "fps": 165,
    "frameNum": 0,
    "frameRecord": False,
    "frameRecordPath": "frames/session/frame",
    "gain": 16,
    "gainIncrement": 0.02,
    "generateWorld": True,
    "gpMode": True,
    "greenTexPath": "models/tex/green.tga",
    "headingListGen": False,
    "headingRate": [0.25, 0.5, 1, 2, 4, 8],
    "humanDisplay": False,
    "imposeStimulus": False,
    "interTrial": 3,
    "intraTrial": 3,
    "loadHUD": False,
    "loadNullGrass": False,
    "loadNullModels": False,
    "loadNullSky": False,
    "loadOdour": False,
    "loadTrajectory": False,
    "loadWind": False,
    "loadWorld": True,
    "loadingString": "11",
    "lockFps": True,
    "lrGain": 1.0,
    "maxBoutDur": 60,
    "maxDistance": 9999,
    "maxFlightSpeed": 1.5,
    "maxSpeed": 1.0,
    "maxWbas": 3.0,
    "metaExpData": "colony",
    "minFlightSpeed": 0.2,
    "minWbas": 1.5,
    "modelHeightMap": "models/height2570.png",
    "modelSizeSuffix": "1025",
    "modelTextureMap": "models/3D_Models/terrain/terrain.egg",
    "modelTextureMapNull": "models/3D_Models/terrain/terrain_null.egg",
    "mouseMode": False,
    "nReps": 20,
    "nSteps": 5,
    "numObj": 4,
    "obj1Scale": 4.0,
    "obj1Z": 5.0,
    "obj2Scale": 4.0,
    "obj2Z": 5.0,
    "object1": "models/3D_Models/appletree/appletree_mp.egg",
    "object2": "models/3D_Models/appletree/appletree_mp_a.egg",
    "odour1": "models/odour/1.png",
    "odour1Mask": "models/odour/s.png",
    "odour2": "models/odour/2.png",
    "odour2Mask": "models/odour/s.png",
    "odour3": "models/odour/3.png",
    "odour3Mask": "models/odour/s.png",
    "odour4": "models/odour/4.png",
    "odour4Mask": "models/odour/s.png",
    "odourQuad": [0, "c", 0, "c"],
    "orderFlip": True,
    "origin": [0, 0, 0],
    "packetDur": 0.048,
    "packetFrequency": 5.0,
    "pausePlot": False,
    "pfGenTimeSeries": True,
    "pfMode": "ordered",
    "pfNReps": 14,
    "pfPostStim": 0,
    "pfPostStimDur": 60.0,
    "pfPreStim": 0,
    "pfPreStimDur": 60.0,
    "pfStimDur": 2.0,
    "pfStimList": [0, 0.032, 0.064, 0.128, 0.256, 0.5, 1, 2, 4, 8, 16],
    "phi": 0.0,
    "playbackIncrement": 1,
    "playerInitH": 0,
    "playerInitPos": [513, 510, 1.3],
    "plotOdourQuad": False,
    "posL": [510, 516, 0],
    "posR": [516, 516, 0],
    "quad": False,
    "race": "apple",
    "radius": 6.0,
    "randPos": False,
    "recordDur": 10.0,
    "recordFps": 30,
    "redTexPath": "models/tex/red.tga",
    "replayPath": "",
    "replayWorld": False,
    "resetObject": False,
    "serPort": "USB",
    "signFlip": True,
    "skyMap": "ame_siege.bam",
    "skyMapNull": "models/sky_null.egg",
    "speed": 0.0,
    "speedIncrement": 0.05,
    "spherePath": "models/sphereG.egg",
    "sphereScale": 1.0,
    "sphereZ": 0.0,
    "startDur": 12,
    "startHeading": 2.1,
    "stepDur": -1,
    "stepMode": True,
    "stopDur": 2,
    "toTuplify": ["camHpr", "posL", "posR", "origin", "camFOV", "playerInitPos"],
    "trackFly": True,
    "trajectoryUpdateInterval": 30,
    "treePath": "models/treeHighB.egg",
    "treeScale": 3.0,
    "treeTexPath": "models/tex/BarkBrown.tga",
    "treeZ": 0.0,
    "trialNo": 1,
    "useOdourMask": False,
    "useValve1": True,
    "useValve2": False,
    "verticalSlider": -32,
    "wbad": 0.0,
    "wbas": 0.0,
    "windDirection": 190,
    "windQuad": [-3, -3, -2, -2],
    "windQuadOpen": [90, 90, 90, 90],
    "windSpeed": 0.3,
    "windowHeight": 720,
    "windowWidth": 1280,
    "worldSize": 1025,
    # Modernized MultiMoVR v2 keys (shared contract with GUI)
    "trackerMode": "auto",
    "rekkeflyHost": "127.0.0.1",
    "rekkeflyUdpPort": 5601,
    "rekkeflyZmqPort": 9871,
    "telemetryPort": 5615,
    "telemetryEnabled": True,
    "displayMode": "single",
    "showHud": True,
    "hardwareMode": "auto",
}

_LEGACY_PREFIX_PATTERNS: tuple[tuple[re.Pattern[str], str], ...] = (
    # /home/<user>/catkin(_ws)/src/World/<rel> or .../world/<rel>
    (re.compile(r"^/home/[^/]+/catkin(?:_ws)?/src/[Ww]orld/+(.+)$"), r"\1"),
    # /home/<user>/catkin/src/beginner/scripts/panda/world/<rel> or nested catkin src
    (re.compile(r"^/home/[^/]+/catkin(?:_ws)?/src/.+?/[Ww]orld/+(.+)$"), r"\1"),
    # /home/<user>/catkin/src/helpingWorld/<rel>
    (re.compile(r"^/home/[^/]+/catkin(?:_ws)?/src/helpingWorld/+(.+)$"), r"helping/\1"),
    # /home/<user>/3D_Models/<rel>
    (re.compile(r"^/home/[^/]+/(3D_Models/.+)$"), r"models/\1"),
    # /media/<user>/<uuid>/<rel> -> bags/<rel> when external drive is absent
    (re.compile(r"^/media/[^/]+/[^/]+/+(.+)$"), r"bags/\1"),
)


def _is_ros_topic_list(val: str) -> bool:
    stripped = val.strip()
    if not stripped.startswith("/"):
        return False
    if " " in stripped and any(
        tok in stripped
        for tok in ("/kinefly", "/trajectory", "/rhag_camera", "/servo_camera")
    ):
        return True
    return stripped in ("/kinefly/flystate", "/trajectory")


def normalize_asset_path(val: Any, repo_root: Path | str = REPO_ROOT) -> Any:
    """Convert legacy hardcoded Linux lab paths into portable repo-relative POSIX paths."""
    if val is None:
        return ""
    if isinstance(val, Path):
        val = val.as_posix()
    elif not isinstance(val, str):
        return val
    if not val or _is_ros_topic_list(val):
        return val

    s = val.strip()
    if not s:
        return ""

    posix = s.replace("\\", "/")
    root_path = Path(repo_root).resolve()

    # If the path is inside repo_root, convert to clean repo-relative POSIX path
    try:
        candidate = Path(s)
        if candidate.is_absolute():
            resolved = candidate.resolve()
            try:
                rel = resolved.relative_to(root_path)
                return rel.as_posix()
            except ValueError:
                pass
            # Preserve genuinely existing absolute paths on the local host (e.g. tmp/test files)
            if candidate.exists():
                return candidate.as_posix()
    except OSError:
        pass

    for pattern, repl in _LEGACY_PREFIX_PATTERNS:
        m = pattern.match(posix)
        if m:
            posix = m.expand(repl)
            break

    while posix.startswith("./"):
        posix = posix[2:]

    return posix


def _resolve_config_path(path: Path | str | None) -> Path:
    if path is None:
        env_cfg = os.environ.get("MULTIMOVR_CONFIG", "").strip()
        if env_cfg:
            path = env_cfg
        elif JSON_VR_PATH.is_file():
            return JSON_VR_PATH
        else:
            return JSON_DEFAULT_PATH

    p = Path(path)
    if p.is_file():
        return p

    # Support shorthand preset names (e.g. "pf", "pf.json", "phase2/appleF_apple.json")
    for candidate in (
        REPO_ROOT / p,
        JSON_DIR / p,
        JSON_DIR / f"{p}.json",
    ):
        if candidate.is_file():
            return candidate
    return p


def load_parameters(
    path: Path | str | None = None,
    *,
    normalize_paths: bool = True,
    tuplify: bool = True,
) -> dict[str, Any]:
    """Load parameters merged onto DEFAULT_PARAMETERS with normalized portable paths."""
    params: dict[str, Any] = copy.deepcopy(DEFAULT_PARAMETERS)
    cfg_path = _resolve_config_path(path)

    if cfg_path.is_file():
        with cfg_path.open("r", encoding="utf-8") as f:
            loaded = json.load(f)
        if isinstance(loaded, dict):
            params.update(loaded)
    elif path is not None:
        raise FileNotFoundError(f"Configuration file not found: {path}")

    if normalize_paths:
        for key in ASSET_PATH_KEYS:
            if key in params and isinstance(params[key], str):
                params[key] = normalize_asset_path(params[key], repo_root=REPO_ROOT)

    # Ensure legacy 2D object positions (e.g. [32, 64] in human.json) have a Z coordinate
    for pos_key in ("posL", "posR", "origin", "playerInitPos"):
        val = params.get(pos_key)
        if isinstance(val, (list, tuple)) and len(val) == 2:
            params[pos_key] = [val[0], val[1], 0]

    if tuplify:
        for item in params.get("toTuplify", []):
            if item in params and isinstance(params[item], list):
                params[item] = tuple(params[item])

    return params


def _json_default(obj: Any) -> Any:
    if isinstance(obj, Path):
        return obj.as_posix()
    if isinstance(obj, tuple):
        return list(obj)
    if hasattr(obj, "tolist"):
        return obj.tolist()
    if hasattr(obj, "item"):
        return obj.item()
    raise TypeError(f"Object of type {type(obj).__name__} is not JSON serializable")


def save_parameters(params: dict[str, Any], path: Path | str | None = None) -> Path:
    """Persist parameters cleanly to JSON (atomically via temp file in the same folder)."""
    target = Path(path) if path is not None else JSON_VR_PATH
    target.parent.mkdir(parents=True, exist_ok=True)

    serializable: dict[str, Any] = {}
    tuple_keys: list[str] = list(params.get("toTuplify", []))
    for k, v in params.items():
        if k == "toTuplify":
            continue
        if isinstance(v, tuple):
            if k not in tuple_keys:
                tuple_keys.append(k)
            serializable[k] = list(v)
        elif k in ASSET_PATH_KEYS and isinstance(v, str):
            serializable[k] = normalize_asset_path(v, repo_root=REPO_ROOT)
        else:
            serializable[k] = v

    for k in DEFAULT_PARAMETERS["toTuplify"]:
        if k in serializable and k not in tuple_keys:
            tuple_keys.append(k)
    if tuple_keys or "toTuplify" in params:
        serializable["toTuplify"] = tuple_keys

    tmp_path = target.with_suffix(target.suffix + ".tmp")
    with tmp_path.open("w", encoding="utf-8") as f:
        json.dump(serializable, f, indent=2, sort_keys=True, default=_json_default)
        f.write("\n")
    tmp_path.replace(target)
    return target


def find_rekkefly_binary() -> str | None:
    """Locate the Rekkefly executable across macOS, Linux, Windows, and dev checkouts."""
    candidates: list[Path] = []

    env_bin = os.environ.get("REKKEFLY_BIN", "").strip()
    if env_bin:
        candidates.append(Path(env_bin).expanduser())

    which_bin = shutil.which("rekkefly")
    if which_bin:
        candidates.append(Path(which_bin))

    candidates.append(Path("/Applications/Rekkefly.app/Contents/MacOS/rekkefly"))

    exe_name = "rekkefly.exe" if os.name == "nt" else "rekkefly"
    candidates.append(REPO_ROOT.parent / "rekkefly" / "target" / "release" / exe_name)
    candidates.append(Path.home() / "src" / "rekkefly" / "target" / "release" / exe_name)
    candidates.append(Path("/usr/bin/rekkefly"))
    candidates.append(Path("/usr/local/bin/rekkefly"))

    local_app_data = os.environ.get("LOCALAPPDATA", "").strip()
    if local_app_data:
        candidates.append(Path(local_app_data) / "Programs" / "Rekkefly" / "rekkefly.exe")

    for cand in candidates:
        try:
            if cand.is_file() and os.access(cand, os.X_OK):
                return str(cand)
        except OSError:
            continue

    return None
