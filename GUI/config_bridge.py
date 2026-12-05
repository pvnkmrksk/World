"""Shared configuration bridge between MultiMoVR GUI and simulation core.

Delegates to ``helping.config`` when present (integrated repository) and falls
back to an identical built-in pure-Python implementation when running in an
isolated GUI worktree or standalone environment. Zero Qt, ROS, serial, or
Panda3D imports occur in this module.
"""

from __future__ import annotations

import copy
import json
import os
import re
import shutil
import sys
from pathlib import Path
from typing import Any

_FALLBACK_REPO_ROOT = Path(__file__).resolve().parent.parent
_FALLBACK_JSON_DIR = _FALLBACK_REPO_ROOT / "GUI" / "jsonFiles"
_FALLBACK_JSON_VR_PATH = _FALLBACK_JSON_DIR / "VR.json"
_FALLBACK_JSON_DEFAULT_PATH = _FALLBACK_JSON_DIR / "default.json"

TUPLIFY_KEYS: list[str] = [
    "camHpr",
    "posL",
    "posR",
    "origin",
    "camFOV",
    "playerInitPos",
]

ASSET_PATH_KEYS: set[str] = {
    "beepPath",
    "frameRecordPath",
    "greenTexPath",
    "modelHeightMap",
    "modelTextureMap",
    "modelTextureMapNull",
    "object1",
    "object2",
    "odour1",
    "odour2",
    "odour3",
    "odour4",
    "odour1Mask",
    "odour2Mask",
    "odour3Mask",
    "odour4Mask",
    "redTexPath",
    "replayPath",
    "skyMap",
    "skyMapNull",
    "spherePath",
    "treePath",
    "treeTexPath",
}

_FALLBACK_DEFAULT_PARAMETERS: dict[str, Any] = {
    # Core experiment & general controls
    "DCoffset": 0.0,
    "DCoffsetIncrement": 0.001,
    "area": 8,
    "areaMode": True,
    "bagFullTopics": (
        "/rhag_camera/image_raw/compressed /kinefly/image_output "
        "/servo_camera/image_raw/compressed /kinefly/flystate /trajectory  "
    ),
    "bagTrajTopics": "/kinefly/flystate /trajectory ",
    "bboxDist": 1.0,
    "beepPath": "models/sounds/beep.wav",
    "boutNum": 1,
    "camFOV": (120, 40),
    "camHpr": (0, 0, 0),
    "captureScale": 1.0,
    "captureStart": 0,
    "durList": [6, 6, 6, 6, 6, 6],
    "durListGen": False,
    "emergence": "2018-06-28",
    "factorDur": 0.65,
    "fly": "apple59",
    "fps": 165,
    "frameNum": 0,
    "frameRecord": False,
    "frameRecordPath": "frames/test/test1",
    "gain": 16,
    "gainIncrement": 0.02,
    "generateWorld": True,
    "gpMode": True,
    "greenTexPath": "models/green.tga",
    "headingListGen": False,
    "headingRate": [0.25, 0.5, 1, 2, 4, 8],
    "humanDisplay": False,
    "imposeStimulus": False,
    "interTrial": 3,
    "intraTrial": 3,
    "loadNullGrass": False,
    "loadNullModels": False,
    "loadNullSky": False,
    "loadOdour": False,
    "loadTrajectory": False,
    "loadWind": False,
    "loadWorld": True,
    "loadingString": "01",
    "lockFps": True,
    "maxBoutDur": 60,
    "maxDistance": 99,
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
    "origin": (0, 0, 0),
    "packetDur": 0.048,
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
    "playerInitPos": (513, 513, 1.3),
    "plotOdourQuad": False,
    "posL": (510, 516, 0),
    "posR": (516, 516, 0),
    "quad": False,
    "race": "apple",
    "radius": 6.0,
    "randPos": False,
    "recordDur": 10.0,
    "recordFps": 30,
    "redTexPath": "models/red.tga",
    "replayPath": "",
    "replayWorld": False,
    "resetObject": False,
    "signFlip": True,
    "skyMap": "ame_siege.bam",
    "skyMapNull": "models/sky_null.egg",
    "speed": 0.0,
    "speedIncrement": 0.05,
    "spherePath": "models/sphere.egg",
    "sphereScale": 3.0,
    "sphereZ": 0.0,
    "startDur": 12,
    "startHeading": 2.1,
    "stepDur": -1,
    "stepMode": True,
    "stopDur": 2,
    "toTuplify": list(TUPLIFY_KEYS),
    "trackFly": True,
    "trajectoryUpdateInterval": 30,
    "treePath": "models/treeHighB.egg",
    "treeScale": 0.1,
    "treeTexPath": "models/BarkBrown.tga",
    "treeZ": 0.0,
    "trialNo": 1,
    "useOdourMask": False,
    "useValve1": True,
    "useValve2": False,
    "verticalSlider": -32,
    "wbad": 0,
    "wbas": 0,
    "windDirection": 190,
    "windQuad": [-3, -3, -2, -2],
    "windQuadOpen": [90, 90, 90, 90],
    "windSpeed": 0.3,
    "windowHeight": 2560,
    "windowWidth": 4320,
    "worldSize": 1025,
    # Shared modern MultiMoVR + Rekkefly parameters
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

_LEGACY_PREFIX_PATTERNS = [
    # /home/<user>/catkin(_ws)/src/World/... or world/...
    (re.compile(r"^/home/[^/]+/catkin(?:_ws)?/src/[Ww]orld/+"), ""),
    # /home/behaviour/catkin/src/beginner/scripts/panda/world/...
    (re.compile(r"^/home/[^/]+/catkin(?:_ws)?/src/.+?/[Ww]orld/+"), ""),
    # /home/<user>/catkin/src/helpingWorld/...
    (re.compile(r"^/home/[^/]+/catkin(?:_ws)?/src/helpingWorld/+"), "helping/"),
    # /home/<user>/3D_Models/...
    (re.compile(r"^/home/[^/]+/3D_Models/+"), "models/3D_Models/"),
    # /media/<user>/<drive-uuid>/...
    (re.compile(r"^/media/[^/]+/[^/]+/+"), "bags/"),
]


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


def _fallback_normalize_asset_path(
    val: Any, repo_root: Path = _FALLBACK_REPO_ROOT
) -> Any:
    """Convert legacy hardcoded lab paths into portable repo-relative POSIX paths."""
    if not isinstance(val, str):
        return val
    if not val or _is_ros_topic_list(val):
        return val

    normalized = val.replace("\\", "/").strip()
    for pattern, replacement in _LEGACY_PREFIX_PATTERNS:
        if pattern.search(normalized):
            normalized = pattern.sub(replacement, normalized)
            break

    # Convert local absolute paths inside repo_root to repo-relative POSIX paths
    if normalized.startswith("/"):
        try:
            rel = Path(normalized).resolve().relative_to(repo_root.resolve())
            return rel.as_posix()
        except Exception:
            pass

    return normalized


def _fallback_load_parameters(path: str | Path | None = None) -> dict[str, Any]:
    """Load parameters from JSON merged onto DEFAULT_PARAMETERS with tuple restoration."""
    params = copy.deepcopy(_FALLBACK_DEFAULT_PARAMETERS)
    target = Path(path) if path is not None else _FALLBACK_JSON_VR_PATH
    if not target.exists() and path is None and _FALLBACK_JSON_DEFAULT_PATH.exists():
        target = _FALLBACK_JSON_DEFAULT_PATH

    if target.exists():
        with open(target, "r", encoding="utf-8") as fp:
            loaded = json.load(fp)
        if isinstance(loaded, dict):
            for k, v in loaded.items():
                if k in ASSET_PATH_KEYS or (isinstance(v, str) and not _is_ros_topic_list(v)):
                    params[k] = _fallback_normalize_asset_path(v, _FALLBACK_REPO_ROOT)
                else:
                    params[k] = v

    tuplify = list(params.get("toTuplify", TUPLIFY_KEYS))
    for key in TUPLIFY_KEYS:
        if key not in tuplify:
            tuplify.append(key)
    for key in tuplify:
        if key in params and isinstance(params[key], (list, tuple)):
            params[key] = tuple(params[key])
    params["toTuplify"] = tuplify
    return params


def _fallback_save_parameters(params: dict[str, Any], path: str | Path) -> Path:
    """Serialize parameters to JSON cleanly with deterministic key ordering."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)

    serializable: dict[str, Any] = {}
    tuple_keys: list[str] = []

    for k, v in params.items():
        if k == "toTuplify":
            continue
        if isinstance(v, tuple):
            tuple_keys.append(k)
            serializable[k] = list(v)
        elif k in ASSET_PATH_KEYS and isinstance(v, str):
            serializable[k] = _fallback_normalize_asset_path(v, _FALLBACK_REPO_ROOT)
        else:
            serializable[k] = v

    for k in TUPLIFY_KEYS:
        if k in serializable and k not in tuple_keys:
            tuple_keys.append(k)
    serializable["toTuplify"] = tuple_keys

    with open(target, "w", encoding="utf-8") as fp:
        json.dump(serializable, fp, indent=2, sort_keys=True)
        fp.write("\n")

    return target


def _fallback_find_rekkefly_binary() -> str | None:
    """Discover an installed or locally built Rekkefly executable across OSes."""
    env_bin = os.environ.get("REKKEFLY_BIN", "").strip()
    if env_bin and Path(env_bin).is_file():
        return str(Path(env_bin))

    which_bin = shutil.which("rekkefly")
    if which_bin:
        return which_bin

    candidates: list[Path] = [
        Path("/Applications/Rekkefly.app/Contents/MacOS/rekkefly"),
        _FALLBACK_REPO_ROOT.parent / "rekkefly" / "target" / "release" / "rekkefly",
        Path.home() / "src" / "rekkefly" / "target" / "release" / "rekkefly",
        Path.home() / ".cargo" / "bin" / "rekkefly",
        Path("/usr/local/bin/rekkefly"),
        Path("/usr/bin/rekkefly"),
    ]
    local_app_data = os.environ.get("LOCALAPPDATA", "")
    if local_app_data:
        candidates.append(Path(local_app_data) / "Programs" / "Rekkefly" / "rekkefly.exe")

    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    return None


def get_rekkefly_config_dir() -> Path:
    """Return the platform-specific Rekkefly configuration directory."""
    if sys.platform == "darwin":
        user_dir = Path.home() / "Library" / "Application Support" / "Rekkefly" / "configs"
    elif os.name == "nt":
        appdata = os.environ.get("APPDATA", str(Path.home()))
        user_dir = Path(appdata) / "Rekkefly" / "configs"
    else:
        xdg = os.environ.get("XDG_CONFIG_HOME", str(Path.home() / ".config"))
        user_dir = Path(xdg) / "rekkefly" / "configs"

    if user_dir.exists():
        return user_dir

    for alt in (
        REPO_ROOT.parent / "rekkefly" / "configs",
        Path.home() / "src" / "rekkefly" / "configs",
    ):
        if alt.exists():
            return alt

    return user_dir


def get_user_recent_path() -> Path:
    """Return the path used for GUI user session persistence (never dirtying default.json)."""
    env_override = os.environ.get("MULTIMOVR_RECENT_PATH", "").strip()
    if env_override:
        return Path(env_override)
    return JSON_DIR / "user_recent.json"


# Delegate to ``helping.config`` when present in the merged repository
try:
    from helping import config as _hc  # type: ignore[import-not-found,attr-defined]
except Exception:
    _hc = None

if _hc is not None and hasattr(_hc, "DEFAULT_PARAMETERS"):
    REPO_ROOT: Path = Path(getattr(_hc, "REPO_ROOT", _FALLBACK_REPO_ROOT))
    JSON_DIR: Path = Path(getattr(_hc, "JSON_DIR", _FALLBACK_JSON_DIR))
    JSON_VR_PATH: Path = Path(getattr(_hc, "JSON_VR_PATH", _FALLBACK_JSON_VR_PATH))
    JSON_DEFAULT_PATH: Path = Path(
        getattr(_hc, "JSON_DEFAULT_PATH", _FALLBACK_JSON_DEFAULT_PATH)
    )
    DEFAULT_PARAMETERS: dict[str, Any] = {
        **_FALLBACK_DEFAULT_PARAMETERS,
        **dict(getattr(_hc, "DEFAULT_PARAMETERS")),
    }
    normalize_asset_path = getattr(
        _hc, "normalize_asset_path", _fallback_normalize_asset_path
    )
    load_parameters = getattr(_hc, "load_parameters", _fallback_load_parameters)
    save_parameters = getattr(_hc, "save_parameters", _fallback_save_parameters)
    find_rekkefly_binary = getattr(
        _hc, "find_rekkefly_binary", _fallback_find_rekkefly_binary
    )
else:
    REPO_ROOT = _FALLBACK_REPO_ROOT
    JSON_DIR = _FALLBACK_JSON_DIR
    JSON_VR_PATH = _FALLBACK_JSON_VR_PATH
    JSON_DEFAULT_PATH = _FALLBACK_JSON_DEFAULT_PATH
    DEFAULT_PARAMETERS = copy.deepcopy(_FALLBACK_DEFAULT_PARAMETERS)
    normalize_asset_path = _fallback_normalize_asset_path
    load_parameters = _fallback_load_parameters
    save_parameters = _fallback_save_parameters
    find_rekkefly_binary = _fallback_find_rekkefly_binary

JSON_USER_RECENT_PATH: Path = get_user_recent_path()

__all__ = [
    "REPO_ROOT",
    "JSON_DIR",
    "JSON_VR_PATH",
    "JSON_DEFAULT_PATH",
    "JSON_USER_RECENT_PATH",
    "TUPLIFY_KEYS",
    "ASSET_PATH_KEYS",
    "DEFAULT_PARAMETERS",
    "normalize_asset_path",
    "load_parameters",
    "save_parameters",
    "find_rekkefly_binary",
    "get_rekkefly_config_dir",
    "get_user_recent_path",
]
