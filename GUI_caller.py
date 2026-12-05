#!/usr/bin/env python3
"""Backward-compatible MultiMoVR GUI entry point (`python GUI_caller.py`).

Historically ``helping/helper.py`` executed ``from GUI_caller import jsonVR`` at
module import time. This module therefore performs zero Qt, ROS, serial, or
subprocess initialization on import while launching the modernized Qt6 GUI when
executed as a script.
"""

from __future__ import annotations

import sys

from GUI.config_bridge import (
    JSON_DEFAULT_PATH,
    JSON_DIR,
    JSON_USER_RECENT_PATH,
    JSON_VR_PATH,
    REPO_ROOT,
)

pathRun: str = str(REPO_ROOT)
pathJson: str = f"{JSON_DIR}/"
pathModel: str = f"{REPO_ROOT / 'models'}/"
jsonDefault: str = str(JSON_DEFAULT_PATH)
jsonRecent: str = str(JSON_USER_RECENT_PATH)
jsonCurrent: str = jsonRecent
jsonVR: str = str(JSON_VR_PATH)

__Version__ = "4.0"


def main(argv: list[str] | None = None) -> int:
    from GUI.app import main as _app_main

    return _app_main(sys.argv[1:] if argv is None else argv)


if __name__ == "__main__":
    raise SystemExit(main())
