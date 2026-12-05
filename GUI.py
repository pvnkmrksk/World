#!/usr/bin/env python3
"""Primary MultiMoVR GUI entry point (`python GUI.py`).

Importing this module has zero side effects (no Qt application, ROS node, or
subprocess is started at import time). Exposes ``jsonVR`` and ``Gui`` for
backward compatibility.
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


class Gui:
    """Backward-compatible launcher wrapper around ``GUI.app.main``."""

    def __init__(self, argv: list[str] | None = None) -> None:
        self.exit_code = main(argv)


def main(argv: list[str] | None = None) -> int:
    from GUI.app import main as _app_main

    return _app_main(sys.argv[1:] if argv is None else argv)


if __name__ == "__main__":
    raise SystemExit(main())
