#!/usr/bin/env python3
"""Main entry point for MultiMoVR 3D virtual reality arena."""

from __future__ import annotations

from classes.cli import main_vr
from classes.myApp import MyApp, e  # noqa: F401 (re-exported for backwards compatibility)


if __name__ == "__main__":
    raise SystemExit(main_vr())
