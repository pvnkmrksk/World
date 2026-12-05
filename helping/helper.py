"""Core serialization, parameter loading, and math helpers for MultiMoVR."""

from __future__ import annotations

import pickle
from pathlib import Path
from typing import Any

import numpy as np

from helping.config import load_parameters


def pickler(obj: Any, path: str | Path) -> None:
    """Pickle a Python object to disk."""
    with open(path, "wb") as pfile:
        pickle.dump(obj, pfile, protocol=pickle.HIGHEST_PROTOCOL)


def depickler(path: str | Path) -> Any:
    """Load a pickled Python object (with Python 2 latin1 fallback for archival bags)."""
    with open(path, "rb") as pfile:
        try:
            return pickle.load(pfile)
        except UnicodeDecodeError:
            pfile.seek(0)
            return pickle.load(pfile, encoding="latin1")


def paramsFromGUI(path: str | Path | None = None) -> dict[str, Any]:
    """Load configuration parameters without importing Qt or GUI modules."""
    return load_parameters(path)


def isInt(s: Any) -> bool:
    try:
        int(s)
        return True
    except (TypeError, ValueError):
        return False


def clamp(n: float, minn: float, maxn: float) -> float:
    """Clamp n into [minn, maxn]."""
    if n <= minn:
        return minn
    if n >= maxn:
        return maxn
    return n


def round_down(num: float, divisor: float) -> float:
    return num - (num % divisor)


def randIndexArray(count: int, shuffle: bool) -> np.ndarray:
    """Create an index array [0 .. count-1], optionally shuffled in place."""
    arr = np.arange(int(count))
    if shuffle:
        np.random.shuffle(arr)
    return arr
