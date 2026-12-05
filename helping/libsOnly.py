"""Lightweight compatibility imports (ROS-free and Qt-free)."""

from __future__ import annotations

import fractions
import json
import os
import pickle
import random
import subprocess
import sys
import time
import zipfile
from datetime import datetime, timedelta
from os import listdir
from os.path import isfile, join
from pathlib import Path

import numpy as np
import pandas as pd
from PIL import Image


def imread(path: str | Path) -> np.ndarray:
    """Read an image file into a NumPy array using Pillow (replaces skimage.io.imread)."""
    with Image.open(path) as img:
        return np.asarray(img)
