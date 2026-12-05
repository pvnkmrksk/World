"""Legacy fallback parameter dictionary (delegating to helping.config)."""

from __future__ import annotations

import copy
from helping.config import DEFAULT_PARAMETERS

parameters = copy.deepcopy(DEFAULT_PARAMETERS)
