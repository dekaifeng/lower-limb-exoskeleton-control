"""Configuration loading and validation."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Any

import yaml


def load_config(path: str | Path) -> dict[str, Any]:
    with Path(path).open(encoding="utf-8") as stream:
        loaded = yaml.safe_load(stream)
    if not isinstance(loaded, dict):
        raise ValueError("configuration root must be a mapping")
    config = deepcopy(loaded)
    required = {
        "simulation",
        "model",
        "human",
        "controller",
        "noise",
        "disturbance",
        "experiments",
    }
    missing = required - set(config)
    if missing:
        raise ValueError(f"configuration is missing sections: {sorted(missing)}")
    return config
