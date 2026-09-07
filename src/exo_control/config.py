"""Configuration loading and validation."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Any

import yaml


def load_config(path: str | Path) -> dict[str, Any]:
    config_path = Path(path)
    with config_path.open(encoding="utf-8") as stream:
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
    gait = config.get("gait")
    if gait is not None:
        if not isinstance(gait, dict):
            raise ValueError("gait section must be a mapping")
        source = str(gait.get("source", "synthetic")).lower().replace("-", "_")
        if source in {"course", "course_data"}:
            if "data_directory" not in gait:
                raise ValueError("course gait configuration requires data_directory")
            data_directory = Path(str(gait["data_directory"]))
            if not data_directory.is_absolute():
                data_directory = (config_path.resolve().parent / data_directory).resolve()
            gait["data_directory"] = str(data_directory)
    return config
