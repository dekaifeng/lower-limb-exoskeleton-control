from __future__ import annotations

import ctypes
import subprocess
from pathlib import Path

import numpy as np
import pytest

from embedded.tools.compare_with_python import (
    CMeasurement,
    CReference,
    initialize_c_controller,
    load_library,
    parity_statistics,
)
from exo_control.config import load_config

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def embedded_library() -> ctypes.CDLL:
    library_path = ROOT / "embedded/build/libexo_control.so"
    if not library_path.exists():
        subprocess.run(
            ["cmake", "-S", "embedded", "-B", "embedded/build", "-DCMAKE_BUILD_TYPE=Release"],
            cwd=ROOT,
            check=True,
        )
        subprocess.run(
            ["cmake", "--build", "embedded/build", "--parallel"], cwd=ROOT, check=True
        )
    return load_library(library_path)


def test_three_modes_match_python_with_strict_float_tolerances(embedded_library) -> None:
    rows = {
        row["controller"]: row
        for row in parity_statistics(embedded_library, load_config(ROOT / "configs/default.yaml"))
    }
    assert float(rows["none"]["max_abs_difference_nm"]) == 0.0
    assert float(rows["pd"]["max_abs_difference_nm"]) < 1.0e-4
    assert float(rows["inverse_dynamics"]["max_abs_difference_nm"]) < 1.0e-3
    assert bool(rows["pd"]["saturation_reached"])
    assert bool(rows["pd"]["rate_limit_reached"])
    assert bool(rows["inverse_dynamics"]["saturation_reached"])
    assert bool(rows["inverse_dynamics"]["rate_limit_reached"])
    assert all(float(row["peak_c_torque_nm"]) <= 35.0 for row in rows.values())
    assert all(float(row["max_step_change_nm"]) <= 0.60001 for row in rows.values())
    assert all(np.isfinite(float(row["peak_c_torque_nm"])) for row in rows.values())


def test_c_api_rejects_nonfinite_input_with_defined_zero_output(embedded_library) -> None:
    config = load_config(ROOT / "configs/default.yaml")
    controller = initialize_c_controller(embedded_library, config, "inverse_dynamics")
    reference = CReference(float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0)
    measurement = CMeasurement(0.0, 0.0)
    output = ctypes.c_float(123.0)
    status = embedded_library.exo_controller_step(
        ctypes.byref(controller),
        ctypes.byref(reference),
        ctypes.byref(measurement),
        ctypes.byref(output),
    )
    assert status != 0
    assert output.value == 0.0
