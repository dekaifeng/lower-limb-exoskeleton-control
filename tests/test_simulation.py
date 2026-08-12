from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest

from exo_control.config import load_config
from exo_control.evaluation.metrics import compute_metrics
from exo_control.simulation.simulator import run_simulation

ROOT = Path(__file__).resolve().parents[1]


def short_config() -> dict:
    config = load_config(ROOT / "configs/default.yaml")
    config["simulation"]["duration"] = 0.3
    return config


def test_seeded_noise_is_reproducible() -> None:
    config = short_config()
    config["noise"]["enabled"] = True
    first = run_simulation(deepcopy(config), "pd", seed=17)
    second = run_simulation(deepcopy(config), "pd", seed=17)
    np.testing.assert_array_equal(first.knee, second.knee)
    np.testing.assert_array_equal(first.assistance_torque, second.assistance_torque)


def test_short_end_to_end_simulation_completes() -> None:
    result = run_simulation(short_config(), "inverse_dynamics")
    metrics = compute_metrics(result)
    assert result.time.size > 100
    assert np.all(np.isfinite(result.knee))
    assert np.isfinite(metrics["knee_rmse_rad"])
    assert np.max(np.abs(result.assistance_torque)) <= 35.0


def test_feedforward_improves_tracking_in_nominal_model() -> None:
    config = load_config(ROOT / "configs/default.yaml")
    config["simulation"]["duration"] = 1.2
    errors = {}
    for controller in ("none", "pd", "inverse_dynamics"):
        result = run_simulation(config, controller)
        errors[controller] = float(compute_metrics(result)["knee_rmse_rad"])
    assert errors["inverse_dynamics"] < errors["pd"] < errors["none"]


def test_nominal_core_result_is_unchanged_by_ros_adapters() -> None:
    result = run_simulation(load_config(ROOT / "configs/default.yaml"), "inverse_dynamics")
    metrics = compute_metrics(result)
    assert float(metrics["knee_rmse_rad"]) == pytest.approx(0.012174429828559874)
    assert float(metrics["peak_assistance_torque_nm"]) == pytest.approx(4.652464762259105)
