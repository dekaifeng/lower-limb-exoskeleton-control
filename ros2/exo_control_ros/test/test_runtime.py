from pathlib import Path

import pytest
from exo_control_ros.runtime import ControllerRuntime

from exo_control.config import load_config
from exo_control.trajectories.synthetic_gait import SyntheticGait

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize(
    ("requested", "actual"),
    [("none", "none"), ("pd", "pd"), ("inverse_dynamics", "inverse_dynamics")],
)
def test_parameters_create_all_controller_types(requested: str, actual: str) -> None:
    runtime = ControllerRuntime(requested, load_config(ROOT / "configs/default.yaml"), 0.002)
    assert runtime.controller.name == actual


def test_controller_waits_for_complete_inputs() -> None:
    runtime = ControllerRuntime(
        "inverse_dynamics", load_config(ROOT / "configs/default.yaml"), 0.002
    )
    assert runtime.compute_if_ready() is None
    runtime.set_reference(SyntheticGait().evaluate(0.0))
    assert runtime.compute_if_ready() is None
    runtime.set_knee_state(0.2, 0.0)
    assert runtime.compute_if_ready() is not None
