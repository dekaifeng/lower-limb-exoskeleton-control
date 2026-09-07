import json
from copy import deepcopy
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest

from exo_control.config import load_config
from exo_control.simulation.simulator import run_simulation
from exo_control.trajectories.course_gait import (
    CourseGait,
    CourseGaitDataset,
    FourierSeries,
    JointConvention,
)
from exo_control.trajectories.factory import build_gait

ROOT = Path(__file__).resolve().parents[1]


def write_example_course_data(directory: Path) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    phase = np.linspace(0.0, 1.0, 101)
    curves = {
        "Hip": 12.0 + 18.0 * np.cos(2.0 * np.pi * phase) - 2.0 * np.sin(4.0 * np.pi * phase),
        "Knee": 25.0 - 20.0 * np.cos(2.0 * np.pi * phase) + 4.0 * np.sin(4.0 * np.pi * phase),
        "Ankle": -15.0 + 8.0 * np.sin(2.0 * np.pi * phase),
    }
    subject_offsets = np.array([-1.0, 0.0, 1.0])[:, None]
    for joint, curve in curves.items():
        np.savetxt(
            directory / f"Comma_Separated_{joint}_Data.txt",
            curve[None, :] + subject_offsets,
            delimiter=",",
        )


def test_dataset_loads_matching_subject_cycles(tmp_path: Path) -> None:
    write_example_course_data(tmp_path)
    dataset = CourseGaitDataset.from_directory(tmp_path)
    assert dataset.subject_count == 3
    assert dataset.sample_count == 101
    np.testing.assert_allclose(dataset.phase[[0, -1]], [0.0, 1.0])
    np.testing.assert_allclose(dataset.mean_deg("hip")[[0, -1]], [30.0, 30.0])


def test_fourier_fit_is_periodic_and_has_analytic_derivatives(tmp_path: Path) -> None:
    write_example_course_data(tmp_path)
    gait = CourseGait(tmp_path, period=1.2, fourier_order=2)
    first = gait.evaluate(0.31)
    repeated = gait.evaluate(1.51)
    np.testing.assert_allclose(
        tuple(vars(first).values()), tuple(vars(repeated).values()), rtol=0.0, atol=1e-12
    )
    assert float(gait.summary()["joints"]["knee"]["fourier_fit_rmse_deg"]) < 1e-10

    epsilon = 1e-6
    before = gait.evaluate(0.31 - epsilon).knee
    after = gait.evaluate(0.31 + epsilon).knee
    finite_difference = (after - before) / (2.0 * epsilon)
    np.testing.assert_allclose(first.knee_velocity, finite_difference, rtol=1e-8, atol=1e-8)


def test_course_gait_runs_through_existing_simulator(tmp_path: Path) -> None:
    write_example_course_data(tmp_path)
    config = deepcopy(load_config(ROOT / "configs/default.yaml"))
    config["simulation"]["duration"] = 0.1
    config["gait"] = {
        "source": "course_data",
        "period": 1.2,
        "data_directory": str(tmp_path),
        "fourier_order": 2,
    }
    assert isinstance(build_gait(config), CourseGait)
    result = run_simulation(config, "inverse_dynamics")
    assert np.all(np.isfinite(result.knee))
    assert np.ptp(result.ankle_reference) > 0.0
    assert np.all(np.isfinite(result.assistance_torque))


def test_bundled_data_match_manifest_and_fit_regression() -> None:
    root = ROOT / "data/course"
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    for filename, digest in manifest["files"].items():
        assert sha256((root / "raw" / filename).read_bytes()).hexdigest() == digest
    gait = build_gait(load_config(ROOT / "configs/course_gait.example.yaml"))
    assert isinstance(gait, CourseGait)
    summary = gait.summary()
    assert (summary["subjects"], summary["samples_per_cycle"]) == (24, 101)
    assert summary["source_sha256"] == manifest["files"]
    np.testing.assert_allclose(
        [summary["joints"][j]["fourier_fit_rmse_deg"] for j in ("hip", "knee", "ankle")],
        [0.20099067, 0.15814015, 0.28926624],
        atol=1e-7,
        rtol=0,
    )


def test_period_scaling_and_second_derivative(tmp_path: Path) -> None:
    write_example_course_data(tmp_path)
    fast = CourseGait(tmp_path, period=1.2, fourier_order=2)
    slow = CourseGait(tmp_path, period=2.4, fourier_order=2)
    first, second = fast.evaluate(0.31), slow.evaluate(0.62)
    np.testing.assert_allclose(first.knee, second.knee, atol=1e-12)
    np.testing.assert_allclose(first.knee_velocity, 2 * second.knee_velocity, atol=1e-12)
    np.testing.assert_allclose(first.knee_acceleration, 4 * second.knee_acceleration, atol=1e-12)
    epsilon = 1e-6
    derivative = (
        fast.evaluate(0.31 + epsilon).knee_velocity
        - fast.evaluate(0.31 - epsilon).knee_velocity
    ) / (2 * epsilon)
    np.testing.assert_allclose(first.knee_acceleration, derivative, rtol=1e-8)


@pytest.mark.parametrize("order", [0, -1, 2.5, True, 50])
def test_rejects_invalid_fourier_order(order: int, tmp_path: Path) -> None:
    write_example_course_data(tmp_path)
    with pytest.raises(ValueError, match="Fourier order"):
        CourseGait(tmp_path, fourier_order=order)


@pytest.mark.parametrize("sign", [0, 2, float("nan"), float("inf")])
def test_rejects_non_sign_coordinate_transform(sign: float) -> None:
    with pytest.raises(ValueError, match="sign"):
        JointConvention(sign=sign).apply(np.array([1.0]))


def test_coordinate_transform_and_unknown_joint(tmp_path: Path) -> None:
    write_example_course_data(tmp_path)
    raw = CourseGait(tmp_path, fourier_order=2)
    mapped = CourseGait(
        tmp_path, fourier_order=2,
        conventions={"knee": JointConvention(sign=-1, offset_deg=10)},
    )
    np.testing.assert_allclose(
        mapped.evaluate(0.31).knee, -raw.evaluate(0.31).knee + np.deg2rad(10)
    )
    np.testing.assert_allclose(
        mapped.evaluate(0.31).knee_velocity, -raw.evaluate(0.31).knee_velocity
    )
    with pytest.raises(ValueError, match="unknown joints"):
        CourseGait(tmp_path, conventions={"kneee": JointConvention()})


@pytest.mark.parametrize("invalid", ["missing", "shape", "nonfinite"])
def test_rejects_incomplete_or_invalid_tables(invalid: str, tmp_path: Path) -> None:
    write_example_course_data(tmp_path)
    path = tmp_path / "Comma_Separated_Hip_Data.txt"
    if invalid == "missing":
        path.unlink()
        expected = FileNotFoundError
    else:
        values = np.ones((2, 9)) if invalid == "shape" else np.full((3, 101), np.nan)
        np.savetxt(path, values, delimiter=",")
        expected = ValueError
    with pytest.raises(expected):
        CourseGaitDataset.from_directory(tmp_path)


def test_legacy_period_and_explicit_override() -> None:
    config = load_config(ROOT / "configs/default.yaml")
    config["simulation"]["gait_period"] = 2.0
    assert build_gait(config).period == 2.0
    config["gait"]["period"] = 3.0
    del config["simulation"]["gait_period"]
    assert build_gait(config).period == 3.0


def test_rejects_nonfinite_evaluation() -> None:
    series = FourierSeries.fit(np.ones(101), 2)
    with pytest.raises(ValueError, match="time"):
        series.evaluate(float("nan"), 1.2)
    with pytest.raises(ValueError, match="period"):
        series.evaluate(0.0, float("inf"))
