from copy import deepcopy
from pathlib import Path

import numpy as np

from exo_control.config import load_config
from exo_control.controllers.dob_controller import DisturbanceObserverController
from exo_control.controllers.pd_controller import ControlLimits, PDController
from exo_control.evaluation.metrics import compute_metrics
from exo_control.simulation.simulator import run_simulation
from exo_control.trajectories.synthetic_gait import GaitState, SyntheticGait

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "configs" / "default.yaml"


def test_dob_converges_to_constant_external_torque() -> None:
    dt = 0.002
    inertia = 0.18
    constant_disturbance = -8.5
    limits = ControlLimits(torque=35.0, torque_rate=300.0, measurement_filter_alpha=1.0)
    controller = DisturbanceObserverController(
        kp=25.0,
        kd=4.0,
        limits=limits,
        dt=dt,
        nominal_inertia=inertia,
        observer_bandwidth=40.0,
    )
    reference = GaitState(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0)
    q = 0.5
    dq = 0.0
    for _ in range(400):
        tau = controller.compute(q, dq, reference)
        ddq = (tau + constant_disturbance) / inertia
        dq += ddq * dt
        q += dq * dt

    assert abs(controller.disturbance_estimate - constant_disturbance) < 0.05


def test_dob_pd_reduces_rmse_under_sustained_external_disturbance() -> None:
    config = deepcopy(load_config(DEFAULT_CONFIG))
    config["disturbance"]["enabled"] = True
    config["disturbance"]["start"] = 2.0
    config["disturbance"]["duration"] = 0.8
    config["disturbance"]["torque"] = -14.0

    pd_result = run_simulation(config, "pd", scenario="sustained_push")
    dob_result = run_simulation(config, "dob_pd", scenario="sustained_push")

    pd_rmse = float(compute_metrics(pd_result)["knee_rmse_rad"])
    dob_rmse = float(compute_metrics(dob_result)["knee_rmse_rad"])
    assert dob_rmse < 0.5 * pd_rmse


def test_dob_respects_torque_saturation_and_slew_rate_under_large_disturbance() -> None:
    dt = 0.002
    inertia = 0.18
    limits = ControlLimits(torque=20.0, torque_rate=250.0, measurement_filter_alpha=1.0)
    controller = DisturbanceObserverController(
        kp=40.0,
        kd=5.0,
        limits=limits,
        dt=dt,
        nominal_inertia=inertia,
        observer_bandwidth=50.0,
    )
    reference = SyntheticGait().evaluate(0.0)
    q = reference.knee
    dq = 0.0
    torques: list[float] = []
    for _ in range(300):
        tau = controller.compute(q, dq, reference)
        torques.append(tau)
        ddq = (tau - 60.0) / inertia
        dq += ddq * dt
        q += dq * dt

    torque_array = np.asarray(torques)
    max_step = limits.torque_rate * dt + 1e-9
    assert np.all(np.abs(torque_array) <= limits.torque + 1e-9)
    assert np.all(np.abs(np.diff(torque_array)) <= max_step)
    assert np.max(np.abs(torque_array)) == limits.torque


def test_zero_bandwidth_dob_matches_pd_and_reset_clears_observer() -> None:
    dt = 0.002
    limits = ControlLimits()
    pd = PDController(28.0, 4.0, limits, dt)
    dob = DisturbanceObserverController(
        28.0, 4.0, limits, dt, nominal_inertia=0.18, observer_bandwidth=0.0
    )
    gait = SyntheticGait()
    for step in range(25):
        ref = gait.evaluate(step * dt)
        assert dob.compute(ref.knee - 0.1, ref.knee_velocity + 0.2, ref) == pd.compute(
            ref.knee - 0.1, ref.knee_velocity + 0.2, ref
        )

    active_dob = DisturbanceObserverController(
        28.0, 4.0, limits, dt, nominal_inertia=0.18, observer_bandwidth=40.0
    )
    ref = gait.evaluate(0.0)
    active_dob.compute(0.0, 0.0, ref)
    active_dob.compute(0.0, -2.0, ref)
    assert active_dob.disturbance_estimate != 0.0
    active_dob.reset()
    assert active_dob.disturbance_estimate == 0.0
