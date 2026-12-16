"""Fixed-step knee simulation with prescribed hip motion."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from exo_control.controllers.dob_controller import DisturbanceObserverController
from exo_control.controllers.inverse_dynamics import InverseDynamicsController
from exo_control.controllers.pd_controller import (
    ControlLimits,
    NoAssistanceController,
    PDController,
)
from exo_control.models.planar_leg import LegParameters, PlanarLegModel
from exo_control.trajectories.factory import build_gait


@dataclass(frozen=True)
class SimulationResult:
    controller: str
    scenario: str
    time: NDArray[np.float64]
    hip: NDArray[np.float64]
    knee_reference: NDArray[np.float64]
    ankle_reference: NDArray[np.float64]
    knee: NDArray[np.float64]
    knee_velocity: NDArray[np.float64]
    assistance_torque: NDArray[np.float64]
    human_torque: NDArray[np.float64]
    disturbance_torque: NDArray[np.float64]
    disturbance_end: float | None


def parameters_from_config(config: dict[str, Any], scale: float = 1.0) -> LegParameters:
    parameters = LegParameters(**config["model"])
    return parameters.scaled_mass_and_inertia(scale) if scale != 1.0 else parameters


def _limits(config: dict[str, Any]) -> ControlLimits:
    values = config["controller"]
    return ControlLimits(
        torque=float(values["torque_limit"]),
        torque_rate=float(values["torque_rate_limit"]),
        measurement_filter_alpha=float(values["measurement_filter_alpha"]),
    )


def build_controller(name: str, config: dict[str, Any], dt: float) -> PDController:
    limits = _limits(config)
    values = config["controller"]
    normalized = name.lower().replace("-", "_")
    if normalized in {"none", "baseline", "no_assistance"}:
        return NoAssistanceController(limits, dt)
    if normalized in {"pd", "impedance"}:
        return PDController(float(values["kp"]), float(values["kd"]), limits, dt)
    if normalized in {"inverse_dynamics", "feedforward", "ff_pd"}:
        nominal_model = PlanarLegModel(parameters_from_config(config))
        return InverseDynamicsController(
            float(values["kp"]),
            float(values["kd"]),
            limits,
            dt,
            nominal_model,
            float(values.get("feedforward_scale", 1.0)),
        )
    if normalized in {"dob", "dob_pd", "dob_impedance"}:
        nominal_model = PlanarLegModel(parameters_from_config(config))
        nominal_inertia = float(nominal_model.mass_matrix([0.0, 0.0])[1, 1])
        return DisturbanceObserverController(
            float(values["kp"]),
            float(values["kd"]),
            limits,
            dt,
            nominal_inertia=nominal_inertia,
            observer_bandwidth=float(values.get("observer_bandwidth", 40.0)),
            compensation_gain=float(values.get("compensation_gain", 1.0)),
        )
    raise ValueError(f"unknown controller: {name}")


def run_simulation(
    config: dict[str, Any],
    controller_name: str,
    *,
    scenario: str = "nominal",
    plant_parameter_scale: float | None = None,
    seed: int | None = None,
) -> SimulationResult:
    """Simulate one controller/scenario pair using semi-implicit Euler."""
    sim = config["simulation"]
    dt, duration = float(sim["dt"]), float(sim["duration"])
    if dt <= 0 or duration <= dt:
        raise ValueError("simulation dt and duration are invalid")
    if plant_parameter_scale is None:
        plant_parameter_scale = float(sim.get("plant_parameter_scale", 1.0))
    time = np.arange(0.0, duration + 0.5 * dt, dt)
    gait = build_gait(config)
    plant = PlanarLegModel(parameters_from_config(config, plant_parameter_scale))
    controller = build_controller(controller_name, config, dt)
    rng = np.random.default_rng(int(sim["seed"] if seed is None else seed))

    count = time.size
    hip = np.empty(count)
    knee_ref = np.empty(count)
    ankle_ref = np.empty(count)
    knee = np.empty(count)
    knee_velocity = np.empty(count)
    assistance = np.zeros(count)
    human = np.zeros(count)
    disturbance = np.zeros(count)

    initial = gait.evaluate(0.0)
    knee[0] = initial.knee + float(sim.get("initial_knee_offset", 0.08))
    knee_velocity[0] = initial.knee_velocity
    noise = config["noise"]
    disturbance_cfg = config["disturbance"]
    noise_enabled = bool(noise.get("enabled", False))
    angle_std = float(noise["angle_std"])
    velocity_std = float(noise["velocity_std"])
    disturbance_enabled = bool(disturbance_cfg.get("enabled", False))
    dist_start = float(disturbance_cfg["start"])
    dist_end = dist_start + float(disturbance_cfg["duration"])
    dist_torque = float(disturbance_cfg["torque"])
    human_kp = float(config["human"]["kp"])
    human_kd = float(config["human"]["kd"])

    for index, current_time in enumerate(time):
        reference = gait.evaluate(current_time)
        hip[index], knee_ref[index], ankle_ref[index] = (
            reference.hip,
            reference.knee,
            reference.ankle,
        )
        measured_q = knee[index] + (rng.normal(0.0, angle_std) if noise_enabled else 0.0)
        measured_dq = knee_velocity[index] + (
            rng.normal(0.0, velocity_std) if noise_enabled else 0.0
        )
        assistance[index] = controller.compute(measured_q, measured_dq, reference)
        human[index] = human_kp * (reference.knee - knee[index]) + human_kd * (
            reference.knee_velocity - knee_velocity[index]
        )
        if disturbance_enabled and dist_start <= current_time < dist_end:
            disturbance[index] = dist_torque

        if index == count - 1:
            break
        q = np.array([reference.hip, knee[index]])
        dq = np.array([reference.hip_velocity, knee_velocity[index]])
        total_knee_torque = assistance[index] + human[index] + disturbance[index]
        acceleration = plant.knee_acceleration(q, dq, reference.hip_acceleration, total_knee_torque)
        knee_velocity[index + 1] = knee_velocity[index] + acceleration * dt
        knee[index + 1] = knee[index] + knee_velocity[index + 1] * dt

    disturbance_end = dist_end if disturbance_enabled else None
    return SimulationResult(
        controller=controller.name,
        scenario=scenario,
        time=time,
        hip=hip,
        knee_reference=knee_ref,
        ankle_reference=ankle_ref,
        knee=knee,
        knee_velocity=knee_velocity,
        assistance_torque=assistance,
        human_torque=human,
        disturbance_torque=disturbance,
        disturbance_end=disturbance_end,
    )
