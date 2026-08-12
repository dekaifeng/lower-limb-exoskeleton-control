"""Tracking and actuation metrics."""

from __future__ import annotations

import math

import numpy as np

from exo_control.simulation.simulator import SimulationResult


def _recovery_time(
    result: SimulationResult,
    threshold: float,
    dwell_time: float,
) -> float:
    if result.disturbance_end is None:
        return math.nan
    error = np.abs(result.knee_reference - result.knee)
    after = np.flatnonzero(result.time >= result.disturbance_end)
    if after.size == 0:
        return math.nan
    dt = float(result.time[1] - result.time[0])
    dwell_samples = max(1, int(np.ceil(dwell_time / dt)))
    for index in after:
        stop = index + dwell_samples
        if stop <= error.size and np.all(error[index:stop] <= threshold):
            return float(result.time[index] - result.disturbance_end)
    return math.nan


def compute_metrics(
    result: SimulationResult,
    *,
    recovery_threshold: float = 0.05,
    recovery_dwell: float = 0.15,
) -> dict[str, float | str]:
    error = result.knee_reference - result.knee
    torque = result.assistance_torque
    return {
        "scenario": result.scenario,
        "controller": result.controller,
        "knee_rmse_rad": float(np.sqrt(np.mean(error**2))),
        "knee_mae_rad": float(np.mean(np.abs(error))),
        "max_error_rad": float(np.max(np.abs(error))),
        "peak_assistance_torque_nm": float(np.max(np.abs(torque))),
        "rms_control_effort_nm": float(np.sqrt(np.mean(torque**2))),
        "disturbance_recovery_time_s": _recovery_time(
            result, recovery_threshold, recovery_dwell
        ),
    }
