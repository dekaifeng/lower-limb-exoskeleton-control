"""Analytic, explicitly synthetic periodic gait reference."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class GaitState:
    hip: float
    hip_velocity: float
    hip_acceleration: float
    knee: float
    knee_velocity: float
    knee_acceleration: float
    ankle: float = 0.0
    ankle_velocity: float = 0.0
    ankle_acceleration: float = 0.0


class SyntheticGait:
    """Small Fourier series chosen for demonstration, not clinical fidelity."""

    def __init__(self, period: float = 1.2) -> None:
        if period <= 0:
            raise ValueError("period must be positive")
        self.period = period
        self.omega = 2.0 * np.pi / period

    def evaluate(self, time: float) -> GaitState:
        w, t = self.omega, float(time)
        hip = 0.24 * np.sin(w * t) - 0.045 * np.sin(2.0 * w * t + 0.2)
        hip_d = 0.24 * w * np.cos(w * t) - 0.09 * w * np.cos(2.0 * w * t + 0.2)
        hip_dd = -0.24 * w**2 * np.sin(w * t) + 0.18 * w**2 * np.sin(2.0 * w * t + 0.2)

        knee = 0.43 - 0.27 * np.cos(w * t) + 0.065 * np.sin(2.0 * w * t - 0.35)
        knee_d = 0.27 * w * np.sin(w * t) + 0.13 * w * np.cos(2.0 * w * t - 0.35)
        knee_dd = 0.27 * w**2 * np.cos(w * t) - 0.26 * w**2 * np.sin(2.0 * w * t - 0.35)
        return GaitState(hip, hip_d, hip_dd, knee, knee_d, knee_dd)
