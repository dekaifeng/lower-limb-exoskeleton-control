"""Feedback controllers and shared actuator safeguards."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from exo_control.trajectories.synthetic_gait import GaitState


@dataclass(frozen=True)
class ControlLimits:
    torque: float = 35.0
    torque_rate: float = 300.0
    measurement_filter_alpha: float = 0.22


class PDController:
    name = "pd"

    def __init__(self, kp: float, kd: float, limits: ControlLimits, dt: float) -> None:
        if dt <= 0 or limits.torque <= 0 or limits.torque_rate <= 0:
            raise ValueError("dt and control limits must be positive")
        self.kp, self.kd, self.limits, self.dt = kp, kd, limits, dt
        self.reset()

    def reset(self) -> None:
        self._last_torque = 0.0
        self._filtered_q: float | None = None
        self._filtered_dq: float | None = None

    def _measure(self, q: float, dq: float) -> tuple[float, float]:
        alpha = float(np.clip(self.limits.measurement_filter_alpha, 0.0, 1.0))
        if self._filtered_q is None:
            self._filtered_q, self._filtered_dq = q, dq
        else:
            self._filtered_q += alpha * (q - self._filtered_q)
            self._filtered_dq += alpha * (dq - self._filtered_dq)  # type: ignore[operator]
        return float(self._filtered_q), float(self._filtered_dq)

    def _feedback(self, measured_q: float, measured_dq: float, reference: GaitState) -> float:
        return self.kp * (reference.knee - measured_q) + self.kd * (
            reference.knee_velocity - measured_dq
        )

    def _limit(self, requested_torque: float) -> float:
        saturated = float(np.clip(requested_torque, -self.limits.torque, self.limits.torque))
        delta = self.limits.torque_rate * self.dt
        limited = float(np.clip(saturated, self._last_torque - delta, self._last_torque + delta))
        self._last_torque = limited
        return limited

    def compute(self, measured_q: float, measured_dq: float, reference: GaitState) -> float:
        q, dq = self._measure(measured_q, measured_dq)
        return self._limit(self._feedback(q, dq, reference))


class NoAssistanceController(PDController):
    name = "none"

    def __init__(self, limits: ControlLimits, dt: float) -> None:
        super().__init__(0.0, 0.0, limits, dt)

    def compute(self, measured_q: float, measured_dq: float, reference: GaitState) -> float:
        self._measure(measured_q, measured_dq)
        return self._limit(0.0)
