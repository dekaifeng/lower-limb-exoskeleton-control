"""Model-based feedforward plus impedance feedback."""

from __future__ import annotations

import numpy as np

from exo_control.controllers.pd_controller import ControlLimits, PDController
from exo_control.models.planar_leg import PlanarLegModel
from exo_control.trajectories.synthetic_gait import GaitState


class InverseDynamicsController(PDController):
    name = "inverse_dynamics"

    def __init__(
        self,
        kp: float,
        kd: float,
        limits: ControlLimits,
        dt: float,
        model: PlanarLegModel,
        feedforward_scale: float = 1.0,
    ) -> None:
        super().__init__(kp, kd, limits, dt)
        self.model = model
        self.feedforward_scale = feedforward_scale

    def compute(self, measured_q: float, measured_dq: float, reference: GaitState) -> float:
        q_knee, dq_knee = self._measure(measured_q, measured_dq)
        q = np.array([reference.hip, reference.knee])
        dq = np.array([reference.hip_velocity, reference.knee_velocity])
        ddq = np.array([reference.hip_acceleration, reference.knee_acceleration])
        feedforward = self.model.required_knee_torque(q, dq, ddq)
        feedback = self._feedback(q_knee, dq_knee, reference)
        return self._limit(self.feedforward_scale * feedforward + feedback)
