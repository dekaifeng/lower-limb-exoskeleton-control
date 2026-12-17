"""Momentum-based disturbance-observer-augmented PD/impedance controller."""

from __future__ import annotations

from exo_control.controllers.pd_controller import ControlLimits, PDController
from exo_control.trajectories.synthetic_gait import GaitState


class DisturbanceObserverController(PDController):
    """PD/impedance controller augmented with a generalized-momentum DOB.

    Estimates the lumped knee torque disturbance via a first-order Q-filter
    driven by nominal knee momentum ``I_nom * dq`` and the actual limited
    applied torque, avoiding numerical acceleration differentiation and
    naturally preventing windup under actuator saturation.
    """

    name = "dob_pd"

    def __init__(
        self,
        kp: float,
        kd: float,
        limits: ControlLimits,
        dt: float,
        nominal_inertia: float,
        observer_bandwidth: float = 40.0,
        compensation_gain: float = 1.0,
    ) -> None:
        if nominal_inertia <= 0:
            raise ValueError("nominal_inertia must be positive")
        if observer_bandwidth < 0:
            raise ValueError("observer_bandwidth must be non-negative")
        if observer_bandwidth * dt >= 1.0:
            raise ValueError("observer_bandwidth * dt must be < 1 for discrete stability")
        if not 0.0 <= compensation_gain <= 1.0:
            raise ValueError("compensation_gain must lie in [0, 1]")
        self.nominal_inertia = float(nominal_inertia)
        self.observer_bandwidth = float(observer_bandwidth)
        self.compensation_gain = float(compensation_gain)
        super().__init__(kp, kd, limits, dt)

    def reset(self) -> None:
        super().reset()
        self._disturbance_estimate = 0.0
        self._momentum_integral = 0.0
        self._observer_initialized = False

    @property
    def disturbance_estimate(self) -> float:
        return self._disturbance_estimate

    def _update_observer(self, dq: float) -> float:
        if self.observer_bandwidth == 0.0:
            self._disturbance_estimate = 0.0
            return 0.0
        momentum = self.nominal_inertia * dq
        if not self._observer_initialized:
            self._momentum_integral = momentum
            self._disturbance_estimate = 0.0
            self._observer_initialized = True
            return 0.0
        self._momentum_integral += (self._last_torque + self._disturbance_estimate) * self.dt
        self._disturbance_estimate = self.observer_bandwidth * (momentum - self._momentum_integral)
        return self._disturbance_estimate

    def compute(self, measured_q: float, measured_dq: float, reference: GaitState) -> float:
        q, dq = self._measure(measured_q, measured_dq)
        d_hat = self._update_observer(dq)
        feedback = self._feedback(q, dq, reference)
        return self._limit(feedback - self.compensation_gain * d_hat)
