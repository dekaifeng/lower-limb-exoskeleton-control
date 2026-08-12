"""ROS-independent state adapters used by nodes and fast unit tests."""

from __future__ import annotations

import math
from typing import Any

from exo_control.simulation.simulator import build_controller
from exo_control.trajectories.synthetic_gait import GaitState


class ControllerRuntime:
    """Hold asynchronous inputs and produce torque only when both are valid."""

    def __init__(self, controller_name: str, config: dict[str, Any], dt: float) -> None:
        self.controller = build_controller(controller_name, config, dt)
        self.reference: GaitState | None = None
        self.knee_state: tuple[float, float] | None = None

    def set_reference(self, reference: GaitState) -> None:
        self.reference = reference

    def set_knee_state(self, position: float, velocity: float) -> None:
        if not math.isfinite(position) or not math.isfinite(velocity):
            raise ValueError("knee state contains NaN or Inf")
        self.knee_state = (position, velocity)

    def compute_if_ready(self) -> float | None:
        if self.reference is None or self.knee_state is None:
            return None
        torque = float(self.controller.compute(*self.knee_state, self.reference))
        if not math.isfinite(torque):
            raise ValueError("controller produced NaN or Inf")
        return torque
