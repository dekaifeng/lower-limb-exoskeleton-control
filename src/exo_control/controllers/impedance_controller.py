"""Impedance form of the knee feedback controller."""

from exo_control.controllers.pd_controller import ControlLimits, PDController


class ImpedanceController(PDController):
    """Joint-space impedance; stiffness/damping map directly to PD gains."""

    name = "impedance"

    def __init__(self, stiffness: float, damping: float, limits: ControlLimits, dt: float) -> None:
        super().__init__(stiffness, damping, limits, dt)
