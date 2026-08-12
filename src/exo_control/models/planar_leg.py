"""Public textbook two-link planar rigid-body dynamics."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np
from numpy.typing import ArrayLike, NDArray


@dataclass(frozen=True)
class LegParameters:
    """Synthetic two-link parameters in SI units."""

    thigh_mass: float = 7.0
    shank_mass: float = 3.5
    thigh_length: float = 0.42
    shank_length: float = 0.43
    thigh_com: float = 0.18
    shank_com: float = 0.19
    thigh_inertia: float = 0.12
    shank_inertia: float = 0.055
    hip_viscous_friction: float = 0.08
    knee_viscous_friction: float = 0.12
    gravity: float = 9.81

    def scaled_mass_and_inertia(self, scale: float) -> "LegParameters":
        """Return a copy with both masses and inertias uniformly scaled."""
        if scale <= 0:
            raise ValueError("scale must be positive")
        return replace(
            self,
            thigh_mass=self.thigh_mass * scale,
            shank_mass=self.shank_mass * scale,
            thigh_inertia=self.thigh_inertia * scale,
            shank_inertia=self.shank_inertia * scale,
        )


class PlanarLegModel:
    """Two rigid links with relative knee angle and viscous friction.

    ``q[0]`` is the thigh angle from vertical and ``q[1]`` is the knee
    relative angle. The formulation is intentionally compact and traceable to
    standard two-link manipulator dynamics.
    """

    def __init__(self, parameters: LegParameters | None = None) -> None:
        self.p = parameters or LegParameters()

    @staticmethod
    def _vector(value: ArrayLike) -> NDArray[np.float64]:
        vector = np.asarray(value, dtype=float)
        if vector.shape != (2,):
            raise ValueError("expected a vector with shape (2,)")
        return vector

    def mass_matrix(self, q: ArrayLike) -> NDArray[np.float64]:
        qv = self._vector(q)
        p = self.p
        coupling = p.shank_mass * p.thigh_length * p.shank_com
        m11 = (
            p.thigh_inertia
            + p.shank_inertia
            + p.thigh_mass * p.thigh_com**2
            + p.shank_mass * (p.thigh_length**2 + p.shank_com**2)
            + 2.0 * coupling * np.cos(qv[1])
        )
        m12 = p.shank_inertia + p.shank_mass * (
            p.shank_com**2 + p.thigh_length * p.shank_com * np.cos(qv[1])
        )
        m22 = p.shank_inertia + p.shank_mass * p.shank_com**2
        return np.array([[m11, m12], [m12, m22]], dtype=float)

    def coriolis(self, q: ArrayLike, dq: ArrayLike) -> NDArray[np.float64]:
        qv, dqv = self._vector(q), self._vector(dq)
        h = self.p.shank_mass * self.p.thigh_length * self.p.shank_com * np.sin(qv[1])
        return np.array(
            [-h * (2.0 * dqv[0] * dqv[1] + dqv[1] ** 2), h * dqv[0] ** 2],
            dtype=float,
        )

    def gravity(self, q: ArrayLike) -> NDArray[np.float64]:
        qv = self._vector(q)
        p = self.p
        g1 = (
            (p.thigh_mass * p.thigh_com + p.shank_mass * p.thigh_length)
            * p.gravity
            * np.sin(qv[0])
            + p.shank_mass * p.shank_com * p.gravity * np.sin(qv.sum())
        )
        g2 = p.shank_mass * p.shank_com * p.gravity * np.sin(qv.sum())
        return np.array([g1, g2], dtype=float)

    def friction(self, dq: ArrayLike) -> NDArray[np.float64]:
        dqv = self._vector(dq)
        return np.array(
            [self.p.hip_viscous_friction * dqv[0], self.p.knee_viscous_friction * dqv[1]],
            dtype=float,
        )

    def bias(self, q: ArrayLike, dq: ArrayLike) -> NDArray[np.float64]:
        """Return C(q,dq)dq + G(q) + F(dq) as a torque vector."""
        return self.coriolis(q, dq) + self.gravity(q) + self.friction(dq)

    def knee_acceleration(
        self,
        q: ArrayLike,
        dq: ArrayLike,
        hip_acceleration: float,
        knee_torque: float,
    ) -> float:
        """Solve the knee row with prescribed hip acceleration."""
        mass = self.mass_matrix(q)
        numerator = knee_torque - mass[1, 0] * hip_acceleration - self.bias(q, dq)[1]
        return float(numerator / mass[1, 1])

    def required_knee_torque(self, q: ArrayLike, dq: ArrayLike, ddq: ArrayLike) -> float:
        ddqv = self._vector(ddq)
        return float((self.mass_matrix(q) @ ddqv + self.bias(q, dq))[1])
