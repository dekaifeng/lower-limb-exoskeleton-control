"""Periodic gait trajectory fitted from course-provided joint-angle data."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from hashlib import sha256
from numbers import Integral
from pathlib import Path
from typing import Mapping

import numpy as np
from numpy.typing import NDArray

from exo_control.trajectories.synthetic_gait import GaitState

JOINT_FILENAMES = {
    "hip": "Comma_Separated_Hip_Data.txt",
    "knee": "Comma_Separated_Knee_Data.txt",
    "ankle": "Comma_Separated_Ankle_Data.txt",
}


@dataclass(frozen=True)
class JointConvention:
    """Map a course angle in degrees to the model coordinate convention."""

    sign: float = 1.0
    offset_deg: float = 0.0

    def apply(self, values_deg: NDArray[np.float64]) -> NDArray[np.float64]:
        if self.sign not in (-1.0, 1.0):
            raise ValueError("joint convention sign must be -1 or +1")
        if not np.isfinite(self.offset_deg):
            raise ValueError("joint convention offset must be finite")
        return self.sign * (values_deg - self.offset_deg)


@dataclass(frozen=True)
class CourseGaitDataset:
    """Raw joint-angle cycles, with subjects in rows and gait samples in columns."""

    hip_deg: NDArray[np.float64]
    knee_deg: NDArray[np.float64]
    ankle_deg: NDArray[np.float64]

    @classmethod
    def from_directory(cls, directory: str | Path) -> "CourseGaitDataset":
        root = Path(directory)
        arrays: dict[str, NDArray[np.float64]] = {}
        for joint, filename in JOINT_FILENAMES.items():
            path = root / filename
            if not path.is_file():
                raise FileNotFoundError(f"course gait file not found: {path}")
            values = np.asarray(np.loadtxt(path, delimiter=","), dtype=float)
            if values.ndim != 2:
                raise ValueError(f"{path} must contain a two-dimensional numeric table")
            if values.shape[0] < 2 or values.shape[1] < 5:
                raise ValueError(f"{path} must contain at least 2 subjects and 5 samples")
            if not np.all(np.isfinite(values)):
                raise ValueError(f"{path} contains NaN or infinite values")
            arrays[joint] = values

        shapes = {array.shape for array in arrays.values()}
        if len(shapes) != 1:
            raise ValueError(f"course gait tables must have matching shapes, received {shapes}")
        return cls(
            hip_deg=arrays["hip"],
            knee_deg=arrays["knee"],
            ankle_deg=arrays["ankle"],
        )

    @property
    def subject_count(self) -> int:
        return int(self.hip_deg.shape[0])

    @property
    def sample_count(self) -> int:
        return int(self.hip_deg.shape[1])

    @property
    def phase(self) -> NDArray[np.float64]:
        """Sample phase from 0 to 1, including the cycle endpoint."""

        return np.linspace(0.0, 1.0, self.sample_count)

    def joint(self, name: str) -> NDArray[np.float64]:
        try:
            return {
                "hip": self.hip_deg,
                "knee": self.knee_deg,
                "ankle": self.ankle_deg,
            }[name]
        except KeyError as error:
            raise ValueError(f"unknown joint: {name}") from error

    def mean_deg(self, name: str) -> NDArray[np.float64]:
        return np.mean(self.joint(name), axis=0)

    def std_deg(self, name: str) -> NDArray[np.float64]:
        return np.std(self.joint(name), axis=0, ddof=1)


@dataclass(frozen=True)
class FourierSeries:
    """Real periodic Fourier series with analytic time derivatives."""

    offset: float
    cosine: NDArray[np.float64]
    sine: NDArray[np.float64]

    @classmethod
    def fit(cls, samples: NDArray[np.float64], order: int) -> "FourierSeries":
        values = np.asarray(samples, dtype=float)
        if values.ndim != 1 or values.size < 5 or not np.all(np.isfinite(values)):
            raise ValueError("Fourier samples must be a finite one-dimensional array")
        if isinstance(order, bool) or not isinstance(order, Integral) or order < 1:
            raise ValueError("Fourier order must be a positive integer")

        # Course files sample 0% and 100% of the same periodic cycle. Merge the
        # two observations so that this phase is not double-weighted.
        periodic = values[:-1].copy()
        periodic[0] = 0.5 * (values[0] + values[-1])
        if 2 * order + 1 > periodic.size:
            raise ValueError("Fourier order is too high for the number of gait samples")
        phase = np.arange(periodic.size, dtype=float) / periodic.size
        harmonics = np.arange(1, order + 1, dtype=float)
        angles = 2.0 * np.pi * phase[:, None] * harmonics[None, :]
        design = np.column_stack((np.ones(periodic.size), np.cos(angles), np.sin(angles)))
        coefficients, *_ = np.linalg.lstsq(design, periodic, rcond=None)
        return cls(
            offset=float(coefficients[0]),
            cosine=np.asarray(coefficients[1 : order + 1], dtype=float),
            sine=np.asarray(coefficients[order + 1 :], dtype=float),
        )

    def evaluate(self, time: float, period: float) -> tuple[float, float, float]:
        if period <= 0.0 or not np.isfinite(period):
            raise ValueError("gait period must be finite and positive")
        if not np.isfinite(time):
            raise ValueError("gait time must be finite")
        phase = (float(time) % period) / period
        harmonic = np.arange(1, self.cosine.size + 1, dtype=float)
        angular_frequency = 2.0 * np.pi / period
        angle = 2.0 * np.pi * harmonic * phase
        cosine, sine = np.cos(angle), np.sin(angle)
        rate = harmonic * angular_frequency
        position = self.offset + np.sum(self.cosine * cosine + self.sine * sine)
        velocity = np.sum(rate * (-self.cosine * sine + self.sine * cosine))
        acceleration = -np.sum(rate**2 * (self.cosine * cosine + self.sine * sine))
        return float(position), float(velocity), float(acceleration)


class CourseGait:
    """Mean course gait represented by smooth periodic Fourier series.

    The supplied joint conventions are explicit because clinical angles cannot
    be assumed to match a robot model's generalized coordinates without a
    documented sign and zero-offset mapping.
    """

    def __init__(
        self,
        directory: str | Path,
        period: float = 1.2,
        fourier_order: int = 8,
        conventions: Mapping[str, JointConvention] | None = None,
        subject_index: int | None = None,
    ) -> None:
        if period <= 0.0 or not np.isfinite(period):
            raise ValueError("gait period must be finite and positive")
        self.directory = Path(directory)
        self.period = float(period)
        self.fourier_order = fourier_order
        self.dataset = CourseGaitDataset.from_directory(self.directory)
        if subject_index is not None and (
            isinstance(subject_index, bool)
            or not isinstance(subject_index, Integral)
            or not 0 <= subject_index < self.dataset.subject_count
        ):
            raise ValueError("subject_index must be a valid zero-based subject row")
        self.subject_index = subject_index
        supplied = dict(conventions or {})
        if set(supplied) - set(JOINT_FILENAMES):
            raise ValueError("joint conventions contain unknown joints")
        self.conventions = {
            joint: supplied.get(joint, JointConvention()) for joint in JOINT_FILENAMES
        }
        self._models: dict[str, FourierSeries] = {}
        for joint in JOINT_FILENAMES:
            mapped_deg = self.mapped_mean_deg(joint)
            self._models[joint] = FourierSeries.fit(np.deg2rad(mapped_deg), self.fourier_order)

    def evaluate(self, time: float) -> GaitState:
        hip = self._models["hip"].evaluate(time, self.period)
        knee = self._models["knee"].evaluate(time, self.period)
        ankle = self._models["ankle"].evaluate(time, self.period)
        return GaitState(
            hip=hip[0],
            hip_velocity=hip[1],
            hip_acceleration=hip[2],
            knee=knee[0],
            knee_velocity=knee[1],
            knee_acceleration=knee[2],
            ankle=ankle[0],
            ankle_velocity=ankle[1],
            ankle_acceleration=ankle[2],
        )

    def fitted_joint_deg(self, name: str) -> NDArray[np.float64]:
        position, _, _ = self.fitted_joint_state(name)
        return np.rad2deg(position)

    def fitted_joint_state(
        self, name: str
    ) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
        if name not in self._models:
            raise ValueError(f"unknown joint: {name}")
        values = np.asarray(
            [
                self._models[name].evaluate(float(phase * self.period), self.period)
                for phase in self.dataset.phase
            ],
            dtype=float,
        )
        return values[:, 0], values[:, 1], values[:, 2]

    def mapped_mean_deg(self, name: str) -> NDArray[np.float64]:
        """Mapped reference: population mean by default, or one selected row."""
        values = (
            self.dataset.mean_deg(name)
            if self.subject_index is None
            else self.dataset.joint(name)[self.subject_index]
        )
        return self.conventions[name].apply(values)

    def summary(self) -> dict[str, object]:
        joints: dict[str, object] = {}
        for joint in JOINT_FILENAMES:
            mean = self.mapped_mean_deg(joint)
            position, velocity, acceleration = self.fitted_joint_state(joint)
            fit = np.rad2deg(position)
            joints[joint] = {
                "angle_convention": asdict(self.conventions[joint]),
                "endpoint_gap_deg": float(mean[-1] - mean[0]),
                "mean_min_deg": float(np.min(mean)),
                "mean_max_deg": float(np.max(mean)),
                "mean_range_deg": float(np.ptp(mean)),
                "fourier_fit_rmse_deg": float(np.sqrt(np.mean((fit - mean) ** 2))),
                "peak_abs_velocity_rad_s": float(np.max(np.abs(velocity))),
                "peak_abs_acceleration_rad_s2": float(np.max(np.abs(acceleration))),
            }
        return {
            "source": "course_gait_data",
            "source_sha256": {
                filename: sha256((self.directory / filename).read_bytes()).hexdigest()
                for filename in JOINT_FILENAMES.values()
            },
            "subjects": self.dataset.subject_count,
            "subject_index": self.subject_index,
            "reference_basis": "population_mean" if self.subject_index is None else "subject_row",
            "samples_per_cycle": self.dataset.sample_count,
            "period_s": self.period,
            "period_basis": "assumed; raw tables provide normalized phase, not timestamps",
            "coordinate_mapping_status": "user-specified; not anatomically validated here",
            "derivative_peak_basis": "sampled at the original phase grid, not continuous extrema",
            "validation_boundary": "kinematic reference fit, not measured dynamics or hardware",
            "fourier_order": self.fourier_order,
            "joints": joints,
        }
