"""Build a gait trajectory from the project configuration."""

from __future__ import annotations

from typing import Any, Protocol

from exo_control.trajectories.course_gait import CourseGait, JointConvention
from exo_control.trajectories.synthetic_gait import GaitState, SyntheticGait


class GaitTrajectory(Protocol):
    period: float

    def evaluate(self, time: float) -> GaitState: ...


def build_gait(config: dict[str, Any]) -> GaitTrajectory:
    simulation = config["simulation"]
    gait = config.get("gait", {})
    source = str(gait.get("source", "synthetic")).lower().replace("-", "_")
    period = float(gait["period"] if "period" in gait else simulation["gait_period"])
    if source == "synthetic":
        return SyntheticGait(period)
    if source not in {"course", "course_data"}:
        raise ValueError(f"unknown gait source: {source}")

    convention_config = gait.get("angle_conventions", {})
    conventions = {
        joint: JointConvention(
            sign=float(convention_config.get(joint, {}).get("sign", 1.0)),
            offset_deg=float(convention_config.get(joint, {}).get("offset_deg", 0.0)),
        )
        for joint in ("hip", "knee", "ankle")
    }
    return CourseGait(
        directory=gait["data_directory"],
        period=period,
        fourier_order=gait.get("fourier_order", 8),
        conventions=conventions,
        subject_index=gait.get("subject_index"),
    )
