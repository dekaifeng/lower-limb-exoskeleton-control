"""Validated conversions between ROS standard messages and core data types."""

from __future__ import annotations

import math
from collections.abc import Sequence

from builtin_interfaces.msg import Duration, Time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from exo_control.trajectories.synthetic_gait import GaitState

JOINT_NAMES = ("hip_joint", "knee_joint")


def _finite(values: Sequence[float], field: str) -> list[float]:
    converted = [float(value) for value in values]
    if not all(math.isfinite(value) for value in converted):
        raise ValueError(f"{field} contains NaN or Inf")
    return converted


def seconds_to_duration(seconds: float) -> Duration:
    if not math.isfinite(seconds) or seconds < 0.0:
        raise ValueError("duration must be finite and non-negative")
    whole_seconds = int(seconds)
    nanoseconds = int(round((seconds - whole_seconds) * 1_000_000_000))
    if nanoseconds == 1_000_000_000:
        whole_seconds += 1
        nanoseconds = 0
    return Duration(sec=whole_seconds, nanosec=nanoseconds)


def gait_state_to_message(state: GaitState, elapsed_seconds: float) -> JointTrajectoryPoint:
    values = _finite(
        [
            state.hip,
            state.knee,
            state.hip_velocity,
            state.knee_velocity,
            state.hip_acceleration,
            state.knee_acceleration,
        ],
        "gait state",
    )
    message = JointTrajectoryPoint()
    message.positions = values[0:2]
    message.velocities = values[2:4]
    message.accelerations = values[4:6]
    message.time_from_start = seconds_to_duration(elapsed_seconds)
    return message


def message_to_gait_state(message: JointTrajectoryPoint) -> GaitState:
    if len(message.positions) != 2 or len(message.velocities) != 2:
        raise ValueError("reference positions and velocities must each contain hip and knee")
    if len(message.accelerations) != 2:
        raise ValueError("reference accelerations must contain hip and knee")
    values = _finite(
        [*message.positions, *message.velocities, *message.accelerations], "reference"
    )
    return GaitState(
        hip=values[0],
        knee=values[1],
        hip_velocity=values[2],
        knee_velocity=values[3],
        hip_acceleration=values[4],
        knee_acceleration=values[5],
    )


def make_joint_state(
    stamp: Time,
    hip: float,
    knee: float,
    hip_velocity: float,
    knee_velocity: float,
) -> JointState:
    values = _finite([hip, knee, hip_velocity, knee_velocity], "joint state")
    message = JointState()
    message.header.stamp = stamp
    message.name = list(JOINT_NAMES)
    message.position = values[0:2]
    message.velocity = values[2:4]
    return message


def knee_state_from_message(message: JointState) -> tuple[float, float]:
    if list(message.name) != list(JOINT_NAMES):
        raise ValueError(f"joint names must be ordered as {list(JOINT_NAMES)}")
    if len(message.position) != 2 or len(message.velocity) != 2:
        raise ValueError("joint position and velocity must each contain two values")
    values = _finite([*message.position, *message.velocity], "joint state")
    return values[1], values[3]
