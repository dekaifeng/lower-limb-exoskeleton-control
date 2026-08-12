import math

import pytest
from builtin_interfaces.msg import Time
from exo_control_ros.message_conversions import (
    JOINT_NAMES,
    gait_state_to_message,
    knee_state_from_message,
    make_joint_state,
    message_to_gait_state,
)

from exo_control.trajectories.synthetic_gait import SyntheticGait


def test_gait_state_message_round_trip() -> None:
    state = SyntheticGait().evaluate(0.37)
    message = gait_state_to_message(state, 0.37)
    recovered = message_to_gait_state(message)
    assert recovered == state
    assert message.time_from_start.sec == 0
    assert message.time_from_start.nanosec == 370_000_000


def test_joint_state_has_stable_names_lengths_stamp_and_finite_values() -> None:
    message = make_joint_state(Time(sec=12, nanosec=34), 0.1, 0.2, 0.3, 0.4)
    assert message.name == list(JOINT_NAMES)
    assert len(message.position) == 2
    assert len(message.velocity) == 2
    assert message.header.stamp.sec == 12
    assert message.header.stamp.nanosec == 34
    assert all(math.isfinite(value) for value in [*message.position, *message.velocity])
    assert knee_state_from_message(message) == (0.2, 0.4)


def test_non_finite_joint_state_is_rejected() -> None:
    with pytest.raises(ValueError, match="NaN or Inf"):
        make_joint_state(Time(), 0.0, float("nan"), 0.0, 0.0)
