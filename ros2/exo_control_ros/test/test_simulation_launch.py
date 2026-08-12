import csv
import math
import os
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

OUTPUT_PATH = Path("/tmp/exo_control_ros_short_launch.csv")
ROS_TEST_LOG_DIR = Path(__file__).resolve().parents[3] / "log" / "launch_testing"
os.environ.setdefault("ROS_LOG_DIR", str(ROS_TEST_LOG_DIR))


@pytest.mark.launch_test
def generate_test_description():
    parameter_file = str(Path(__file__).resolve().parents[1] / "config" / "default.yaml")
    gait = Node(
        package="exo_control_ros",
        executable="gait_reference_node",
        parameters=[parameter_file, {"publish_rate": 500.0}],
    )
    controller = Node(
        package="exo_control_ros",
        executable="controller_node",
        parameters=[parameter_file, {"controller_type": "inverse_dynamics"}],
    )
    logger = Node(
        package="exo_control_ros",
        executable="data_logger_node",
        parameters=[parameter_file, {"output_path": str(OUTPUT_PATH)}],
    )
    plant = Node(
        package="exo_control_ros",
        executable="plant_simulator_node",
        parameters=[parameter_file, {"duration": 0.3}],
    )
    stop = RegisterEventHandler(
        OnProcessExit(
            target_action=plant,
            on_exit=[EmitEvent(event=Shutdown(reason="short launch completed"))],
        )
    )
    return (
        launch.LaunchDescription(
            [gait, controller, logger, plant, stop, launch_testing.actions.ReadyToTest()]
        ),
        {"plant": plant},
    )


class TestWhileRunning:
    def test_plant_exits_after_duration(self, proc_info, plant):
        proc_info.assertWaitForShutdown(process=plant, timeout=10.0)


@launch_testing.post_shutdown_test()
class TestAfterShutdown:
    def test_processes_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)

    def test_csv_is_nonempty_and_finite(self):
        assert OUTPUT_PATH.exists()
        with OUTPUT_PATH.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        assert rows
        assert all(math.isfinite(float(value)) for row in rows for value in row.values())
        assert max(abs(float(row["assistance_torque_nm"])) for row in rows) <= 35.0
