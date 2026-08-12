"""Launch the complete synthetic knee-assistance ROS 2 simulation."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("exo_control_ros"))
    parameter_file = str(package_share / "config" / "default.yaml")
    controller = LaunchConfiguration("controller")
    duration = LaunchConfiguration("duration")
    publish_rate = LaunchConfiguration("publish_rate")
    output_path = LaunchConfiguration("output_path")

    gait = Node(
        package="exo_control_ros",
        executable="gait_reference_node",
        name="gait_reference_node",
        output="screen",
        parameters=[parameter_file, {"publish_rate": publish_rate}],
    )
    control = Node(
        package="exo_control_ros",
        executable="controller_node",
        name="controller_node",
        output="screen",
        parameters=[parameter_file, {"controller_type": controller}],
    )
    plant = Node(
        package="exo_control_ros",
        executable="plant_simulator_node",
        name="plant_simulator_node",
        output="screen",
        parameters=[parameter_file, {"duration": duration}],
    )
    logger = Node(
        package="exo_control_ros",
        executable="data_logger_node",
        name="data_logger_node",
        output="screen",
        parameters=[parameter_file, {"output_path": output_path}],
    )
    shutdown = RegisterEventHandler(
        OnProcessExit(
            target_action=plant,
            on_exit=[
                LogInfo(msg="Plant exited; shutting down the remaining simulation nodes"),
                EmitEvent(event=Shutdown(reason="simulation duration reached")),
            ],
        )
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("controller", default_value="inverse_dynamics"),
            DeclareLaunchArgument("duration", default_value="4.8"),
            DeclareLaunchArgument("publish_rate", default_value="500.0"),
            DeclareLaunchArgument(
                "output_path", default_value="results/ros2/nominal_inverse_dynamics.csv"
            ),
            gait,
            control,
            logger,
            plant,
            shutdown,
        ]
    )
