"""Run a selected existing core controller on ROS reference and joint messages."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectoryPoint

from exo_control_ros.message_conversions import knee_state_from_message, message_to_gait_state
from exo_control_ros.parameters import controller_config
from exo_control_ros.runtime import ControllerRuntime


class ControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("controller_node")
        controller_name = str(self.declare_parameter("controller_type", "inverse_dynamics").value)
        controller_dt = float(self.declare_parameter("controller_dt", 0.002).value)
        self._runtime = ControllerRuntime(
            controller_name, controller_config(self), controller_dt
        )
        self._publisher = self.create_publisher(Float64, "/exo/assistance_torque", 10)
        self.create_subscription(
            JointTrajectoryPoint, "/exo/reference", self._reference_callback, 10
        )
        self.create_subscription(JointState, "/exo/joint_states", self._state_callback, 10)
        self.get_logger().info(
            f"Using {self._runtime.controller.name} controller on /exo/assistance_torque"
        )

    def _reference_callback(self, message: JointTrajectoryPoint) -> None:
        try:
            self._runtime.set_reference(message_to_gait_state(message))
        except ValueError as error:
            self.get_logger().warning(f"Ignored invalid reference: {error}")

    def _state_callback(self, message: JointState) -> None:
        try:
            self._runtime.set_knee_state(*knee_state_from_message(message))
            torque = self._runtime.compute_if_ready()
        except ValueError as error:
            self.get_logger().warning(f"Ignored invalid joint state: {error}")
            return
        if torque is not None:
            self._publisher.publish(Float64(data=torque))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
