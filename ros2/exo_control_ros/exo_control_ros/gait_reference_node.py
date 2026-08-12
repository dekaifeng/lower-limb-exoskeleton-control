"""Publish the existing analytic synthetic gait through a standard ROS message."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

from exo_control.trajectories.synthetic_gait import SyntheticGait
from exo_control_ros.message_conversions import gait_state_to_message


class GaitReferenceNode(Node):
    def __init__(self) -> None:
        super().__init__("gait_reference_node")
        period = float(self.declare_parameter("gait_period", 1.2).value)
        publish_rate = float(self.declare_parameter("publish_rate", 500.0).value)
        if publish_rate <= 0.0:
            raise ValueError("publish_rate must be positive")
        self._gait = SyntheticGait(period)
        self._elapsed = 0.0
        self._step = 1.0 / publish_rate
        self._publisher = self.create_publisher(JointTrajectoryPoint, "/exo/reference", 10)
        self._timer = self.create_timer(self._step, self._publish_reference)
        self.get_logger().info(
            f"Publishing synthetic gait on /exo/reference at {publish_rate:.1f} Hz"
        )

    def _publish_reference(self) -> None:
        state = self._gait.evaluate(self._elapsed)
        self._publisher.publish(gait_state_to_message(state, self._elapsed))
        self._elapsed += self._step


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = GaitReferenceNode()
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
