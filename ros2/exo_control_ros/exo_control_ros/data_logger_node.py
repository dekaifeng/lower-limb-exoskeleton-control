"""Write synchronized snapshots of ROS simulation topics to a dedicated CSV."""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import TextIO

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectoryPoint

from exo_control_ros.message_conversions import knee_state_from_message, message_to_gait_state

CSV_HEADER = (
    "time_s",
    "knee_reference_rad",
    "knee_angle_rad",
    "knee_velocity_rad_s",
    "assistance_torque_nm",
    "human_torque_nm",
    "disturbance_torque_nm",
)


def open_csv_writer(path: str | Path) -> tuple[TextIO, csv.writer]:
    output = Path(path).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    stream = output.open("w", newline="", encoding="utf-8")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(CSV_HEADER)
    stream.flush()
    return stream, writer


class DataLoggerNode(Node):
    def __init__(self) -> None:
        super().__init__("data_logger_node")
        output_path = str(
            self.declare_parameter(
                "output_path", "results/ros2/nominal_inverse_dynamics.csv"
            ).value
        )
        self._stream, self._writer = open_csv_writer(output_path)
        self._output_path = output_path
        self._reference_knee: float | None = None
        self._assistance = 0.0
        self._human = 0.0
        self._disturbance = 0.0
        self._first_stamp: float | None = None
        self._closed = False
        self.create_subscription(
            JointTrajectoryPoint, "/exo/reference", self._reference_callback, 10
        )
        self.create_subscription(JointState, "/exo/joint_states", self._state_callback, 10)
        self.create_subscription(Float64, "/exo/assistance_torque", self._assistance_callback, 10)
        self.create_subscription(Float64, "/exo/human_torque", self._human_callback, 10)
        self.create_subscription(
            Float64, "/exo/disturbance_torque", self._disturbance_callback, 10
        )
        self.get_logger().info(f"Logging synthetic ROS simulation to {output_path}")

    @staticmethod
    def _finite_or_keep(message: Float64, previous: float) -> float:
        return float(message.data) if math.isfinite(message.data) else previous

    def _reference_callback(self, message: JointTrajectoryPoint) -> None:
        try:
            self._reference_knee = message_to_gait_state(message).knee
        except ValueError as error:
            self.get_logger().warning(f"Ignored invalid reference: {error}")

    def _assistance_callback(self, message: Float64) -> None:
        self._assistance = self._finite_or_keep(message, self._assistance)

    def _human_callback(self, message: Float64) -> None:
        self._human = self._finite_or_keep(message, self._human)

    def _disturbance_callback(self, message: Float64) -> None:
        self._disturbance = self._finite_or_keep(message, self._disturbance)

    def _state_callback(self, message: JointState) -> None:
        if self._reference_knee is None:
            return
        try:
            knee, knee_velocity = knee_state_from_message(message)
        except ValueError as error:
            self.get_logger().warning(f"Ignored invalid joint state: {error}")
            return
        stamp = float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9
        if not math.isfinite(stamp):
            return
        if self._first_stamp is None:
            self._first_stamp = stamp
        elapsed = stamp - self._first_stamp
        row = (
            elapsed,
            self._reference_knee,
            knee,
            knee_velocity,
            self._assistance,
            self._human,
            self._disturbance,
        )
        if all(math.isfinite(value) for value in row):
            self._writer.writerow(row)

    def close(self) -> None:
        if not self._closed:
            self._stream.flush()
            self._stream.close()
            self._closed = True

    def destroy_node(self) -> bool:
        self.close()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DataLoggerNode()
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
