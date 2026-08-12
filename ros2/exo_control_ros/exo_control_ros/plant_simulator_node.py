"""Fixed-step prescribed-hip knee plant using the existing dynamics model."""

from __future__ import annotations

import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectoryPoint

from exo_control.models.planar_leg import PlanarLegModel
from exo_control.simulation.simulator import parameters_from_config
from exo_control.trajectories.synthetic_gait import GaitState
from exo_control_ros.message_conversions import make_joint_state, message_to_gait_state
from exo_control_ros.parameters import MODEL_DEFAULTS, declare_group


class PlantSimulatorNode(Node):
    def __init__(self) -> None:
        super().__init__("plant_simulator_node")
        self._dt = float(self.declare_parameter("simulation_dt", 0.002).value)
        self._duration = float(self.declare_parameter("duration", 4.8).value)
        self._initial_offset = float(self.declare_parameter("initial_knee_offset", 0.08).value)
        parameter_scale = float(self.declare_parameter("plant_parameter_scale", 1.0).value)
        self._human_kp = float(self.declare_parameter("human.kp", 10.0).value)
        self._human_kd = float(self.declare_parameter("human.kd", 1.4).value)
        self._noise_enabled = bool(self.declare_parameter("noise.enabled", False).value)
        self._angle_noise = float(self.declare_parameter("noise.angle_std", 0.012).value)
        self._velocity_noise = float(self.declare_parameter("noise.velocity_std", 0.08).value)
        seed = int(self.declare_parameter("noise.seed", 2026).value)
        self._disturbance_enabled = bool(
            self.declare_parameter("disturbance.enabled", False).value
        )
        self._disturbance_start = float(
            self.declare_parameter("disturbance.start", 2.4).value
        )
        self._disturbance_duration = float(
            self.declare_parameter("disturbance.duration", 0.12).value
        )
        self._disturbance_value = float(
            self.declare_parameter("disturbance.torque", -18.0).value
        )
        if self._dt <= 0.0 or self._duration <= 0.0:
            raise ValueError("simulation_dt and duration must be positive")

        model_values = declare_group(self, "model", MODEL_DEFAULTS)
        self._model = PlanarLegModel(
            parameters_from_config({"model": model_values}, parameter_scale)
        )
        self._rng = np.random.default_rng(seed)
        self._reference: GaitState | None = None
        self._assistance = 0.0
        self._knee = 0.0
        self._knee_velocity = 0.0
        self._initialized = False
        self._elapsed = 0.0
        self.complete = False

        self._joint_publisher = self.create_publisher(JointState, "/exo/joint_states", 10)
        self._human_publisher = self.create_publisher(Float64, "/exo/human_torque", 10)
        self._disturbance_publisher = self.create_publisher(
            Float64, "/exo/disturbance_torque", 10
        )
        self.create_subscription(
            JointTrajectoryPoint, "/exo/reference", self._reference_callback, 10
        )
        self.create_subscription(Float64, "/exo/assistance_torque", self._torque_callback, 10)
        self._timer = self.create_timer(self._dt, self._step)
        self.get_logger().info(
            f"Fixed-step plant dt={self._dt:.4f} s, duration={self._duration:.3f} s"
        )

    def _reference_callback(self, message: JointTrajectoryPoint) -> None:
        try:
            self._reference = message_to_gait_state(message)
        except ValueError as error:
            self.get_logger().warning(f"Ignored invalid reference: {error}")

    def _torque_callback(self, message: Float64) -> None:
        if math.isfinite(message.data):
            self._assistance = float(message.data)
        else:
            self.get_logger().warning("Ignored non-finite assistance torque")

    def _step(self) -> None:
        reference = self._reference
        if reference is None:
            return
        if not self._initialized:
            self._knee = reference.knee + self._initial_offset
            self._knee_velocity = reference.knee_velocity
            self._initialized = True

        human = self._human_kp * (reference.knee - self._knee) + self._human_kd * (
            reference.knee_velocity - self._knee_velocity
        )
        disturbance = 0.0
        disturbance_end = self._disturbance_start + self._disturbance_duration
        if self._disturbance_enabled and self._disturbance_start <= self._elapsed < disturbance_end:
            disturbance = self._disturbance_value
        acceleration = self._model.knee_acceleration(
            np.array([reference.hip, self._knee]),
            np.array([reference.hip_velocity, self._knee_velocity]),
            reference.hip_acceleration,
            self._assistance + human + disturbance,
        )
        self._knee_velocity += acceleration * self._dt
        self._knee += self._knee_velocity * self._dt
        measured_knee = self._knee
        measured_velocity = self._knee_velocity
        if self._noise_enabled:
            measured_knee += self._rng.normal(0.0, self._angle_noise)
            measured_velocity += self._rng.normal(0.0, self._velocity_noise)

        joint_state = make_joint_state(
            self.get_clock().now().to_msg(),
            reference.hip,
            measured_knee,
            reference.hip_velocity,
            measured_velocity,
        )
        self._joint_publisher.publish(joint_state)
        self._human_publisher.publish(Float64(data=float(human)))
        self._disturbance_publisher.publish(Float64(data=float(disturbance)))
        self._elapsed += self._dt
        if self._elapsed + 0.5 * self._dt >= self._duration:
            self.complete = True
            self._timer.cancel()
            self.get_logger().info("Simulation duration reached; requesting launch shutdown")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PlantSimulatorNode()
    try:
        while rclpy.ok() and not node.complete:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
