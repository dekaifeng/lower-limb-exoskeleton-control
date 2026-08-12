"""Shared declaration and conversion of ROS parameters into core configuration."""

from __future__ import annotations

from typing import Any

from rclpy.node import Node

MODEL_DEFAULTS = {
    "thigh_mass": 7.0,
    "shank_mass": 3.5,
    "thigh_length": 0.42,
    "shank_length": 0.43,
    "thigh_com": 0.18,
    "shank_com": 0.19,
    "thigh_inertia": 0.12,
    "shank_inertia": 0.055,
    "hip_viscous_friction": 0.08,
    "knee_viscous_friction": 0.12,
    "gravity": 9.81,
}

CONTROLLER_DEFAULTS = {
    "kp": 28.0,
    "kd": 4.0,
    "feedforward_scale": 1.0,
    "torque_limit": 35.0,
    "torque_rate_limit": 300.0,
    "measurement_filter_alpha": 0.22,
}


def declare_group(node: Node, prefix: str, defaults: dict[str, Any]) -> dict[str, Any]:
    values: dict[str, Any] = {}
    for name, default in defaults.items():
        parameter_name = f"{prefix}.{name}"
        values[name] = node.declare_parameter(parameter_name, default).value
    return values


def controller_config(node: Node) -> dict[str, Any]:
    return {
        "model": declare_group(node, "model", MODEL_DEFAULTS),
        "controller": declare_group(node, "controller", CONTROLLER_DEFAULTS),
    }
