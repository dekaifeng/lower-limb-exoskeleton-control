"""Compare the single-precision C controller against the Python reference."""

from __future__ import annotations

import argparse
import csv
import ctypes
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from exo_control.config import load_config
from exo_control.simulation.simulator import build_controller
from exo_control.trajectories.synthetic_gait import SyntheticGait


class CModelParameters(ctypes.Structure):
    _fields_ = [
        ("thigh_mass", ctypes.c_float),
        ("shank_mass", ctypes.c_float),
        ("thigh_length", ctypes.c_float),
        ("shank_length", ctypes.c_float),
        ("thigh_com", ctypes.c_float),
        ("shank_com", ctypes.c_float),
        ("thigh_inertia", ctypes.c_float),
        ("shank_inertia", ctypes.c_float),
        ("hip_viscous_friction", ctypes.c_float),
        ("knee_viscous_friction", ctypes.c_float),
        ("gravity", ctypes.c_float),
    ]


class CControllerConfig(ctypes.Structure):
    _fields_ = [
        ("kp", ctypes.c_float),
        ("kd", ctypes.c_float),
        ("feedforward_scale", ctypes.c_float),
        ("torque_limit", ctypes.c_float),
        ("torque_rate_limit", ctypes.c_float),
        ("measurement_filter_alpha", ctypes.c_float),
        ("control_period", ctypes.c_float),
    ]


class CControllerState(ctypes.Structure):
    _fields_ = [
        ("last_torque", ctypes.c_float),
        ("filtered_knee", ctypes.c_float),
        ("filtered_knee_velocity", ctypes.c_float),
        ("initialized", ctypes.c_uint8),
        ("fault", ctypes.c_int),
    ]


class CController(ctypes.Structure):
    _fields_ = [
        ("mode", ctypes.c_int),
        ("model", CModelParameters),
        ("config", CControllerConfig),
        ("state", CControllerState),
    ]


class CReference(ctypes.Structure):
    _fields_ = [
        ("hip", ctypes.c_float),
        ("hip_velocity", ctypes.c_float),
        ("hip_acceleration", ctypes.c_float),
        ("knee", ctypes.c_float),
        ("knee_velocity", ctypes.c_float),
        ("knee_acceleration", ctypes.c_float),
    ]


class CMeasurement(ctypes.Structure):
    _fields_ = [("knee", ctypes.c_float), ("knee_velocity", ctypes.c_float)]


MODE_VALUES = {"none": 0, "pd": 1, "inverse_dynamics": 2}


def load_library(path: str | Path) -> ctypes.CDLL:
    library = ctypes.CDLL(str(Path(path).resolve()))
    library.exo_controller_init.argtypes = [
        ctypes.POINTER(CController),
        ctypes.c_int,
        ctypes.POINTER(CModelParameters),
        ctypes.POINTER(CControllerConfig),
    ]
    library.exo_controller_init.restype = ctypes.c_int
    library.exo_controller_reset.argtypes = [ctypes.POINTER(CController)]
    library.exo_controller_reset.restype = ctypes.c_int
    library.exo_controller_step.argtypes = [
        ctypes.POINTER(CController),
        ctypes.POINTER(CReference),
        ctypes.POINTER(CMeasurement),
        ctypes.POINTER(ctypes.c_float),
    ]
    library.exo_controller_step.restype = ctypes.c_int
    return library


def _model(config: dict[str, Any]) -> CModelParameters:
    values = {
        name: float(config["model"][name]) for name, _ in CModelParameters._fields_
    }
    return CModelParameters(**values)


def _controller_config(config: dict[str, Any]) -> CControllerConfig:
    values = config["controller"]
    return CControllerConfig(
        kp=float(values["kp"]),
        kd=float(values["kd"]),
        feedforward_scale=float(values["feedforward_scale"]),
        torque_limit=float(values["torque_limit"]),
        torque_rate_limit=float(values["torque_rate_limit"]),
        measurement_filter_alpha=float(values["measurement_filter_alpha"]),
        control_period=float(config["simulation"]["dt"]),
    )


def initialize_c_controller(
    library: ctypes.CDLL, config: dict[str, Any], mode: str
) -> CController:
    controller = CController()
    model = _model(config)
    controller_config = _controller_config(config)
    status = library.exo_controller_init(
        ctypes.byref(controller),
        MODE_VALUES[mode],
        ctypes.byref(model),
        ctypes.byref(controller_config),
    )
    if status != 0:
        raise RuntimeError(f"C controller initialization failed with status {status}")
    return controller


def deterministic_inputs(
    config: dict[str, Any], count: int = 600
) -> list[tuple[Any, float, float]]:
    dt = float(config["simulation"]["dt"])
    gait = SyntheticGait(float(config["simulation"]["gait_period"]))
    rows = []
    for index in range(count):
        reference = gait.evaluate(index * dt)
        block = index % 300
        if block < 150:
            measured_knee = reference.knee + 0.08 * math.sin(index * 0.17)
            measured_velocity = reference.knee_velocity + 0.12 * math.cos(index * 0.11)
        else:
            direction = 1.0 if index < 300 else -1.0
            measured_knee = reference.knee - direction * 10.0
            measured_velocity = reference.knee_velocity - direction * 2.0
        rows.append((reference, measured_knee, measured_velocity))
    return rows


def run_mode(
    library: ctypes.CDLL,
    config: dict[str, Any],
    mode: str,
) -> tuple[np.ndarray, np.ndarray]:
    python_controller = build_controller(mode, config, float(config["simulation"]["dt"]))
    c_controller = initialize_c_controller(library, config, mode)

    python_outputs: list[float] = []
    c_outputs: list[float] = []
    for index, (reference, knee, velocity) in enumerate(deterministic_inputs(config)):
        if index == 300:
            python_controller.reset()
            if library.exo_controller_reset(ctypes.byref(c_controller)) != 0:
                raise RuntimeError("C controller reset failed")
        python_outputs.append(float(python_controller.compute(knee, velocity, reference)))
        c_reference = CReference(
            reference.hip,
            reference.hip_velocity,
            reference.hip_acceleration,
            reference.knee,
            reference.knee_velocity,
            reference.knee_acceleration,
        )
        c_measurement = CMeasurement(knee, velocity)
        c_output = ctypes.c_float(0.0)
        status = library.exo_controller_step(
            ctypes.byref(c_controller),
            ctypes.byref(c_reference),
            ctypes.byref(c_measurement),
            ctypes.byref(c_output),
        )
        if status != 0:
            raise RuntimeError(f"C controller step failed with status {status} at index {index}")
        c_outputs.append(float(c_output.value))
    return np.asarray(python_outputs), np.asarray(c_outputs)


def parity_statistics(library: ctypes.CDLL, config: dict[str, Any]) -> list[dict[str, object]]:
    rows: list[dict[str, object]] = []
    torque_limit = float(config["controller"]["torque_limit"])
    maximum_delta = float(config["controller"]["torque_rate_limit"]) * float(
        config["simulation"]["dt"]
    )
    for mode in MODE_VALUES:
        python_outputs, c_outputs = run_mode(library, config, mode)
        difference = c_outputs - python_outputs
        deltas = np.concatenate(
            (np.abs(np.diff(c_outputs[:300])), np.abs(np.diff(c_outputs[300:])))
        )
        rows.append(
            {
                "controller": mode,
                "max_abs_difference_nm": float(np.max(np.abs(difference))),
                "mean_abs_difference_nm": float(np.mean(np.abs(difference))),
                "rms_difference_nm": float(np.sqrt(np.mean(difference**2))),
                "peak_c_torque_nm": float(np.max(np.abs(c_outputs))),
                "max_step_change_nm": float(np.max(deltas)),
                "saturation_reached": bool(
                    np.any(np.isclose(np.abs(c_outputs), torque_limit, atol=1e-5))
                ),
                "rate_limit_reached": bool(np.any(np.isclose(deltas, maximum_delta, atol=1e-5))),
            }
        )
    return rows


def write_statistics(path: str | Path, rows: Sequence[dict[str, object]]) -> None:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(rows[0]), lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", default="embedded/build/libexo_control.so")
    parser.add_argument("--config", default="configs/default.yaml")
    parser.add_argument("--output", default="results/embedded/parity_metrics.csv")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    rows = parity_statistics(load_library(args.library), load_config(args.config))
    write_statistics(args.output, rows)
    for row in rows:
        print(row)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
