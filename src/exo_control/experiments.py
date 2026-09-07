"""Reusable experiment orchestration and artifact export."""

from __future__ import annotations

import csv
from copy import deepcopy
from pathlib import Path
from typing import Any, Iterable

from exo_control.evaluation.metrics import compute_metrics
from exo_control.evaluation.plots import plot_metric_bars, plot_robustness, plot_tracking
from exo_control.simulation.simulator import SimulationResult, run_simulation

CONTROLLERS = ("none", "pd", "inverse_dynamics")


def _scenario_config(config: dict[str, Any], scenario: str) -> tuple[dict[str, Any], float]:
    current = deepcopy(config)
    current["noise"]["enabled"] = scenario == "sensor_noise"
    current["disturbance"]["enabled"] = scenario == "disturbance"
    configured_scales = current["experiments"]["plant_parameter_scales"]
    scale = float(configured_scales.get(scenario, 1.0))
    return current, scale


def run_scenario(config: dict[str, Any], scenario: str) -> list[SimulationResult]:
    current, scale = _scenario_config(config, scenario)
    return [
        run_simulation(current, controller, scenario=scenario, plant_parameter_scale=scale)
        for controller in CONTROLLERS
    ]


def _write_rows(path: Path, rows: Iterable[dict[str, object]]) -> None:
    materialized = list(rows)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(materialized[0]), lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(materialized)


def export_timeseries(result: SimulationResult, path: Path) -> None:
    rows = zip(
        result.time,
        result.hip,
        result.knee_reference,
        result.ankle_reference,
        result.knee,
        result.knee_velocity,
        result.assistance_torque,
        result.human_torque,
        result.disturbance_torque,
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(
            [
                "time_s",
                "hip_angle_rad",
                "knee_reference_rad",
                "ankle_reference_rad",
                "knee_angle_rad",
                "knee_velocity_rad_s",
                "assistance_torque_nm",
                "human_torque_nm",
                "disturbance_torque_nm",
            ]
        )
        writer.writerows(rows)


def run_comparison(config: dict[str, Any], output: str | Path) -> list[dict[str, object]]:
    output_path = Path(output)
    scenarios = ("nominal", "mass_minus_20", "mass_plus_20", "sensor_noise", "disturbance")
    all_results: dict[str, list[SimulationResult]] = {}
    rows: list[dict[str, object]] = []
    for scenario in scenarios:
        results = run_scenario(config, scenario)
        all_results[scenario] = results
        for result in results:
            rows.append(
                compute_metrics(
                    result,
                    recovery_threshold=float(config["disturbance"]["recovery_threshold"]),
                    recovery_dwell=float(config["disturbance"]["recovery_dwell"]),
                )
            )
            export_timeseries(result, output_path / "data" / f"{scenario}_{result.controller}.csv")
        title = scenario.replace("_", " ").title() + " tracking comparison"
        plot_tracking(results, output_path / "figures" / f"{scenario}_tracking.png", title)

    _write_rows(output_path / "metrics.csv", rows)
    plot_metric_bars(rows, output_path / "figures" / "controller_metrics.png")
    plot_robustness(rows, output_path / "figures" / "parameter_robustness.png")
    return rows
