"""Plotting helpers for simulation and comparison results."""

from __future__ import annotations

from pathlib import Path
from typing import Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from exo_control.simulation.simulator import SimulationResult

STYLE = {
    "none": ("No assistance", "#6b7280"),
    "pd": ("PD / impedance", "#2563eb"),
    "inverse_dynamics": ("Feedforward + PD", "#dc2626"),
    "dob_pd": ("DOB-PD", "#059669"),
}


def _save(fig: plt.Figure, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=180, bbox_inches="tight")
    plt.close(fig)


def plot_tracking(results: Sequence[SimulationResult], path: str | Path, title: str) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    reference = results[0]
    axes[0].plot(reference.time, np.rad2deg(reference.knee_reference), "k--", label="Reference")
    for result in results:
        label, color = STYLE[result.controller]
        axes[0].plot(result.time, np.rad2deg(result.knee), color=color, label=label, linewidth=1.3)
        axes[1].plot(
            result.time,
            np.rad2deg(result.knee_reference - result.knee),
            color=color,
            label=label,
        )
        axes[2].plot(result.time, result.assistance_torque, color=color, label=label)
    axes[0].set_ylabel("Knee angle (deg)")
    axes[1].set_ylabel("Tracking error (deg)")
    axes[2].set_ylabel("Assistance torque (N m)")
    axes[2].set_xlabel("Time (s)")
    axes[0].legend(ncol=2, fontsize=8)
    for axis in axes:
        axis.grid(True, alpha=0.25)
    fig.suptitle(title)
    _save(fig, Path(path))


def plot_metric_bars(rows: Sequence[dict[str, object]], path: str | Path) -> None:
    metrics = [
        ("knee_rmse_rad", "RMSE (deg)", 180.0 / np.pi),
        ("max_error_rad", "Max error (deg)", 180.0 / np.pi),
        ("rms_control_effort_nm", "RMS torque (N m)", 1.0),
    ]
    nominal = [row for row in rows if row["scenario"] == "nominal"]
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.6))
    for axis, (key, label, scale) in zip(axes, metrics):
        names = [STYLE[row["controller"]][0] for row in nominal]
        colors = [STYLE[row["controller"]][1] for row in nominal]
        values = [float(row[key]) * scale for row in nominal]
        axis.bar(names, values, color=colors)
        axis.set_ylabel(label)
        axis.tick_params(axis="x", rotation=20)
        axis.grid(True, axis="y", alpha=0.25)
    fig.suptitle("Nominal controller metrics")
    _save(fig, Path(path))


def plot_robustness(rows: Sequence[dict[str, object]], path: str | Path) -> None:
    scenarios = ["mass_minus_20", "nominal", "mass_plus_20"]
    labels = ["-20%", "Nominal", "+20%"]
    fig, axis = plt.subplots(figsize=(8, 4.5))
    x = np.arange(len(scenarios))
    width = 0.24
    for offset, controller in enumerate(("none", "pd", "inverse_dynamics")):
        values = []
        for scenario in scenarios:
            row = next(
                row
                for row in rows
                if row["scenario"] == scenario and row["controller"] == controller
            )
            values.append(np.rad2deg(float(row["knee_rmse_rad"])))
        name, color = STYLE[controller]
        axis.bar(x + (offset - 1) * width, values, width, label=name, color=color)
    axis.set_xticks(x, labels)
    axis.set_xlabel("Plant mass and inertia mismatch")
    axis.set_ylabel("Knee angle RMSE (deg)")
    axis.set_title("Robustness to model-parameter mismatch")
    axis.grid(True, axis="y", alpha=0.25)
    axis.legend()
    _save(fig, Path(path))
