"""Benchmark comparing baseline PD/impedance against DOB-PD across perturbation regimes."""

from __future__ import annotations

import argparse
import csv
import json
from copy import deepcopy
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from exo_control.config import load_config
from exo_control.evaluation.metrics import compute_metrics
from exo_control.simulation.simulator import SimulationResult, run_simulation

BANDWIDTH_SWEEP = (0.0, 5.0, 10.0, 20.0, 40.0, 60.0, 80.0)

REGIME_LABELS = {
    "nominal": "Nominal",
    "payload_plus_35": "Payload +35%",
    "external_push": "External push",
    "friction_5x": "Friction 5x",
    "noisy_push": "Noisy push",
}


def build_perturbation_regimes(
    base_config: dict[str, Any],
) -> dict[str, tuple[dict[str, Any], float]]:
    """Construct realistic perturbation regimes from a base configuration."""
    nominal = deepcopy(base_config)

    payload_plus_35 = deepcopy(base_config)

    external_push = deepcopy(base_config)
    external_push["disturbance"]["enabled"] = True
    external_push["disturbance"]["start"] = 2.4
    external_push["disturbance"]["duration"] = 0.40
    external_push["disturbance"]["torque"] = -15.0

    friction_5x = deepcopy(base_config)
    friction_5x["model"]["knee_viscous_friction"] = (
        float(base_config["model"]["knee_viscous_friction"]) * 5.0
    )

    noisy_push = deepcopy(external_push)
    noisy_push["noise"]["enabled"] = True

    return {
        "nominal": (nominal, 1.0),
        "payload_plus_35": (payload_plus_35, 1.35),
        "external_push": (external_push, 1.0),
        "friction_5x": (friction_5x, 1.0),
        "noisy_push": (noisy_push, 1.0),
    }


def mechanical_work_joules(result: SimulationResult) -> float:
    """Compute total absolute mechanical assistance work integral(|tau * dq| dt)."""
    dt = float(result.time[1] - result.time[0])
    return float(np.sum(np.abs(result.assistance_torque * result.knee_velocity)) * dt)


def summarize_run(result: SimulationResult, observer_bandwidth: float = 0.0) -> dict[str, Any]:
    metrics = compute_metrics(result)
    return {
        "regime": result.scenario,
        "controller": result.controller,
        "observer_bandwidth_rad_s": float(observer_bandwidth),
        "knee_rmse_deg": round(float(np.rad2deg(metrics["knee_rmse_rad"])), 4),
        "peak_error_deg": round(float(np.rad2deg(metrics["max_error_rad"])), 4),
        "peak_torque_nm": round(float(metrics["peak_assistance_torque_nm"]), 4),
        "rms_torque_nm": round(float(metrics["rms_control_effort_nm"]), 4),
        "mechanical_work_j": round(mechanical_work_joules(result), 4),
    }


def run_dob_benchmark(
    config: dict[str, Any],
    *,
    default_bandwidth: float = 40.0,
    bandwidths: tuple[float, ...] = BANDWIDTH_SWEEP,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], dict[str, SimulationResult]]:
    """Run PD vs. DOB-PD across all regimes plus a bandwidth Pareto sweep."""
    regimes = build_perturbation_regimes(config)
    comparison_rows: list[dict[str, Any]] = []
    push_traces: dict[str, SimulationResult] = {}

    for regime_name, (regime_cfg, scale) in regimes.items():
        pd_result = run_simulation(
            regime_cfg, "pd", scenario=regime_name, plant_parameter_scale=scale
        )
        comparison_rows.append(summarize_run(pd_result, observer_bandwidth=0.0))

        dob_cfg = deepcopy(regime_cfg)
        dob_cfg["controller"]["observer_bandwidth"] = default_bandwidth
        dob_result = run_simulation(
            dob_cfg, "dob_pd", scenario=regime_name, plant_parameter_scale=scale
        )
        comparison_rows.append(summarize_run(dob_result, observer_bandwidth=default_bandwidth))

        if regime_name == "external_push":
            push_traces["pd"] = pd_result
            push_traces["dob_pd"] = dob_result

    pareto_rows: list[dict[str, Any]] = []
    for regime_name in ("nominal", "payload_plus_35", "external_push"):
        regime_cfg, scale = regimes[regime_name]
        for bandwidth in bandwidths:
            sweep_cfg = deepcopy(regime_cfg)
            sweep_cfg["controller"]["observer_bandwidth"] = bandwidth
            ctrl_name = "pd" if bandwidth == 0.0 else "dob_pd"
            res = run_simulation(
                sweep_cfg, ctrl_name, scenario=regime_name, plant_parameter_scale=scale
            )
            pareto_rows.append(summarize_run(res, observer_bandwidth=bandwidth))

    return comparison_rows, pareto_rows, push_traces


def plot_dob_benchmark(
    comparison_rows: list[dict[str, Any]],
    pareto_rows: list[dict[str, Any]],
    push_traces: dict[str, SimulationResult],
    output_path: Path,
) -> None:
    """Save a 2x2 publication-grade comparison and Pareto tradeoff figure."""
    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.4))
    pd_color = "#2563eb"
    dob_color = "#059669"

    # Panel A: Tracking error during external push
    ax_err = axes[0, 0]
    pd_res = push_traces["pd"]
    dob_res = push_traces["dob_pd"]
    mask = (pd_res.time >= 1.8) & (pd_res.time <= 3.6)
    ax_err.axvspan(2.4, 2.8, color="#fef3c7", alpha=0.85, label="Push (-15 N·m)")
    ax_err.plot(
        pd_res.time[mask],
        np.rad2deg(pd_res.knee_reference[mask] - pd_res.knee[mask]),
        color=pd_color,
        linewidth=1.7,
        label="PD / impedance",
    )
    ax_err.plot(
        dob_res.time[mask],
        np.rad2deg(dob_res.knee_reference[mask] - dob_res.knee[mask]),
        color=dob_color,
        linewidth=1.7,
        label="DOB-PD (ω=40 rad/s)",
    )
    ax_err.axhline(0.0, color="#9ca3af", linewidth=0.8, linestyle="--")
    ax_err.set_title("A. Knee Tracking Error Under External Push", fontsize=10.5, fontweight="bold")
    ax_err.set_xlabel("Time (s)")
    ax_err.set_ylabel("Tracking error (deg)")
    ax_err.grid(True, alpha=0.25)
    ax_err.legend(loc="upper right", fontsize=8.5, framealpha=0.92)

    # Panel B: Actuator torque during external push
    ax_tau = axes[0, 1]
    ax_tau.axvspan(2.4, 2.8, color="#fef3c7", alpha=0.85, label="Push (-15 N·m)")
    ax_tau.plot(
        pd_res.time[mask],
        pd_res.assistance_torque[mask],
        color=pd_color,
        linewidth=1.7,
        label="PD / impedance",
    )
    ax_tau.plot(
        dob_res.time[mask],
        dob_res.assistance_torque[mask],
        color=dob_color,
        linewidth=1.7,
        label="DOB-PD (ω=40 rad/s)",
    )
    ax_tau.set_title(
        "B. Assistance Torque Response (With Actuator Limits)",
        fontsize=10.5,
        fontweight="bold",
    )
    ax_tau.set_xlabel("Time (s)")
    ax_tau.set_ylabel("Assistance torque (N·m)")
    ax_tau.grid(True, alpha=0.25)
    ax_tau.legend(loc="upper right", fontsize=8.5, framealpha=0.92)

    # Panel C: Regime RMSE comparison
    ax_bar = axes[1, 0]
    regime_keys = list(REGIME_LABELS.keys())
    x = np.arange(len(regime_keys))
    width = 0.36
    pd_rmse = [
        next(
            r["knee_rmse_deg"]
            for r in comparison_rows
            if r["regime"] == k and r["controller"] == "pd"
        )
        for k in regime_keys
    ]
    dob_rmse = [
        next(
            r["knee_rmse_deg"]
            for r in comparison_rows
            if r["regime"] == k and r["controller"] == "dob_pd"
        )
        for k in regime_keys
    ]
    bars_pd = ax_bar.bar(x - width / 2, pd_rmse, width, color=pd_color, label="PD / impedance")
    bars_dob = ax_bar.bar(
        x + width / 2, dob_rmse, width, color=dob_color, label="DOB-PD (ω=40 rad/s)"
    )
    for bar in (*bars_pd, *bars_dob):
        height = bar.get_height()
        ax_bar.annotate(
            f"{height:.2f}",
            xy=(bar.get_x() + bar.get_width() / 2, height),
            xytext=(0, 3),
            textcoords="offset points",
            ha="center",
            va="bottom",
            fontsize=7.8,
        )
    ax_bar.set_xticks(x, [REGIME_LABELS[k] for k in regime_keys], rotation=15, ha="right")
    ax_bar.set_ylim(0, max(pd_rmse) * 1.18)
    ax_bar.set_ylabel("Knee tracking RMSE (deg)")
    ax_bar.set_title(
        "C. Tracking RMSE Across Perturbation Regimes", fontsize=10.5, fontweight="bold"
    )
    ax_bar.grid(True, axis="y", alpha=0.25)
    ax_bar.legend(loc="upper left", fontsize=8.5, framealpha=0.92)

    # Panel D: RMSE vs Mechanical Work Pareto frontier across observer bandwidths
    ax_par = axes[1, 1]
    pareto_styles = {
        "nominal": ("Nominal", "#0284c7", "D"),
        "payload_plus_35": ("Payload +35%", "#7c3aed", "o"),
        "external_push": ("External push", "#dc2626", "s"),
    }
    label_offsets = {
        "nominal": {0.0: (6, 4), 10.0: (-8, -14), 80.0: (6, -4)},
        "payload_plus_35": {0.0: (6, 4), 10.0: (-6, 7), 80.0: (6, -4)},
        "external_push": {0.0: (6, 4), 10.0: (-12, -14), 80.0: (6, 4)},
    }
    for regime_key, (label, color, marker) in pareto_styles.items():
        pts = [r for r in pareto_rows if r["regime"] == regime_key]
        works = [p["mechanical_work_j"] for p in pts]
        rmses = [p["knee_rmse_deg"] for p in pts]
        ax_par.plot(
            works,
            rmses,
            color=color,
            marker=marker,
            linewidth=1.6,
            markersize=5.2,
            label=label,
        )
        for p in pts:
            bw = p["observer_bandwidth_rad_s"]
            if bw in label_offsets[regime_key]:
                tag = "PD" if bw == 0.0 else f"ω={int(bw)}"
                dx, dy = label_offsets[regime_key][bw]
                ax_par.annotate(
                    tag,
                    xy=(p["mechanical_work_j"], p["knee_rmse_deg"]),
                    xytext=(dx, dy),
                    textcoords="offset points",
                    fontsize=7.8,
                    color=color,
                    fontweight="bold" if bw == 0.0 else "normal",
                )
    ax_par.set_xlim(6.8, 23.2)
    ax_par.set_ylim(0.8, 7.6)
    ax_par.set_title(
        "D. Tracking RMSE vs. Mechanical Work (DOB Bandwidth Sweep)",
        fontsize=10.5,
        fontweight="bold",
    )
    ax_par.set_xlabel("Mechanical assistance work (J)")
    ax_par.set_ylabel("Knee tracking RMSE (deg)")
    ax_par.grid(True, alpha=0.25)
    ax_par.legend(loc="upper right", fontsize=8.5, framealpha=0.92)

    fig.suptitle(
        "Disturbance-Observer-Augmented PD (DOB-PD) Robustness & Mechanical-Work Tradeoff",
        fontsize=12.5,
        fontweight="bold",
    )
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    output_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def save_benchmark_artifacts(
    comparison_rows: list[dict[str, Any]],
    pareto_rows: list[dict[str, Any]],
    push_traces: dict[str, SimulationResult],
    output_dir: Path,
) -> tuple[Path, Path, Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    figure_path = output_dir / "dob_robustness_comparison.png"
    json_path = output_dir / "dob_benchmark_summary.json"
    csv_path = output_dir / "dob_benchmark_metrics.csv"

    plot_dob_benchmark(comparison_rows, pareto_rows, push_traces, figure_path)

    payload = {
        "comparison": comparison_rows,
        "bandwidth_pareto": pareto_rows,
    }
    json_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    fieldnames = list(comparison_rows[0].keys())
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(comparison_rows)

    return figure_path, json_path, csv_path


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description="Run the DOB-PD robustness and mechanical-work Pareto benchmark."
    )
    parser.add_argument("--config", type=Path, default=Path("configs/default.yaml"))
    parser.add_argument("--output-dir", type=Path, default=Path("results"))
    parser.add_argument("--bandwidth", type=float, default=40.0)
    args = parser.parse_args(argv)

    config = load_config(args.config)
    comparison_rows, pareto_rows, push_traces = run_dob_benchmark(
        config, default_bandwidth=args.bandwidth
    )
    figure_path, json_path, csv_path = save_benchmark_artifacts(
        comparison_rows, pareto_rows, push_traces, args.output_dir
    )

    print(f"Saved figure: {figure_path}")
    print(f"Saved JSON:   {json_path}")
    print(f"Saved CSV:    {csv_path}")
    print()
    header = (
        f"{'Regime':<16} {'Controller':<8} {'RMSE (deg)':>10} {'Peak Err':>10} "
        f"{'Peak Tau':>10} {'RMS Tau':>9} {'Work (J)':>9}"
    )
    print(header)
    print("-" * len(header))
    for row in comparison_rows:
        print(
            f"{row['regime']:<16} {row['controller']:<8} "
            f"{row['knee_rmse_deg']:>10.2f} {row['peak_error_deg']:>10.2f} "
            f"{row['peak_torque_nm']:>10.2f} {row['rms_torque_nm']:>9.2f} "
            f"{row['mechanical_work_j']:>9.2f}"
        )


if __name__ == "__main__":
    main()
