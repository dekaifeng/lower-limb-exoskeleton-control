"""Command-line interface for simulations and comparison experiments."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence

from exo_control.config import load_config
from exo_control.evaluation.cohort_report import export_cohort_report
from exo_control.evaluation.course_gait_report import export_course_gait_report
from exo_control.evaluation.metrics import compute_metrics
from exo_control.evaluation.plots import plot_tracking
from exo_control.experiments import export_timeseries, run_comparison
from exo_control.simulation.simulator import run_simulation
from exo_control.trajectories.course_gait import CourseGait
from exo_control.trajectories.factory import build_gait


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    run = subparsers.add_parser("run", help="run one controller simulation")
    run.add_argument("--config", default="configs/default.yaml")
    run.add_argument(
        "--controller",
        choices=("none", "pd", "inverse_dynamics"),
        default="inverse_dynamics",
    )
    run.add_argument("--output", default="results/single_run")

    compare = subparsers.add_parser("compare", help="run the complete controller comparison")
    compare.add_argument("--config", default="configs/default.yaml")
    compare.add_argument("--output", default="results")

    gait_summary = subparsers.add_parser(
        "gait-summary", help="analyze course-provided gait data"
    )
    gait_summary.add_argument("--config", default="configs/course_gait.example.yaml")
    gait_summary.add_argument("--output", default="tmp/course-gait-analysis")
    cohort = subparsers.add_parser("gait-cohort", help="inspect fits for every subject row")
    cohort.add_argument("--config", default="configs/course_gait.example.yaml")
    cohort.add_argument("--output", default="tmp/course-gait-cohort")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    config = load_config(args.config)
    if args.command in {"gait-summary", "gait-cohort"}:
        gait = build_gait(config)
        if not isinstance(gait, CourseGait):
            raise ValueError("gait-summary requires gait.source: course_data")
        report = (
            export_cohort_report if args.command == "gait-cohort" else export_course_gait_report
        )
        summary = report(gait, args.output)
        print(json.dumps(summary, indent=2))
        return 0
    if args.command == "run":
        output = Path(args.output)
        if config["noise"]["enabled"]:
            scenario = "sensor_noise"
        elif config["disturbance"]["enabled"]:
            scenario = "disturbance"
        elif float(config["simulation"].get("plant_parameter_scale", 1.0)) != 1.0:
            scenario = "parameter_mismatch"
        else:
            scenario = "nominal"
        result = run_simulation(config, args.controller, scenario=scenario)
        export_timeseries(result, output / f"{result.controller}.csv")
        plot_tracking([result], output / f"{result.controller}.png", "Single-run knee tracking")
        metrics = compute_metrics(
            result,
            recovery_threshold=float(config["disturbance"]["recovery_threshold"]),
            recovery_dwell=float(config["disturbance"]["recovery_dwell"]),
        )
        print(json.dumps(metrics, indent=2, allow_nan=True))
        return 0
    rows = run_comparison(config, args.output)
    print(f"Wrote {len(rows)} metric rows and experiment artifacts to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
