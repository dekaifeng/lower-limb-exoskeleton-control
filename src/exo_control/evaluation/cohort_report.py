"""Inspect every subject row without treating assumed mappings as validation."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from exo_control.trajectories.course_gait import JOINT_FILENAMES, CourseGait


def export_cohort_report(gait: CourseGait, output: str | Path) -> dict[str, object]:
    root = Path(output)
    root.mkdir(parents=True, exist_ok=True)
    rows = []
    for index in range(gait.dataset.subject_count):
        subject = CourseGait(
            gait.directory, gait.period, gait.fourier_order, gait.conventions, index
        )
        for joint, metrics in subject.summary()["joints"].items():
            rows.append({
                "subject_index": index, "joint": joint,
                "fit_rmse_deg": metrics["fourier_fit_rmse_deg"],
                "endpoint_gap_deg": metrics["endpoint_gap_deg"],
                "peak_velocity_rad_s": metrics["peak_abs_velocity_rad_s"],
                "peak_acceleration_rad_s2": metrics["peak_abs_acceleration_rad_s2"],
            })
    with (root / "subject_fit_metrics.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = gait.summary()
    summary["reference_basis"] = "all_subject_rows"
    summary["subject_index"] = None
    summary.pop("joints")
    summary["fit_rmse_by_joint"] = {}
    for joint in JOINT_FILENAMES:
        selected = [row for row in rows if row["joint"] == joint]
        errors = np.array([row["fit_rmse_deg"] for row in selected])
        summary["fit_rmse_by_joint"][joint] = {
            "median_deg": float(np.median(errors)),
            "p95_deg": float(np.quantile(errors, 0.95)),
            "max_deg": float(errors.max()),
            "worst_subject_index": selected[int(errors.argmax())]["subject_index"],
        }
    (root / "cohort_summary.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return summary
