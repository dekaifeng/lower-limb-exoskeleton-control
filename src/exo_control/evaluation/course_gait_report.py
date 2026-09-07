"""Export auditable statistics and fit diagnostics for course gait data."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from exo_control.trajectories.course_gait import JOINT_FILENAMES, CourseGait


def export_course_gait_report(gait: CourseGait, output: str | Path) -> dict[str, object]:
    output_path = Path(output)
    output_path.mkdir(parents=True, exist_ok=True)
    summary = gait.summary()
    single_subject = gait.subject_index is not None
    reference_label = f"subject row {gait.subject_index}" if single_subject else "subject mean"
    basename = "subject_gait_and_fit" if single_subject else "mean_gait_and_fit"
    with (output_path / "summary.json").open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, indent=2)
        stream.write("\n")

    phase_percent = 100.0 * gait.dataset.phase
    means = {joint: gait.mapped_mean_deg(joint) for joint in JOINT_FILENAMES}
    standard_deviations = {
        joint: gait.dataset.std_deg(joint) for joint in JOINT_FILENAMES
    }
    fitted_states = {joint: gait.fitted_joint_state(joint) for joint in JOINT_FILENAMES}
    fits = {joint: np.rad2deg(fitted_states[joint][0]) for joint in JOINT_FILENAMES}
    with (output_path / f"{basename}.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(
            ["phase_percent"]
            + [
                field
                for joint in JOINT_FILENAMES
                for field in _joint_headers(joint, single_subject)
            ]
        )
        for index, phase in enumerate(phase_percent):
            row: list[float] = [float(phase)]
            for joint in JOINT_FILENAMES:
                row.extend(
                    [
                        float(means[joint][index]),
                        float(standard_deviations[joint][index]),
                        float(fits[joint][index]),
                        float(fitted_states[joint][1][index]),
                        float(fitted_states[joint][2][index]),
                    ]
                )
            writer.writerow(row)

    figure, axes = plt.subplots(3, 1, figsize=(8.0, 8.5), sharex=True)
    for axis, joint in zip(axes, JOINT_FILENAMES):
        mean, std, fit = means[joint], standard_deviations[joint], fits[joint]
        if not single_subject:
            axis.fill_between(
                phase_percent, mean - std, mean + std,
                color="#9ecae1", alpha=0.45, label="subject mean +/- 1 SD",
            )
        axis.plot(phase_percent, mean, color="#2171b5", linewidth=1.8, label=reference_label)
        axis.plot(
            phase_percent,
            fit,
            color="#cb181d",
            linewidth=1.5,
            linestyle="--",
            label=f"Fourier order {gait.fourier_order}",
        )
        axis.set_ylabel(f"{joint.title()} angle (deg)")
        axis.grid(alpha=0.25)
    axes[0].legend(loc="best", fontsize=8)
    axes[-1].set_xlabel("Gait cycle (%)")
    figure.suptitle(f"Course gait data: {reference_label} and periodic fit")
    figure.tight_layout()
    figure.savefig(output_path / f"{basename}.png", dpi=180)
    plt.close(figure)
    return summary


def _joint_headers(joint: str, single_subject: bool = False) -> tuple[str, ...]:
    return (
        f"{joint}_subject_deg" if single_subject else f"{joint}_mean_deg",
        f"{joint}_population_std_deg" if single_subject else f"{joint}_std_deg",
        f"{joint}_fourier_fit_deg",
        f"{joint}_fourier_velocity_rad_s",
        f"{joint}_fourier_acceleration_rad_s2",
    )
