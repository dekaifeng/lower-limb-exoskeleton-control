"""Generate the README animation from the deterministic nominal simulation."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from exo_control.config import load_config
from exo_control.simulation.simulator import SimulationResult, run_simulation

CONTROLLERS = ("none", "pd", "inverse_dynamics")
LABELS = {
    "none": "No assistance",
    "pd": "PD / impedance",
    "inverse_dynamics": "Feedforward + PD",
}
COLORS = {
    "none": "#6b7280",
    "pd": "#2563eb",
    "inverse_dynamics": "#dc2626",
}


def _joint_positions(
    hip_angle: float,
    knee_angle: float,
    thigh_length: float,
    shank_length: float,
) -> tuple[np.ndarray, np.ndarray]:
    knee = np.array(
        [thigh_length * np.sin(hip_angle), -thigh_length * np.cos(hip_angle)]
    )
    ankle = knee + np.array(
        [
            shank_length * np.sin(hip_angle + knee_angle),
            -shank_length * np.cos(hip_angle + knee_angle),
        ]
    )
    return knee, ankle


def _sample_cycle(
    results: dict[str, SimulationResult], frames: int, gait_period: float
) -> tuple[np.ndarray, dict[str, np.ndarray]]:
    reference = results["inverse_dynamics"]
    cycle_start = float(reference.time[-1] - gait_period)
    sample_time = np.linspace(cycle_start, float(reference.time[-1]), frames, endpoint=False)
    indices = np.searchsorted(reference.time, sample_time, side="left")
    indices = np.clip(indices, 0, reference.time.size - 1)
    sampled = {name: result.knee[indices] for name, result in results.items()}
    return indices, sampled


def generate_animation(config_path: Path, output_path: Path, frames: int, fps: int) -> None:
    if frames < 12 or fps <= 0:
        raise ValueError("frames must be at least 12 and fps must be positive")

    config = load_config(config_path)
    results = {
        controller: run_simulation(config, controller, scenario="nominal")
        for controller in CONTROLLERS
    }
    reference = results["inverse_dynamics"]
    frame_indices, sampled_knees = _sample_cycle(
        results, frames, float(config["simulation"]["gait_period"])
    )
    model = config["model"]
    thigh_length = float(model["thigh_length"])
    shank_length = float(model["shank_length"])

    plt.style.use("default")
    fig = plt.figure(figsize=(9.0, 5.0), dpi=90)
    grid = fig.add_gridspec(2, 2, width_ratios=(0.9, 1.65), hspace=0.34, wspace=0.28)
    motion_ax = fig.add_subplot(grid[:, 0])
    angle_ax = fig.add_subplot(grid[0, 1])
    torque_ax = fig.add_subplot(grid[1, 1], sharex=angle_ax)

    fig.subplots_adjust(left=0.07, right=0.98, bottom=0.15, top=0.95, wspace=0.32, hspace=0.40)
    fig.text(
        0.5,
        0.025,
        "Planar two-link simulation · synthetic gait · not hardware or clinical data",
        ha="center",
        fontsize=8,
        color="#4b5563",
    )

    motion_ax.set_title("Sagittal-plane leg motion", fontsize=10)
    motion_ax.set_aspect("equal")
    motion_ax.set_xlim(-0.72, 0.72)
    motion_ax.set_ylim(-0.98, 0.16)
    motion_ax.set_xticks([])
    motion_ax.set_yticks([])
    motion_ax.grid(False)
    motion_ax.axhline(-0.90, color="#d1d5db", linewidth=1.0)

    x_offsets = {"none": -0.43, "pd": 0.0, "inverse_dynamics": 0.43}
    motion_labels = {"none": "None", "pd": "PD", "inverse_dynamics": "FF + PD"}
    leg_lines = {}
    joint_points = {}
    reference_lines = {}
    for controller in CONTROLLERS:
        color = COLORS[controller]
        offset = x_offsets[controller]
        (reference_line,) = motion_ax.plot(
            [], [], color="#111827", linestyle="--", linewidth=1.2, alpha=0.45
        )
        (leg_line,) = motion_ax.plot([], [], color=color, linewidth=3.0, solid_capstyle="round")
        (joint_point,) = motion_ax.plot([], [], "o", color=color, markersize=4.5)
        motion_ax.text(
            offset,
            0.07,
            motion_labels[controller],
            color=color,
            ha="center",
            va="bottom",
            fontsize=8,
            weight="bold",
        )
        reference_lines[controller] = reference_line
        leg_lines[controller] = leg_line
        joint_points[controller] = joint_point

    cycle_time = reference.time[frame_indices] - reference.time[frame_indices[0]]
    reference_deg = np.rad2deg(reference.knee_reference[frame_indices])
    angle_ax.plot(cycle_time, reference_deg, "k--", linewidth=1.5, label="Reference")
    for controller in CONTROLLERS:
        angle_ax.plot(
            cycle_time,
            np.rad2deg(sampled_knees[controller]),
            color=COLORS[controller],
            linewidth=1.6,
            label=LABELS[controller],
        )
        torque_ax.plot(
            cycle_time,
            results[controller].assistance_torque[frame_indices],
            color=COLORS[controller],
            linewidth=1.6,
            label=LABELS[controller],
        )

    angle_ax.set_title("Knee tracking", fontsize=10)
    angle_ax.set_ylabel("Angle (deg)")
    torque_ax.set_title("Assistance torque", fontsize=10)
    torque_ax.set_ylabel("Torque (N·m)")
    torque_ax.set_xlabel("Gait-cycle time (s)")
    angle_ax.tick_params(labelbottom=False)
    angle_ax.legend(loc="upper right", ncol=2, fontsize=7, frameon=True)
    for axis in (angle_ax, torque_ax):
        axis.grid(True, alpha=0.25)
        axis.set_xlim(float(cycle_time[0]), float(cycle_time[-1]))

    angle_cursor = angle_ax.axvline(cycle_time[0], color="#111827", linewidth=1.0, alpha=0.7)
    torque_cursor = torque_ax.axvline(cycle_time[0], color="#111827", linewidth=1.0, alpha=0.7)
    time_label = motion_ax.text(
        0.0, -0.96, "", ha="center", va="bottom", fontsize=9, color="#111827"
    )

    def update(frame: int):
        index = int(frame_indices[frame])
        hip_angle = float(reference.hip[index])
        reference_knee = float(reference.knee_reference[index])
        ref_knee_point, ref_ankle_point = _joint_positions(
            hip_angle, reference_knee, thigh_length, shank_length
        )

        artists = [angle_cursor, torque_cursor, time_label]
        for controller in CONTROLLERS:
            offset = x_offsets[controller]
            actual_knee = float(results[controller].knee[index])
            knee_point, ankle_point = _joint_positions(
                hip_angle, actual_knee, thigh_length, shank_length
            )
            x_values = np.array([0.0, knee_point[0], ankle_point[0]]) + offset
            y_values = np.array([0.0, knee_point[1], ankle_point[1]])
            ref_x = np.array([0.0, ref_knee_point[0], ref_ankle_point[0]]) + offset
            ref_y = np.array([0.0, ref_knee_point[1], ref_ankle_point[1]])
            leg_lines[controller].set_data(x_values, y_values)
            joint_points[controller].set_data(x_values, y_values)
            reference_lines[controller].set_data(ref_x, ref_y)
            artists.extend(
                [leg_lines[controller], joint_points[controller], reference_lines[controller]]
            )

        current_time = float(cycle_time[frame])
        angle_cursor.set_xdata([current_time, current_time])
        torque_cursor.set_xdata([current_time, current_time])
        time_label.set_text(f"t = {current_time:.2f} s")
        return artists

    output_path.parent.mkdir(parents=True, exist_ok=True)
    animation = FuncAnimation(fig, update, frames=frames, interval=1000 / fps, blit=False)
    animation.save(output_path, writer=PillowWriter(fps=fps), dpi=90)
    plt.close(fig)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/default.yaml"))
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("docs/assets/exoskeleton-control-demo.gif"),
    )
    parser.add_argument("--frames", type=int, default=48)
    parser.add_argument("--fps", type=int, default=12)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    generate_animation(args.config, args.output, args.frames, args.fps)
    print(f"Wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
