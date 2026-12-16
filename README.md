# Lower-Limb Exoskeleton Knee-Assistance Control

A knee-assistance control prototype for a planar lower-limb exoskeleton, combining a two-link rigid-body Python simulator, a ROS 2 Humble node graph, and an allocation-free ISO C11 control core.

The benchmark compares three assistance modes — no assistance, PD/impedance feedback, and nominal inverse-dynamics feedforward plus PD — under model-parameter mismatch, sensor noise, and external knee torque disturbances.

![Lower-limb exoskeleton control comparison](docs/assets/exoskeleton-control-demo.gif)

*Steady-state gait cycle comparing no assistance, PD/impedance feedback, and inverse-dynamics feedforward plus PD against the dashed reference trajectory.*

## Key Results

![Nominal knee tracking comparison](results/figures/nominal_tracking.png)

Across all five simulated scenarios (`configs/default.yaml`), adding nominal inverse-dynamics feedforward to PD feedback reduces knee tracking RMSE:

| Scenario | No assistance RMSE | PD RMSE | Feedforward + PD RMSE |
|---|---:|---:|---:|
| Nominal | 10.99 deg | 3.87 deg | **0.70 deg** |
| Mass/inertia -20% | 9.35 deg | 3.18 deg | **1.00 deg** |
| Mass/inertia +20% | 12.43 deg | 4.53 deg | **1.07 deg** |
| Sensor noise | 10.99 deg | 3.86 deg | **0.70 deg** |
| External disturbance | 14.48 deg | 4.93 deg | **2.38 deg** |

After the external torque pulse, PD recovers in 0.256 s and feedforward + PD in 0.192 s. Nominal RMS assistance torque increases from 2.01 N·m (PD) to 3.00 N·m (feedforward + PD), reflecting the tracking-versus-effort tradeoff.

Additional artifacts: [complete metrics](results/metrics.csv), [disturbance response](results/figures/disturbance_tracking.png), [controller metrics](results/figures/controller_metrics.png), and [parameter robustness](results/figures/parameter_robustness.png).

### Disturbance-Observer-Augmented PD (DOB-PD)

`DisturbanceObserverController` (`src/exo_control/controllers/dob_controller.py`) augments the baseline PD/impedance controller with a discrete-time generalized-momentum disturbance observer driven by nominal knee inertia $I_{\text{nom}}$ and the actual limited applied torque:

$$
\hat{d}_k = \omega_o \left(I_{\text{nom}}\dot{q}_k - \int_0^{t_k} (\tau_{\text{applied}} + \hat{d})\,dt\right), \qquad \tau_{\text{req}, k} = K_p(q_d - q) + K_d(\dot{q}_d - \dot{q}) - \hat{d}_k.
$$

Because it avoids numerical acceleration differentiation and feeds back the saturated, slew-limited torque $\tau_{\text{applied}}$, it rejects unmodeled coupling, inertia mismatch, viscous friction, and external pushes while preserving actuator saturation (35 N·m) and slew-rate (300 N·m/s) limits without windup.

![DOB-PD robustness and mechanical-work comparison](results/dob_robustness_comparison.png)

Measured across five perturbation regimes (`configs/default.yaml`, $\omega_o = 40\text{ rad/s}$):

| Regime | Controller | Knee RMSE (deg) | Peak Error (deg) | Peak Torque (N·m) | RMS Torque (N·m) | Mechanical Work (J) |
|---|---|---:|---:|---:|---:|---:|
| Nominal | PD / impedance | 3.87 | 6.30 | 3.35 | 2.01 | 7.76 |
| Nominal | **DOB-PD** | **1.61** | **4.58** | 5.48 | 3.14 | 12.52 |
| Payload +35% | PD / impedance | 5.01 | 8.26 | 4.54 | 2.64 | 10.26 |
| Payload +35% | **DOB-PD** | **1.63** | **4.58** | 7.33 | 4.23 | 16.66 |
| External push (-15 N·m, 0.4 s) | PD / impedance | 6.83 | 20.99 | 14.08 | 3.85 | 10.64 |
| External push (-15 N·m, 0.4 s) | **DOB-PD** | **2.42** | **8.97** | 23.31 | 5.73 | 20.69 |
| Friction 5× | PD / impedance | 3.73 | 5.92 | 3.29 | 1.97 | 6.95 |
| Friction 5× | **DOB-PD** | **1.72** | **4.58** | 5.57 | 3.14 | 11.61 |
| Noisy push | PD / impedance | 6.81 | 20.93 | 14.39 | 3.85 | 10.65 |
| Noisy push | **DOB-PD** | **2.36** | **8.80** | 23.44 | 5.74 | 20.62 |

DOB-PD cuts knee tracking RMSE by 54%–67% across all regimes (and reduces peak error under the -15 N·m push from 20.99 deg to 8.97 deg) at the expected cost of higher peak/RMS assistance torque and mechanical work, with a Pareto knee around $\omega_o \in [10, 40]\text{ rad/s}$ before measurement-filter phase lag begins to erode further gains. Reproduce the benchmark, JSON/CSV summaries, and figure with:

```bash
python -m exo_control.evaluation.dob_benchmark
```

## Architecture and Dynamics

```text
Gait reference ──────────────> hip q/dq/ddq ─────────────────┐
                      └──────> knee reference ─> controller  ├─> prescribed-hip leg plant
Sensor noise ───────> filter ──────────────────┘             │
External disturbance ────────────────────────────────────────┤
Simulated human impedance ───────────────────────────────────┘
```

The plant models a sagittal-plane two-link rigid leg with viscous joint friction:

$$
M(q)\ddot q + C(q,\dot q)\dot q + G(q) + F(\dot q) = \tau_{\text{human}} + \tau_{\text{exo}} + \tau_{\text{disturbance}}.
$$

The hip trajectory is prescribed analytically and the knee row is integrated with semi-implicit Euler. Feedback assistance uses

$$
\tau_{\text{exo}} = K_p(q_d - q) + K_d(\dot q_d - \dot q),
$$

with optional nominal inverse-dynamics feedforward evaluated along the reference trajectory. In parameter-mismatch runs, only the plant masses and inertias are perturbed (±20%) while the controller retains nominal parameters. Every active controller applies an exponential measurement filter, symmetric torque saturation (35 N·m), and a per-step slew-rate limit (300 N·m/s).

See [docs/dynamics.md](docs/dynamics.md) and [docs/controller_design.md](docs/controller_design.md) for equations and conventions.

## Quick Start (Python Simulation)

Tested on Ubuntu 22.04 with Python 3.10. The Python simulation does not require ROS 2 or CMake.

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
```

Run a single controller:

```bash
python -m exo_control.cli run \
  --config configs/default.yaml \
  --controller inverse_dynamics \
  --output results/single_run
```

Run the full five-scenario comparison matrix:

```bash
python -m exo_control.cli compare \
  --config configs/default.yaml \
  --output tmp/reproduction-results/
```

Regenerate the demo animation:

```bash
PYTHONPATH=src:. python scripts/generate_demo_gif.py
```

The installed CLI entry point is `exo-control`. Model parameters, controller gains, noise, disturbance, seed, and integration settings are configured in YAML (`configs/default.yaml`, `configs/noisy_sensor.yaml`, `configs/parameter_mismatch.yaml`).

### Course Gait Dataset Workflow

Three course-provided hip, knee, and ankle angle tables (24 subjects × 101 normalized gait-cycle samples) are included under `data/course/raw/` with Professor Homayoon Kazerooni's permission (see [data/course/README.md](data/course/README.md)).

```bash
python -m exo_control.cli gait-summary \
  --config configs/course_gait.example.yaml \
  --output tmp/course-gait-analysis
```

This computes the across-subject mean and standard deviation, fits an order-8 periodic Fourier series with analytic velocity and acceleration derivatives, and exports JSON, CSV, and a fit diagnostic plot (see [results/course_gait/summary.json](results/course_gait/summary.json) and [results/course_gait/mean_gait_and_fit.png](results/course_gait/mean_gait_and_fit.png)). The same YAML config can be passed to `run` or `compare`. Note that the 1.2 s cycle period is assumed (the tables store normalized phase) and the identity sign/offset mappings in `configs/course_gait.example.yaml` are placeholders; see [docs/course_gait_data.md](docs/course_gait_data.md).

## ROS 2 Humble Integration

`ros2/exo_control_ros` is an `ament_python` package wrapping the core `SyntheticGait`, `PlanarLegModel`, and controller classes in four nodes using standard ROS 2 messages:

```text
gait_reference_node ── /exo/reference ──┬─> controller_node
                                        │          │
                                        │  /exo/assistance_torque
                                        v          v
                               plant_simulator_node ── /exo/joint_states ──┐
                                        │                                 │
                                        ├─ /exo/human_torque              v
                                        └─ /exo/disturbance_torque ─> data_logger_node
```

| Node | Subscribes | Publishes |
|---|---|---|
| `gait_reference_node` | — | `/exo/reference` (`JointTrajectoryPoint`) |
| `controller_node` | `/exo/reference`, `/exo/joint_states` | `/exo/assistance_torque` (`Float64`) |
| `plant_simulator_node` | `/exo/reference`, `/exo/assistance_torque` | `/exo/joint_states` (`JointState`), `/exo/human_torque`, `/exo/disturbance_torque` |
| `data_logger_node` | All five topics | CSV file (`results/ros2/`) |

Build, launch, and test on Ubuntu 22.04 with ROS 2 Humble:

```bash
source /opt/ros/humble/setup.bash
python -m pip install -e .
colcon build --base-paths ros2 --symlink-install
source install/setup.bash

ros2 launch exo_control_ros simulation.launch.py \
  controller:=inverse_dynamics \
  duration:=4.8 \
  publish_rate:=500.0 \
  output_path:=results/ros2/nominal_inverse_dynamics.csv

colcon test --base-paths ros2
colcon test-result --verbose
```

Parameters for nominal, parameter-mismatch, sensor-noise, and disturbance runs live in `ros2/exo_control_ros/config/default.yaml`. See [ros2/README.md](ros2/README.md) for details.

## Embedded C11 Control Core

`embedded/` implements the same three control modes, measurement filter, torque saturation, slew-rate limiter, and fault/input checks in single-precision ISO C11 with no dynamic allocation, file I/O, or OS/HAL dependencies:

```text
Reference + Measurement -> Input validation -> Measurement filter -> PD + optional ID -> Saturation -> Slew limit -> Torque
```

Build and run host tests (GCC / CMake / CTest):

```bash
cmake -S embedded -B embedded/build -DCMAKE_BUILD_TYPE=Release
cmake --build embedded/build --parallel
ctest --test-dir embedded/build --output-on-failure
```

Check float-C vs. double-Python numerical parity and replay CSV inputs:

```bash
PYTHONPATH=src:. python embedded/tools/compare_with_python.py \
  --library embedded/build/libexo_control.so \
  --output results/embedded/parity_metrics.csv

embedded/build/replay_controller \
  --controller inverse_dynamics \
  --input embedded/testdata/reference_input.csv \
  --output results/embedded/inverse_dynamics_output.csv
```

Host parity results (GCC 11.4.0, default config, covering unsaturated tracking, reset, 35 N·m saturation, and 0.6 N·m/step slew limiting):

| Mode | Max diff | Mean diff | RMS diff |
|---|---:|---:|---:|
| None | 0 N·m | 0 N·m | 0 N·m |
| PD | 1.50×10⁻⁵ N·m | 1.46×10⁻⁶ N·m | 3.45×10⁻⁶ N·m |
| Inverse dynamics + PD | 1.54×10⁻⁵ N·m | 1.50×10⁻⁶ N·m | 3.46×10⁻⁶ N·m |

See [embedded/README.md](embedded/README.md) for the C API and replay CSV schema.

## Verification

Offline verification scripts cover each layer independently:

```bash
./scripts/verify_python.sh
./scripts/verify_embedded.sh
./scripts/verify_ros2.sh
```

## Repository Layout

```text
configs/                 YAML model, gait-source, and experiment settings
data/course/             Course gait tables, attribution, and checksums
src/exo_control/         Dynamics, trajectories, controllers, simulator, metrics, CLI
experiments/             Direct experiment runner scripts
tests/                   Unit, simulation, course-gait, and C-parity tests
scripts/                 Verification and demo GIF generation scripts
docs/                    Dynamics derivation, controller notes, data workflow, limitations
results/                 Checked-in metrics, figures, and parity snapshots
ros2/exo_control_ros/    ROS 2 Humble ament_python package
embedded/                Portable C11 control core, CTest suite, replay and parity tools
```

## Limitations

This is a software simulation prototype using synthetic baseline parameters and a simplified planar rigid-body model (prescribed hip, single dynamic knee, impedance-based human torque). It omits ground contact, actuator dynamics, communication delays, 3D motion, and hardware-in-the-loop or STM32 peripheral integration. See [docs/limitations.md](docs/limitations.md) for the full scope.

## License

Code is released under the [MIT License](LICENSE). The course-provided gait tables in `data/course/raw/` are subject to their separate attribution and permission notice in [data/course/TERMS.md](data/course/TERMS.md).
