# Lower-Limb Exoskeleton Knee-Assistance Control

Compare PD and model-based knee assistance in reproducible simulation, with
Python, ROS 2, and a numerically cross-checked portable C11 core.

**Start here:** [simulation](#install-and-run) · [results](#key-simulation-result) ·
[CI](https://github.com/dekaifeng/lower-limb-exoskeleton-control/actions) ·
[course-data coordinate contract](docs/course_coordinates.md).

## Project timeline and provenance

| Milestone | Date | Scope |
|---|---|---|
| Engineering experience | Jan–Mar 2025 | During my algorithm internship, I worked on knee-assistance control, dynamics/D–H torque compensation, embedded C/STM32 gait tracking, and ROS sensor processing. |
| Public implementation and extension | Aug 2026 | I independently rewrote and extended that work as this Python/ROS 2/C11 repository, using public formulations and synthetic gait inputs. |

The repository preserves the technical direction of my internship work while keeping the public implementation independent: it contains no employer source code, data, parameters, documents, or other company IP.

A reproducible lower-limb exoskeleton knee-assistance control prototype with
planar dynamics, feedforward compensation, impedance control, ROS 2 Humble
integration, and a portable C11 control core.

> **My contribution and validation boundary:** I implemented the two-link
> dynamics, controllers and safeguards, deterministic experiments, ROS 2 Humble
> node graph, portable C11 controller, pytest/CTest coverage, and Python/C
> numerical-parity checks in this public version. Controller validation uses
> synthetic inputs and software simulation. A separate course-data workflow
> includes joint-angle tables with Professor Kazerooni's permission;
> physical-device, clinical, and safety-critical validation remain outside scope.

The project asks one focused question: does nominal dynamics compensation
improve knee trajectory tracking when the simulation includes model error,
sensor noise, and an external torque disturbance?

## What is implemented

- Standard sagittal-plane two-link rigid-body dynamics with inertia,
  Coriolis/centrifugal, gravity, and viscous-friction terms.
- A known analytic hip trajectory and a dynamically simulated knee.
- An explicitly synthetic Fourier-series gait reference, plus an optional
  loader and periodic fitting workflow for population hip, knee, and ankle data.
- No-assistance, PD/impedance, and inverse-dynamics feedforward plus PD cases.
- Torque saturation, slew-rate limiting, and low-pass measurement filtering.
- Nominal, ±20% mass/inertia mismatch, noisy-sensor, and impulse-like external
  disturbance experiments.
- CSV time histories, summary metrics, reproducible PNG figures, and pytest
  coverage of dynamics, safeguards, determinism, and end-to-end execution.
- ROS 2 Humble nodes for synthetic gait publication, fixed-step plant
  simulation, assistance control, and CSV logging.
- Portable ISO C11 controller core, host CSV replay, CTest coverage, and
  automatic float-C versus double-Python numerical parity checks.

STM32 peripheral integration and real-hardware deployment remain future work.

## Simulation demo

![Synthetic lower-limb exoskeleton control comparison](docs/assets/exoskeleton-control-demo.gif)

The dashed pose is the synthetic reference. The three colored legs show no
assistance, PD/impedance feedback, and inverse-dynamics feedforward plus PD over
one steady-state gait cycle. The animation is generated from the same nominal
simulation used by the quantitative evaluation below.

## Key simulation result

![Nominal knee tracking comparison](results/figures/nominal_tracking.png)

For the checked-in synthetic configuration, nominal inverse-dynamics
feedforward plus PD reduces knee tracking error under every simulated scenario:

| Scenario | No assistance RMSE | PD RMSE | Feedforward + PD RMSE |
|---|---:|---:|---:|
| Nominal | 10.99 deg | 3.87 deg | **0.70 deg** |
| Mass/inertia -20% | 9.35 deg | 3.18 deg | **1.00 deg** |
| Mass/inertia +20% | 12.43 deg | 4.53 deg | **1.07 deg** |
| Sensor noise | 10.99 deg | 3.86 deg | **0.70 deg** |
| External disturbance | 14.48 deg | 4.93 deg | **2.38 deg** |

After the configured disturbance, PD recovers in 0.256 s and feedforward + PD
in 0.192 s. Nominal RMS assistance increases from 2.01 N·m to 3.00 N·m, so this
is a tracking-versus-effort tradeoff, not a universal superiority claim. See
the [complete metrics](results/metrics.csv),
[disturbance response](results/figures/disturbance_tracking.png),
[controller metrics](results/figures/controller_metrics.png), and
[parameter robustness](results/figures/parameter_robustness.png).

## System architecture

```text
Synthetic or locally fitted gait ──> hip q/dq/ddq ────────────┐
                              └─> knee reference ─> controller ├─> prescribed-hip leg plant
Sensor noise ────────────────> filter ─────────┘             │
External disturbance ────────────────────────────────────────┤
Simulated human impedance ───────────────────────────────────┘
```

The controller estimates torque using nominal parameters. The robustness test
changes only plant masses and inertias, preserving a genuine model mismatch.

## Python simulation

### Dynamics and controllers

The full model is

\[
M(q)\ddot q+C(q,\dot q)\dot q+G(q)+F(\dot q)
=\tau_{human}+\tau_{exo}+\tau_{disturbance}.
\]

The hip state is prescribed, and the knee row is integrated numerically. The
feedback condition uses

\[
\tau_{exo}=K_p(q_d-q)+K_d(\dot q_d-\dot q),
\]

while the model-based condition adds the nominal knee inverse-dynamics torque
evaluated along the desired trajectory. See [the dynamics derivation](docs/dynamics.md)
and [controller design](docs/controller_design.md) for conventions and details.

### Install and run

The target environment is Ubuntu 22.04 and Python 3.10. The pure Python
simulation does not require ROS 2.

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e ".[dev]"
```

Run one controller:

```bash
python -m exo_control.cli run \
  --config configs/default.yaml \
  --controller inverse_dynamics \
  --output results/single_run
```

Run the complete reproducible experiment matrix:

```bash
python -m exo_control.cli compare \
  --config configs/default.yaml \
  --output results/
```

Regenerate the README animation:

```bash
PYTHONPATH=src:. python scripts/generate_demo_gif.py
```

The equivalent installed command is `exo-control`. All model, controller,
noise, disturbance, seed, and integration settings live in YAML rather than in
experiment scripts. `configs/noisy_sensor.yaml` is a directly runnable noisy
case, while the comparison command programmatically applies the two explicit
±20% plant perturbations from the nominal parameter set.

### Authorized course gait data

Three course-provided hip, knee, and ankle tables (24 subjects × 101 normalized
phase samples per joint) are included under `data/course/raw/` with Professor
Homayoon Kazerooni's permission, as confirmed by the maintainer on 2026-09-07.
See the [source, permission record, and checksums](data/course/README.md).
No additional download is needed after cloning. Run:

```bash
python -m exo_control.cli gait-summary \
  --config configs/course_gait.example.yaml \
  --output tmp/course-gait-analysis
```

This computes the population mean and standard deviation, fits a periodic
Fourier series, differentiates the series analytically, and exports JSON, CSV,
and a visual fit diagnostic. The same configuration can drive `run` or
`compare`. Hip, knee, and ankle are all fitted, while the current plant still
uses prescribed hip motion and simulates only the knee.

The [checked-in data inspection](results/course_gait/summary.json) and
[fit plot](results/course_gait/mean_gait_and_fit.png) document this new data path.
They do not replace the synthetic controller benchmark above. The 1.2 s period
is assumed, not measured; velocity and acceleration depend on that assumption.

Inspect every subject separately, including fit-error distributions and the
worst-fitting row, without averaging away between-subject variation:

```bash
python -m exo_control.cli gait-cohort --output tmp/course-gait-cohort
```

The report retains source checksums, assumed timing, and unverified mapping
status. Set `gait.subject_index` to a zero-based row to inspect or simulate one
subject; omission preserves the population-mean reference. These row indices
are file positions, not independently verified cross-joint participant IDs.

The example sign and offset mappings are explicit placeholders. Validate the
course dataset's clinical angle definitions against the model coordinates
before interpreting inverse-dynamics torque. See the [course gait data
workflow](docs/course_gait_data.md) for the data contract and claim boundary.

### Experiments and metrics

| Experiment | Change | Question |
|---|---|---|
| Nominal tracking | Nominal model, clean sensing | Does each controller track the synthetic gait? |
| Parameter mismatch | Plant mass and inertia at 80% and 120% | Does nominal feedforward remain useful? |
| Sensor noise | Seeded angle and velocity noise | Does filtering keep torque and tracking bounded? |
| External disturbance | Short, configured knee torque pulse | How large is the error and how quickly does it recover? |

Each run reports knee-angle RMSE, MAE, maximum absolute error, peak assistance
torque, RMS assistance torque, and disturbance recovery time. Recovery requires
the error to remain within the configured band for the configured dwell time.

The numerical outputs are simulation evidence, not experimental evidence from
a person or physical exoskeleton. Review `results/metrics.csv` together with the
configured assumptions before drawing conclusions. The dedicated
`parameter_mismatch.yaml` runs a +20% single case; the full comparison reads
both mismatch scales from the `experiments` section of `default.yaml`.

## ROS 2 Humble integration

The `ament_python` package under `ros2/exo_control_ros` wraps the same
`SyntheticGait`, `PlanarLegModel`, and controller classes used by the offline
experiments. The ROS reference node currently remains synthetic; local course
data are integrated first in the offline research workflow. The ROS layer does
not contain a second set of dynamics equations.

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
| `data_logger_node` | All five topics | CSV file |

Build and launch on Ubuntu 22.04 with ROS 2 Humble:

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
```

Run the package tests after building:

```bash
colcon test --base-paths ros2
colcon test-result --verbose
```

While a longer run is active, inspect the graph and standard messages with:

```bash
ros2 topic list
ros2 topic echo /exo/reference --once
ros2 topic echo /exo/joint_states --once
ros2 topic echo /exo/assistance_torque --once
```

The logger creates parent directories and writes elapsed time, reference and
actual knee angles, knee velocity, assistance torque, simulated human torque,
and disturbance torque. Its default output is under `results/ros2/`; it never
modifies the offline `results/metrics.csv`. When the fixed-duration plant exits,
the launch file shuts down the other processes and the logger flushes its CSV.

ROS parameters in `ros2/exo_control_ros/config/default.yaml` provide nominal,
parameter-mismatch, sensor-noise, and disturbance entry points. Select
`none`, `pd`, or `inverse_dynamics` with the launch `controller` argument.

This remains a **synthetic ROS 2 simulation**. It does not use Gazebo, connect
to an exoskeleton or STM32, contain clinical or company data, run with real-time
safety guarantees, or represent laboratory hardware measurements. Asynchronous
ROS timer and subscription scheduling can produce small differences from the
single-process fixed-order offline simulator.

## Embedded C implementation

`embedded/` provides a portable, allocation-free C11 controller core using
single-precision `float`, representative of a future STM32 numerical path. It
implements the same three modes, measurement filter, torque saturation,
slew-rate limit, initialization, reset, and validity checks as the Python
reference. The core library contains no Python, ROS, Linux-specific calls,
file I/O, dynamic allocation, HAL, or FreeRTOS dependency.

```text
Reference + Measurement
        ↓
Input validation
        ↓
Measurement filter
        ↓
PD feedback + optional inverse dynamics
        ↓
Torque saturation
        ↓
Slew-rate limiter
        ↓
Assistance torque
```

Build and run the dependency-free host tests on Ubuntu 22.04:

```bash
cmake -S embedded -B embedded/build -DCMAKE_BUILD_TYPE=Release
cmake --build embedded/build --parallel
ctest --test-dir embedded/build --output-on-failure
```

Run the deterministic Python/C comparison:

```bash
PYTHONPATH=src:. python embedded/tools/compare_with_python.py \
  --library embedded/build/libexo_control.so \
  --output results/embedded/parity_metrics.csv
```

Host validation with GCC 11.4.0 and the default configuration produced:

| Mode | Maximum difference | Mean difference | RMS difference |
|---|---:|---:|---:|
| None | 0 N·m | 0 N·m | 0 N·m |
| PD | 1.50×10⁻⁵ N·m | 1.46×10⁻⁶ N·m | 3.45×10⁻⁶ N·m |
| Inverse dynamics + PD | 1.54×10⁻⁵ N·m | 1.50×10⁻⁶ N·m | 3.46×10⁻⁶ N·m |

The parity sequence covers nominal unsaturated operation, inverse-dynamics
feedforward, startup and reset, filtering, 35 N·m saturation, and the 0.6 N·m
per-step rate limit. Differences are expected because C uses `float` while the
Python reference uses NumPy/Python double precision.

Replay a stable input CSV through the host utility:

```bash
embedded/build/replay_controller \
  --controller inverse_dynamics \
  --input embedded/testdata/reference_input.csv \
  --output results/embedded/inverse_dynamics_output.csv
```

This is host-side portability validation only. The code has not been deployed
to an STM32, connected to a real exoskeleton, integrated with sensors or an
actuator, measured for worst-case execution time, or assessed for hard
real-time, functional-safety, or medical-device requirements. See the
[embedded README](embedded/README.md) for the API, CSV schema, and safety
boundary.

## Verification

Install the Python development dependencies first. The embedded check also
requires CMake, GCC, and CTest; the ROS check requires ROS 2 Humble and colcon.
The scripts do not install software, access the network, or modify system
configuration.

```bash
./scripts/verify_python.sh
./scripts/verify_embedded.sh
./scripts/verify_ros2.sh
```

To reproduce the complete Python experiment matrix without overwriting the
checked-in release snapshot:

```bash
python -m exo_control.cli compare \
  --config configs/default.yaml \
  --output tmp/reproduction-results/
```

GitHub Actions defines separate Python, ROS 2 Humble, and embedded C jobs. The
latest remote results are available in the linked Actions history; a green run
validates that revision's configured checks, not hardware performance.

## Repository layout

```text
configs/                 YAML model, gait-source, and experiment settings
data/course/             Authorized course tables, attribution, and checksums
src/exo_control/         dynamics, trajectory, control, simulation, evaluation, CLI
experiments/             direct experiment entry scripts
tests/                   unit and end-to-end tests
scripts/                 offline verification entry points
docs/                    equations, controller rationale, and limitations
results/                 generated CSV and PNG artifacts
ros2/exo_control_ros/    ROS 2 Humble ament_python integration
embedded/                portable C11 core, CTest, replay, and parity tools
.github/workflows/       Ubuntu CI
```

## Relationship to prior internship experience

This repository may demonstrate transferable control, simulation, testing, and
software-engineering skills associated with exoskeleton work, but it is not a
release, derivative, or reproduction of an employer's system. The equations
were implemented independently from public textbook formulations. Checked-in
baseline gait signals and numerical parameters are synthetic or illustrative;
the separately attributed course data are not employer data. No company source code,
datasets, documents, tuned gains, device parameters, or validation claims are
included.

## Limitations and safety

The model omits contact dynamics, actuator and communication delays,
three-dimensional motion, human biomechanics, uncertainty identification, and
formal stability guarantees. The simulated human torque is only a simple
impedance term. Nothing has been validated on hardware or with human subjects.

Read the full [limitations and safety boundary](docs/limitations.md) before
reuse. Do not deploy this controller to a person, medical device, or physical
actuator without an independent safety engineering and validation process.

## License

Software: MIT. The course-provided raw tables have a separate
[permission and attribution notice](data/course/TERMS.md); the MIT license
does not relicense them. Software licensing does not provide medical,
regulatory, hardware-safety, or fitness-for-purpose assurance.
