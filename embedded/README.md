# Portable embedded C controller

This directory contains an ISO C11, single-precision implementation of the
three controller modes used by the Python reference: no assistance, PD joint
impedance, and nominal inverse dynamics plus PD. The control library uses no
dynamic allocation, file I/O, operating-system API, ROS API, STM32 HAL, or
FreeRTOS facility. Only the host-side replay executable performs file I/O.

The implementation is intended as a clean portability boundary for future
microcontroller work. It has only been compiled and tested on Ubuntu 22.04
with GCC; it has not run on an STM32, an exoskeleton, or a real sensor stream.

## Build and test

```bash
cmake -S embedded -B embedded/build -DCMAKE_BUILD_TYPE=Release
cmake --build embedded/build --parallel
ctest --test-dir embedded/build --output-on-failure
```

The build applies `-Wall -Wextra -Wpedantic -Wconversion -Wshadow` to project C
targets. Products include:

- `embedded/build/libexo_control.so`: host shared library used by parity tests.
- `embedded/build/libexo_control.a`: static library suitable for a future
  cross-compiled firmware link.
- `embedded/build/replay_controller`: host CSV replay utility.
- `test_controller` and `test_dynamics`: small dependency-free C test programs.

## Public API and units

Headers are installed conceptually below `include/exo_control/`:

- `exo_dynamics.h` defines synthetic link parameters and inverse dynamics.
- `exo_controller.h` defines modes, status/fault values, configuration, state,
  reference and measurement structures, plus `init`, `reset`, and `step`.

`q1` is thigh angle relative to vertical and `q2` is the relative knee angle.
Angles use rad, rates use rad/s, accelerations use rad/s², and torque uses N·m.
Every pointer and numeric input is validated. On a step error, a non-null
output is set to zero and no undefined torque is returned.

The step order matches the Python reference exactly:

```text
Reference + measurement
          ↓
Input validation
          ↓
First-order measurement filter
          ↓
PD feedback + optional inverse dynamics
          ↓
Symmetric torque saturation
          ↓
Per-step slew-rate limiter
          ↓
Stored state + assistance torque
```

The first measurement initializes the filter directly. Reset clears the last
torque, filter values, initialization flag, and fault state.

## CSV replay

The input header is deliberately strict:

```text
time_s,hip_rad,hip_velocity_rad_s,hip_acceleration_rad_s2,knee_reference_rad,knee_reference_velocity_rad_s,knee_reference_acceleration_rad_s2,knee_measured_rad,knee_measured_velocity_rad_s
```

Example:

```bash
embedded/build/replay_controller \
  --controller inverse_dynamics \
  --input embedded/testdata/reference_input.csv \
  --output results/embedded/inverse_dynamics_output.csv
```

Malformed headers, missing fields, non-finite data, invalid modes, and file
errors produce a non-zero exit status.

## Python/C numerical parity

```bash
PYTHONPATH=src:. python embedded/tools/compare_with_python.py \
  --library embedded/build/libexo_control.so \
  --output results/embedded/parity_metrics.csv
```

The deterministic comparison includes nominal unsaturated motion, startup and
post-reset transients, filtering, inverse dynamics, 35 N·m saturation, and the
configured 0.6 N·m per-step slew limit. Float-versus-double differences are
reported rather than hidden.

## Safety boundary

All parameters and inputs are synthetic. This code has no measured execution
time, interrupt integration, watchdog, HAL, communication driver, actuator
interface, functional-safety process, or medical-device validation. Do not
connect it to a person or actuator without an independent hardware and safety
engineering programme.
