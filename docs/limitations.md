# Limitations

- The checked-in benchmark uses an analytic Fourier-series reference. A separate workflow fits course-provided subject gait angles (included with Professor Kazerooni's permission); those coordinate mappings require anatomical validation before interpreting inverse-dynamics torques, and the 1.2 s cycle period is assumed because the tables store normalized phase.
- The leg is planar and rigid, with a prescribed hip and one simulated knee
  degree of freedom. It omits foot contact, actuator dynamics, delays,
  compliance, backlash, and three-dimensional motion.
- The simulated human contribution is a simple impedance term and is not a
  neuromusculoskeletal model.
- Population joint-angle curves do not provide ground-reaction forces,
  center-of-pressure trajectories, subject-specific segment parameters, or
  evidence from an exoskeleton worn by a participant.
- Parameters are illustrative and have not been identified for a person or a
  physical exoskeleton.
- The numerical experiments demonstrate behavior only inside this simulation;
  they do not establish stability or safety on hardware.
- The embedded core has only been compiled with host GCC. It has not been
  cross-compiled, timed, connected to STM32 peripherals, run under interrupts
  or FreeRTOS, or exercised with real sensors and actuators.
- Single-precision numerical parity does not establish hard real-time
  performance, worst-case execution time, functional safety, or medical-device
  compliance.

This repository is for research and educational use and is not intended for clinical or hardware deployment without independent safety engineering and validation.
