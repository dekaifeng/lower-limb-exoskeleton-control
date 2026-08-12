# Limitations and safety boundary

- The gait is an analytic Fourier-series reference, not motion-capture or
  clinical data.
- The leg is planar and rigid, with a prescribed hip and one simulated knee
  degree of freedom. It omits foot contact, actuator dynamics, delays,
  compliance, backlash, and three-dimensional motion.
- The simulated human contribution is a simple impedance term and is not a
  neuromusculoskeletal model.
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

This repository is for research, education, and portfolio demonstration. It
is not medical-device software and must not be used for clinical or
safety-critical control.
