# Controller design

Three assistance conditions share the same simulated human feedback torque:

1. **No assistance:** exoskeleton torque is zero.
2. **PD / impedance:** joint stiffness and damping act on knee tracking error.
3. **Feedforward + PD:** nominal inverse-dynamics knee torque is added to the
   same feedback term.

The inverse-dynamics term is evaluated on the reference state using the
nominal model. In mismatch experiments, only the plant mass and inertia are
scaled, so the controller does not receive the perturbed values.

Every active controller applies an exponential measurement filter, symmetric
torque saturation, and a per-step torque slew-rate limit. These protections
are useful software constraints, but they do not constitute a certified
real-time safety layer.

## Embedded C behavior

The portable C11 implementation in `embedded/` uses `float` and preserves the
Python operation order: validate, update the first-order filter, compute PD,
optionally add reference-state inverse dynamics, saturate, then slew-limit.
Python's saturation-before-slew behavior is intentionally retained. The first
valid measurement directly initializes both filtered states; reset restores
the zero last-torque and uninitialized-filter state.

The public API passes inputs through const pointers and returns torque through
an explicit output pointer. Null pointers, non-finite inputs, invalid periods,
non-positive torque limits, and filter coefficients outside `[0, 1]` are
rejected. No allocation, logging, or file I/O occurs inside the controller
step. Host-side ctypes tests compare every torque sample against the existing
double-precision Python implementation.

Disturbance recovery is the first time after the disturbance ends for which
absolute knee error remains below the configured threshold for the full dwell
window. It is reported as unavailable if that condition is never met.
