# Course angle coordinate contract

The model uses thigh angle `q1` from vertical and relative knee angle `q2`.
The shank absolute angle is `q1 + q2`. Angles passed to dynamics are radians.
For each course column the implemented conversion is:

```text
model_angle_rad = sign * (course_angle_deg - offset_deg) * pi / 180
```

The example's `sign=1, offset_deg=0` is an explicit placeholder, not evidence
that a clinical flexion convention matches these generalized coordinates.
The raw numeric tables do not resolve the anatomical reference plane, angle
direction, or row correspondence across the three joint files. Confirmation
must come from the source definitions. A plausible plot alone cannot supply it.

Before interpreting course-driven torque, record the source definition for
each joint, its zero pose, positive rotation, and whether the knee angle is
relative or absolute. Verify row correspondence across joints. Check a known
pose and a known direction of motion against the equation above, then retain
the verified mapping in a separate configuration with its source reference.

`gait-summary` inspects the selected row or population mean. `gait-cohort`
exports all rows' fit RMSE, endpoint discontinuity and sampled derivative peaks,
plus median, p95 and worst-row fit error. No controller accuracy or anatomical
validation follows from those kinematic diagnostics.

The 1.2 s cycle is assumed: at equal normalized phase, doubling the period
halves velocity and quarters acceleration. Raw tables contain no measured
timestamps. Keep this assumption attached to any torque study.
