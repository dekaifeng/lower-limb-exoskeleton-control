# Course gait data workflow

## Purpose and boundary

The optional course-data workflow replaces the illustrative gait reference
with a subject mean computed from course-provided hip, knee, and ankle
angle cycles. It creates an auditable bridge from a source table to a smooth
periodic reference and its analytic first and second derivatives.

The three source tables are included with Professor Homayoon Kazerooni's
permission, as confirmed by the repository maintainer on 2026-09-07. See the
[data attribution and permission record](../data/course/README.md). This does
not imply Professor Kazerooni's endorsement or hardware validation of the project.

## Expected files

The repository includes these files in `data/course/raw/`:

```text
Comma_Separated_Hip_Data.txt
Comma_Separated_Knee_Data.txt
Comma_Separated_Ankle_Data.txt
```

Each file must be a comma-separated numeric table with the same shape. Rows are
subjects and columns are normalized gait-cycle samples. The provided files
contain 24 rows and 101 columns, representing 0% to
100% of a gait cycle, but the loader validates structure rather than hard-coding
those counts.

## Periodic model

For each joint, the workflow computes the across-subject mean and fits

\[
q(t)=a_0+\sum_{n=1}^{N}\left[a_n\cos(n\omega t)+b_n\sin(n\omega t)\right],
\qquad \omega=\frac{2\pi}{T}.
\]

The 0% and 100% observations describe the same periodic phase and are merged
before least-squares fitting. Velocity and acceleration are analytic
derivatives of the fitted series; raw finite differences are not used.

The example configuration uses order 8. Treat the order as a modeling choice:
inspect fit residuals and derivative smoothness instead of assuming that a
higher order is always better.

The configured period of 1.2 s is assumed, not measured in the raw tables.
Changing the period scales velocity by 1/T and acceleration by 1/T²; derivative
amplitudes and resulting torques must not be presented as measured values.
Set `simulation.gait_period`; an optional `gait.period` explicitly overrides it.

## Angle conventions

The course tables contain joint angles in degrees. The controller and dynamics
use radians. More importantly, a clinical joint angle is not automatically the
same generalized coordinate as a robot-link angle measured from vertical.

`configs/course_gait.example.yaml` therefore records a sign and zero offset for
every joint. Its identity mappings are placeholders for an initial data
inspection, not a validated anatomical calibration. Before interpreting
inverse-dynamics torques, document the source definitions and validate several
known poses against the model coordinate system.

## Run the analysis

```bash
python -m exo_control.cli gait-summary \
  --config configs/course_gait.example.yaml \
  --output tmp/course-gait-analysis
```

The command writes:

- `summary.json`: counts, SHA-256 checksums, coordinate mappings, endpoint gaps,
  assumed timing, ranges, fit RMSE, and phase-grid derivative peaks;
- `mean_gait_and_fit.csv`: phase, population mean, standard deviation, fitted
  position, analytic velocity, and analytic acceleration;
- `mean_gait_and_fit.png`: a visual fit diagnostic for all three joints.

A reproducible inspection snapshot is in [`results/course_gait/`](../results/course_gait/).
It reports fit quality, not controller or clinical validation. Standard deviation
is across subjects (sample SD, ddof=1), not a confidence interval or sensor error.

Use the same data as the offline knee-control reference with:

```bash
python -m exo_control.cli run \
  --config configs/course_gait.example.yaml \
  --controller inverse_dynamics \
  --output tmp/course-gait-run
```

This is an exploratory software run using unvalidated coordinate mappings.
The current plant still prescribes the hip and integrates only the knee. The
ankle reference is loaded, fitted, and reported, but is not yet part of the
two-link plant or controller. Full lower-limb kinematics, stance contact, and
actuator models remain separate research steps.

The ROS reference publisher and the embedded parity fixture remain synthetic.
Course-data integration in this release covers the offline Python workflow,
not an end-to-end ROS/embedded data replay or a three-joint physical model.

## Research claims

Population gait angles improve input realism but do not make the simulation a
human-subject validation. The repository does not currently include subject
metadata, ground-reaction forces, force-plate center of pressure, identified
segment parameters, actuator measurements, or outcomes from an exoskeleton
worn by a participant.
