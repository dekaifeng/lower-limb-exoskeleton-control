# Course gait inspection snapshot

Generated from the three authorized raw tables with:

```bash
python -m exo_control.cli gait-summary \
  --config configs/course_gait.example.yaml \
  --output results/course_gait
```

This snapshot includes the subject mean, sample SD, Fourier order-8 fit,
analytic derivatives, source checksums, and assumptions. Fit RMSE is measured
against the same 101-point mean curve used to construct the fit (with endpoints
merged), not against held-out subjects or measured forces.

| Joint | Fit RMSE (degree) |
|---|---:|
| Hip | 0.200991 |
| Knee | 0.158140 |
| Ankle | 0.289266 |

The period of 1.2 s is assumed. Identity sign/offset mappings are for data
inspection and are not anatomically validated. Ankle kinematics are reported
but are not simulated in the two-link knee plant. The artifacts do not establish
controller performance on people, measured inverse-dynamics torque, or hardware
safety. The synthetic controller benchmark in `../metrics.csv` is unchanged.

See [data permission](../../data/course/TERMS.md) and
[workflow details](../../docs/course_gait_data.md).
