# Release result snapshot

This directory keeps a compact, reviewable subset of deterministic synthetic
outputs:

- `metrics.csv`: complete controller/scenario summary metrics.
- `figures/`: nominal tracking, disturbance response, controller metrics, and
  parameter robustness figures referenced by the root README.
- `embedded/parity_metrics.csv`: Python/C numerical comparison summary.
- `embedded/inverse_dynamics_output.csv`: small representative replay output.

Full per-step Python and ROS time histories are intentionally ignored because
they are reproducible and would add repeated generated data. Reproduce the
complete Python matrix without replacing this snapshot with:

```bash
python -m exo_control.cli compare \
  --config configs/default.yaml \
  --output tmp/reproduction-results/
```
