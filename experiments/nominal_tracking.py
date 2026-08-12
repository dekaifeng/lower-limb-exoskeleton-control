"""Run the three-controller nominal tracking experiment."""

from exo_control.config import load_config
from exo_control.evaluation.metrics import compute_metrics
from exo_control.evaluation.plots import plot_tracking
from exo_control.experiments import run_scenario

if __name__ == "__main__":
    results = run_scenario(load_config("configs/default.yaml"), "nominal")
    plot_tracking(results, "results/figures/nominal_tracking.png", "Nominal tracking comparison")
    for result in results:
        print(compute_metrics(result))
