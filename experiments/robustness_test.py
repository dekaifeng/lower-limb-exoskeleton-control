"""Run parameter mismatch, sensor-noise, and disturbance experiments."""

from exo_control.config import load_config
from exo_control.evaluation.metrics import compute_metrics
from exo_control.experiments import run_scenario

if __name__ == "__main__":
    config = load_config("configs/default.yaml")
    for scenario in ("mass_minus_20", "mass_plus_20", "sensor_noise", "disturbance"):
        for result in run_scenario(config, scenario):
            print(compute_metrics(result))
