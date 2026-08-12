"""Run and export all configured comparison experiments."""

from exo_control.config import load_config
from exo_control.experiments import run_comparison

if __name__ == "__main__":
    rows = run_comparison(load_config("configs/default.yaml"), "results")
    print(f"Generated {len(rows)} result rows")
