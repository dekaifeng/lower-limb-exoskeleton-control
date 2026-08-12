from exo_control.controllers.pd_controller import ControlLimits, PDController
from exo_control.trajectories.synthetic_gait import SyntheticGait


def test_controller_applies_rate_limit_then_saturation() -> None:
    controller = PDController(
        kp=1000.0,
        kd=0.0,
        limits=ControlLimits(torque=5.0, torque_rate=10.0, measurement_filter_alpha=1.0),
        dt=0.1,
    )
    reference = SyntheticGait().evaluate(0.0)
    first = controller.compute(-10.0, 0.0, reference)
    second = controller.compute(-10.0, 0.0, reference)
    assert first == 1.0
    assert second == 2.0
    for _ in range(10):
        output = controller.compute(-10.0, 0.0, reference)
    assert output == 5.0


def test_reset_restores_rate_limiter_state() -> None:
    limits = ControlLimits(torque=5.0, torque_rate=10.0, measurement_filter_alpha=1.0)
    controller = PDController(1000.0, 0.0, limits, 0.1)
    reference = SyntheticGait().evaluate(0.0)
    controller.compute(-10.0, 0.0, reference)
    controller.compute(-10.0, 0.0, reference)
    controller.reset()
    assert controller.compute(-10.0, 0.0, reference) == 1.0
