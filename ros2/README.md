# ROS 2 Humble integration

`exo_control_ros` is an `ament_python` package that exposes the existing
`exo_control` gait, dynamics, and controllers as four cooperating ROS 2 nodes.
It uses standard messages only and simulates a prescribed hip plus one dynamic
knee. It does not use Gazebo, hardware, human-subject data, or custom messages.

From the repository root:

```bash
source /opt/ros/humble/setup.bash
python -m pip install -e .
colcon build --base-paths ros2 --symlink-install
source install/setup.bash
ros2 launch exo_control_ros simulation.launch.py \
  controller:=inverse_dynamics \
  duration:=4.8 \
  output_path:=results/ros2/nominal_inverse_dynamics.csv
```

The plant exits at the requested simulated duration. The launch service then
shuts down the gait, controller, and logger so the CSV stream is flushed and
closed. Scenario controls such as `plant_parameter_scale`, `noise.enabled`,
and `disturbance.enabled` are available in `config/default.yaml`.

Run ROS package tests with:

```bash
colcon test --base-paths ros2
colcon test-result --verbose
```

All outputs are synthetic simulation data and are not evidence from an
exoskeleton, a person, or an embedded deployment.
