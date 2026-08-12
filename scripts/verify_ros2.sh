#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(dirname -- "${script_dir}")"
cd "${project_root}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ROS 2 Humble was not found at /opt/ros/humble/setup.bash" >&2
    exit 1
fi

# Humble's generated setup files read optional variables without `${var:-}`
# guards, so nounset must be suspended only while sourcing trusted ROS files.
set +u
source /opt/ros/humble/setup.bash
set -u
export COLCON_HOME="${project_root}/.colcon"
export ROS_LOG_DIR="${project_root}/log/verification"

colcon build --base-paths ros2 --symlink-install
set +u
source install/setup.bash
set -u
colcon test --base-paths ros2
colcon test-result --verbose
