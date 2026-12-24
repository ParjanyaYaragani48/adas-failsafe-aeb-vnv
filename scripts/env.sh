if [ -n "${CONDA_PREFIX:-}" ]; then
  conda deactivate 2>/dev/null || true
fi

export REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export SCENARIO_RUNNER_ROOT="$REPO_ROOT/third_party/scenario_runner"
export CARLA_PYTHONAPI_DIR="$REPO_ROOT/.carla_cache/carla_pythonapi"
export PYTHONPATH="$SCENARIO_RUNNER_ROOT:$CARLA_PYTHONAPI_DIR:${PYTHONPATH:-}"

source /opt/ros/jazzy/setup.bash
source "$REPO_ROOT/.venv/bin/activate"
[ -f "$REPO_ROOT/ros2_ws/install/setup.bash" ] && source "$REPO_ROOT/ros2_ws/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$REPO_ROOT/config/cyclonedds.xml"
export ROS_DOMAIN_ID=42
