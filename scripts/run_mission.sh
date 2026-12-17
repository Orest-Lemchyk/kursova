#!/usr/bin/env bash
cd "$(dirname "$0")/.." || exit 1
ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
source /opt/ros/humble/setup.bash
source "$ARDU_WS/install/setup.bash"
colcon build --packages-select uav_mission > /dev/null || exit 1
source install/setup.bash
ros2 launch uav_mission mission.launch.py label:="${1:-run}" max_speed:="${2:-0.7}" results_dir:="$PWD/results"
