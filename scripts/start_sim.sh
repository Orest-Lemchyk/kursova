#!/usr/bin/env bash
cd "$(dirname "$0")/.." || exit 1
ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
source /opt/ros/humble/setup.bash
source "$ARDU_WS/install/setup.bash"
export GZ_VERSION=harmonic
export GZ_SIM_RESOURCE_PATH="$ARDU_WS/install/ardupilot_gazebo/share${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export LIBGL_ALWAYS_SOFTWARE=1
mkdir -p run && cd run
[ "$1" = "--no-gui" ] || (sleep 15; gz sim -g) &
ros2 launch ardupilot_gz_bringup iris_maze.launch.py lidar_dim:=2 rviz:=false use_gz_sim_gui:=false
