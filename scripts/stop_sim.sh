#!/usr/bin/env bash
for p in "gz sim" arducopter mavproxy micro_ros_agent parameter_bridge robot_state_publisher rviz2 slam_toolbox mission_node; do
    pkill -f "$p"
done
sleep 2
for p in "gz sim" arducopter mavproxy; do pkill -9 -f "$p"; done
echo "Симуляцію зупинено"
