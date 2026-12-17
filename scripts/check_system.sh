#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash"
ok=0
for t in /scan /odometry /map /ap/v1/status /tf; do
    ros2 topic list | grep -qx "$t" && echo "OK   тема $t" || { echo "НЕМА тема $t"; ok=1; }
done
for s in /ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff; do
    ros2 service list | grep -qx "$s" && echo "OK   сервіс $s" || { echo "НЕМА сервіс $s"; ok=1; }
done
timeout 10 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep -q Translation \
    && echo "OK   TF map -> base_link" || { echo "НЕМА TF map -> base_link"; ok=1; }
[ $ok = 0 ] && echo "Т1: система готова до виконання місії" || echo "Т1: є проблеми"
exit $ok
