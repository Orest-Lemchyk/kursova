#!/usr/bin/env bash
cd "$(dirname "$0")/.." || exit 1
mkdir -p run results

wait_for_drone() {
    source /opt/ros/humble/setup.bash
    until ros2 topic echo --once /odometry --field pose.pose.position 2>/dev/null \
        | awk '/^y:/{exit !($2 > 0.8)}'; do
        sleep 2
    done
}

experiment() {
    local label=$1 speed=$2 obstacle=$3
    scripts/stop_sim.sh > /dev/null
    scripts/start_sim.sh --no-gui > "run/sim_$label.log" 2>&1 &
    until grep -q "is using GPS" "run/sim_$label.log"; do sleep 5; done
    sleep 10
    case "$obstacle" in
        static) scripts/spawn_obstacle.sh 0.9 2.0 static_box 0.6 ;;
        dynamic) (wait_for_drone; scripts/spawn_obstacle.sh 1.3 2.6 dynamic_box 0.6) & ;;
        both) scripts/spawn_obstacle.sh 0.9 2.0 static_box 0.6
              (wait_for_drone; scripts/spawn_obstacle.sh 2.4 3.0 dynamic_box 0.6) & ;;
    esac
    scripts/run_mission.sh "$label" "$speed" > "run/mission_$label.log" 2>&1
    grep "Mission finished" "run/mission_$label.log" | cut -c1-200
}

experiment "${1:-T2_v0.7}" "${2:-0.7}" "${3:-none}"
scripts/stop_sim.sh > /dev/null
