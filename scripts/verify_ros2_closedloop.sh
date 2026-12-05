#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=~/vtail_ros2_ws/install/vtail_description/share:~/vtail_ros2_ws/install/vtail_description/share/vtail_description/models

# Start collector first so it captures t=0.00..24.0 cleanly
python3 /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/verify_ros2_metrics.py &
P_COL=$!
sleep 0.3

ros2 run vtail_fuzzypid_control vtail_closedloop_node --ros-args -p scenario:=demo_all -p loop_demo:=false > /tmp/ros2_node.log 2>&1 &
P_SIM=$!

wait $P_COL
kill $P_SIM 2>/dev/null || true
wait $P_SIM 2>/dev/null || true
