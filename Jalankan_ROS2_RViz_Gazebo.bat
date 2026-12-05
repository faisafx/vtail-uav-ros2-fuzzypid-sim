@echo off
title ROS 2 + RViz2 + Gazebo Harmonic + RC/Keyboard - V-Tail Fuzzy-PID 1.40m
echo ===========================================================================
echo  Launching V-Tail UAV Fuzzy-PID (ROS 2 + RViz2 + Gazebo + RC/Keyboard)
echo ===========================================================================
start "VTail RC & Keyboard Controller" python "C:\VTail_ROS2_Gazebo_FuzzyPID\RC_Keyboard_Controller_ROS2.py"
wsl -d ArduPilotUbuntu -e bash -lc "export DISPLAY=${DISPLAY:-:0}; export WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0}; export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}; source /opt/ros/humble/setup.bash; source ~/vtail_ros2_ws/install/setup.bash; ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=rc_udp"
pause
