#!/usr/bin/env bash
set -e
cd /mnt/c/VTail_ROS2_Gazebo_FuzzyPID 2>/dev/null || cd "$(dirname "$0")/.."

echo "=== [1/3] Bash Syntax Checks ==="
for f in scripts/*.sh; do
  sed -i 's/\r$//' "$f"
  bash -n "$f"
done
echo "BASH_SYNTAX_OK"

echo "=== [2/3] Python Syntax Checks ==="
python3 -m py_compile RC_Keyboard_Controller_ROS2.py ros2_ws/src/vtail_fuzzypid_control/src/*.py scripts/*.py
echo "PYTHON_SYNTAX_OK"

echo "=== [3/3] Xacro & check_urdf Validation ==="
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash
XACRO_PATH=$(ros2 pkg prefix vtail_description)/share/vtail_description/urdf/vtail_uav.urdf.xacro
xacro "$XACRO_PATH" prefix:='' is_ghost:=false > /tmp/ci_fuzzy.urdf
xacro "$XACRO_PATH" prefix:='classic_' is_ghost:=true > /tmp/ci_classic.urdf
check_urdf /tmp/ci_fuzzy.urdf
check_urdf /tmp/ci_classic.urdf
echo "URDF_CHECK_OK"
