#!/usr/bin/env bash
export DISPLAY=${DISPLAY:-:0}
export WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0}
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash

rm -rf /tmp/gz_shots /tmp/gui_verify.log
mkdir -p /tmp/gz_shots
rm -f /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/verify_gz_follow.png

ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=rc_udp use_plotter:=false > /tmp/gui_verify.log 2>&1 &
P_LAUNCH=$!

cleanup() {
  kill $P_LAUNCH 2>/dev/null || true
  pkill -f "vtail_closedloop_node" 2>/dev/null || true
  pkill -f "vtail_gz_sync_node" 2>/dev/null || true
  pkill -f "parameter_bridge" 2>/dev/null || true
  pkill -f "rviz2" 2>/dev/null || true
  pkill -f "gz sim" 2>/dev/null || true
  pkill -f "ruby.*gz" 2>/dev/null || true
}
trap cleanup EXIT

# Wait up to 25s for launch + Gazebo GUI screenshot service + Windows UDP trigger file
for i in $(seq 1 50); do
  if [ -f /tmp/do_capture_now ]; then
    break
  fi
  sleep 0.5
done

sleep 1.5
ros2 topic list > /tmp/ros2_topics_verify.txt 2>&1 || true
ros2 topic echo --once /vtail/pose > /tmp/vtail_pose_verify.txt 2>&1 || true
ros2 topic echo --once /joint_states > /tmp/joint_states_verify.txt 2>&1 || true

# Trigger Gazebo GUI screenshot (service uses StringMsg directory path)
gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req 'data: "/tmp/gz_shots"' > /tmp/gz_shot_srv.txt 2>&1 || true
sleep 1.5

LATEST_PIC=$(ls -t /tmp/gz_shots/*.png /root/.gz/gui/pictures/*.png 2>/dev/null | head -n 1 || true)
if [ -n "$LATEST_PIC" ]; then
  cp -f "$LATEST_PIC" /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/verify_gz_follow.png
  echo "SAVED_FROM=$LATEST_PIC"
else
  echo "SAVED_FROM=NONE"
fi

# Print summary checks from logs
echo "=== LOG SUMMARY ==="
grep -E "Fixed Function|OGRE EXCEPTION|ERROR|WARN|CameraTrack|UDP RC" /tmp/gui_verify.log | head -n 30 || true
if [ -f /root/.gz/auto_default.log ]; then
  echo "=== GZ AUTO DEFAULT LOG (tail 25) ==="
  tail -n 25 /root/.gz/auto_default.log || true
fi
echo "=== TOPIC ECHO & RVIZ CAP ==="
cat /tmp/rviz_cap.txt 2>/dev/null || true
head -n 25 /tmp/vtail_pose_verify.txt /tmp/joint_states_verify.txt /tmp/gz_shot_srv.txt 2>/dev/null || true
