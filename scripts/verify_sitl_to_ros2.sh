#!/usr/bin/env bash
export DISPLAY=${DISPLAY:-:0}
export WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0}
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}
export QT_QPA_PLATFORM=xcb
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash

cleanup() {
  pkill -f "vtail_mavlink_bridge" 2>/dev/null || true
  pkill -f "vtail_gz_sync_node" 2>/dev/null || true
  pkill -f "parameter_bridge" 2>/dev/null || true
  pkill -f "rviz2" 2>/dev/null || true
  pkill -f "gz sim" 2>/dev/null || true
  pkill -f "ruby.*gz" 2>/dev/null || true
  pkill -f "arduplane" 2>/dev/null || true
  pkill -f "robot_state_publisher" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

rm -rf /tmp/gz_sitl_shots /tmp/sitl_ros2_verify.log
mkdir -p /tmp/gz_sitl_shots
rm -f /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/verify_gz_sitl.png

# 1. Launch ArduPlane V-Tail SITL directly with existing vtail_fuzzypid_sitl.parm
mkdir -p /root/sitl_run
rm -f /root/sitl_run/eeprom.bin
(
  cd /root/sitl_run || exit 1
  exec /root/ardupilot/build/sitl/bin/arduplane \
    --model plane-vtail:vtail_racing_30_50.json \
    --speedup 1 \
    --home -35.363261,149.165230,584,0 \
    --defaults /root/sitl_run/vtail_fuzzypid_sitl.parm > /tmp/sitl_proc.log 2>&1
) &

for _ in $(seq 1 60); do
  if ss -tln 2>/dev/null | grep -q ":5763 "; then
    break
  fi
  sleep 0.2
done
echo "=== SITL LISTENING PORTS ==="
ss -tln | grep -E "576[0-9]" || true

# 2. Launch ROS 2 + RViz2 + Gazebo Harmonic (scenario:=sitl_mavlink)
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=sitl_mavlink use_plotter:=false > /tmp/sitl_ros2_verify.log 2>&1 &
sleep 3.0

# 3. Drive ArduPlane SITL via Mission Planner port 5760 (Takeoff -> FBWA banked climb)
python3 /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/sitl_test_driver.py

# 4. Verify live ROS 2 topics bridged from SITL in ONE single rclpy subscriber + Gazebo screenshot
echo "=== LIVE ROS 2 BRIDGE DATA (from SITL) ==="
python3 -c "
import rclpy, time
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
rclpy.init(); n=Node('chk')
got={}
n.create_subscription(PoseStamped,'/vtail/pose',lambda m: got.__setitem__('pose',(round(m.pose.position.x,2),round(m.pose.position.y,2),round(m.pose.position.z,2))),10)
n.create_subscription(JointState,'/joint_states',lambda m: got.__setitem__('js',[round(v,3) for v in m.position]),10)
n.create_subscription(String,'/resp/phase',lambda m: got.__setitem__('phase',m.data),10)
t0=time.monotonic()
while time.monotonic()-t0<6.0 and len(got)<3:
    rclpy.spin_once(n,timeout_sec=0.1)
print('VERIFIED_TOPICS:', got)
n.destroy_node(); rclpy.shutdown()
assert len(got)==3, f'Missing topics: {got}'
"

mkdir -p /tmp/gz_sitl_shots
gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req 'data: "/tmp/gz_sitl_shots"' || true
sleep 1.0
LATEST=$(ls -t /tmp/gz_sitl_shots/*.png 2>/dev/null | head -n 1 || true)
if [ -n "$LATEST" ]; then
  cp -f "$LATEST" /mnt/c/VTail_ROS2_Gazebo_FuzzyPID/scripts/verify_gz_sitl.png
  echo "SAVED_SITL_SHOT=$LATEST"
else
  echo "SAVED_SITL_SHOT=NONE"
fi

echo "=== LOG ERRORS/INFO ==="
grep -iE "Connected live|Fixed Function|OGRE EXCEPTION|traceback|ERROR" /tmp/sitl_ros2_verify.log | head -n 20 || true
