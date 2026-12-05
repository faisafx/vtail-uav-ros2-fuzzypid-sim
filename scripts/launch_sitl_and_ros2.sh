#!/usr/bin/env bash
export DISPLAY=${DISPLAY:-:0}
export WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0}
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}
export QT_QPA_PLATFORM=xcb

source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash

STARTED_OWN_SITL=0
P_SITL=0

cleanup() {
  if [ "$STARTED_OWN_SITL" = "1" ] && [ "$P_SITL" -gt 0 ]; then
    kill "$P_SITL" 2>/dev/null || true
    pkill -f "arduplane.*vtail_racing" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

# Check if SITL TCP 5760 is already running in WSL (e.g. from Jalankan_SITL_VTail_MissionPlanner.bat)
if ! ss -tln 2>/dev/null | grep -q ":5760 "; then
  echo "[INFO] Port 5760 belum aktif; menyalakan ArduPlane V-Tail Fuzzy-PID SITL di background..."
  mkdir -p /root/sitl_run
  rm -f /root/sitl_run/eeprom.bin
  # Ensure SERIAL2_PROTOCOL=2 (TCP 5763) is enabled for simultaneous Mission Planner (5760) + RC (5762) + ROS2 (5763)
  PARM_TMP=/tmp/vtail_ros2_sitl.parm
  cp /root/sitl_run/vtail_fuzzypid_sitl.parm "$PARM_TMP"
  if ! grep -q "^SERIAL2_PROTOCOL" "$PARM_TMP"; then
    printf "\nSERIAL2_PROTOCOL\t2\nSERIAL1_PROTOCOL\t2\n" >> "$PARM_TMP"
  fi
  (
    cd /root/sitl_run || exit 1
    exec /root/ardupilot/build/sitl/bin/arduplane \
      --model plane-vtail:vtail_racing_30_50.json \
      --speedup 1 \
      --home -35.363261,149.165230,584,0 \
      --defaults "$PARM_TMP" > /tmp/sitl_ros2_bg.log 2>&1
  ) &
  P_SITL=$!
  STARTED_OWN_SITL=1
  for _ in $(seq 1 50); do
    if ss -tln 2>/dev/null | grep -q ":5760 "; then
      break
    fi
    sleep 0.2
  done
  echo "[INFO] SITL aktif! Connect Mission Planner ke TCP 127.0.0.1:5760 | Ports: $(ss -tln | grep -E '576[0-9]' | awk '{print $4}' | tr '\n' ' ')"
else
  echo "[INFO] Mendeteksi SITL sudah aktif pada port 5760; ROS 2 menumpang paralel!"
fi

ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=sitl_mavlink
