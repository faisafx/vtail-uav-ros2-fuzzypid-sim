# 04 — ArduPlane SITL + Mission Planner Real-Time 3D Bridge

Connects **ArduPlane SITL** simultaneously to **Mission Planner** (2D GPS map + HUD) and **RViz2 + Gazebo Harmonic** (3D visual twin) at `30–50 Hz` with zero port contention.

---

## 1. Multi-Port MAVLink Architecture

ArduPlane SITL exposes multiple parallel TCP MAVLink2 interfaces:

```text
ArduPlane SITL (--model plane-vtail:vtail_racing_30_50.json)
 ├── SERIAL0 (TCP 5760) ◄──► sitl_mp_udp14550_relay.py ◄──► Mission Planner (AutoConnect UDP 14550)
 ├── SERIAL1 (TCP 5762) ◄──► Remote_RC_Keyboard_SITL.py (Manual override / FBWA / AUTO)
 └── SERIAL2 (TCP 5763) ───► vtail_mavlink_bridge.py ───► RViz2 + Gazebo Harmonic + Plotter
```

If running Mission Planner's built-in Windows SITL instead of WSL ArduPlane, configure **Mission Planner MAVLink Forwarding (`Ctrl+F` → `Mavlink`)** to send UDP to `<WSL_IP>:14555`. [`vtail_mavlink_bridge.py`](../ros2_ws/src/vtail_fuzzypid_control/src/vtail_mavlink_bridge.py) automatically falls back from `tcp:127.0.0.1:5763` / `5762` to **`udpin:0.0.0.0:14555`**.

---

## 2. Launch Sequence

### Windows 1-Click Launcher
Double-click **[`Jalankan_SITL_MissionPlanner_dan_ROS2.bat`](../Jalankan_SITL_MissionPlanner_dan_ROS2.bat)**:
1. Launches `MissionPlanner.exe` (`C:\Program Files (x86)\Mission Planner\MissionPlanner.exe`) if not already running.
2. Starts [`scripts/sitl_mp_udp14550_relay.py`](../scripts/sitl_mp_udp14550_relay.py) bridging `TCP 127.0.0.1:5760` ↔ `UDP 127.0.0.1:14550` so Mission Planner connects via its enabled `AutoConnect UDP 14550` profile.
3. Opens `Remote_RC_Keyboard_SITL.py` on `TCP 5762` (if present in `C:\SKRIPSIKUUU\`).
4. Runs [`scripts/launch_sitl_and_ros2.sh`](../scripts/launch_sitl_and_ros2.sh): starts ArduPlane SITL (`SERIAL2_PROTOCOL=2`) if port `5760` is not already bound, then starts `ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=sitl_mavlink`.

### Attaching ROS 2 to an Already-Running SITL Instance
```bash
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=sitl_mavlink
```

Override connection URL explicitly if needed:

```bash
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=sitl_mavlink mavlink_url:=udpin:0.0.0.0:14555
```

---

## 3. Coordinate & Actuator Mapping Inside `vtail_mavlink_bridge.py`

1. **Stream Rate Negotiation (`30 Hz`):** Sends `MAV_CMD_SET_MESSAGE_INTERVAL` for `ATTITUDE`, `LOCAL_POSITION_NED`, `GLOBAL_POSITION_INT`, `SERVO_OUTPUT_RAW`, and `VFR_HUD`, plus `MAV_DATA_STREAM_ALL` so 3D motion is smooth rather than default `2–4 Hz`.
2. **Orthogonal `NED / FRD → ENU / FLU` Transform ($\det = +1$):**
   - Position from `LOCAL_POSITION_NED` (with `GLOBAL_POSITION_INT` relative-home fallback):
     `x_enu = y_ned` (East), `y_enu = x_ned` (North), `z_enu = -z_ned` (Up).
   - Orientation matrix converted directly to unit quaternion `(qx, qy, qz, qw)`:
     $$\mathbf{R}_{\text{ENU}\leftarrow\text{FLU}} = \mathbf{P}_{\text{ENU}\leftarrow\text{NED}} \, \mathbf{R}_{\text{NED}\leftarrow\text{FRD}} \, \mathbf{C}_{\text{FRD}\leftarrow\text{FLU}}$$
3. **V-Tail Servo Deflection (`SERVO2_RAW` & `SERVO4_RAW`):**
   Maps `1000–2000 µs` into `±25°` (`±0.436332 rad`) using `servo2_sign:=1.0` and `servo4_sign:=-1.0`, matching `SERVO2_FUNCTION=79`, `SERVO4_FUNCTION=80`, `SERVO2_REVERSED=1`. `SERVO3_RAW` drives continuous propeller spin rate.
4. **Terrain & Ghost Suppression:**
   [`worlds/vtail_runway.sdf`](../ros2_ws/src/vtail_description/worlds/vtail_runway.sdf) includes a `24 km × 24 km` terrain box and a North-aligned `3.2 km` runway (`runway_north`) matching ArduPlane `--home ...,0` heading. Launching with `scenario:=sitl_mavlink` sets `hide_classic:=true` on `vtail_gz_sync_node` and skips `rsp_classic` so only the active SITL aircraft is shown.

---

## 4. Automated End-to-End Test

```bash
bash scripts/verify_sitl_to_ros2.sh
```

Arms ArduPlane SITL over `TCP 5760` (`TAKEOFF` → `FBWA` banked climb), verifies parallel `vtail_mavlink_bridge.py` connection on `TCP 5763`, asserts live `/vtail/pose`, `/joint_states`, and `/resp/phase`, and captures a Gazebo `/gui/screenshot`.

Next: [05 — CAD SolidWorks Export Pipeline & Swapping Controllers/Airframes](05_cad_and_embedded_coder_pipeline.md)
