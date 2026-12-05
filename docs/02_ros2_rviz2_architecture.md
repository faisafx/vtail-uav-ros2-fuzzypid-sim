# 02 — ROS 2 Dataflow, RViz2 Camera/Grid Setup & Gazebo Tracking

Details how transforms, joint angles, 3D meshes, RViz2 view settings, and Gazebo Harmonic camera tracking interact at runtime.

---

## 1. Runtime Communication Flow

```mermaid
sequenceDiagram
    participant Sim as vtail_closedloop_node / vtail_mavlink_bridge
    participant RSP as robot_state_publisher
    participant RViz as RViz2
    participant Sync as vtail_gz_sync_node & ros_gz_bridge
    participant GZ as Gazebo Harmonic

    Note over Sim: 50 Hz ROS tick (250 Hz physics substeps in C++ node)
    Sim->>RViz: /tf (world -> base_link & world -> vehicle_ground)
    Sim->>RSP: /joint_states (left/right ruddervator + propeller)
    RSP->>RViz: /tf & /tf_static (base_link -> wing/V-tail/prop)
    Sim->>RViz: /vtail/path & /vtail/markers (Runway + HUD + Gust arrow)
    Sim->>Sync: /vtail/pose (PoseStamped)
    Sim->>Sync: /model/vtail_uav/joint/*/cmd_pos (Float64)
    Sync->>GZ: /world/vtail_world/set_pose_vector + /gui/track
    Sync->>GZ: gz.msgs.Double (ruddervator joint targets)
```

---

## 2. Topics & Transform Frames

| Topic / TF Frame | Type | Rate | Producer | Function |
| :--- | :--- | :---: | :--- | :--- |
| `/tf` (`world -> base_link`) | `tf2_msgs/TFMessage` | `50 Hz` | Closed-loop / MAVLink | 6-DOF pose of Fuzzy-PID aircraft (or live SITL aircraft) |
| `/tf` (`world -> vehicle_ground`) | `tf2_msgs/TFMessage` | `50 Hz` | Closed-loop / MAVLink | Ground projection `(x, y, 0, yaw)` for RViz local tracking grid |
| `/tf` (`world -> classic_base_link`) | `tf2_msgs/TFMessage` | `50 Hz` | `vtail_closedloop_node` | 6-DOF pose of Classic PID comparison ghost (`demo_all`/`rc_udp`) |
| `/joint_states` | `sensor_msgs/JointState` | `50 Hz` | Closed-loop / MAVLink | `left_ruddervator_joint`, `right_ruddervator_joint`, `propeller_joint` |
| `/vtail/pose` & `/classic/pose` | `geometry_msgs/PoseStamped` | `50 Hz` | Closed-loop / MAVLink | Synced to Gazebo via `vtail_gz_sync_node` |
| `/vtail/path` & `/classic/path` | `nav_msgs/Path` | `10–50 Hz` | Closed-loop / MAVLink | Trajectory ribbons in RViz2 |
| `/vtail/markers` | `visualization_msgs/MarkerArray` | `50 Hz` | Closed-loop / MAVLink | Runway geometry, attitude HUD text, and wind-gust arrow |
| `/resp/*` | `std_msgs/Float64`, `String` | `50 Hz` | Closed-loop / MAVLink | Telemetry for `vtail_response_plotter.py` and `rqt_plot` |

---

## 3. Articulated V-Tail Xacro (`vtail_uav.urdf.xacro`)

[`vtail_uav.urdf.xacro`](../ros2_ws/src/vtail_description/urdf/vtail_uav.urdf.xacro) accepts `prefix` and `is_ghost` arguments so the same CAD meshes generate both the primary solid airframe (`vtail_uav`) and the translucent red baseline (`classic_vtail`).

- `ruddervator_hinge.stl` is exported centered on its hinge axis `(0, 0, 0)` (originally SolidWorks `X_sw = 1055.0 mm`).
- Joints attach at `xyz="-0.585 0.0 0.0"` relative to CG:
  - Left hinge: `rpy="0.6981317 0.0 0.0"` (`+40°` dihedral)
  - Right hinge: `rpy="2.4434610 0.0 0.0"` (`+140°` mirrored right dihedral)
  - Joint axis: `<axis xyz="0 1 0"/>` (`±0.436332 rad` = `±25°`). Because the right link is rotated by `+140°`, raising both trailing edges symmetrically requires `+q_left` and `-q_right`.

---

## 4. Key RViz2 & Gazebo Fixes Applied

1. **RViz2 Rear Chase Angle (`Yaw: 2.80`, not `0.0`):**
   Under REP-103 (`+X` nose forward), `ThirdPersonFollower` / `Orbit` with `Yaw: 0.0` places the camera in front of the nose looking backwards. [`vtail_fuzzypid.rviz`](../ros2_ws/src/vtail_description/rviz/vtail_fuzzypid.rviz) sets `Target Frame: base_link`, `Distance: 2.55`, `Pitch: 0.25`, `Yaw: 2.80`, and `Focal Point: (0.1, -0.45, 0.0)` for a clear 3/4 rear chase framing both V-tail surfaces and the ghost.
2. **Dual Ground Grids (`WorldGrid_20km` + `LocalGroundGrid`):**
   A single grid centered on `world` disappears after ~1 km flight. `vtail_fuzzypid.rviz` combines `WorldGrid_20km` (`100 × 200 m = 20 km`) on `world` with `LocalGroundGrid` (`40 × 15 m = 600 m`) attached to `vehicle_ground` (`z = 0`), keeping ground motion cues visible anywhere on the map.
3. **Ogre2 Material Alpha & Translucent Ghost Separation:**
   In Gazebo Harmonic (`ogre2`), semi-transparent `<material>` blocks (`alpha < 1`) without shader scripts trigger `OGRE EXCEPTION: Fixed Function pipeline is no longer allowed nor supported`. Gazebo models (`vtail_uav`, `vtail_classic`) use opaque `alpha = 1` PBR `<ambient>/<diffuse>/<specular>`, while translucency (`Alpha: 0.6`) is handled natively in RViz2.
4. **Zero-Lag Gazebo Tracking (`/gui/track` with `pgain = 1.0`):**
   `/gui/follow` is deprecated in Gazebo Harmonic 8 and leaves high-speed aircraft out of frame. [`vtail_gz_sync_node.cpp`](../ros2_ws/src/vtail_fuzzypid_control/src/vtail_gz_sync_node.cpp) publishes `gz::msgs::CameraTrack` to **`/gui/track`** targeting `vtail_uav` with `follow_offset=(-2.15, 0.75, 0.58)` and `follow_pgain = 1.0`, `track_pgain = 1.0`.

---

## 5. Runtime CLI Inspection

```bash
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash

# URDF mesh & joint inspection only (no Gazebo)
ros2 launch vtail_description display_rviz.launch.py

# Live Closed-Loop 24s Benchmark (RViz2 + Gazebo + Plotter)
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=demo_all

# Verify TF rates & telemetry streams
ros2 topic hz /tf /joint_states /vtail/pose
ros2 topic echo /resp/fuzzy_pitch_deg
```

Next: [03 — Manual Control: USB RC Joystick, Keyboard & Wind-Tunnel Bench Mode](03_rc_keyboard_and_gazebo_control.md)
