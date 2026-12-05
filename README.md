# V-Tail UAV Fuzzy-PID Simulator (ROS 2 Humble · RViz2 · Gazebo Harmonic · ArduPlane SITL)

Real-time 3D fixed-wing V-Tail simulator built from SolidWorks CAD (`1.40 m` wingspan, `40°` V-Tail dihedral, `2.15 kg` takeoff mass) running a `250 Hz` MATLAB/Simulink Embedded Coder **Self-Tuning Mamdani Fuzzy-PID** C controller alongside a **Classic PID** comparison ghost, Windows USB RC/keyboard control, and a live MAVLink bridge to **ArduPlane SITL / Mission Planner**.

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic_8-FF6F00?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![ArduPlane SITL](https://img.shields.io/badge/ArduPilot-SITL_%2B_Mission_Planner-yellow)](docs/04_ardupilot_sitl_mission_planner.md)
[![CI](https://github.com/faisafx/vtail-uav-ros2-fuzzypid-sim/actions/workflows/ros2_ci.yml/badge.svg)](.github/workflows/ros2_ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

---

## Visual Overview

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/gazebo_fuzzypid_chase.png" alt="Gazebo Chase View Fuzzy-PID vs Classic PID" width="100%"/>
      <br/><sub><b>Gazebo Harmonic (`/gui/track`)</b> — Fuzzy-PID V-Tail (orange/blue) vs Classic PID baseline (red) during +12° pitch / +15° yaw step.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/gazebo_sitl_live.png" alt="Live ArduPlane SITL in Gazebo" width="100%"/>
      <br/><sub><b>Live ArduPlane SITL Twin</b> — banking climb driven by real SITL telemetry over TCP <code>5763</code> with ruddervator deflection from <code>SERVO2/SERVO4</code>.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/cad_isometric_uav.png" alt="SolidWorks CAD V-Tail Assembly" width="100%"/>
      <br/><sub><b>SolidWorks Master CAD (`1.40 m`, pusher `AT3525`)</b> — converted to 5 articulated REP-103 binary STL meshes.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/ros2_response_plot.png" alt="ROS 2 250 Hz Closed-Loop Response" width="100%"/>
      <br/><sub><b>250 Hz Closed-Loop Benchmark (`U-01..U-04`)</b> — Pitch/Yaw tracking, V-Tail deflections, and live Mamdani <code>Kp/Ki</code> scheduling.</sub>
    </td>
  </tr>
</table>

---

## Architecture & Operating Modes

All nodes publish in **REP-103** (`world -> base_link` + ground-projected `world -> vehicle_ground`) so **RViz2**, **Gazebo Harmonic**, the 4-panel plotter, and **ArduPlane SITL** stay aligned across multi-kilometer flights.

```mermaid
flowchart LR
    subgraph Sources["Control / Telemetry Sources"]
      RC["USB RC Joystick / Keyboard\n(Windows UDP :14565)"]
      AUTO["24s Test Sequence\nU-01 .. U-04"]
      SITL["ArduPlane SITL + Mission Planner\n(TCP :5760 / :5763)"]
    end

    subgraph ROS2["ROS 2 Humble Nodes (50 Hz Output / 250 Hz Physics)"]
      NODE["vtail_closedloop_node (C++)\nEmbedded C Fuzzy-PID vs Classic PID"]
      MAV["vtail_mavlink_bridge.py\nNED/FRD -> ENU/FLU + Servo PWM"]
      RSP["robot_state_publisher\nXacro URDF Links"]
      SYNC["vtail_gz_sync_node (C++)\n/world/vtail_world/set_pose_vector + /gui/track"]
      BRG["ros_gz_bridge\n/model/*/joint/*/cmd_pos"]
    end

    subgraph Views["3D Visualization & Plots"]
      RVIZ["RViz2\nThirdPersonFollower + Dual Grids + HUD"]
      GZ["Gazebo Harmonic\n24 km Terrain + East/North Runways"]
      PLOT["vtail_response_plotter.py\n4-Panel Live Response"]
    end

    RC --> NODE
    AUTO --> NODE
    SITL --> MAV

    NODE -->|/tf, /joint_states, /vtail/markers, /vtail/path| RVIZ
    NODE -->|/vtail/pose, /classic/pose| SYNC
    NODE -->|/model/*/cmd_pos| BRG
    NODE -->|/resp/*| PLOT

    MAV -->|/tf, /joint_states, /vtail/markers, /vtail/path| RVIZ
    MAV -->|/vtail/pose| SYNC
    MAV -->|/model/*/cmd_pos| BRG
    MAV -->|/resp/*| PLOT

    RSP -->|Static Wing/Tail/Prop TF| RVIZ
    SYNC -->|Pose + CameraTrack| GZ
    BRG -->|Ruddervator Joint Angle| GZ
```

| Mode | Command / Launcher | Purpose |
| :--- | :--- | :--- |
| **1. URDF / RViz2 Inspect** | `ros2 launch vtail_description display_rviz.launch.py` | Check CAD meshes, `+40°/+140°` V-tail hinges, and joint limits via `joint_state_publisher_gui`. |
| **2. USB RC & Keyboard** *(Default)* | Double-click `Jalankan_ROS2_RViz_Gazebo.bat` (`scenario:=rc_udp`) | Manual flight via `pygame` USB HID joystick or keyboard (`W/S/A/D/Q/E`), plus Wind-Tunnel Bench Hold (`T`). |
| **3. Benchmark `U-01..U-04`** | `ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=demo_all` | Reproducible `24 s` comparison (Yaw step, Pitch step, simultaneous step, `30–50 m/s` sweep, gust) vs Classic PID. |
| **4. Live ArduPlane SITL Twin** | Double-click `Jalankan_SITL_MissionPlanner_dan_ROS2.bat` (`scenario:=sitl_mavlink`) | Opens Mission Planner (`UDP 14550` relay), Remote RC (`5762`), SITL, and live RViz2 + Gazebo tracking (`5763`). |

---

## Quick Start

### Windows 11 + WSL2 (`Ubuntu 22.04` + WSLg)

1. Install ROS 2 Humble, Gazebo Harmonic, and `ros-humble-ros-gzharmonic` inside WSL2:
   ```powershell
   wsl -d Ubuntu -e bash -lc "sed -i 's/\r$//' /mnt/c/<repo-path>/scripts/install_ros2_gz_wsl.sh; sudo bash /mnt/c/<repo-path>/scripts/install_ros2_gz_wsl.sh"
   ```
   Install Windows Python packages (for the RC GUI and SITL relays):
   ```powershell
   pip install pygame pymavlink pyserial matplotlib pandas
   ```
2. Symlink and build the ROS 2 workspace on the Linux filesystem (much faster than building on `/mnt/c/`):
   ```bash
   mkdir -p ~/vtail_ros2_ws
   ln -sfn /mnt/c/<repo-path>/ros2_ws/src ~/vtail_ros2_ws/src
   cd ~/vtail_ros2_ws
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```
3. Launch:
   - Standalone RViz2 + Gazebo + RC UI: **`Jalankan_ROS2_RViz_Gazebo.bat`**
   - Live SITL + Mission Planner + RViz2 + Gazebo: **`Jalankan_SITL_MissionPlanner_dan_ROS2.bat`**

### Native Ubuntu 22.04

```bash
sudo bash scripts/install_ros2_gz_wsl.sh
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=demo_all
```

---

## Documentation

1. **[Setup: WSL2, WSLg GPU Acceleration, ROS 2 Humble & Gazebo Harmonic](docs/01_setup_wsl2_ros2_gazebo.md)**
2. **[ROS 2 Dataflow, RViz2 Camera/Grid Setup & Gazebo Tracking](docs/02_ros2_rviz2_architecture.md)**
3. **[Manual Control: USB RC Joystick, Keyboard & Wind-Tunnel Bench Mode](docs/03_rc_keyboard_and_gazebo_control.md)**
4. **[ArduPlane SITL + Mission Planner Real-Time 3D Bridge](docs/04_ardupilot_sitl_mission_planner.md)**
5. **[CAD SolidWorks Export Pipeline & Swapping Controllers/Airframes](docs/05_cad_and_embedded_coder_pipeline.md)**

---

## Verified Benchmark Results (`250 Hz` Closed-Loop)

Recorded by [`scripts/verify_ros2_closedloop.sh`](scripts/verify_ros2_closedloop.sh) across `1,101` samples (`0.30–23.78 s`, output in [`ROS2_ClosedLoop_Metrics.json`](ROS2_ClosedLoop_Metrics.json)):

| Metric | Classic PID (Hard Clamp) | Proposed Fuzzy-PID (Embedded C) | Delta |
| :--- | :---: | :---: | :--- |
| **Pitch Step Overshoot (`U-02b`)** | `0.00%` | `0.01%` | Preserved with reference shaper |
| **Pitch → Yaw Coupling (`U-02b`)** | `1.951°` | **`1.048°`** | **`-46.3%` parasitic yaw** |
| **Simultaneous Pitch Track (`U-03`)** | `15.93°` | `15.99°` | `+16.0°` setpoint |
| **Simultaneous Yaw Track (`U-03`)** | `15.89°` | `15.99°` | `+16.0°` setpoint |
| **Adaptive Gains (`Kp / Ki`)** | Fixed (`1.15 / 3.10`) | **`0.982–1.318` / `1.753–4.447`** | Scheduled online by Mamdani FIS & $V_a$ |

Hardware-in-the-Loop (Pixhawk 6C, `STM32H743 @ 250 Hz`) reference logs are stored in [`hil_ref_data/Ringkasan_Uji_HIL_Pixhawk6C.csv`](hil_ref_data/Ringkasan_Uji_HIL_Pixhawk6C.csv).

---

## Repository Layout

```text
├── .github/workflows/ros2_ci.yml      # colcon build + xacro/check_urdf + Python/Bash CI
├── docs/                              # 5 step-by-step technical guides + verified media
├── cad_source/                        # SolidWorks master (.SLDASM/.SLDPRT/.STEP) + 11x11 prop
├── firmware_fuzzypid/                 # Simulink Embedded Coder C source + ArduPlane wrapper
├── hil_ref_data/                      # Pixhawk 6C physical HIL CSV time-series & summary
├── matlab_ref/                        # MATLAB plant script & FuzzyPID_VTail.fis
├── ros2_ws/src/
│   ├── vtail_description/             # Xacro URDF, REP-103 STL meshes, SDF models/world, RViz config
│   └── vtail_fuzzypid_control/        # C++ 250 Hz closed-loop node, Gazebo sync, MAVLink bridge, plotter
├── scripts/                           # WSL installer, STL converter, MP UDP relay, CI/sim verifiers
├── RC_Keyboard_Controller_ROS2.py     # Windows USB RC & Keyboard UI
├── Jalankan_ROS2_RViz_Gazebo.bat      # 1-Click Standalone ROS 2 + RC Launcher
└── Jalankan_SITL_MissionPlanner_dan_ROS2.bat # 1-Click ArduPlane SITL + Mission Planner + ROS 2 Launcher
```

---

## Upload to GitHub

```bash
cd C:\VTail_ROS2_Gazebo_FuzzyPID
git branch -M main
git remote add origin https://github.com/faisafx/vtail-uav-ros2-fuzzypid-sim.git
git push -u origin main
```

Licensed under **MIT** ([LICENSE](LICENSE)). Citation metadata is provided in [`CITATION.cff`](CITATION.cff).
