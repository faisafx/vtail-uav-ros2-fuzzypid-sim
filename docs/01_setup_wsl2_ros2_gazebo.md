# 01 — Setup: WSL2, WSLg GPU Acceleration, ROS 2 Humble & Gazebo Harmonic

Exact environment requirements and installation steps for **Windows 11 + WSL2 (`Ubuntu 22.04`)** and **Native Ubuntu 22.04**.

---

## 1. Software Stack

| Component | Target Version | Notes |
| :--- | :--- | :--- |
| **OS** | Ubuntu `22.04 LTS` (Native or WSL2 + WSLg) | Requires XWayland (`QT_QPA_PLATFORM=xcb`) on WSLg |
| **ROS 2** | **Humble Hawksbill** | `ros-humble-desktop`, `ros-humble-xacro`, `ros-humble-rqt-plot` |
| **Gazebo** | **Harmonic (`gz-sim 8`)** | Install `gz-harmonic` + `ros-humble-ros-gzharmonic` (do not mix Ignition Fortress) |
| **Windows Python** *(Optional for UI/Relays)* | Python `3.10+` | `pygame`, `pymavlink`, `pyserial`, `matplotlib`, `pandas` |

---

## 2. Verify WSLg GPU OpenGL Support

Inside WSL Ubuntu, install `mesa-utils` and verify hardware-accelerated D3D12 rendering:

```bash
sudo apt update && sudo apt install -y mesa-utils
glxinfo -B | grep -E "OpenGL renderer|direct rendering|OpenGL version"
```

Expected output:
```text
direct rendering: Yes
OpenGL renderer string: D3D12 (...)
OpenGL version string: 4.1 (Compatibility Profile) ...
```

Force XWayland for Qt windows (`rviz2` and `gz sim` GUI) to prevent Wayland subsurface glitches:

```bash
export DISPLAY=${DISPLAY:-:0}
export WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0}
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}
export QT_QPA_PLATFORM=xcb
```

---

## 3. Install ROS 2 Humble & Gazebo Harmonic

Run [`scripts/install_ros2_gz_wsl.sh`](../scripts/install_ros2_gz_wsl.sh). Always strip Windows CRLF line endings when executing scripts stored under `/mnt/c/`:

```bash
cd /mnt/c/<repo-path>
sed -i 's/\r$//' scripts/*.sh
sudo bash scripts/install_ros2_gz_wsl.sh
```

> **Known APT / Bash Pitfalls Handled by the Script:**
> - Uses `http://packages.ros.org/ros2/ubuntu` signed with `ros-archive-keyring.gpg` (avoids HTTPS SAN failures behind some institutional proxies).
> - Do not enable `set -u` before running `source /opt/ros/humble/setup.bash`, because ROS setup scripts read unset `AMENT_*` environment variables.

Verify binaries:

```bash
source /opt/ros/humble/setup.bash
which ros2 rviz2 gz colcon
gz sim --versions
```

---

## 4. Build the ROS 2 Workspace

### Ubuntu / WSL2

Keep `build/`, `install/`, and `log/` inside the Linux filesystem (`~/vtail_ros2_ws`) with a symlink to `/mnt/c/<repo>/ros2_ws/src` for fast C++ compilation:

```bash
mkdir -p ~/vtail_ros2_ws
ln -sfn /mnt/c/<repo-path>/ros2_ws/src ~/vtail_ros2_ws/src
cd ~/vtail_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

If running the MAVLink SITL visualizer (`scenario:=sitl_mavlink`):

```bash
pip3 install pymavlink pyserial
```

### Windows Host Dependencies (for RC UI & Mission Planner Relay)

```powershell
pip install pygame pymavlink pyserial matplotlib pandas
```

---

## 5. Sanity Verification

```bash
bash scripts/run_ci_checks.sh
```

Should print `BASH_SYNTAX_OK`, `PYTHON_SYNTAX_OK`, and `URDF_CHECK_OK`.

Next: [02 — ROS 2 Dataflow, RViz2 Camera/Grid Setup & Gazebo Tracking](02_ros2_rviz2_architecture.md)
