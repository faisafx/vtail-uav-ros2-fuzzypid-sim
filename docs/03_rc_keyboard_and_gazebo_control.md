# 03 — Manual Control: USB RC Joystick, Keyboard & Wind-Tunnel Bench Mode

Covers interactive flight via [`RC_Keyboard_Controller_ROS2.py`](../RC_Keyboard_Controller_ROS2.py), physical USB HID transmitters, and Wind-Tunnel inspection mode.

---

## 1. Launch

### Windows (1-Click)
Double-click **[`Jalankan_ROS2_RViz_Gazebo.bat`](../Jalankan_ROS2_RViz_Gazebo.bat)**. It starts the Windows `Tkinter + pygame` controller and launches WSL2 ROS 2 with `scenario:=rc_udp`.

### Native Ubuntu Linux
```bash
# Terminal 1
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=rc_udp

# Terminal 2
pip install pygame
python3 RC_Keyboard_Controller_ROS2.py
```

---

## 2. Keyboard & UI Controls

Click inside the **Remote RC & Keyboard** window to keep focus on keybindings:

| Key / Control | Action | Range / Behavior |
| :--- | :--- | :--- |
| `W` / `S` (or `Up` / `Down`) | Pitch command | `±20.0°` (switches from Auto Demo to Manual) |
| `Q` / `E` | Ruddervator yaw command | `±25.0°` |
| `A` / `D` (or `Left` / `Right`) | Roll / Bank-to-Turn | `±35.0°` (steers free-flight heading dynamically) |
| `R` / `F` (or `30 / 40 / 50 m/s` buttons) | Airspeed $V_a$ | `28.0–52.0 m/s` (drives $V_0 / V_a$ gain scheduling) |
| Hold `G` | Vertical wind gust injection | `0.35` normalized pitch gust (draws cyan arrow in RViz2) |
| `T` (`Wind Tunnel Bench`) | Lock XYZ position in mid-air | Holds aircraft stationary in front of chase camera while attitude & control surfaces react live |
| `M` | Toggle Auto Demo | Switches between `Manual RC/Keyboard` and `U-01..U-04` sequence |
| `Space` / `C` | Center sticks / Reset | Zeroes stick inputs / resets simulation state |

---

## 3. Physical USB RC Transmitter Setup (`pygame.joystick`)

WSL2 isolates Windows USB HID joysticks from Linux `/dev/input`. Reading HID natively on Windows and streaming UDP avoids fragile `usbipd` passthrough:

1. Plug in an EdgeTX / RadioMaster / FlySky / Taranis transmitter over USB in **USB Joystick (HID)** mode.
2. Click **`Scan USB RC`** in `RC_Keyboard_Controller_ROS2.py` and check **`Aktifkan Stik USB`**.
3. Default Mode 2 axis map (`0.04` center deadband):
   - Axis 0 → Roll (`±35°`)
   - Axis 1 → Pitch (`±20°`; toggle **Invert Pitch** if needed)
   - Axis 2 → Airspeed $V_a$ (`28–52 m/s`)
   - Axis 3 → Yaw (`±25°`)

---

## 4. Windows ↔ WSL2 UDP Protocol (`Port 14565`)

- **Windows → WSL2 (`CMD` @ `25 Hz`):**
  `CMD <mode_auto> <pitch_deg> <yaw_deg> <roll_deg> <va_mps> <gust> <bench_hold> <reset_flag>`
- **WSL2 → Windows (`TEL` @ `50 Hz`):**
  `TEL <fz_pitch> <fz_yaw> <fz_roll> <cl_pitch> <cl_yaw> <rv_l_deg> <rv_r_deg> <kp> <ki> <kd> <va> <mode_auto> <bench_hold>|<phase_label>`
- **WSL2 Networking Notes:** `RC_Keyboard_Controller_ROS2.py` resolves WSL2's `eth0` IP via `wsl -d ArduPilotUbuntu -e hostname -I` (with `127.0.0.1` fallback) and disables Winsock `SIO_UDP_CONNRESET` (`WSAECONNRESET` 10054) so startup packets sent before ROS 2 binds port `14565` do not drop the receive socket.

---

## 5. Headless / Parameter-Only Control

```bash
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=interactive
ros2 param set /vtail_closedloop_node bench_hold true
ros2 param set /vtail_closedloop_node cmd_pitch_deg 12.0
ros2 param set /vtail_closedloop_node cmd_yaw_deg 15.0
ros2 param set /vtail_closedloop_node airspeed_ms 50.0
```

Next: [04 — ArduPlane SITL + Mission Planner Real-Time 3D Bridge](04_ardupilot_sitl_mission_planner.md)
