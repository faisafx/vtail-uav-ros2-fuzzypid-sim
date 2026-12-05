# 05 — CAD SolidWorks Export Pipeline & Swapping Controllers/Airframes

Explains how raw SolidWorks parts become REP-103 ROS 2 / Gazebo meshes and how to plug in a different airframe or flight controller.

---

## 1. SolidWorks CAD → ROS 2 REP-103 Pipeline

### Step A — Export Assembly Parts (`scripts/export_cad_stls_sw.py`)
Exports the 14 `.SLDPRT` files in `cad_source/parts/` to binary `mm` STLs under `ros2_ws/src/vtail_description/meshes/raw_sw/` with `DontTranslateToPositive = True` so original assembly coordinates stay intact.

### Step B — Transform to Hinged ROS Meshes (`scripts/convert_stls_to_ros.py`)
[`scripts/convert_stls_to_ros.py`](../scripts/convert_stls_to_ros.py) produces 5 ROS binary STLs under `ros2_ws/src/vtail_description/meshes/ros/`:

1. **Proper Rotation & Scaling (`sw_to_ros`):**
   ```text
   X_ros = -(X_sw - x_ref_mm) * 0.001   # +X Nose forward
   Y_ros = +Z_sw * 0.001                # +Y Port (left wing)
   Z_ros = +Y_sw * 0.001                # +Z Up
   ```
2. **Normal Recomputation:** Computes face normals `(v1 - v0) × (v2 - v0)` after coordinate mapping so faces shade properly in RViz2 and Gazebo `ogre2`.
3. **Articulated Hinge & Rotor Split:**
   - `fuselage_grey.stl`, `canopy_dark.stl`, `aero_orange.stl`: centered on `x_ref_mm = 470.0` (aircraft CG); left/right V-tail stabilizers are pre-rotated `+40°` and `+140°` around `+X_ros`.
   - `ruddervator_hinge.stl`: centered on the hinge axis `x_ref_mm = 1055.0` so rotating around local `Y` in URDF/SDF (`xyz="-0.585 0 0"`) pivots cleanly without gap or offset.
   - `propeller_pusher.stl`: separates spinning blades/spinner (`cx > 1148.5 mm`) from the stationary motor stator.

STL assembly check image ([`scripts/verify_ros_stl_assembly.py`](../scripts/verify_ros_stl_assembly.py)): [`docs/media/rviz_stl_assembly.png`](media/rviz_stl_assembly.png).

---

## 2. Swapping the Airframe or Controller (`vtail_sim_core.hpp`)

1. **Aerodynamics & Mass Properties ([`vtail_sim_core.hpp`](../ros2_ws/src/vtail_fuzzypid_control/include/vtail_fuzzypid_control/vtail_sim_core.hpp)):**
   - Geometry/inertia (`b = 1.40`, `c_bar = 0.215`, `m = 2.15`, `Iyy = 0.135`, `Izz = 0.210`, `kCosG = cos(36°)`, `kSinG = sin(36°)`).
   - `compute_aero_deriv(va_ms)` computes dynamic pressure-scaled pitching/yawing/coupling derivatives across `V_a`.
   - `step_actuator_250hz()` applies `tau = 0.040 s` servo lag + rate limit; `step_plant_rk4_250hz()` integrates coupled 250 Hz RK4 dynamics + bank-to-turn heading.
2. **Embedded Coder C Controller vs Baseline:**
   - [`vtail_closedloop_node.cpp`](../ros2_ws/src/vtail_fuzzypid_control/src/vtail_closedloop_node.cpp) calls `Pixhawk6C_FuzzyPID_VTail_Embed_step()` `5 × 4 ms` per `20 ms` ROS wall timer (`250 Hz` exact match to HIL/Simulink).
   - Replace `Pixhawk6C_FuzzyPID_VTail_Embed.c` / `_data.c` in `CMakeLists.txt` or override `ClassicPidVTailController` in `vtail_sim_core.hpp` to benchmark custom controllers (PID, LQR, MPC, SMC) directly against the baseline in RViz2, Gazebo, and the 4-panel response plotter.

---

## 3. Automated Validation

- **Local CI parity (syntax + URDF):**
  ```bash
  bash scripts/run_ci_checks.sh
  ```
- **24-second closed-loop benchmark + JSON/PNG export:**
  ```bash
  bash scripts/verify_ros2_closedloop.sh
  ```
- **Gazebo + RViz2 + Windows UDP RC verification (`154` telemetry roundtrips + `/gui/screenshot`):**
  ```powershell
  python scripts/test_udp_rc_and_capture.py
  ```
