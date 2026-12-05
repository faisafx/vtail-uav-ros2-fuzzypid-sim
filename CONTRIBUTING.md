# Contributing

Contributions covering CAD conversion improvements, additional airframe URDF/SDF packages, controller comparisons, or CI coverage are welcome.

## Development Workflow

1. Fork the repository and create a topic branch from `main`:
   ```bash
   git checkout -b feat/your-change
   ```
2. Keep ROS 2 package boundaries clean:
   - `ros2_ws/src/vtail_description/`: REP-103 STL meshes, Xacro/URDF, Gazebo SDF models/worlds, and `.rviz` layouts.
   - `ros2_ws/src/vtail_fuzzypid_control/`: 250 Hz C++ dynamics/controller node, Gazebo `CameraTrack` sync, MAVLink SITL bridge, and plotter.
   - `docs/`: Architecture references, setup steps, and CAD/controller adaptation guides.
3. Verify locally before opening a PR:
   ```bash
   bash scripts/run_ci_checks.sh
   ```
   Also ensure `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release` exits `0`.
4. For visual changes (meshes, RViz layout, camera tracking, joint signs), include a `/gui/screenshot` PNG capture from Gazebo Harmonic or RViz2 verification output.
