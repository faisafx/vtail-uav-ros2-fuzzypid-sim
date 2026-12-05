# Panduan Kontribusi (`CONTRIBUTING.md`)

Terima kasih tertarik mengembangkan repositori simulator UAV ROS 2 + RViz2 + Gazebo Harmonic ini!

## Cara Berkontribusi

1. **Fork** repositori ini lalu buat branch baru dari `main`:
   ```bash
   git checkout -b feat/nama-fitur-anda
   ```
2. Ikuti pemisahan paket agar bersih:
   - **`ros2_ws/src/vtail_description/`**: khusus geometri CAD/STL REP-103, URDF/Xacro, model SDF Gazebo, world, dan konfigurasi `.rviz`.
   - **`ros2_ws/src/vtail_fuzzypid_control/`**: node dinamika C++ (`250 Hz`), pengendali Embedded C / custom controller, bridge Gazebo (`CameraTrack`), plotter, dan bridge MAVLink (`ArduPlane SITL`).
   - **`docs/`**: tutorial terstruktur dan diagram alur ROS 2.
3. Pastikan **CI checks** lolos sebelum membuka Pull Request:
   - `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release` bersih tanpa error.
   - `xacro` + `check_urdf` valid untuk varian normal dan ghost.
   - `bash -n` pada semua `.sh` dan `python3 -m py_compile` pada semua `.py`.
4. Sertakan tangkapan layar **RViz2 / Gazebo (`/gui/screenshot`)** jika memodifikasi mesh, kamera, atau kontrol permukaan kendali agar perubahan visual terverifikasi.
