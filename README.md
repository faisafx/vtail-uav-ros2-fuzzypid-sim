<div align="center">

# V-Tail UAV Fuzzy-PID Simulator (`ROS 2 Humble · RViz2 · Gazebo Harmonic · ArduPlane SITL`)

**Simulator UAV fixed-wing V-Tail 3D real-time berbasis CAD SolidWorks (`1.40 m` span, `40°` V-Tail dihedral), kontroler C MATLAB Embedded Coder `250 Hz` (*Self-Tuning Mamdani Fuzzy-PID* vs *Classic PID Ghost*), pengendali Remote RC USB / Keyboard, serta jembatan live ke ArduPlane SITL & Mission Planner.**

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic_8-FF6F00?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![RViz2](https://img.shields.io/badge/Visualizer-RViz2-007ACC)](#-alur-sistem--mode-operasi)
[![ArduPlane SITL](https://img.shields.io/badge/ArduPilot-SITL_%2B_Mission_Planner-yellow)](docs/04_INTEGRASI_ARDUPILOT_SITL_MISSION_PLANNER.md)
[![CI](https://github.com/faisafx/vtail-uav-ros2-fuzzypid-sim/actions/workflows/ros2_ci.yml/badge.svg)](.github/workflows/ros2_ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

[**Quick Start**](#-quick-start-5-menit) · [**Alur ROS 2 & Arsitektur**](#-alur-sistem--mode-operasi) · [**Tutorial Lengkap (5 Bagian)**](#-seri-tutorial-lengkap-step-by-step) · [**Benchmark**](#-hasil-benchmark-terverifikasi) · [**Upload ke GitHub**](#-cara-upload-ke-github-anda)

</div>

---

## Mengapa Proyek Ini Dibuat?

Saat menguji autopilot pesawat **V-Tail UAV** (*ruddervator mixing*) di **ArduPilot SITL / Mission Planner**, tampilan bawaan hanya memperlihatkan ikon 2D di peta GPS dan HUD instrumen — pergerakan fisik sirip *ruddervator*, osilasi *cross-coupling* **Pitch ↔ Yaw**, *bank-to-turn*, dan perbandingan langsung dua pengendali di ruang 3D sulit diamati.

Repositori ini menyediakan paket **end-to-end siap pakai**:
- **Model 3D Asli dari CAD SolidWorks:** Mesh STL berengsel dalam kerangka **ROS REP-103** (`+X` Forward, `+Y` Left, `+Z` Up) dengan engsel miring presisi `+40°` & `+140°` (*V-Tail ruddervators*) serta propeller pusher berputar.
- **Perbandingan Dual-Aircraft Live (`RViz2` + `Gazebo`):** Pesawat **Proposed Fuzzy-PID** terbang bersisian dengan bayangan **Classic PID Ghost** untuk melihat perbedaan *overshoot* dan *cross-coupling* secara visual.
- **Kode Kontroler Asli `250 Hz`:** Menjalankan langsung kode C hasil **MATLAB/Simulink Embedded Coder** ([`Pixhawk6C_FuzzyPID_VTail_Embed.c`](firmware_fuzzypid/Pixhawk6C_FuzzyPID_VTail_Embed.c)) dengan penjadwalan kecepatan udara $V_0 / V_a$ (`30–50 m/s`), identik dengan yang berjalan di flight controller fisik **Pixhawk 6C**.
- **4 Mode Operasi Lengkap:** Preview RViz2, Uji Otomatis `U-01..U-04`, Kontrol Manual **Remote RC USB / Keyboard**, dan **Live 3D Twin ArduPlane SITL + Mission Planner**.

---

## Galeri Visual Simulasi

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/gazebo_fuzzypid_chase.png" alt="Gazebo Chase View Fuzzy-PID vs Classic PID" width="100%"/>
      <br/><sub><b>Gazebo Harmonic Chase View (`/gui/track`)</b> — Fuzzy-PID V-Tail (oranye-biru) vs Classic PID pembanding (merah) saat Step Pitch +12° / Yaw +15°.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/gazebo_sitl_live.png" alt="Live ArduPlane SITL in Gazebo" width="100%"/>
      <br/><sub><b>Live ArduPlane SITL + Mission Planner 3D Twin</b> — pesawat bermanuver banking & climb real-time dengan ruddervator biru aktif berdefleksi dari <code>SERVO2/SERVO4</code>.</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/cad_isometric_uav.png" alt="SolidWorks CAD Isometric V-Tail" width="100%"/>
      <br/><sub><b>Model CAD Master (`1.40 m` span, `2.15 kg`)</b> — diekspor dari SolidWorks assembly menjadi 5 komponen STL ROS REP-103.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/ros2_response_plot.png" alt="ROS 2 4-Panel Response Benchmark" width="100%"/>
      <br/><sub><b>Plot Respons Closed-Loop `250 Hz` (`U-01..U-04`)</b> — Pitch/Yaw tracking, defleksi ruddervator, dan gain Mamdani <code>Kp/Ki</code> adaptif real-time.</sub>
    </td>
  </tr>
</table>

---

## Alur Sistem & Mode Operasi

Seluruh node ROS 2 menggunakan kerangka koordinat **REP-103** (`world` → `base_link` & `vehicle_ground`) agar tampilan **RViz2**, **Gazebo Harmonic**, **Plotter**, dan **Mission Planner SITL** selalu tersinkronisasi:

```mermaid
flowchart LR
    subgraph Input["1. Sumber Kendali / Simulator"]
      RC["Remote RC USB / Keyboard\n(Windows UDP :14565)"]
      AUTO["Auto Benchmark\nU-01 .. U-04 (24s)"]
      SITL["ArduPlane SITL\nMission Planner (:5760 / :5763)"]
    end

    subgraph ROS2["2. Node Inti ROS 2 Humble (50 Hz Loop / 250 Hz Physics)"]
      NODE["vtail_closedloop_node (C++)\nEmbedded C Fuzzy-PID vs Classic PID"]
      MAV["vtail_mavlink_bridge.py\nNED/FRD -> ENU/FLU + Servo PWM"]
      RSP["robot_state_publisher\nURDF Xacro + JointStates"]
      SYNC["vtail_gz_sync_node (C++)\n/world/vtail_world/set_pose_vector + /gui/track"]
      BRG["ros_gz_bridge\n/model/*/joint/*/cmd_pos"]
    end

    subgraph Vis["3. Visualisasi & Analisis 3D"]
      RVIZ["RViz2\nThirdPersonFollower + Dual Grid + HUD"]
      GZ["Gazebo Harmonic (gz-sim 8)\n24km Terrain + East/North Runways"]
      PLOT["vtail_response_plotter.py\n4-Panel Live Matplotlib"]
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

    RSP -->|TF Link Sayap/V-Tail/Prop| RVIZ
    SYNC -->|Pose + CameraTrack| GZ
    BRG -->|Defleksi Ruddervator| GZ
```

### Pilih Mode Sesuai Kebutuhan Anda

| Mode | Launch Argument / Cara Menjalankan | Fungsi Utama |
| :--- | :--- | :--- |
| **1. Preview Model di RViz2** | `ros2 launch vtail_description display_rviz.launch.py` | Memeriksa mesh STL, engsel V-Tail `+40°`/`+140°`, serta menguji sudut ruddervator manual lewat slider `joint_state_publisher_gui`. |
| **2. RC USB / Keyboard *(Default)*** | Klik `Jalankan_ROS2_RViz_Gazebo.bat` (`scenario:=rc_udp`) | Terbang interaktif pakai stik RC USB (`pygame.joystick`), keyboard `W/S/A/D/Q/E`, atau mode **Wind Tunnel (`T`)** agar pesawat diam di depan kamera. |
| **3. Benchmark Skripsi `U-01..U-04`** | `ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=demo_all` | Memutar skenario uji terstandar 24 detik (Yaw step, Pitch step, Simultan, Airspeed `30–50 m/s`, Wind Gust) melawan Classic PID. |
| **4. Live ArduPlane SITL + Mission Planner** | Klik `Jalankan_SITL_MissionPlanner_dan_ROS2.bat` (`scenario:=sitl_mavlink`) | Menyalakan Mission Planner (AutoConnect `UDP 14550`), Remote RC (`5762`), ArduPlane V-Tail SITL, dan Visual Twin 3D RViz2+Gazebo secara bersamaan! |

---

## Quick Start (< 5 Menit)

### Opsi A — Windows 11 + WSL2 (`Ubuntu 22.04` + WSLg) *(Direkomendasikan untuk pengguna Mission Planner)*

1. **Siapkan dependensi ROS 2 Humble & Gazebo Harmonic di WSL:**
   ```powershell
   wsl -d Ubuntu -e bash -lc "sed -i 's/\r$//' /mnt/c/<path-repo>/scripts/install_ros2_gz_wsl.sh; sudo bash /mnt/c/<path-repo>/scripts/install_ros2_gz_wsl.sh"
   ```
   *(Di Windows, pasang Python package untuk controller: `pip install pygame pymavlink pyserial`.)*
2. **Build workspace ROS 2 di WSL:**
   ```bash
   mkdir -p ~/vtail_ros2_ws
   ln -sfn /mnt/c/<path-repo>/ros2_ws/src ~/vtail_ros2_ws/src
   cd ~/vtail_ros2_ws
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```
3. **Jalankan satu klik dari Windows:**
   - Simulator mandiri + Remote RC/Keyboard: klik ganda **[`Jalankan_ROS2_RViz_Gazebo.bat`](Jalankan_ROS2_RViz_Gazebo.bat)**
   - Simulator paralel Mission Planner + SITL: klik ganda **[`Jalankan_SITL_MissionPlanner_dan_ROS2.bat`](Jalankan_SITL_MissionPlanner_dan_ROS2.bat)**

### Opsi B — Native Ubuntu 22.04

```bash
sudo bash scripts/install_ros2_gz_wsl.sh
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Jalankan RViz2 + Gazebo + Auto Benchmark U-01..U-04
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=demo_all
```

*(Jika hanya ingin melihat model 3D UAV dan menggerakkan engsel di RViz2 tanpa Gazebo: `ros2 launch vtail_description display_rviz.launch.py`.)*

---

## Seri Tutorial Lengkap (Step-by-Step)

Dirancang berurutan bagi pembaca yang ingin mempelajari cara membangun simulator UAV di RViz2 & ROS 2 dari nol hingga terhubung ke autopilot:

1. **[Bagian 1 — Setup WSL2/Ubuntu, WSLg OpenGL, ROS 2 Humble & Gazebo Harmonic](docs/01_SETUP_WSL2_ROS2_GAZEBO.md)**
   *Mengatasi masalah klasik APT HTTPS key, error `setup.bash` pada bash, akselerasi GPU D3D12 di WSLg, dan struktur `colcon` workspace.*
2. **[Bagian 2 — Memahami Alur Kerja ROS 2 & Konfigurasi RViz2 UAV](docs/02_ALUR_SIMULASI_ROS2_RVIZ2.md)**
   *Membedah relasi TF (`world -> base_link` & `vehicle_ground`), `/joint_states` V-Tail, perbaikan kamera `ThirdPersonFollower` (`Yaw: 2.80`), dual grid 20 km, dan `/gui/track` Gazebo.*
3. **[Bagian 3 — Kontrol Manual Remote RC USB, Keyboard & Mode Wind Tunnel](docs/03_KONTROL_RC_KEYBOARD_DAN_GAZEBO.md)**
   *Daftar lengkap tombol kendali, mapping joystick HID Mode 2, serta cara kerja protokol UDP bi-direksional `CMD/TEL` Windows ↔ WSL2.*
4. **[Bagian 4 — Visualisasi Real-Time ArduPlane SITL & Mission Planner di ROS 2](docs/04_INTEGRASI_ARDUPILOT_SITL_MISSION_PLANNER.md)**
   *Arsitektur multi-port (`5760`/`5762`/`5763` + AutoConnect `UDP 14550`), matriks rotasi `NED/FRD -> ENU/FLU`, serta pemetaan PWM servo V-Tail.*
5. **[Bagian 5 — Pipeline CAD SolidWorks → URDF/SDF & Ganti Kontroler Sendiri](docs/05_PIPELINE_CAD_DAN_EMBEDDED_CODER.md)**
   *Cara mengekspor pesawat/roket Anda sendiri ke format STL REP-103 berengsel serta mengganti pengendali di `vtail_sim_core.hpp`.*

---

## Hasil Benchmark Terverifikasi

Pengukuran dari skrip verifikasi otomatis [`scripts/verify_ros2_closedloop.sh`](scripts/verify_ros2_closedloop.sh) (`1.101` sampel pada siklus `24 s` skenario `U-01..U-04`, tersimpan di [`ROS2_ClosedLoop_Metrics.json`](ROS2_ClosedLoop_Metrics.json)):

| Metrik Pengujian | Classic PID (Hard Clamp) | Proposed Fuzzy-PID (Embedded C) | Catatan |
| :--- | :---: | :---: | :--- |
| **Pitch Step Overshoot (`U-02b`)** | `0.00%` | **`0.01%`** | Zero overshoot dengan *reference shaper* |
| **Cross-Coupling Pitch → Yaw (`U-02b`)** | `1.951°` | **`1.048°`** | **Simpangan parasit turun 46.3%** |
| **Max Pitch Tracking (`U-03` Simultan)** | `15.93°` | **`15.99°`** | Target `+16.0°` tercapai presisi |
| **Max Yaw Tracking (`U-03` Simultan)** | `15.89°` | **`15.99°`** | Target `+16.0°` tercapai presisi |
| **Rentang Adaptif Gain `Kp / Ki` Mamdani** | Statis (`1.15 / 3.10`) | **`Kp: 0.982–1.318`** / **`Ki: 1.753–4.447`** | Terjadwal dinamis terhadap *error* & $V_a$ |

Data referensi pengujian **Hardware-in-the-Loop (HIL)** fisik pada **Pixhawk 6C (`STM32H743 @ 250 Hz`)** tersedia lengkap di [`hil_ref_data/Ringkasan_Uji_HIL_Pixhawk6C.csv`](hil_ref_data/Ringkasan_Uji_HIL_Pixhawk6C.csv).

---

## Struktur Repositori

```text
├── .github/workflows/ros2_ci.yml      # GitHub Actions CI: colcon build + check_urdf + syntax checks
├── docs/                              # 5 modul tutorial lengkap (Setup -> SITL -> CAD Pipeline)
│   └── media/                         # Screenshot terverifikasi Gazebo, CAD, dan plot benchmark
├── cad_source/                        # Master CAD SolidWorks (.SLDASM/.SLDPRT/.STEP) + prop 11x11
├── firmware_fuzzypid/                 # Kode C Embedded Coder asli + Wrapper ArduPlane V0/Va
├── hil_ref_data/                      # Data log & ringkasan benchmark fisik Pixhawk 6C HIL
├── matlab_ref/                        # Model desain Simulink/MATLAB & Fuzzy Inference System (.fis)
├── ros2_ws/src/
│   ├── vtail_description/             # URDF Xacro, STL REP-103, SDF Gazebo, World 24km, RViz config
│   └── vtail_fuzzypid_control/        # Node C++ 250 Hz, Gazebo CameraTrack sync, MAVLink bridge, Plotter
├── scripts/                           # Installer WSL, konverter STL, relay MP UDP 14550, verifier
├── RC_Keyboard_Controller_ROS2.py     # Aplikasi UI Windows untuk USB Joystick RC & Keyboard
├── Jalankan_ROS2_RViz_Gazebo.bat      # Launcher 1-klik Simulator ROS 2 Mandiri
└── Jalankan_SITL_MissionPlanner_dan_ROS2.bat # Launcher 1-klik SITL + Mission Planner + ROS 2
```

---

## Cara Upload ke GitHub Anda

```bash
git status
# (Opsional jika ingin mengganti nama branch atau commit tambahan)
git branch -M main
git remote add origin https://github.com/faisafx/vtail-uav-ros2-fuzzypid-sim.git
git push -u origin main
```

---

## Lisensi & Sitasi

Dirilis di bawah lisensi **MIT** ([LICENSE](LICENSE)). Jika repositori atau alur simulasi ini bermanfaat untuk penelitian/skripsi Anda, silakan cantumkan sitasi melalui [`CITATION.cff`](CITATION.cff) atau beri bintang (**Star**) di GitHub!
