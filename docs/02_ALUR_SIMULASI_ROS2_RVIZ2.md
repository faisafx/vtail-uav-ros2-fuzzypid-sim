# Bagian 2 — Memahami Alur Kerja ROS 2 & Konfigurasi RViz2 UAV

Dokumen ini membedah secara lengkap **bagaimana data mengalir di ROS 2** agar pesawat V-Tail di **RViz2** dan **Gazebo Harmonic** bergerak serempak secara real-time, lengkap dengan daftar topik, *transform frame* (TF), URDF/Xacro, serta trik penting yang membuat visualisasi RViz2 tetap mulus hingga puluhan kilometer.

---

## 1. Alur Lengkap Publikasi Gerak ke RViz2 & Gazebo

Banyak pemula mengira **URDF** langsung menggerakkan pesawat. Di ROS 2, pembagian tugasnya selalu tiga lapis:

```mermaid
sequenceDiagram
    participant Sim as vtail_closedloop_node / vtail_mavlink_bridge
    participant RSP as robot_state_publisher
    participant RViz as RViz2
    participant Sync as vtail_gz_sync_node & ros_gz_bridge
    participant GZ as Gazebo Harmonic

    Note over Sim: Tiap 20 ms (50 Hz loop; fisika dalam 250 Hz)
    Sim->>RViz: /tf (world -> base_link & world -> vehicle_ground)
    Sim->>RSP: /joint_states (left_ruddervator, right_ruddervator, prop)
    RSP->>RViz: /tf & /tf_static (base_link -> sayap/ekor/prop)
    Sim->>RViz: /vtail/path & /vtail/markers (Runway + HUD 3D)
    Sim->>Sync: /vtail/pose (PoseStamped)
    Sim->>Sync: /model/vtail_uav/joint/*/cmd_pos (Float64)
    Sync->>GZ: /world/vtail_world/set_pose_vector + /gui/track
    Sync->>GZ: gz.msgs.Double (defleksi sirip di Gazebo)
```

---

## 2. Daftar Topik & Frame TF Wajib Diketahui

| Topik / TF | Tipe Pesan | Laju | Sumber | Penerima & Fungsi |
| :--- | :--- | :---: | :--- | :--- |
| **`/tf` (`world → base_link`)** | `tf2_msgs/TFMessage` | `50 Hz` | Closed-loop / MAVLink | Posisi `(X,Y,Z)` & orientasi quaternion pesawat Fuzzy-PID |
| **`/tf` (`world → vehicle_ground`)** | `tf2_msgs/TFMessage` | `50 Hz` | Closed-loop / MAVLink | Proyeksi posisi pesawat pada tanah `z=0` untuk *local grid* RViz2 |
| **`/tf` (`world → classic_base_link`)** | `tf2_msgs/TFMessage` | `50 Hz` | `vtail_closedloop_node` | Posisi pesawat pembanding Classic PID (bayangan merah) |
| **`/joint_states`** | `sensor_msgs/JointState` | `50 Hz` | Closed-loop / MAVLink | Sudut `left_ruddervator_joint`, `right_ruddervator_joint`, `propeller_joint` |
| **`/robot_description`** | `std_msgs/String` | latched | `robot_state_publisher` | Deskripsi URDF lengkap beserta path `package://vtail_description/meshes/ros/...` |
| **`/vtail/pose`** | `geometry_msgs/PoseStamped` | `50 Hz` | Closed-loop / MAVLink | Diteruskan `vtail_gz_sync_node` ke entity `vtail_uav` Gazebo |
| **`/vtail/path` & `/classic/path`** | `nav_msgs/Path` | `10–50 Hz` | Closed-loop / MAVLink | Garis lintasan jejak terbang biru & merah |
| **`/vtail/markers`** | `visualization_msgs/MarkerArray` | `50 Hz` | Closed-loop / MAVLink | Runway visual, HUD teks mengambang, & panah *wind gust* cyan |
| **`/resp/*`** | `std_msgs/Float64`, `String` | `50 Hz` | Closed-loop / MAVLink | Sinyal real-time untuk `vtail_response_plotter.py` & inspeksi `rqt_plot` |

---

## 3. Membedah Model URDF V-Tail (`vtail_uav.urdf.xacro`)

File [`vtail_uav.urdf.xacro`](../ros2_ws/src/vtail_description/urdf/vtail_uav.urdf.xacro) memakai parameter `prefix` dan `is_ghost` agar **satu file Xacro** bisa melahirkan pesawat solid (Fuzzy-PID) sekaligus pesawat transparan merah (Classic PID Ghost).

### Kenapa Engsel V-Tail Dihedral `40°` Bisa Berputar Presisi?
1. STL `ruddervator_hinge.stl` diekspor agar **garis engselnya tepat berada di sumbu lokal `(0, 0, 0)`**.
2. Pada URDF & SDF Gazebo, link ruddervator diputar di pangkal engsel (`x = -0.585 m` di belakang CG):
   - **Kiri:** `<origin xyz="-0.585 0.0 0.0" rpy="0.6981317 0.0 0.0"/>` (`+40°` dihedral)
   - **Kanan:** `<origin xyz="-0.585 0.0 0.0" rpy="2.4434610 0.0 0.0"/>` (`+140°` miring simetris)
   - Sumbu putar lokal `<axis xyz="0 1 0"/>`:
     - Defleksi **Pitch Up** mengangkat sisi belakang kedua sirip bersamaan (`q_left > 0`, `q_right < 0` karena orientasi `140°` membalik arah normal Y kanan).
     - Defleksi **Yaw** memutar kedua sirip searah berlawanan (*differential ruddervator mixing* sudut $\gamma = 36^\circ$: `cosG = 0.80902`, `sinG = 0.58779`).

---

## 4. Rahasia Setting RViz2 (`vtail_fuzzypid.rviz`) Agar Nyaman Dipakai

Empat konfigurasi penting pada [`vtail_fuzzypid.rviz`](../ros2_ws/src/vtail_description/rviz/vtail_fuzzypid.rviz) yang memecahkan kendala umum simulator UAV di RViz2:

1. **Kamera Kejar `ThirdPersonFollower` (`Yaw: 2.80` bukan `0.0`!):**
   - Di RViz2 dengan koordinat **REP-103 (`+X` hidung maju)**, nilai `Yaw: 0.0` justru menaruh kamera **di depan hidung pesawat menghadap ke belakang**.
   - Dengan `Target Frame: base_link`, `Distance: 2.55`, `Pitch: 0.25`, **`Yaw: 2.80`**, dan `Focal Point: (0.1, -0.45, 0.0)`, kamera selalu mengejar dari posisi 3/4 kiri-belakang sehingga ekor V-Tail biru dan bayangan Classic PID merah langsung terlihat jelas.
2. **Sistem Grid Ganda (`WorldGrid_20km` + `LocalGroundGrid`):**
   - Grid statis biasa sering hilang saat pesawat terbang melampaui 1 km. Kami memakai `WorldGrid_20km` (`100 x 200 m = 20 km`) di frame `world` **ditambah** `LocalGroundGrid` (`40 x 15 m = 600 m`) yang ditempelkan pada frame dinamis **`vehicle_ground`** (`x, y, z = 0`), sehingga garis tanah tidak pernah habis ke mana pun pesawat terbang.
3. **Classic Ghost (`Alpha: 0.6`) di RViz2 — Bukan di Gazebo:**
   - Di Gazebo Harmonic (`ogre2`), material transparan tanpa shader script menyebabkan exception `Fixed Function pipeline`. Efek transparan Classic Ghost dirender murni di RViz2 (`Alpha: 0.6`), sementara model `vtail_classic` di Gazebo tetap memakai material solid merah PBR (`alpha = 1`).
4. **Kamera Kejar Gazebo Harmonic (`/gui/track` dengan `pgain = 1.0`):**
   - Service `/gui/follow` sudah *deprecated* di Gazebo Harmonic `8`. Node [`vtail_gz_sync_node.cpp`](../ros2_ws/src/vtail_fuzzypid_control/src/vtail_gz_sync_node.cpp) mem-publish pesan `gz::msgs::CameraTrack` ke **`/gui/track`** (`follow_pgain = 1.0`, `track_pgain = 1.0`) agar kamera menempel rapat tanpa tertinggal oleh pesawat berkecepatan `40–50 m/s`.

---

## 5. Perintah Uji & Inspeksi ROS 2 di Terminal

```bash
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash

# 1. Uji tampilan statis + slider engsel di RViz2 (tanpa Gazebo)
ros2 launch vtail_description display_rviz.launch.py

# 2. Jalankan full closed-loop demo (RViz2 + Gazebo + Plotter)
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=demo_all

# 3. Pantau laju TF & grafik angka live di terminal lain
ros2 topic hz /tf /joint_states /vtail/pose
ros2 topic echo /resp/fuzzy_pitch_deg
```

Lanjut ke **[Bagian 3 — Kontrol Manual Remote RC USB, Keyboard & Mode Wind Tunnel](03_KONTROL_RC_KEYBOARD_DAN_GAZEBO.md)**.
