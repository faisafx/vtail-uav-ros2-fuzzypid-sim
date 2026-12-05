# Bagian 4 — Visualisasi Real-Time ArduPlane SITL & Mission Planner di ROS 2

Jika biasanya di **Mission Planner** Anda hanya melihat titik pesawat 2D di peta satelit dan HUD instrumen, mode `scenario:=sitl_mavlink` menyulap **RViz2 dan Gazebo Harmonic menjadi *3D Digital Twin* real-time (`30–50 Hz`)** tanpa mengubah cara Anda memakai Mission Planner maupun Remote RC.

---

## 1. Arsitektur Multi-Port Paralel MAVLink (`5760`, `5762`, `5763`, `14550`)

Binary SITL ArduPlane membuka **tiga port serial TCP MAVLink2 sekaligus**, sehingga ketiga aplikasi tidak pernah saling berebut koneksi:

```text
ArduPlane SITL (--model plane-vtail:vtail_racing_30_50.json)
 ├── SERIAL0 (TCP 5760) ◄──► sitl_mp_udp14550_relay.py ◄──► Mission Planner (AutoConnect UDP 14550)
 ├── SERIAL1 (TCP 5762) ◄──► Remote_RC_Keyboard_SITL.py (Kendali stik / keyboard / mode FBWA/AUTO)
 └── SERIAL2 (TCP 5763) ───► vtail_mavlink_bridge.py ───► RViz2 + Gazebo Harmonic + Live Plotter
```

> Jika Anda menggunakan SITL bawaan GUI Mission Planner di Windows (bukan ArduPlane WSL), arahkan output MAVLink dari Mission Planner (**`Ctrl+F` → `Mavlink`**) ke **`<WSL_IP>:14555` (UDP)** — node `vtail_mavlink_bridge.py` otomatis akan mendengarkan di **`udpin:0.0.0.0:14555`**.

---

## 2. Menjalankan Semua Jendela Sekaligus (1 Klik)

Klik ganda **[`Jalankan_SITL_MissionPlanner_dan_ROS2.bat`](../Jalankan_SITL_MissionPlanner_dan_ROS2.bat)** (pada setup dengan distro WSL `ArduPilotUbuntu` dan `/root/ardupilot`):

1. Membuka **Mission Planner** ke layar depan dan menghubungkannya otomatis ke `UDP 14550` lewat [`scripts/sitl_mp_udp14550_relay.py`](../scripts/sitl_mp_udp14550_relay.py).
2. Membuka **Remote RC Keyboard SITL** (jika tersedia di `C:\SKRIPSIKUUU\Remote_RC_Keyboard_SITL.py` pada port `5762`).
3. Menjalankan `launch_sitl_and_ros2.sh`: bila port `5760` belum menyala, otomatis menjalankan SITL `arduplane` + `SERIAL2_PROTOCOL=2`; lalu membuka **RViz2 + Gazebo Harmonic + Plotter** dengan `scenario:=sitl_mavlink`.

Atau secara manual dari terminal ROS 2 (jika SITL sudah berjalan lebih dulu):

```bash
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=sitl_mavlink
```

---

## 3. Membedah Jembatan MAVLink → ROS 2 (`vtail_mavlink_bridge.py`)

Node [`vtail_mavlink_bridge.py`](../ros2_ws/src/vtail_fuzzypid_control/src/vtail_mavlink_bridge.py) mengerjakan empat tugas konversi real-time pada `50 Hz`:

1. **Sinkronisasi Laju Stream MAVLink (`30 Hz`):**
   Mengirim `MAV_CMD_SET_MESSAGE_INTERVAL` untuk `ATTITUDE`, `LOCAL_POSITION_NED`, `GLOBAL_POSITION_INT`, `SERVO_OUTPUT_RAW`, dan `VFR_HUD`, plus `MAV_DATA_STREAM_ALL`. Ini krusial karena laju *default* Mission Planner sering terlalu lambat (`2–4 Hz`).
2. **Konversi Ortogonal Koordinat `NED/FRD → ENU/FLU` ($\det = +1$):**
   ArduPilot memakai **NED** (`+X` North, `+Y` East, `+Z` Down) dan bodi **FRD** (`+x` Nose, `+y` Right, `+z` Down), sedangkan ROS 2 / Gazebo memakai **ENU** (`+X` East, `+Y` North, `+Z` Up) dan bodi **FLU** (`+x` Nose, `+y` Left, `+z` Up):
   - Posisi: `x_enu = y_ned`, `y_enu = x_ned`, `z_enu = -z_ned` *(plus fallback dari `GLOBAL_POSITION_INT` bila `LOCAL_POSITION_NED` belum masuk)*.
   - Orientasi: $\mathbf{R}_{\text{ENU}\leftarrow\text{FLU}} = \mathbf{P}_{\text{ENU}\leftarrow\text{NED}} \, \mathbf{R}_{\text{NED}\leftarrow\text{FRD}} \, \mathbf{C}_{\text{FRD}\leftarrow\text{FLU}}$ lalu dikonversi ke quaternion unit `(x, y, z, w)`.
3. **Pemetaan PWM Servo V-Tail (`SERVO2_RAW` & `SERVO4_RAW`):**
   Sinyal `1000–2000 µs` dinormalisasi ke `[-1, +1]` lalu dikalikan sudut defleksi maks (`25°`) dengan parameter `servo2_sign:=1.0` dan `servo4_sign:=-1.0`, menggerakkan sirip biru V-Tail di RViz2 dan Gazebo persis seperti kenyataan; sementara `SERVO3_RAW` memutar baling-baling.
4. **Penyesuaian Dunia `24 km` & Runway Utara:**
   Karena home ArduPlane (`--home ...,0`) menghadap **Utara (`0°` = `+Y_enu`)**, file [`worlds/vtail_runway.sdf`](../ros2_ws/src/vtail_description/worlds/vtail_runway.sdf) memiliki terrain `24000 x 24000 m` dan landasan berarah Utara (`runway_north`), serta parameter `hide_classic:=true` pada `vtail_gz_sync_node` menyembunyikan model pembanding merah saat mode SITL aktif.

---

## 4. Uji Otomatis Terukur (`scripts/verify_sitl_to_ros2.sh`)

```bash
bash scripts/verify_sitl_to_ros2.sh
```
Skrip ini memicu **TAKEOFF + FBWA banked climb** lewat `TCP 5760`, lalu membuktikan `vtail_mavlink_bridge.py` tersambung paralel di **`TCP 5763`**, memverifikasi `/vtail/pose`, `/joint_states`, dan `/resp/phase`, serta mengambil tangkapan layar `/gui/screenshot` di Gazebo.

Lanjut ke **[Bagian 5 — Pipeline CAD SolidWorks → URDF/SDF & Ganti Kontroler Sendiri](05_PIPELINE_CAD_DAN_EMBEDDED_CODER.md)**.
