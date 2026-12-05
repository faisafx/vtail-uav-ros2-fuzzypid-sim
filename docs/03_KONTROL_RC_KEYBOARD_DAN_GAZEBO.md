# Bagian 3 — Kontrol Manual Remote RC USB, Keyboard & Mode Wind Tunnel

Panduan ini membahas cara menerbangkan simulator V-Tail secara langsung memakai **keyboard**, **slider virtual**, atau **remote RC fisik (USB HID Joystick)** melalui aplikasi [`RC_Keyboard_Controller_ROS2.py`](../RC_Keyboard_Controller_ROS2.py).

---

## 1. Menjalankan Mode Kontrol RC & Keyboard

### Dari Windows (1 Klik)
Klik ganda **[`Jalankan_ROS2_RViz_Gazebo.bat`](../Jalankan_ROS2_RViz_Gazebo.bat)** — skrip ini otomatis:
1. Membuka jendela **Remote RC & Keyboard Controller** di Windows (`Python Tkinter + pygame`).
2. Menyalakan stack ROS 2 di WSL2 dalam mode default `scenario:=rc_udp` (RViz2 + Gazebo Harmonic + Plotter).

### Dari Terminal Linux / Native Ubuntu
Jika menggunakan Ubuntu asli (bukan Windows host), jalankan controller di terminal terpisah sambil menjalankan ROS 2:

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

## 2. Peta Tombol Keyboard & Slider

Pastikan jendela **Remote RC & Keyboard** dalam keadaan fokus (*klik sekali jendelanya*), lalu gunakan tombol berikut:

| Tombol / Kontrol | Aksi | Rentang / Efek |
| :--- | :--- | :--- |
| **`W` / `S`** *(atau Panah Atas/Bawah)* | **Pitch Up / Down** | `±20.0°` (otomatis pindah ke mode Manual) |
| **`Q` / `E`** | **Yaw Ruddervator Kiri / Kanan** | `±25.0°` |
| **`A` / `D`** *(atau Panah Kiri/Kanan)* | **Roll Bank-to-Turn** | `±35.0°` (pesawat miring & berbelok mulus di 3D) |
| **`R` / `F`** *(atau tombol `30/40/50 m/s`)* | **Airspeed $V_a$** | `28.0–52.0 m/s` (amati perubahan gain `Kp/Ki` akibat *V0/Va scheduling*) |
| **Tahan `G`** | **Wind Gust Injection** | Gangguan hembusan angin pitch `+0.35` (memunculkan panah cyan di RViz2) |
| **`T`** (*Wind Tunnel Bench*) | **Pesawat Diam di Udara** | Mengunci posisi XYZ di udara depan kamera agar defleksi sirip V-Tail sangat jelas terlihat |
| **`M`** | **Pindah Mode Terbang** | Beralih cepat antara `Manual RC/Keyboard` ↔ `Auto Demo U-01..U-04` |
| **`Space`** / **`C`** | **Netral Stik** / **Reset Posisi** | Menetralkan seluruh input / mengembalikan pesawat ke awal runway |

---

## 3. Menghubungkan Remote RC Fisik via USB (EdgeTX / RadioMaster / FlySky)

WSL2 secara bawaan memblokir perangkat USB HID Joystick Windows agar tidak langsung muncul di Linux `/dev/input`. Dengan **arsitektur Windows-side USB HID → UDP WSL2**, remote RC dapat langsung terbaca tanpa `usbipd` yang rentan putus:

1. Nyalakan remote RC Anda (RadioMaster / EdgeTX / FlySky / Taranis) lalu colok kabel USB-C/USB dan pilih **USB Joystick (HID)**.
2. Pada aplikasi `RC_Keyboard_Controller_ROS2.py`, klik tombol **`Scan USB RC`** dan pastikan **`Aktifkan Stik USB`** tercentang.
3. Pemetaan kanal default (Mode 2 standar HID `pygame.joystick` dengan deadband `0.04`):
   - **Axis 0:** Roll / Aileron (`±35°`)
   - **Axis 1:** Pitch / Elevator (`±20°`, centang **Invert Pitch** bila terbalik)
   - **Axis 2:** Throttle → memetakan kecepatan udara $V_a$ (`28–52 m/s`)
   - **Axis 3:** Yaw / Rudder (`±25°`)

---

## 4. Arsitektur Protokol UDP `14565` (Windows ↔ WSL2)

```text
[Windows RC_Keyboard_Controller_ROS2.py]  ──(UDP CMD @ 25 Hz)──► [WSL2 vtail_closedloop_node :14565]
[Windows RC_Keyboard_Controller_ROS2.py]  ◄─(UDP TEL @ 50 Hz)─── [WSL2 vtail_closedloop_node :14565]
```

- **Format Paket `CMD`:**
  `CMD <mode_auto> <pitch_deg> <yaw_deg> <roll_deg> <va_mps> <gust> <bench_hold> <reset_flag>`
- **Format Paket `TEL`:**
  `TEL <fz_pitch> <fz_yaw> <fz_roll> <cl_pitch> <cl_yaw> <rv_l_deg> <rv_r_deg> <kp> <ki> <kd> <va> <mode_auto> <bench_hold>|<phase_label>`
- **Tips Penting WSL2 NAT:** Controller otomatis mendeteksi IP interface `eth0` WSL (`wsl -d ArduPilotUbuntu -e hostname -I`) dan menonaktifkan error Winsock `WSAECONNRESET` (`SIO_UDP_CONNRESET`) jika Windows mulai mengirim sebelum node ROS 2 selesai booting.

---

## 5. Alternatif Kontrol CLI via `ros2 param set` (Tanpa GUI RC)

```bash
ros2 launch vtail_fuzzypid_control vtail_rviz_gazebo.launch.py scenario:=interactive
ros2 param set /vtail_closedloop_node bench_hold true
ros2 param set /vtail_closedloop_node cmd_pitch_deg 12.0
ros2 param set /vtail_closedloop_node cmd_yaw_deg 15.0
ros2 param set /vtail_closedloop_node airspeed_ms 50.0
```

Lanjut ke **[Bagian 4 — Visualisasi Real-Time ArduPlane SITL & Mission Planner di ROS 2](04_INTEGRASI_ARDUPILOT_SITL_MISSION_PLANNER.md)**.
