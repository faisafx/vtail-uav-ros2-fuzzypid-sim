# Bagian 1 — Setup Lengkap WSL2/Ubuntu, WSLg OpenGL, ROS 2 Humble & Gazebo Harmonic

Panduan ini menjelaskan instalasi bersih dari nol hingga workspace ROS 2 siap dijalankan di **Windows 11 + WSL2 (`Ubuntu 22.04 LTS`)** maupun **Native Ubuntu 22.04**.

---

## 1. Prasyarat Sistem

| Komponen | Versi Disarankan | Keterangan |
| :--- | :--- | :--- |
| **OS Host** | Windows 11 (`WSL2` + `WSLg` aktif) atau Ubuntu `22.04 LTS` | WSL2 harus sudah mendukung GUI Linux (*WSLg*) |
| **ROS 2** | **Humble Hawksbill** | Paket `ros-humble-desktop` + `ros-humble-ros-gzharmonic` |
| **Simulator 3D** | **Gazebo Harmonic (`gz-sim 8`)** | Jangan memakai Gazebo Fortress (`ign-gazebo6`) agar plugin `CameraTrack` & `JointPositionController` sesuai |
| **Python Windows** *(opsional untuk GUI RC/SITL)* | Python `3.10+` | Library: `pygame`, `pymavlink`, `pyserial`, `numpy`, `pillow` |

---

## 2. Langkah Setup WSL2 & Verifikasi Akselerasi GPU (`WSLg`)

Di PowerShell Windows:

```powershell
# 1. Pastikan distro Ubuntu 22.04 berjalan di WSL2
wsl --list --verbose

# 2. Masuk ke Ubuntu WSL
wsl -d Ubuntu
```

Di dalam terminal Ubuntu (`WSL`), instal paket grafis utilitas dan pastikan **Direct Rendering (`D3D12` / GPU)** aktif agar Gazebo Ogre2 & RViz2 tidak patah-patah:

```bash
sudo apt update && sudo apt install -y mesa-utils
glxinfo -B | grep -E "OpenGL renderer|direct rendering|OpenGL version"
```

Keluaran yang sehat:
```text
direct rendering: Yes
OpenGL renderer string: D3D12 (Intel(R) UHD Graphics / NVIDIA ...)
OpenGL version string: 4.1 (Compatibility Profile) ...
```

> **Catatan Penting WSLg:** Saat menjalankan `rviz2` dan `gz sim`, selalu ekspor `QT_QPA_PLATFORM=xcb` agar jendela Qt berjalan stabil lewat lapisan XWayland WSLg dan bebas glitch *compositor*.

---

## 3. Instalasi Otomatis ROS 2 Humble + Gazebo Harmonic (`scripts/install_ros2_gz_wsl.sh`)

Skrip [`scripts/install_ros2_gz_wsl.sh`](../scripts/install_ros2_gz_wsl.sh) sudah menyiapkan langkah instalasi lengkap beserta *keyring* resmi ROS 2 & OSRF Gazebo.

> **Penting jika menyalin repo di Windows (`/mnt/c/...`):** File `.sh` yang diedit di Windows dapat membawa akhiran baris CRLF (`\r\n`). Selalu bersihkan dengan `sed -i 's/\r$//'` sebelum mengeksekusi.

```bash
# Dari terminal Ubuntu WSL:
cd /mnt/c/path/ke/repo
sed -i 's/\r$//' scripts/*.sh
sudo bash scripts/install_ros2_gz_wsl.sh
```

**Kenapa memakai `http://packages.ros.org/ros2/ubuntu` di skrip?**  
Di beberapa jaringan kampus/proxy, server `https://packages.ros.org` dapat gagal verifikasi sertifikat SAN. Menggunakan `http://` yang tetap diverifikasi GPG *keyring* `ros-archive-keyring.gpg` jauh lebih andal.

Verifikasi hasil instalasi:

```bash
source /opt/ros/humble/setup.bash
which ros2 rviz2 gz colcon
gz sim --versions
```

---

## 4. Setup Workspace `colcon build` & Python Dependencies

### A. Di sisi Ubuntu / WSL2

Disarankan membuat workspace build terpisah di filesystem Linux (`~/vtail_ros2_ws`) dengan *symlink* ke folder `ros2_ws/src` agar kecepatan kompilasi C++ jauh lebih cepat dibanding kompilasi langsung di `/mnt/c/`:

```bash
mkdir -p ~/vtail_ros2_ws
ln -sfn /mnt/c/path/ke/repo/ros2_ws/src ~/vtail_ros2_ws/src
cd ~/vtail_ros2_ws

# Jangan aktifkan `set -u` saat source setup.bash (karena AMENT_* bisa unbound)
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Jika menggunakan **Mode Live SITL + Mission Planner**, pasang `pymavlink` di Python Ubuntu WSL:

```bash
pip3 install pymavlink pyserial
```

### B. Di sisi Windows *(untuk Remote RC GUI & Mission Planner Relay)*

```powershell
pip install pygame pymavlink pyserial matplotlib pandas
```

---

## 5. Checklist Uji Cepat Setelah Instalasi

Jalankan dua perintah singkat berikut di Ubuntu WSL untuk memastikan package ROS 2 terbaca dan file URDF Xacro tervalidasi:

```bash
source /opt/ros/humble/setup.bash
source ~/vtail_ros2_ws/install/setup.bash

ros2 pkg list | grep vtail
xacro $(ros2 pkg prefix vtail_description)/share/vtail_description/urdf/vtail_uav.urdf.xacro > /tmp/check_vtail.urdf
check_urdf /tmp/check_vtail.urdf
```

Lanjut ke **[Bagian 2 — Memahami Alur Kerja ROS 2 & Konfigurasi RViz2 UAV](02_ALUR_SIMULASI_ROS2_RVIZ2.md)**.
