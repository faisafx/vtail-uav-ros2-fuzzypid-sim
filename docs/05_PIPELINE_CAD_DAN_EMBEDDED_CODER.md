# Bagian 5 — Pipeline CAD SolidWorks → URDF/SDF & Mengganti Kontroler/Airframe Sendiri

Tutorial ini menjelaskan bagaimana repositori ini dapat dimodifikasi untuk **airframe pesawat/roket Anda sendiri** maupun mengganti algoritma kontroler di loop `250 Hz`.

---

## 1. Alur Ekspor CAD SolidWorks → STL REP-103 Berengsel

File CAD default biasanya masih dalam **milimeter (`mm`)** dengan sumbu CAD (misalnya hidung pesawat di `X_sw = 0` ke arah `-X` atau `+X` tertentu), sehingga jika langsung dimasukkan ke RViz2/Gazebo ukurannya akan tampak `1000x` terlalu besar atau terbalik.

### Tahap A — Ekspor STL Biner dari SolidWorks (`scripts/export_cad_stls_sw.py`)
Skrip [`scripts/export_cad_stls_sw.py`](../scripts/export_cad_stls_sw.py) mengekspor 14 komponen `.SLDPRT` dari `cad_source/parts/` ke STL biner `mm` (`DontTranslateToPositive = True` agar koordinat perakitan tetap utuh).

### Tahap B — Konversi Koordinat ke ROS REP-103 (`scripts/convert_stls_to_ros.py`)
Skrip [`scripts/convert_stls_to_ros.py`](../scripts/convert_stls_to_ros.py) mengubah STL mentah menjadi **5 mesh artikulasi berengsel** (`meshes/ros/*.stl`):

1. **Rotasi Ortogonal (`det = +1`):**
   ```text
   X_ros = -(X_sw - x_ref_mm) * 0.001   # +X Hidung maju, CG di X=0
   Y_ros = +Z_sw * 0.001                # +Y Sayap Kiri (Port)
   Z_ros = +Y_sw * 0.001                # +Z Atas (Up)
   ```
2. **Hitung Ulang Normal Segitiga:** Menggunakan *cross product* tangan kanan `(v1 - v0) × (v2 - v0)` supaya permukaan tidak gelap/tembus pandang di RViz2 dan Ogre2.
3. **Pusat Engsel Lokal:**
   - **Fuselage, Canopy, Sayap:** dipusatkan ke CG (`x_ref_mm = 470.0`).
   - **Ruddervator (`ruddervator_hinge.stl`):** dipusatkan tepat pada garis engselnya (`x_ref_mm = 1055.0`), lalu dipasang lewat joint URDF di `xyz="-0.585 0.0 0.0"` dengan rotasi dihedral `rpy="0.6981317 0 0"` (`+40°`) dan `rpy="2.4434610 0 0"` (`+140°`).
   - **Propeller (`propeller_pusher.stl`):** dipisahkan dari stator motor (`cx > 1148.5`) sehingga hanya baling-baling dan *spinner* yang berputar.

Lihat hasil verifikasi susunan STL pada gambar: [`docs/media/rviz_stl_assembly.png`](media/rviz_stl_assembly.png).

---

## 2. Cara Memodifikasi Dinamika Pesawat atau Mengganti Kontroler (`vtail_sim_core.hpp`)

Seluruh parameter aerodinamika dan pengendali berada di dua tempat terpisah yang mudah diganti:

1. **Parameter Fisika & Matriks Inersia ([`vtail_sim_core.hpp`](../ros2_ws/src/vtail_fuzzypid_control/include/vtail_fuzzypid_control/vtail_sim_core.hpp)):**
   - Bentang sayap `b = 1.40 m`, chord rata-rata `c_bar = 0.215 m`, massa `m = 2.15 kg`, inersia `Iyy = 0.135`, `Izz = 0.210`, serta sudut V-Tail `kCosG = cos(36°)`, `kSinG = sin(36°)`.
   - Dinamika aktuator diintegrasikan dengan *first-order lag + rate limit* (`step_actuator_250hz`), sedangkan plant diintegrasikan via **RK4 `250 Hz`** (`step_plant_rk4_250hz`).
2. **Kontroler Embedded C (`Pixhawk6C_FuzzyPID_VTail_Embed.c`) vs Pengendali Custom Anda:**
   - Node [`vtail_closedloop_node.cpp`](../ros2_ws/src/vtail_fuzzypid_control/src/vtail_closedloop_node.cpp) memanggil `Pixhawk6C_FuzzyPID_VTail_Embed_step()` sebanyak **5 sub-step × `4 ms` (`250 Hz`)** di dalam timer ROS `20 ms` (`50 Hz`).
   - Untuk menguji algoritma Anda sendiri (misalnya LQR, MPC, SMC, atau gain PID lain), Anda bisa mengganti kelas `ClassicPidVTailController` di `vtail_sim_core.hpp` atau menautkan kode C Embedded Coder baru ke `CMakeLists.txt`, lalu membandingkannya langsung secara visual terhadap Fuzzy-PID atau Classic PID!

---

## 3. Verifikasi & Continuous Integration (`ros2_ci.yml`)

Setiap perubahan yang di-push ke GitHub otomatis diuji oleh [`.github/workflows/ros2_ci.yml`](../.github/workflows/ros2_ci.yml):
1. Build penuh paket `vtail_description` dan `vtail_fuzzypid_control` (`colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`).
2. Validasi skema `xacro -> check_urdf` untuk model utama dan model ghost.
3. Pemeriksaan sintaks `python3 -m py_compile` dan `bash -n`.

Untuk menjalankan uji benchmark closed-loop lokal lengkap (`U-01..U-04`):

```bash
bash scripts/verify_ros2_closedloop.sh
```
