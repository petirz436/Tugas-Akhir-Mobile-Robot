# Proyek Mobile Robot AGV (`mybot`)

Simulasi dan sistem kendali Mobile Robot AGV berbasis **ROS Noetic** dan **Gazebo** di lingkungan gudang/industri (`10m x 20m` memanjang dengan pagar pengaman keliling), dilengkapi sensor **LiDAR 2D 360°**, mode **Manual (WASD)**, **Autonomous (LiDAR Obstacle Avoidance)**, serta dukungan **SLAM** dan **Navigation Stack (`move_base`)**.

---

## 1. Panduan untuk User (Umum)

### Gambaran Umum
`mybot` adalah robot beroda *differential drive* yang dirancang untuk bernavigasi di area kerja gudang. Robot dapat dikendalikan secara langsung oleh pengguna maupun berjalan secara otonom menghindari rintangan.

### Menjalankan Cepat (Quick Start — Full Autonomous Mapping)
Untuk membiarkan robot **mengeksplorasi & memetakan seluruh arena secara penuh otomatis**, otomatis menyimpan peta (`peta_arena.pgm/.yaml`), lalu **pulang ke posisi awal (*Return to Home*)**:

**Terminal 1 — Full Autonomous Mapping (Default: Cartographer SLAM + `move_base` + `frontier_explorer`):**
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
roslaunch mybot full_auto_mapping.launch
```
*(Jika ingin memakai `slam_gmapping` sebagai alternatif, jalankan: `roslaunch mybot full_auto_mapping.launch slam_engine:=gmapping`)*

**Terminal 2 (Opsional) — Manual Override (`teleop_wasd.py`):**
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
rosrun mybot teleop_wasd.py
```
*(Tekan `WASD`/`Spasi` kapan saja untuk mengambil alih manual; tekan `M` untuk melanjutkan eksplorasi otomatis.)*

**Terminal 3 (Opsional) — Pantau Status Eksplorasi:**
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
rostopic echo /exploration_status
```

---

### Menjalankan Cepat (Quick Start — Mode Terpisah Terminal 1 sampai 4)
Buka 4 terminal terpisah (sertakan reset IP lokal jika sebelumnya muncul error `Unable to contact my own server`):

**Terminal 1 — Jalankan Simulasi Gazebo + Mode Otonom:**
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
unset ROS_IP && export ROS_HOSTNAME=localhost && export ROS_MASTER_URI=http://localhost:11311
roslaunch mybot auto_manual.launch
```

**Terminal 2 — Jalankan Kontrol Manual (WASD) & Pengalih Mode (`M`):**
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
unset ROS_IP && export ROS_HOSTNAME=localhost && export ROS_MASTER_URI=http://localhost:11311
rosrun mybot teleop_wasd.py
```

**Terminal 3 — Jalankan SLAM (Pemetaan) + Visualisasi RViz:**
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
unset ROS_IP && export ROS_HOSTNAME=localhost && export ROS_MASTER_URI=http://localhost:11311
roslaunch mybot slam.launch
```
*(Jika peta sudah dibuat dan ingin navigasi titik tujuan via `move_base`, ganti dengan `roslaunch mybot navigation.launch`.)*

**Terminal 4 — Monitoring Mode Robot / Simpan Peta SLAM:**
- Untuk memantau status mode aktif (`AUTO` / `MANUAL`) secara *real-time*:
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
unset ROS_IP && export ROS_HOSTNAME=localhost && export ROS_MASTER_URI=http://localhost:11311
rostopic echo /robot_mode
```
- Atau untuk menyimpan peta hasil SLAM dari Terminal 3:
```bash
cd /home/fathir/proyek_mobile_robot
source devel/setup.bash
unset ROS_IP && export ROS_HOSTNAME=localhost && export ROS_MASTER_URI=http://localhost:11311
rosrun map_server map_saver -f /home/fathir/proyek_mobile_robot/src/mybot/maps/peta_arena
```

---

## 2. Panduan untuk Operator

### Kontrol Mode Manual & Autonomous
Di Terminal 2 (`teleop_wasd.py`), operator dapat mengendalikan robot dan berpindah mode kapan saja:

| Tombol | Fungsi | Keterangan |
| :--- | :--- | :--- |
| **`W`** | Maju | Otomatis masuk ke mode `MANUAL` |
| **`S`** | Mundur | Otomatis masuk ke mode `MANUAL` |
| **`A`** | Belok Kiri | Otomatis masuk ke mode `MANUAL` |
| **`D`** | Belok Kanan | Otomatis masuk ke mode `MANUAL` |
| **`Spasi` / `X`** | **BERHENTI (Emergency Stop)** | Menghentikan robot seketika (`MANUAL`) |
| **`M`** | **Toggle Mode (`MANUAL` ↔ `AUTO`)** | Menyerahkan/mengambil alih kendali otonom |
| **`E` / `Q`** | Naik / Turun Kecepatan | Mengatur kecepatan linear & angular |
| **`Ctrl + C`** | Keluar | Menghentikan robot dan menutup node teleop |

### Prosedur Keselamatan Operasi
1. Pastikan jendela terminal `teleop_wasd.py` aktif (terklik) sebelum menekan tombol.
2. Menekan tombol gerak (`W/A/S/D`) atau `Spasi/X` saat robot dalam mode `AUTO` akan langsung memindahkan robot ke mode `MANUAL` (*manual override*).
3. Tekan `M` kembali jika ingin robot melanjutkan patroli otonom (`AUTO`).

---

## 3. Panduan untuk Teknisi

### Spesifikasi Simulasi Robot & Arena
- **Kinematika:** Differential Drive (`wheelSeparation = 0.495 m`, `wheelDiameter = 0.15 m`, `wheelTorque = 40 Nm`)
- **Sensor Utama:** LiDAR 2D 360° (`360 samples`, jarak `0.20 m – 12.0 m`, `20 Hz`, topik `/scan`, frame `laser_link`)
- **Dimensi Arena:** `10 m x 20 m` (gabungan memanjang `work_arena` `Y=0..10m` dan `work_arena_2` `Y=10..20m`)
- **Pagar Pengaman:** Pagar keliling `perimeter_fence` setinggi `1.20 m` di sekeliling batas `X=[0, 10]`, `Y=[0, 20]`
- **Posisi Spawn Awal:** `x = 4.5`, `y = 8.75`, `z = 0.05`

### Kalibrasi & Troubleshooting Umum
1. **Model 3D Arena tidak muncul di Gazebo:**
   Pastikan `GAZEBO_MODEL_PATH` menyertakan folder `src` workspace (sudah diatur otomatis di `gazebo.launch`).
2. **Error IDE WebSocket `close code 1009`:**
   Jangan membuka file peta berukuran besar seperti `src/mybot/maps/peta_arena.pgm` (`~46 MB`) di tab aktif editor saat memulai sesi chat AI.
3. **Peta SLAM (`peta_arena.pgm`) perlu diperbarui:**
   Karena arena telah diperpanjang menjadi `10m x 20m` dan rintangan forklift/kotak hitam telah dibersihkan, jalankan ulang SLAM sebelum memakai `navigation.launch`:
   ```bash
   roslaunch mybot gazebo.launch
   roslaunch mybot slam.launch
   # Setelah selesai memetakan:
   rosrun map_server map_saver -f /home/fathir/proyek_mobile_robot/src/mybot/maps/peta_arena
   ```

---

## 4. Panduan untuk Engineer

### Algoritma yang Digunakan (Sesuai Materi Presentasi UAS)
1. **Kinematika *Differential Drive* (`mybot`):** Jarak antar roda `0.495 m`, diameter roda `0.15 m`, radius aman `0.38 m`, dengan LiDAR 2D 360° (`720 samples`, `0.20–12.0 m`, `20 Hz`) dan odometri (`30 Hz`).
2. **Google Cartographer 2D SLAM (`mybot_cartographer.lua`):**
   - *Local SLAM:* *Online Correlative Scan Matching* membentuk *submap* lokal.
   - *Global SLAM:* *Pose Graph Loop Closure* setiap `35` node (`min_score = 0.65`) untuk mengoreksi *drift* dan menerbitkan `/map` (`0.05 m/sel`).
3. **Costmap 2D & *Inflation Layer* (`costmap_common_params.yaml`):** Menginflasi rintangan pada `robot_radius = 0.38 m`, `inflation_radius = 0.48 m`, dan `cost_scaling_factor = 6.0`.
4. **Frontier-Based Exploration (`frontier_explorer.py`):** Deteksi batas *Free–Unknown/Uncertain*, *Euclidean Distance Transform* (`clearance ≥ 0.62 m`), *Active LiDAR Escape* (deteksi macet `7 detik`), mode pindah area `ALT-REGION`, *Auto-Save* peta, dan *Return to Home*.
5. **Navigasi Otonom (`AMCL` + `NavfnROS` + `DWA`):** Lokalisasi `500–2000` partikel, pencarian jalur terpendek *Global Planner*, dan *Dynamic Window Approach* (`240` sampel `(v, ω)`, `sim_time = 1.5 s`), plus *Manual Override* (`teleop_wasd.py`).

### Arsitektur Sistem & Topik ROS
- **Node Utama:**
  - `gazebo` + `differential_drive_controller` + `gazebo_ros_head_hokuyo_controller`
  - `robot_state_publisher` & `joint_state_publisher`
  - `autonomous_driver` (`scripts/autonomous_driver.py`): membaca `/scan` & `/robot_mode`, menerbitkan `/cmd_vel` saat mode `AUTO`.
  - `teleop_wasd` (`scripts/teleop_wasd.py`): menerbitkan `/robot_mode` (`"AUTO"`/`"MANUAL"`) dan `/cmd_vel` saat mode `MANUAL`.
  - `move_base` + `amcl` + `map_server` (`launch/navigation.launch`): navigasi berbasis peta dengan `DWAPlannerROS`.

### Topik ROS Penting
| Topik | Tipe Pesan | Deskripsi |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/Twist` | Perintah kecepatan linear & angular robot |
| `/scan` | `sensor_msgs/LaserScan` | Data LiDAR 2D 360° |
| `/odom` | `nav_msgs/Odometry` | Odometri robot |
| `/robot_mode` | `std_msgs/String` | Mode kendali aktif (`"AUTO"` atau `"MANUAL"`) |

### Struktur Direktori
```text
proyek_mobile_robot/
├── README.md                    # Dokumentasi lengkap (User, Operator, Teknisi, Engineer)
├── PROGRESSION.md               # Log progres & riwayat perubahan wajib untuk AI Agent
└── src/mybot/
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/                  # Parameter costmap, DWA, Cartographer, RViz
    ├── launch/
    │   ├── gazebo.launch        # Simulasi Gazebo + spawn mybot
    │   ├── auto_manual.launch   # Gazebo + autonomous_driver (mode AUTO/MANUAL)
    │   ├── slam.launch          # GMapping SLAM + RViz
    │   ├── cartographer_slam.launch
    │   └── navigation.launch    # AMCL + move_base + map_server
    ├── maps/                    # Peta hasil SLAM (.pgm & .yaml)
    ├── meshes/
    │   ├── arena/               # Mesh STL arena (forklift & structures sudah dibersihkan)
    │   └── robot/               # Mesh STL robot
    ├── scripts/
    │   ├── autonomous_driver.py # Node patroli & penghindar rintangan otonom
    │   └── teleop_wasd.py       # Node teleop manual WASD + toggle mode M
    ├── urdf/
    │   ├── robot.xacro          # Deskripsi kinematika & fisik robot
    │   └── robot.gazebo         # Plugin diff_drive & LiDAR Gazebo
    └── worlds/
        └── ruangan.world        # World 10m x 20m (2 arena memanjang + pagar keliling)
```

### Build Workspace
```bash
cd /home/fathir/proyek_mobile_robot
catkin_make
source devel/setup.bash
```

