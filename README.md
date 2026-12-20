# Perancangan Sistem Pemetaan dan Navigasi Otonom pada Robot AGV Menggunakan Algoritma Cartographer SLAM

Simulasi sistem pemetaan 2D (*SLAM*), eksplorasi otonom (*frontier exploration*), dan navigasi bebas tabrakan pada robot **AGV (*Automated Guided Vehicle*) *differential drive*** (`mybot`) berbasis **ROS Noetic**, **Gazebo**, dan **RViz** di lingkungan gudang memanjang (`10 m × 20 m`).

---

## Fitur Utama

- **Pemetaan 2D Real-Time (`Google Cartographer SLAM`):** Membangun *Occupancy Grid Map* (`0.05 m/sel`) menggunakan *Local SLAM Submap* dan *Global SLAM Pose Graph Loop Closure* untuk meminimalkan *drift* pada lintasan panjang.
- **Eksplorasi Otonom Penuh (`frontier_explorer.py`):** Mendeteksi batas area *Free–Unknown*, menarik target ke titik ruang bebas aman (*Euclidean Distance Transform*), melakukan pemulihan aktif saat macet (*Active LiDAR Escape* + mode pindah area `ALT-REGION`), menyimpan peta otomatis (`map_saver`), lalu kembali ke posisi awal (*Return to Home*).
- **Navigasi Otonom Berbasis Peta (`AMCL` + `move_base`):** Lokalisasi partikel (`500–2000` partikel), pencarian rute terpendek (*Global Planner `NavfnROS`*), dan pengendalian kecepatan bebas tabrakan (*Dynamic Window Approach / DWA*).
- **Kontrol Hibrida (`AUTO ↔ MANUAL`):** Dukungan *Manual Override* melalui keyboard (`teleop_wasd.py`) untuk pengambilalihan kendali kapan saja.

---

## Flowchart Sistem & Alur Algoritma

```mermaid
flowchart TD
    A["Inisialisasi Gazebo & Robot AGV mybot\nLiDAR 360° (/scan, 720 ray, 20Hz) & Odometri (/odom, 30Hz)"] --> B{"Mode Operasi\n(/robot_mode)"}

    B -- "MANUAL (teleop_wasd.py)" --> M1["Input Keyboard (W/A/S/D/Spasi)\nKirim /cmd_vel Langsung ke Roda"]

    B -- "AUTO — Tahap 1: Pemetaan Otonom" --> C1["Cartographer 2D SLAM\n1. Online Correlative Scan Matching -> Submap\n2. Pose Graph Loop Closure (tiap 35 node)\n3. Terbitkan TF map->odom & /map (0.05 m/sel)"]
    C1 --> C2["Frontier Explorer (/map)\n1. Klasifikasi Free, Uncertain, Unknown, Occupied\n2. Hitung Distance Transform (EDT)\n3. Klasterisasi Frontier & Tarik ke Titik Aman (clr >= 0.62 m)"]
    C2 --> C3{"Ada Frontier\nTersedia?"}
    C3 -- "Ya" --> C4["Pilih Target Frontier Skor Terbaik\nKirim Goal ke move_base (Global Planner + DWA)"]
    C4 --> C5{"Pantau Eksekusi\n(Tiap 7 detik)"}
    C5 -- "Tercapai (SUCCEEDED)" --> C1
    C5 -- "Macet / Gagal / Timeout" --> C6["Active Escape & Recovery:\n1. Cancel Goal & Clear Costmaps\n2. Mundur & Putar ke Sisi Terlapang (/scan)\n3. Blacklist Target (r=1.5m) & Aktifkan ALT-REGION"]
    C6 --> C1
    C3 -- "Tidak Ada" --> C7{"Blacklist Pernah\nDireset (< 1x)?"}
    C7 -- "Belum" --> C8["Reset Blacklist Sekali\nCek Ulang Frontier dari Posisi Baru"]
    C8 --> C1
    C7 -- "Sudah" --> C9["1. Auto-Save Peta (map_saver -> peta_arena)\n2. Return to Home (Kembali ke Posisi Awal)\n3. Status: MAPPING_DONE"]

    B -- "AUTO — Tahap 2: Navigasi Peta" --> N1["Load peta_arena.yaml (map_server)\n& Lokalisasi Partikel AMCL (500–2000 partikel)"]
    N1 --> N2["Terima Target Tujuan (2D Nav Goal / Waypoint)"]
    N2 --> N3["Global Planner (NavfnROS)\nHitung Jalur Terpendek di Global Costmap"]
    N3 --> N4["DWA Local Planner (20Hz)\nSampel 240 (v, w) -> Simulasi 1.5s -> Pilih G(v, w) Optimal"]
    N4 --> N5{"Robot Sampai\ndi Goal?"}
    N5 -- "Belum" --> N4
    N5 -- "Ya" --> N6["Robot Berhenti Aman di Tujuan\nSiap Menerima Goal Berikutnya"]
```

---

## Ringkasan Algoritma yang Digunakan

1. **Kinematika *Differential Drive* (`mybot`):**
   Jarak antar roda $L = 0.495\text{ m}$, diameter roda $d = 0.15\text{ m}$, radius bodi aman $R = 0.38\text{ m}$, dilengkapi LiDAR 2D 360° (`720 samples`, `0.20–12.0 m`, `20 Hz`) dan *wheel odometry* (`30 Hz`).
2. **Google Cartographer 2D SLAM (`mybot_cartographer.lua`):**
   - *Local SLAM:* *Online Correlative Scan Matching* membentuk *submap* lokal.
   - *Global SLAM:* *Pose Graph Loop Closure* setiap `35` node (`min_score = 0.65`, `global_localization_min_score = 0.70`) untuk meluruskan peta dan menerbitkan `/map` (`0.05 m/sel`).
3. **Costmap 2D & *Inflation Layer* (`costmap_common_params.yaml`):**
   Menginflasi rintangan dengan `robot_radius = 0.38 m`, `inflation_radius = 0.48 m`, dan `cost_scaling_factor = 6.0`.
4. **Frontier-Based Exploration (`frontier_explorer.py`):**
   Deteksi batas *Free–Unknown/Uncertain*, *Euclidean Distance Transform* (`clearance ≥ 0.62 m`), *Active LiDAR Escape* (deteksi macet `7 detik`), mode pindah area `ALT-REGION`, *Auto-Save* peta, dan *Return to Home*.
5. **Navigasi Otonom (`AMCL` + `NavfnROS` + `DWA`):**
   Lokalisasi `500–2000` partikel, pencarian jalur terpendek *Global Planner*, dan *Dynamic Window Approach* (`240` sampel `(v, ω)`, `sim_time = 1.5 s`), disertai *Manual Override* (`teleop_wasd.py`).

---

## Hasil Pemetaan & Plot Evaluasi

Peta 2D arena gudang (`10 m × 20 m`) berhasil dibangun secara otonom dengan resolusi `0.05 m/sel`, mencakup pagar keliling, forklift, rak trolley, tong, kios, serta tiga titik uji navigasi (**Start/Base `(2.0, 18.8)`**, **Waypoint 1 Pojok `(8.2, 1.6)`**, dan **Waypoint 2 Tengah `(5.0, 9.5)`**).

<p align="center">
  <img src="docs/images/plot_peta_arena.png" alt="Peta 2D Hasil SLAM dan Titik Waypoint" width="460"/>
</p>

---

## Dokumentasi & Video Simulasi

### Tahap 1 — Pemetaan Otonom (*Full Autonomous Mapping*)

| Tahap | Cuplikan Simulasi | Video Demo |
| :--- | :---: | :---: |
| **1. Awal Pemetaan** *(Start dari pojok kiri atas)* | ![Mapping Awal](docs/images/mapping_1_awal.png) | [Tonton `mapping_1.webm`](docs/videos/mapping_1.webm) |
| **2. Tengah Pemetaan** *(Eksplorasi setengah arena)* | ![Mapping Tengah](docs/images/mapping_2_tengah.png) | [Tonton `mapping_2.webm`](docs/videos/mapping_2.webm) |
| **3. Akhir Pemetaan** *(Auto-save & Return to Base)* | ![Mapping Akhir](docs/images/mapping_3_akhir_home.png) | [Tonton `mapping_3.webm`](docs/videos/mapping_3.webm) |

### Tahap 2 — Navigasi Otonom Multi-Waypoint (`navigation.launch`)

| Tahap | Cuplikan Simulasi | Video Demo |
| :--- | :---: | :---: |
| **1. Waypoint 1** *(Start → Pojok kanan bawah)* | ![Waypoint 1 Pojok](docs/images/waypoint_1_pojok.png) | [Tonton `waypoint_1.webm`](docs/videos/waypoint_1.webm) |
| **2. Waypoint 2** *(Pojok → Area tengah arena)* | ![Waypoint 2 Tengah](docs/images/waypoint_2_tengah.png) | [Tonton `waypoin_2.webm`](docs/videos/waypoin_2.webm) |
| **3. Waypoint 3** *(Tengah → Kembali ke Start)* | ![Waypoint 3 Kembali Start](docs/images/waypoint_3_kembali_start.png) | [Tonton `waypoint_3.webm`](docs/videos/waypoint_3.webm) |

---

## Cara Menjalankan Simulasi

### Prasyarat & Build Workspace
- **OS & Middleware:** Ubuntu 20.04 + ROS Noetic + Gazebo 11
- **Paket ROS:** `cartographer_ros`, `move_base`, `amcl`, `map_server`, `dwa_local_planner`, `gmapping`

```bash
cd /home/fathir/proyek_mobile_robot
catkin_make
source devel/setup.bash
```

### 1. Menjalankan *Full Autonomous Mapping* (Cartographer SLAM)
```bash
# Terminal 1: Gazebo + Cartographer SLAM + move_base + Frontier Explorer
roslaunch mybot full_auto_mapping.launch

# Terminal 2 (Opsional): Pantau status eksplorasi
rostopic echo /exploration_status

# Terminal 3 (Opsional): Kontrol Manual Override (WASD / tombol M untuk AUTO <-> MANUAL)
rosrun mybot teleop_wasd.py
```
*(Alternatif memakai GMapping: `roslaunch mybot full_auto_mapping.launch slam_engine:=gmapping`.)*

### 2. Menjalankan Navigasi Otonom Berbasis Peta (`navigation.launch`)
```bash
# Terminal 1: Simulasi Gazebo + spawn robot di pojok kiri atas (x=2.0, y=18.8)
roslaunch mybot gazebo.launch

# Terminal 2: map_server + AMCL + move_base + RViz
roslaunch mybot navigation.launch
```
Di RViz, klik **`2D Nav Goal`** pada titik tujuan untuk menjalankan perencanaan jalur terpendek dan penghindaran rintangan secara otomatis.

### 3. Kontrol Manual Operator (`teleop_wasd.py`)

| Tombol | Fungsi | Keterangan |
| :--- | :--- | :--- |
| **`W` / `S` / `A` / `D`** | Maju / Mundur / Belok Kiri / Kanan | Otomatis beralih ke mode `MANUAL` |
| **`Spasi` / `X`** | **Berhenti (Emergency Stop)** | Menghentikan robot seketika (`MANUAL`) |
| **`M`** | **Toggle Mode (`MANUAL` ↔ `AUTO`)** | Mengembalikan/mengambil alih kendali otonom |
| **`E` / `Q`** | Naik / Turun Kecepatan | Mengatur kecepatan linear & angular |

---

## Struktur Direktori

```text
proyek_mobile_robot/
├── README.md
├── docs/
│   ├── images/                  # Plot peta & screenshot hasil simulasi
│   └── videos/                  # Video demo pemetaan & navigasi waypoint (.webm)
└── src/mybot/
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/                  # Parameter Cartographer, costmap, DWA, & RViz
    ├── launch/
    │   ├── gazebo.launch
    │   ├── full_auto_mapping.launch
    │   ├── cartographer_slam.launch
    │   ├── slam.launch
    │   ├── auto_manual.launch
    │   └── navigation.launch
    ├── maps/                    # Peta hasil SLAM (peta_arena.pgm & peta_arena.yaml)
    ├── meshes/                  # Model 3D robot & arena
    ├── scripts/
    │   ├── frontier_explorer.py # Eksplorasi frontier + Active Escape + Auto-Save
    │   ├── autonomous_driver.py # Penghindar rintangan reaktif + Stuck Detector
    │   └── teleop_wasd.py       # Kontrol manual WASD + toggle mode M
    ├── urdf/
    │   ├── robot.xacro          # Deskripsi kinematika & fisik robot
    │   └── robot.gazebo         # Plugin differential drive & LiDAR 2D
    └── worlds/
        └── ruangan.world        # Lingkungan gudang 10 m x 20 m + pagar keliling
```
