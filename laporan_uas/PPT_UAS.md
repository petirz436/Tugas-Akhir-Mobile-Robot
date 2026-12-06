# Materi Presentasi UAS — Penjelasan Metode & Alur Algoritma

**Judul:**
**Perancangan Sistem Pemetaan dan Navigasi Otonom pada Robot AGV Menggunakan Algoritma Cartographer SLAM**

---

## Bagian 1 — Penjelasan Metode (Dari Awal Sampai Akhir)

Sistem ini terdiri atas **5 metode utama** yang saling terhubung dalam arsitektur ROS (*Robot Operating System*) untuk membawa robot AGV dari kondisi lingkungan belum dikenal (*unknown*) hingga mampu bernavigasi secara otonom:

### 1. Pemodelan Kinematika *Differential Drive* & Sensor (`mybot`)
- **Kinematika Robot:** AGV menggunakan penggerak *differential drive* dua roda utama (kiri dan kanan) serta dua *caster* penyeimbang depan-belakang, dengan jarak antar roda $L = 0.495\text{ m}$, diameter roda $d = 0.15\text{ m}$, dan radius bodi aman $R = 0.38\text{ m}$.
- Hubungan kecepatan roda kiri ($v_L$) dan roda kanan ($v_R$) terhadap kecepatan linear ($v$) dan kecepatan sudut ($\omega$) robot:
  $$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{L}$$
- Model gerak pada bidang 2D $(x, y, \theta)$:
  $$\begin{bmatrix} \dot{x} \\ \dot{y} \\ \dot{\theta} \end{bmatrix} = \begin{bmatrix} v \cos\theta \\ v \sin\theta \\ \omega \end{bmatrix}$$
- **Sensor & Odometri:**
  - **LiDAR 2D 360° (`/scan`):** Memindai sekeliling robot dengan `720` titik sampel per putaran, jarak `0.20 m – 12.0 m`, frekuensi `20 Hz` pada frame `laser_link` (tinggi `0.71 m`).
  - **Odometri (`/odom`):** Menghitung estimasi perpindahan dan orientasi robot pada frekuensi `30 Hz` serta menerbitkan transformasi TF `odom -> base_footprint`.

---

### 2. Pemetaan 2D Menggunakan *Google Cartographer SLAM* (`mybot_cartographer.lua`)
Cartographer membangun peta 2D secara *real-time* melalui dua tingkatan SLAM:
- **Local SLAM (*Submap Construction*):**
  1. Setiap scan LiDAR (`/scan`) dan data odometri (`/odom`) disinkronkan oleh *pose extrapolator*.
  2. Dilakukan *Online Correlative Scan Matching* (`use_online_correlative_scan_matching = true`) untuk mencocokkan bentuk scan terbaru terhadap *submap* aktif sehingga posisi robot tidak bergeser meskipun odometri memiliki sedikit selip.
  3. Scan yang lolos *motion filter* (`max_angle_radians = 0.1°`) dimasukkan ke dalam grid probabilitas *submap*.
- **Global SLAM (*Loop Closure & Pose Graph Optimization*):**
  1. Setiap `35` node baru (`optimize_every_n_nodes = 35`), *Pose Graph* mencari konstrain kecocokan antara scan terbaru dan *submap* lama (*branch-and-bound scan matching*).
  2. Jika skor kecocokan melewati ambang batas (`min_score = 0.65`, `global_localization_min_score = 0.70`), terjadi *loop closure* yang meluruskan seluruh peta dan menerbitkan transformasi TF `map -> odom`.
- **Konversi ke *Occupancy Grid* (`/map`):**
  `cartographer_occupancy_grid_node` mengubah kumpulan *submap* menjadi peta grid 2D beresolusi `0.05 m/sel` dengan nilai probabilitas kontinu `0–100` dan `-1` (*unknown*).

---

### 3. Representasi Rintangan Menggunakan *Costmap 2D & Inflation Layer*
Agar perencana jalur menjaga jarak aman dari tembok dan rak, peta dan data LiDAR dipetakan ke dalam **Global Costmap** dan **Local Costmap** (`0.05 m/sel`) dengan aturan *inflation decay* (`robot_radius = 0.38 m`, `inflation_radius = 0.48 m`, `cost_scaling_factor = 6.0`):

$$C(d) = \begin{cases} 254 & d = 0 \text{ (Lethal / Tepat di Rintangan)} \\ 253 & 0 < d \le 0.38\text{ m (Inscribed / Zona Tabrakan Bodi)} \\ 252 \cdot e^{-6.0(d - 0.38)} & 0.38 < d \le 0.48\text{ m (Zona Inflasi Aman)} \\ 0 & d > 0.48\text{ m (Free Space)} \end{cases}$$

---

### 4. Eksplorasi Otonom (*Frontier-Based Exploration*) (`frontier_explorer.py`)
Metode ini membuat robot mampu memetakan seluruh ruangan tanpa dikendalikan manusia:
1. **Klasifikasi Grid Cartographer:** Memisahkan peta `/map` menjadi sel *Free* (`0..42`), *Uncertain* (`43..57`), *Unknown* (`-1`), dan *Occupied* (`≥ 58`).
2. **Deteksi Batas *Frontier*:** Menggunakan operasi morfologi dilasi pada area `Unknown | Uncertain` yang bersentuhan dengan `Free`, lalu menghitung jarak aman ke rintangan terdekat menggunakan *Euclidean Distance Transform* (`distance_transform_edt`).
3. **Klasterisasi & Pemilihan Target Aman:** Sel *frontier* dikelompokkan (*connected-component labeling*), disaring ukurannya (`≥ 10 sel`), lalu titik tujuan ditarik mundur ke sel *Free* paling lapang (`clearance ≥ 0.62 m`) di sekitar pusat klaster agar target tidak menempel tembok.
4. **Fungsi Skor Pemilihan Target:**
   - Mode Normal: $\text{Score} = \text{jarak} - 0.03 \cdot \min(\text{ukuran}, 200) - 0.6 \cdot \min(\text{clearance}, 2.0) + \text{penalti\_macet}$
   - Mode Pindah Area (`ALT-REGION`, bila gagal `≥ 2×` di satu area): memprioritaskan klaster besar dan lapang yang jauh dari lokasi macet sebelumnya.
5. **Deteksi Macet & Pemulihan (*Active Escape*):** Jika robot berpindah `< 0.12 m` selama `7 detik`, goal dibatalkan, *costmap* dibersihkan (`/move_base/clear_costmaps`), robot mundur/menjauh dipandu LiDAR, lalu memutar ke sisi paling lapang.
6. **Penyelesaian Otomatis:** Jika tidak ada *frontier* tersisa (setelah 1× *reset blacklist* untuk cek ulang), sistem memanggil `map_saver` menyimpan `peta_arena.pgm/.yaml` dan memerintahkan robot kembali ke titik awal (*Return to Home*).

---

### 5. Navigasi Otonom (*AMCL* + *Global Planner* + *DWA Local Planner*) & *Manual Override*
Setelah peta tersimpan, navigasi ke titik tujuan menggunakan 3 komponen utama di `move_base` + `amcl`:
1. **Lokalisasi *AMCL* (*Adaptive Monte Carlo Localization*):** Memperkirakan posisi $(x, y, \theta)$ robot di atas peta tersimpan memakai `500–2000` partikel yang dicocokkan dengan scan LiDAR `/scan`.
2. **Global Path Planner (`NavfnROS`):** Menghitung jalur terpendek dari posisi robot ke *goal* di atas *Global Costmap* (berbasis algoritma graf Dijkstra/A*).
3. **Local Path Planner (*Dynamic Window Approach / DWA*):**
   - Mengambil sampel `12 × 20 = 240` pasangan kecepatan $(v, \omega)$ dalam batas dinamis robot (`v ∈ [-0.2, 0.8] m/s`, `ω ∈ [-1.5, 1.5] rad/s`, `acc_lim_x = 2.0 m/s²`, `acc_lim_theta = 2.5 rad/s²`).
   - Mensimulasikan lintasan tiap sampel selama `sim_time = 1.5 detik` dan memilih $(v, \omega)$ terbaik berdasarkan fungsi objektif:
     $$G(v, \omega) = 32.0 \cdot \text{path\_dist} + 24.0 \cdot \text{goal\_dist} + 0.02 \cdot \text{occdist}$$
4. **Kontrol Hibrida (*Manual Override* via `teleop_wasd.py`):** Node membaca topik `/robot_mode` (`"AUTO"` atau `"MANUAL"`). Menekan tombol `W/A/S/D/Spasi` langsung menghentikan kendali otonom dan memindahkan robot ke mode `MANUAL`, sedangkan tombol `M` mengembalikan ke mode `AUTO`.

---

## Bagian 2 — Alur Algoritma Lengkap (Diagram Alur & Deskriptif)

### A. Diagram Alur Keseluruhan (*End-to-End*)

```mermaid
flowchart TD
    A["1. Inisialisasi Simulasi Gazebo & Robot mybot\nAktifkan /scan (720 ray, 20Hz) & /odom (30Hz)"] --> B{"Pilih Mode Operasi\n(/robot_mode)"}

    B -- "MANUAL (teleop_wasd.py)" --> M1["Baca Input Keyboard (W/A/S/D/Spasi)\nKirim /cmd_vel Langsung ke Roda"]

    B -- "AUTO - Tahap 1: Pemetaan Otonom" --> C1["Cartographer 2D SLAM\n1. Online Correlative Scan Matching -> Submap\n2. Pose Graph Loop Closure (tiap 35 node)\n3. Terbitkan TF map->odom & /map (0.05m/sel)"]
    C1 --> C2["Frontier Explorer (/map)\n1. Klasifikasi Free, Uncertain, Unknown, Occupied\n2. Hitung Distance Transform (EDT)\n3. Klasterisasi Frontier & Tarik ke Titik Aman (clr>=0.62m)"]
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

    B -- "AUTO - Tahap 2: Navigasi Peta" --> N1["Load peta_arena.yaml (map_server)\n& Lokalisasi Partikel AMCL (500-2000 partikel)"]
    N1 --> N2["Terima Target Tujuan (2D Nav Goal / Waypoint)"]
    N2 --> N3["Global Planner (NavfnROS)\nHitung Jalur Terpendek di Global Costmap"]
    N3 --> N4["DWA Local Planner (20Hz)\nSampel 240 (v, w) -> Simulasi 1.5s -> Pilih G(v,w) Optimal"]
    N4 --> N5{"Robot Sampai\ndi Goal?"}
    N5 -- "Belum" --> N4
    N5 -- "Ya" --> N6["Robot Berhenti Aman di Tujuan\nSiap Menerima Goal Berikutnya"]
```

---

### B. Penjelasan Deskriptif Alur Algoritma (Langkah demi Langkah)

#### Tahap 1 — Proses Pemetaan Otonom (*Autonomous Exploration & Cartographer SLAM*)
1. **Inisialisasi:** Simulasi Gazebo memunculkan robot `mybot` beserta sensor LiDAR 360° (`/scan`) dan odometri (`/odom`). Node `cartographer_node`, `cartographer_occupancy_grid_node`, `move_base`, dan `frontier_explorer` aktif secara bersamaan.
2. **Pencatatan Posisi Awal (*Home*):** Begitu transformasi `map -> base_footprint` tersedia, `frontier_explorer` menyimpan koordinat posisi awal robot sebagai titik *Home*.
3. **Pembentukan Peta Real-Time (Cartographer SLAM):**
   - Scan LiDAR terbaru dicocokkan dengan *submap* lokal menggunakan *Online Correlative Scan Matching*.
   - Setiap `35` node lintasan terbentuk, *Pose Graph* menjalankan optimasi *loop closure* untuk mengoreksi akumulasi error odometri.
   - `cartographer_occupancy_grid_node` menerbitkan topik `/map` (`0.05 m/sel`) secara berkala.
4. **Pencarian Target Eksplorasi (*Frontier Selection*):**
   - `frontier_explorer` mengonversi `/map` menjadi matriks grid, menghitung jarak setiap sel bebas ke rintangan terdekat (*Distance Transform*), dan mencari klaster batas antara area *Free* dengan area *Unknown / Uncertain*.
   - Titik tujuan ditarik ke posisi *Free* yang memiliki *clearance* minimal `0.62 m` dari dinding/rak agar aman dari zona inflasi costmap.
5. **Eksekusi Gerak & Pemulihan Macet:**
   - Target dikirim ke `move_base` (*Global Planner* merencanakan rute, *DWA* menggerakkan roda).
   - Setiap `7 detik`, sistem mengecek perpindahan robot. Jika robot bergerak `< 0.12 m`, sistem memicu *Active Escape* (batalkan goal, bersihkan costmap, mundur/putar ke sisi terlapang berdasar LiDAR), memasukkan titik tersebut ke *blacklist* (`radius 1.5 m`), dan beralih ke mode `ALT-REGION` untuk mengeksplorasi area lain.
6. **Penyelesaian & *Return to Home*:**
   - Saat seluruh *frontier* habis, sistem melakukan `1×` *reset blacklist* sebagai verifikasi akhir.
   - Jika tetap kosong, sistem otomatis menjalankan `map_saver` untuk menyimpan `peta_arena.pgm` dan `peta_arena.yaml`, lalu mengirim robot pulang kembali ke titik *Home* sebelum berstatus `MAPPING_DONE`.

---

#### Tahap 2 — Proses Navigasi Otonom Berbasis Peta (*AMCL + Global Planner + DWA*)
1. **Pemuatan Peta & Lokalisasi:** `map_server` memuat `peta_arena.yaml`, dan `amcl` menyebarkan `500–2000` partikel di sekitar pose awal untuk mengestimasi posisi $(x, y, \theta)$ robot secara akurat berdasarkan kecocokan `/scan` terhadap peta.
2. **Penerimaan Titik Tujuan (*Goal*):** Pengguna atau skrip misi menentukan titik tujuan (misal melalui `2D Nav Goal` di RViz untuk rute Start → Pojok → Tengah → kembali ke Start).
3. **Perencanaan Jalur Global (*Global Planning*):** `NavfnROS` menghitung lintasan terpendek yang bebas tabrakan dari posisi robot saat ini menuju titik tujuan pada *Global Costmap*.
4. **Pelacakan Jalur & Penghindaran Rintangan Lokal (*DWA*):**
   - Pada setiap siklus kontrol, *DWA Local Planner* membentuk jendela kecepatan dinamis $(v, \omega)$ yang mampu dicapai robot sesuai batas akselerasi.
   - Sebanyak `240` lintasan kandidat disimulasikan selama `1.5 detik` ke depan di atas *Local Costmap* (yang terus diperbarui oleh LiDAR secara *real-time*).
   - Kandidat dengan nilai fungsi objektif terbaik (mengikuti jalur global, mendekati goal, dan menjauhi rintangan) dikirim ke `/cmd_vel` untuk menggerakkan roda.
5. **Pencapaian Goal & *Manual Override*:** Proses berulang hingga robot berada dalam toleransi tujuan (`xy_goal_tolerance = 0.25 m`, `yaw_goal_tolerance = 0.35 rad`) lalu berhenti. Kapan saja selama operasi, operator dapat menekan tombol keyboard di `teleop_wasd.py` untuk mengambil alih kendali secara manual.
