# Line-Follower

## Deskripsi

Paket simulasi dan kendali robot *Line Follower* berbasis **ROS 2** (Humble / Jazzy) dan **Gazebo Sim** (Fortress / Harmonic). Proyek ini mencakup model robot 3D lengkap (URDF dan *mesh* STL termasuk modul kipas vakum/*suction fan*), sensor garis virtual 16-kanal berbasis pantulan lantai (*virtual IR reflectance array*), arena lintasan KRPY dan stadion di Gazebo, kendali PID dengan *damping* giroskop IMU serta *output shaping*, mode rencana misi (*mission plan*), node manuver belokan, pengaturan prioritas kecepatan menggunakan `twist_mux`, serta skrip *replay* kinematik *offline*.

### Fitur Utama

- **Sensor IR Virtual 16-Kanal (`line_sensor_node.py` & `reflectance_model.py`):** Mengambil sampel tekstur lantai arena berdasarkan pose robot dari Gazebo (`/world/<world_name>/dynamic_pose/info`) pada 16 posisi kanal IR (`ir_channel_01..16`), lalu mempublikasikan `/line_sensors`, `/ir_reflectance`, `/line_position`, `/ir_pattern`, `/krpy_ir/pose`, dan `/krpy_ir/state`. Mendukung mode garis gelap (`dark`) maupun terang (`bright`) tanpa memerlukan rendering kamera, sehingga dapat berjalan dalam mode *headless*.
- **Dua Mode Kendali PID (`line_pid.py`):**
  1. **Mode Misi / Kompetisi (default):** Menggunakan `config/krpy_pid_plan.yaml` untuk arena KRPY Merah (`arena_krpy_merah`), dilengkapi ekstraksi klaster histeresis, pemilihan cabang (`left`/`center`/`right`), pergantian polaritas otomatis (`dark` ↔ `bright`), pemicu persimpangan/kotak terbalik berbasis odometri (`/odom`), *heading-hold gap coasting*, *damping* laju sudut dari `/imu` (`k_gyro`), *output shaping* (`steering_tau`, `v_tau`, `w_tau`, batas akselerasi, batas percepatan sentripetal, batas kecepatan roda), serta penjadwalan *preset* kecepatan per langkah.
  2. **Mode PID Reaktif:** Aktif ketika parameter `plan_file` dikosongkan (`plan_file:=""`), untuk mengikuti garis secara umum di lintasan mana pun.
- **Prioritas Kecepatan (`twist_mux`):** Menggabungkan `/cmd_vel_turn` (prioritas 100), `/cmd_vel_manual` (prioritas 50), dan `/cmd_vel_line` (prioritas 10) ke `/cmd_vel`.
- **Simulasi & Evaluasi Offline (`replay_pid.py`):** Menguji `PidMissionCore` secara cepat tanpa menjalankan Gazebo menggunakan model pantulan 16-IR dan odometri kinematik.

## Struktur Repositori

```text
Line-Follower/
├── config/
│   ├── krpy_pid_plan.yaml             # Rencana misi & preset kecepatan untuk Arena KRPY Merah
│   ├── line_pid.yaml                  # Parameter PID, damping IMU, shaping, dan batas gerak
│   └── twist_mux.yaml                 # Prioritas perintah kecepatan (velocity multiplexer)
├── launch/
│   └── spawn_line_follower.launch.py  # Launch utama: Gazebo, bridge, robot, sensor, mux, & node kendali
├── meshes/                            # Model 3D (.stl) rangka, roda, motor, PCB, baterai, dan kipas
├── scripts/
│   ├── line_pid.py                    # Node kendali PID (mode reaktif & mode misi)
│   ├── line_sensor_node.py            # Node sensor IR virtual 16-kanal berbasis pose Gazebo
│   ├── reflectance_model.py           # Model pantulan lantai IR 16-kanal & klasifikasi pola
│   ├── replay_pid.py                  # Skrip replay kinematik offline untuk uji & benchmark PID
│   └── turn_node.py                   # Node putar di tempat berdasarkan sudut relatif (/turn_deg)
├── worlds/
│   ├── Arena_KRPY_Separuh/            # Arena default (3,3 × 4,4 m)
│   │   ├── arena_krpy_merah.sdf       # World Gazebo (world_name: arena_krpy_merah)
│   │   └── assets/                    # Tekstur (arena_track.png) & mesh lantai (arena_floor.dae)
│   ├── line_track.sdf                 # Arena alternatif (lintasan stadion 4,0 × 4,0 m)
│   └── track.png                      # Tekstur lintasan stadion
├── Dockerfile                         # Image Docker ROS 2 (Humble / Jazzy) + Gazebo + dependensi
├── how2docker.txt                     # Panduan membangun dan menjalankan simulasi di Docker
├── Run_Line_Follower.txt              # Catatan lengkap perintah menjalankan & tuning simulasi
├── Untitled.urdf                      # Deskripsi fisik robot (link, joint, 16 frame IR, IMU, diff-drive)
└── README.md                          # Dokumentasi utama repositori
```

## Prasyarat Sistem

Sebelum menginstal dan menjalankan proyek ini, pastikan perangkat sudah terpasang:

- **Sistem Operasi:** Ubuntu Linux (22.04 untuk Humble atau 24.04 untuk Jazzy) dengan **ROS 2** ([Panduan Instalasi ROS 2](https://docs.ros.org/)).
- **Simulator Gazebo Sim** (`ros_gz_sim` & `ros_gz_bridge`, mendukung Humble/Fortress dan Jazzy/Harmonic). Proyek ini **tidak** memakai Gazebo Classic.
- **Paket Pendukung ROS 2:**

  ```bash
  sudo apt update
  sudo apt install ros-$ROS_DISTRO-twist-mux ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-ros-gz-sim ros-$ROS_DISTRO-ros-gz-bridge ros-$ROS_DISTRO-teleop-twist-keyboard
  ```

- **Library Python 3** (digunakan oleh skrip sensor, kendali, dan *replay*):

  ```bash
  pip install numpy pyyaml pillow
  ```

> **Catatan:** Jika ingin menjalankan seluruh simulasi di dalam container tanpa menginstal ROS 2/Gazebo di host, lihat `Dockerfile` dan panduan di `how2docker.txt`.

## Mengunduh Repositori (Clone)

### Clone Repositori ke Komputer

```bash
git clone git@github.com:zmerrrrlem/Line-Follower.git
cd Line-Follower
```

*(Atau gunakan tautan HTTPS jika belum mengatur kunci SSH di GitHub:)*

```bash
git clone https://github.com/zmerrrrlem/Line-Follower.git
cd Line-Follower
```

### Memperbarui Kode dari Repositori (Pull)

```bash
git pull --rebase
```

Opsi `--rebase` digunakan agar riwayat *commit* tetap lurus tanpa *merge commit* yang tidak perlu. Jika terjadi konflik, selesaikan file yang ditandai, jalankan `git add <nama_file>`, lalu lanjutkan dengan `git rebase --continue`.

## Instalasi

Repositori ini dijalankan langsung dari direktori proyek (belum memiliki `package.xml` / belum dibungkus sebagai paket `colcon`). Cukup pastikan seluruh skrip Python memiliki izin eksekusi dan *environment* ROS 2 sudah di-*source*:

```bash
chmod +x scripts/*.py
source /opt/ros/$ROS_DISTRO/setup.bash
```

*(Ganti `$ROS_DISTRO` dengan `humble` atau `jazzy` sesuai instalasi ROS 2 Anda.)*

## Cara Penggunaan

### 1. Menjalankan Simulasi Gazebo & Memunculkan Robot

Jalankan file *launch* utama dari direktori `Line-Follower/` untuk membuka arena default (`worlds/Arena_KRPY_Separuh/arena_krpy_merah.sdf`), memunculkan robot di garis START merah (`x=1.2939, y=1.5412, yaw=π`), menjalankan jembatan Gazebo–ROS, `twist_mux`, `line_sensor_node.py`, `turn_node.py`, dan `line_pid.py` (dengan rencana misi `config/krpy_pid_plan.yaml`):

```bash
ros2 launch "$PWD/launch/spawn_line_follower.launch.py"
```

*(Catatan: karena repositori ini belum memiliki `package.xml`, gunakan path ke file `.launch.py` secara langsung.)*

Jika simulasi di Gazebo dalam keadaan *paused*, tekan tombol **Play** pada jendela Gazebo.

Opsi argumen *launch* yang sering digunakan:

- **Mode *headless* (tanpa GUI Gazebo):**
  ```bash
  ros2 launch "$PWD/launch/spawn_line_follower.launch.py" headless:=true
  ```
- **Mode PID reaktif (tanpa rencana misi KRPY):**
  ```bash
  ros2 launch "$PWD/launch/spawn_line_follower.launch.py" plan_file:=""
  ```
- **Menonaktifkan node tertentu untuk *debugging*:**
  ```bash
  ros2 launch "$PWD/launch/spawn_line_follower.launch.py" line_pid:=false turn_node:=false
  ```
- **Menggunakan arena stadion alternatif (`worlds/line_track.sdf`):**
  ```bash
  ros2 launch "$PWD/launch/spawn_line_follower.launch.py" \
    world:="$PWD/worlds/line_track.sdf" world_name:=line_track \
    arena_texture:="$PWD/worlds/track.png" floor_width:=4.0 floor_height:=4.0 \
    plan_file:="" x:=0.0 y:=-0.6 z:=0.02 yaw:=0.0
  ```

### 2. Mengaktifkan & Mengendalikan Robot

Secara default, `line_pid` memulai dalam keadaan nonaktif (`start_enabled: false`) agar tidak langsung bergerak sebelum siap.

- **Aktifkan *line following*:**
  ```bash
  ros2 topic pub --once /line_follow_enable std_msgs/msg/Bool "{data: true}"
  ```
- **Hentikan *line following*:**
  ```bash
  ros2 topic pub --once /line_follow_enable std_msgs/msg/Bool "{data: false}"
  ```
- **Kendali manual (prioritas lebih tinggi dari PID):**
  Kirim perintah ke `/cmd_vel_manual` (bukan `/cmd_vel`), misalnya dengan `teleop_twist_keyboard`:
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_manual
  ```
- **Putar di tempat dengan sudut relatif (prioritas tertinggi):**
  ```bash
  ros2 topic pub --once /turn_deg std_msgs/msg/Float64 "{data: 90.0}"
  ```

### 3. Menjalankan Node Secara Terpisah (Untuk Debugging / Tuning)

Jika ingin menjalankan masing-masing node di terminal berbeda (pastikan Gazebo dan `ros_gz_bridge` sudah berjalan):

1. **Node Sensor Garis (`line_sensor_node.py`):**
   ```bash
   python3 scripts/line_sensor_node.py --ros-args -p use_sim_time:=true
   ```
2. **Node Penanganan Belokan (`turn_node.py`):**
   ```bash
   python3 scripts/turn_node.py --ros-args -p use_sim_time:=true
   ```
3. **Node Kendali PID (`line_pid.py`):**
   ```bash
   python3 scripts/line_pid.py --ros-args --params-file config/line_pid.yaml -p plan_file:=config/krpy_pid_plan.yaml
   ```
   *(Hapus `-p plan_file:=...` jika ingin menjalankan mode PID reaktif.)*
4. **Twist Mux (Pengatur Prioritas Kecepatan):**
   ```bash
   ros2 run twist_mux twist_mux --ros-args --params-file config/twist_mux.yaml -r cmd_vel_out:=/cmd_vel
   ```

### 4. Uji & Evaluasi Offline (`replay_pid.py`)

Untuk menguji logika `PidMissionCore` dan rencana misi tanpa membuka Gazebo:

```bash
python3 scripts/replay_pid.py
```

Opsi berguna lainnya:
- `--cases 10` atau `--case 0` untuk memilih jumlah/indeks skenario uji.
- `--stress` dan `--delay-ticks <n>` untuk menguji ketahanan terhadap gangguan dan latensi.
- `--trace` untuk menampilkan detail objektif dan *checkpoint*.
- `--output hasil.json` untuk menyimpan ringkasan metrik ke file JSON.

### 5. Mengatur Parameter PID, Rencana Misi, & Prioritas Kecepatan

- **`config/line_pid.yaml`**: Mengatur konstanta PID (`kp`, `ki`, `kd`), *damping* giroskop IMU (`k_gyro`), *error shaping* (`error_curve`), kecepatan (`base_speed`, `min_speed`, `slow_gain`), filter & batas akselerasi (`steering_tau`, `v_tau`, `w_tau`, `max_lin_accel`, `max_ang_accel`, `lateral_limit`, `wheel_speed`), serta perilaku saat garis hilang (`lost_timeout`, `lost_turn_speed`).
  Parameter `kp`, `ki`, `kd`, dan kecepatan juga dapat diubah langsung saat simulasi berjalan:
  ```bash
  ros2 param set /line_pid kp 3.5
  ```
- **`config/krpy_pid_plan.yaml`**: Mengatur *preset* (`fast`, `medium`, `curve`, `zigzag`, `slow`) dan urutan langkah misi untuk Arena KRPY Merah.
- **`config/twist_mux.yaml`**: Mengatur urutan prioritas topik kecepatan (`/cmd_vel_turn`: 100, `/cmd_vel_manual`: 50, `/cmd_vel_line`: 10).

Panduan langkah demi langkah yang lebih rinci (termasuk cara *reset* pose robot dan *troubleshooting*) tersedia di `Run_Line_Follower.txt`.

## Kontribusi

Jika ingin ikut mengembangkan proyek ini, silakan *fork* repositori ini atau buat *branch* baru sebelum mengajukan *Pull Request*:

1. *Fork* repositori ini di GitHub
2. Buat *branch* fitur baru (`git checkout -b fitur/perbaikan-pid`)
3. Simpan perubahan dengan *commit* yang jelas (`git commit -m "Menyesuaikan nilai PID untuk tikungan tajam"`)
4. Unggah ke GitHub (`git push origin fitur/perbaikan-pid`)
5. Buka *Pull Request*

## Ucapan Terima Kasih

- Terima kasih kepada komunitas *open-source* ROS 2 dan Gazebo atas perangkat lunak simulasi dan kendali robotika.
- Terinspirasi dari struktur dokumentasi *workspace* robotika modular ROS 2.

## Rencana Pengembangan (TODO)

- [ ] Mengubah nama file `Untitled.urdf` menjadi nama yang lebih deskriptif (misalnya `line_follower.urdf`) beserta pembaruan di file *launch* dan skrip terkait.
- [ ] Menambahkan file `package.xml` dan `CMakeLists.txt` / `setup.py` agar kompatibel penuh dengan standar `colcon build`.
- [x] Menghapus folder cache Python (`__pycache__/`) dari repositori dan menambahkan file `.gitignore`.
- [ ] Menambahkan antarmuka komunikasi serial ke mikrokontroler untuk pengujian pada robot fisik (hardware asli).
