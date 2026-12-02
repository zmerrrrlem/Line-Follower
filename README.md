# Line-Follower

## Deskripsi
Paket simulasi dan kendali robot *Line Follower* berbasis **ROS 2**. Proyek ini mencakup model robot 3D lengkap (URDF dan *mesh* STL termasuk modul kipas vakum/*suction fan*), arena lintasan simulasi di Gazebo, pemrosesan sensor garis, penanganan belokan tajam/persimpangan, kendali PID untuk mengikuti garis, serta pengaturan prioritas kecepatan menggunakan `twist_mux`.

## Struktur Repositori

```text
Line-Follower/
├── config/
│   ├── line_pid.yaml               # Pengaturan parameter PID (Kp, Ki, Kd) dan kecepatan dasar
│   └── twist_mux.yaml              # Pengaturan prioritas perintah kecepatan (velocity multiplexer)
├── launch/
│   └── spawn_line_follower.launch.py # File utama untuk menjalankan Gazebo, memunculkan robot, dan node
├── meshes/                         # File model 3D (.stl) untuk rangka, roda, motor, PCB, dan kipas
├── scripts/
│   ├── line_pid.py                 # Node pengendali PID untuk menjaga robot tetap di atas garis
│   ├── line_sensor_node.py         # Node pembaca dan pengolah data sensor garis
│   └── turn_node.py                # Node khusus untuk manuver belokan tajam atau persimpangan
├── worlds/
│   ├── Arena_KRPY_Separuh/          # Arena default (3,3 × 4,4 m)
│   │   ├── arena_krpy_merah.sdf     # World Gazebo (world name: arena_krpy_merah)
│   │   └── assets/                  # Tekstur & mesh lantai arena
│   ├── line_track.sdf               # Arena alternatif (lintasan stadion)
│   └── track.png                    # Gambar tekstur lintasan stadion
├── Run_Line_Follower.txt           # Catatan langkah-langkah dan perintah menjalankan program
├── how2docker.txt                   # Panduan menjalankan simulasi di Docker
├── Untitled.urdf                   # Deskripsi fisik robot (link, joint, roda, dan sensor)
└── README.md                       # Dokumentasi utama repositori
```

## Prasyarat Sistem
Sebelum menginstal dan menjalankan proyek ini, pastikan perangkatmu sudah terpasang:
- **Sistem Operasi:** Ubuntu Linux (disarankan versi 22.04 atau 24.04) dengan **ROS 2** (Humble atau Jazzy Jalisco):
  [Panduan Instalasi ROS 2](https://docs.ros.org/)
- **Simulator Gazebo Sim** (`ros_gz_sim`, tersedia untuk Humble/Fortress dan Jazzy/Harmonic) dan `robot_state_publisher`. Proyek ini **tidak** memakai Gazebo Classic.
- **Paket Pendukung ROS 2 (`twist_mux`, `xacro`, dll.):**

  ```bash
  sudo apt update
  sudo apt install ros-$ROS_DISTRO-twist-mux ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-joint-state-publisher ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-ros-gz-sim ros-$ROS_DISTRO-ros-gz-bridge
  ```

- **Library Python 3** (jika dibutuhkan oleh skrip sensor dan kendali):

  ```bash
  pip install numpy
  ```

## Mengunduh Repositori (Clone)

### Clone Repositori ke Komputer

```bash
git clone git@github.com:zmerrrrlem/Line-Follower.git
cd Line-Follower
```

*(Atau gunakan tautan HTTPS jika belum mengatur kunci SSH di GitHub:)*

```bash
git clone [https://github.com/zmerrrrlem/Line-Follower.git](https://github.com/zmerrrrlem/Line-Follower.git)
cd Line-Follower
```

### Memperbarui Kode dari Repositori (Pull)

```bash
git pull --rebase
```

Opsi `--rebase` digunakan agar riwayat *commit* tetap lurus dan rapi tanpa membuat *merge commit* yang tidak perlu. Jika terjadi bentrok kode (*conflict*), perbaiki file yang ditandai, jalankan `git add <nama_file>`, lalu lanjutkan dengan perintah `git rebase --continue`.

## Instalasi

### Menyiapkan Workspace ROS 2

1. Buat folder *workspace* ROS 2 (jika belum ada) dan masukkan repositori ini ke dalam folder `src/`:

   ```bash
   mkdir -p ~/ros2_ws/src
   cd ~/ros2_ws/src
   git clone [https://github.com/zmerrrrlem/Line-Follower.git](https://github.com/zmerrrrlem/Line-Follower.git)
   ```

2. Berikan izin eksekusi (*executable*) pada seluruh skrip Python di dalam folder `scripts/`:

   ```bash
   chmod +x ~/ros2_ws/src/Line-Follower/scripts/*.py
   ```

3. Pasang dependensi ROS yang mungkin belum terinstal menggunakan `rosdep`:

   ```bash
   cd ~/ros2_ws
   rosdep update
   rosdep install --from-paths src --ignore-src -y -r
   ```

4. Bangun (*build*) workspace menggunakan `colcon`:

   ```bash
   cd ~/ros2_ws
   colcon build --symlink-install
   ```

5. Aktifkan *environment* workspace agar dikenali oleh terminal:

   ```bash
   source ~/ros2_ws/install/setup.bash
   ```

   *(Opsional)* Tambahkan perintah di atas ke file `~/.bashrc` agar kamu tidak perlu mengetiknya ulang setiap kali membuka terminal baru:

   ```bash
   echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
   ```

## Cara Penggunaan

### 1. Menjalankan Simulasi Gazebo & Memunculkan Robot

Gunakan file *launch* utama untuk membuka arena default (`worlds/Arena_KRPY_Separuh/arena_krpy_merah.sdf`) sekaligus memunculkan model robot (`Untitled.urdf`):

```bash
ros2 launch "$PWD/launch/spawn_line_follower.launch.py"
```

*(Catatan: repositori ini belum memiliki `package.xml`, jadi `ros2 launch line_follower ...` belum bisa dipakai. Berikan path lengkap ke file launch, atau ikuti urutan perintah manual di `Run_Line_Follower.txt`.)*

Untuk memakai arena stadion alternatif:

```bash
ros2 launch "$PWD/launch/spawn_line_follower.launch.py" \
  world:="$PWD/worlds/line_track.sdf" world_name:=line_track \
  x:=0.0 y:=-0.6 z:=0.02 yaw:=0.0
```

### 2. Menjalankan Node Secara Terpisah (Untuk Debugging / Tuning)

Jika ingin menjalankan dan memantau masing-masing bagian program di terminal yang berbeda:

1. **Jalankan Node Sensor Garis (`line_sensor_node.py`):**
   ```bash
   python3 scripts/line_sensor_node.py --ros-args -p use_sim_time:=true
   ```
2. **Jalankan Node Penanganan Belokan (`turn_node.py`):**
   ```bash
   python3 scripts/turn_node.py --ros-args -p use_sim_time:=true
   ```
3. **Jalankan Node Kendali PID (`line_pid.py`):**
   ```bash
   python3 scripts/line_pid.py --ros-args --params-file config/line_pid.yaml
   ```
4. **Jalankan Twist Mux (Pengatur Prioritas Kecepatan):**
   ```bash
   ros2 run twist_mux twist_mux --ros-args --params-file config/twist_mux.yaml
   ```

### 3. Mengatur Parameter PID & Prioritas Kecepatan

- Buka dan ubah file `config/line_pid.yaml` untuk menyesuaikan nilai konstanta **Kp** (proporsional), **Ki** (integral), **Kd** (derivatif), serta kecepatan maju dasar robot.
- Buka dan ubah file `config/twist_mux.yaml` untuk mengatur urutan prioritas perintah gerak antara kendali PID normal (`line_pid.py`), manuver belokan tajam (`turn_node.py`), dan kendali manual.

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

- [ ] Mengubah nama file `Untitled.urdf` menjadi nama yang lebih deskriptif (misalnya `line_follower.urdf`) beserta pembaruan di file *launch*.
- [ ] Menambahkan file `package.xml` dan `CMakeLists.txt` / `setup.py` agar kompatibel penuh dengan standar `colcon build`.
- [x] Menghapus folder cache Python (`__pycache__/`) dari repositori dan menambahkan file `.gitignore`.
- [ ] Menambahkan antarmuka komunikasi serial ke mikrokontroler untuk pengujian pada robot fisik (hardware asli).
