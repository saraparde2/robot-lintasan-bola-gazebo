# Simulasi Robot Lintasan Bola

Simulasi robot beroda dua yang melewati gerbang bola merah dan hijau secara otomatis, menyalakan LED saat melewati kotak biru dan kotak hijau, lalu berhenti di garis finish. Dibuat dengan **ROS 2**, **Gazebo Sim**, dan **RViz**.

Robot tidak memakai jalur yang digambar manual. Posisinya dibaca dari penanda ArUco lewat kamera atas, lalu jalurnya dihitung dengan algoritma A* supaya tidak menyentuh bola.

| | |
|---|---|
| **Nama** | Sara Devina Pardede |
| **NIM** | 4222411053 |
| **Program studi** | Teknik Robotika, Politeknik Negeri Batam |

![Denah arena](docs/denah-arena.svg)

## Misi robot

1. Berangkat dari START di kiri bawah arena.
2. Melewati 3 gerbang kiri, 4 gerbang atas, dan 3 gerbang kanan.
3. Melewati kotak biru, LED biru menyala.
4. Melewati kotak hijau, LED hijau menyala.
5. Berhenti di depan 3 bola biru (FINISH).

Bola hijau selalu berada di sisi kiri robot dan bola merah di sisi kanan. Saat setiap LED menyala, kamera atas menyimpan satu foto secara otomatis.

## Cara kerja

```mermaid
flowchart LR
    A[Kamera atas] --> B[pose_estimator<br/>baca ArUco]
    B -->|posisi robot| C[mission_manager<br/>pilih titik tujuan]
    B -->|posisi robot| D[path_planner<br/>A*]
    A --> D
    C -->|titik tujuan| D
    D -->|jalur| E[goal_controller]
    E -->|/cmd_vel| F[Robot]
    B --> G[led_controller]
    C --> G
    G --> H[led_snapshot<br/>simpan foto]
```

| Node | Fungsi |
|---|---|
| `pose_estimator` | Menghitung posisi dan arah robot dari penanda ArUco |
| `mission_manager` | Mengirim 15 titik misi secara berurutan |
| `path_planner` | Mencari jalur aman dengan A* dari gambar kamera atas |
| `goal_controller` | Memutar dan memajukan robot mengikuti jalur |
| `led_controller` | Menyalakan LED saat robot sejajar dengan tengah kotak |
| `led_snapshot` | Menyimpan foto kamera atas saat LED menyala |

## Spesifikasi simulasi

| Bagian | Nilai |
|---|---|
| Ukuran arena | 1,5 m x 3 m |
| Diameter bola | 3 cm |
| Jarak bola hijau ke merah | 20 cm |
| Lebar robot | 10 cm termasuk roda |
| Kecepatan maju | 0,07 m/s |
| Kamera atas | Tinggi 2 m, gambar 720 x 1280 piksel |
| Penanda robot | ArUco DICT_4X4_50, ID 0 |

## Hasil simulasi

### 1. Posisi start di Gazebo

Robot berada di depan balok start dan menghadap gerbang pertama.

![Posisi start di Gazebo](docs/01-gazebo-start.png)

### 2. Arena dan titik misi di RViz

Titik merah adalah tujuan yang sedang aktif, sedangkan titik oranye adalah tujuan berikutnya. Satu kotak grid berukuran 10 cm.

![Arena dan titik misi di RViz](docs/02-rviz-arena.png)

### 3. Deteksi ArUco dan perencanaan jalur

Jendela kiri menunjukkan posisi dan arah robot dari penanda ArUco. Jendela kanan menunjukkan jalur A* (garis biru) ke tengah gerbang pertama, dengan zona aman di sekitar setiap bola dan dinding.

![Deteksi ArUco dan jalur A*](docs/03-aruco-dan-jalur.png)

### 4. LED biru menyala

Foto otomatis dari kamera atas saat robot sejajar dengan tengah kotak biru.

![LED biru menyala](docs/04-led-biru.png)

### 5. LED hijau menyala

Foto otomatis kedua, diambil sekitar 5 detik kemudian. LED biru tetap menyala karena LED tidak dimatikan sampai misi selesai.

![LED hijau menyala](docs/05-led-hijau.png)

## Struktur folder

```text
docs/                      denah, hasil simulasi, dan catatan teknis
src/
  robot_aku_control/       misi, pengendali gerak, dan LED
  robot_aku_description/   model robot (URDF/Xacro)
  robot_aku_gazebo/        arena, launch file, dan tampilan RViz
  robot_aku_monitor/       pemantau posisi robot
  robot_aku_vision/        ArUco, A*, dan foto otomatis
```

## Instalasi

Dibuat untuk Ubuntu 24.04 dengan ROS 2 Jazzy.

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge python3-opencv python3-numpy python3-colcon-common-extensions
```

Gunakan OpenCV dari `apt`, bukan dari `pip`. Kode ini memakai fungsi ArUco versi lama yang sudah dihapus di OpenCV 4.7 ke atas.

```bash
git clone https://github.com/saraparde2/robot-lintasan-bola-gazebo.git
cd robot-lintasan-bola-gazebo
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Menjalankan simulasi

Buka 3 terminal. Di setiap terminal, masuk ke folder repo dan jalankan:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

**Terminal 1: Gazebo**

```bash
ros2 launch robot_aku_gazebo uts_gazebo.launch.py
```

**Terminal 2: navigasi otomatis** (setelah robot muncul di Gazebo)

```bash
ros2 launch robot_aku_gazebo uts_nav.launch.py
```

**Terminal 3: RViz**

```bash
ros2 launch robot_aku_gazebo uts_rviz.launch.py
```

Foto LED tersimpan di folder `~/uts_screenshots`. Penjelasan parameter dan penyetelan ada di [catatan teknis](docs/catatan-teknis.md).
