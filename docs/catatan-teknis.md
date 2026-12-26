# UTS - Arena bola (arena kanan pada gambar soal), skala asli

## Ukuran
- Lapangan 150 x 300 cm (lebar x tinggi di kamera atas) = gambar soal arena
  KANAN dengan skala kiri-kanan 1 satuan = 5 cm, atas-bawah 1 satuan = 10 cm
  (dibuat oleh gen_arena_15x30.py dari tata letak lama 300 x 150)
- Start: robot di depan balok hitam + 3 bola biru (kiri-bawah), menghadap atas
- Rute: 3 gerbang kiri (naik) -> 4 gerbang atas (ke kanan) -> 3 gerbang kanan
  (turun) -> lewat di antara kotak biru (dalam) dan kotak hijau (luar) ->
  finish di depan 3 bola biru
- Jarak bola hijau-merah 20 cm (tengah ke tengah), bola diameter 3 cm;
  ukuran benda (bola, kotak, balok, robot) tetap ukuran asli
- Gerbang kanan dan kotak biru/hijau diletakkan sesuai sketsa soal (kotak
  biru di dalam lintasan, hijau di luar; robot lewat di antaranya)
- Robot UTS: lebar 10 cm termasuk roda, pelat marker ArUco 11 cm, 2 LED
- Kamera atas: tinggi 2.0 m, citra TEGAK 720 x 1280 (pandang 1.8 x 3.2 m,
  2.5 mm/piksel), horizontal_fov 0.8442 rad
- Hijau = kiri robot (sisi luar), merah = kanan robot (sisi dalam)
- 15 titik misi: 10 gerbang + 2 titik bantu + 2 kotak + finish

## LED
- Dua LED di ATAP robot, di "bilah atap" hitam tepat di belakang pelat marker
  ArUco (biru kiri, hijau kanan): terlihat dari kamera atas, tidak menutupi
  marker sehingga deteksi ArUco tetap aman
- LED biru menyala TEPAT saat robot sejajar tengah kotak biru (posisi robot
  di sumbu panjang kotak, SUMBU_KOTAK = 'y', melintasi pusat kotak), LED
  hijau di tengah kotak hijau; robot tidak
  berhenti; sekali menyala tetap menyala sampai finish
- Node led_controller -> topic /led/biru, /led/hijau (Bool) + warna LED di
  Gazebo diubah lewat layanan /world/arena_uts/visual_config
- RViz: dua bola LED di atap robot + teks status LED

## Foto otomatis LED (dari KAMERA ATAS)
- Node led_snapshot menyimpan 2 foto ke ~/uts_screenshots/:
  foto1_led_biru_*.png (tengah kotak biru) dan foto2_led_hijau_*.png (tengah kotak hijau)
- Sumber gambar: kamera atas /overhead_camera/image_raw
- Foto disimpan begitu LED benar-benar terlihat menyala di kamera atas
  (dicek dari warna piksel di sekitar robot); cadangan 2 detik
- Isi foto: kiri = gambar penuh kamera atas (robot dilingkari kuning),
  kanan = keterangan + zoom ke robot supaya LED di atap terlihat jelas
- Setelah foto 2 tersimpan, folder ~/uts_screenshots langsung dibuka di
  aplikasi Files (parameter buka_folder, default True)

## Menjalankan
Terminal 1:
    cd ~/uts_ws && source install/setup.bash
    ros2 launch robot_aku_gazebo uts_gazebo.launch.py
Terminal 2:
    cd ~/uts_ws && source install/setup.bash
    ros2 launch robot_aku_gazebo uts_nav.launch.py
Terminal 3 (RViz):
    cd ~/uts_ws && source install/setup.bash
    ros2 launch robot_aku_gazebo uts_rviz.launch.py

## File baru / berubah
- robot_aku_description/urdf/robot_uts.urdf.xacro  robot kecil
- robot_aku_gazebo/worlds/arena_uts.sdf            arena skala asli
- robot_aku_gazebo/launch/uts_gazebo.launch.py     Gazebo + robot di titik start
- robot_aku_gazebo/launch/uts_nav.launch.py        4 node + semua angka penyetelan
- robot_aku_gazebo/launch/uts_rviz.launch.py       RViz arena UTS
- robot_aku_gazebo/config/arena_uts.rviz           tampilan RViz
- robot_aku_gazebo/uts_rviz_display.py             marker arena, robot, jejak, titik misi
- robot_aku_gazebo/uts_layout.py                   tata letak (cocok dengan world)
- robot_aku_vision/led_snapshot.py                 foto kamera atas saat LED menyala
- robot_aku_control/led_controller.py              LED biru/hijau
- robot_aku_control/mission_manager.py             urutan 15 titik -> /target_pose
- robot_aku_control/uts_waypoints.py               koordinat titik (cocok dengan world)
- robot_aku_control/goal_controller.py             + parameter size_scale, speed, rotate_*
- robot_aku_vision/pose_estimator.py               + parameter kamera
- robot_aku_vision/path_planner.py                 + parameter kamera/ukuran, peta diingat
Semua parameter baru punya nilai bawaan lama, jadi gazebo.launch.py + auto_nav
(arena lama, robot besar) tetap jalan seperti sebelumnya.

## Alur data
kamera atas -> pose_estimator -> /robot_pose_estimated
mission_manager -> /target_pose -> path_planner (A*) -> /planned_path
-> goal_controller -> /cmd_vel -> robot

## Penyetelan (uts_nav.launch.py)
- speed          kecepatan maju (0.07 m/s). Turunkan kalau menyenggol bola.
- hard_radius_m  jarak minimum jalur dari obstacle (0.06 m).
- reach_radius   gerbang dianggap dilewati kalau < 3 cm dari titik tengah.

## RViz
- Arena: lantai, dinding, bola hijau/merah/biru, balok start, kotak biru/hijau
- Robot (kuning + panah hijau = arah hadap), jejak lintasan (ungu)
- Titik misi: merah = sedang dituju, oranye = belum, hijau pudar = sudah dilewati
- Garis biru = jalur A* (/planned_path), teks = status dari /mission_status
- Grid 30 x 30 kotak, 1 kotak = 10 cm (sama dengan satuan gambar soal)
