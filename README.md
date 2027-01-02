# 6-DOF-ARM

Simulator robot lengan **6-DOF dengan gripper** yang bisa mengambil dan memindahkan benda sendiri. Robotnya dikembangkan dari BCN3D Moveo, robot sumber terbuka yang aslinya 5-DOF.

Dibangun dengan ROS 2 Jazzy, Gazebo Harmonic, ros2_control, dan MoveIt 2.

[![Robot memindahkan kubus dan silinder](docs/img/pick_place.gif)](docs/video/pick_place.mp4)

**Kiri:** Gazebo menghitung fisikanya. **Kanan:** RViz menampilkan rencana gerak MoveIt 2. Keduanya direkam dari gerakan yang sama. [Tonton videonya (32 detik)](docs/video/pick_place.mp4).

## Kemampuan

| Kemampuan | Hasil di simulasi |
|---|---|
| Menuju posisi dan arah yang diminta | Galat paling besar 0,99 mm dan 0,78° |
| Menghindari penghalang | 20 dari 20 rencana bebas tabrakan |
| Memindahkan kubus 30 mm | 5 dari 5 berhasil, meleset paling besar 1,4 mm |
| Memindahkan silinder Ø30 × 50 mm | 4 dari 4 berhasil, meleset paling besar 2,8 mm |

Benda dipegang hanya oleh gesekan jari, tidak ditempelkan ke gripper. Semua angka berasal dari simulasi; robot fisiknya belum dibuat.

## Mengenal robotnya

![Robot pada pose tegak dan pose siaga](docs/img/phase02_rviz.png)

Kiri: pose nol, semua sudut 0°. Kanan: pose siaga, posisi aman untuk memulai gerak.

| Joint | Gerakan | Batas sudut |
|---|---|---|
| J1 | Memutar seluruh lengan | ±110° |
| J2 | Mengayun lengan atas | ±85° |
| J3 | Menekuk siku | ±75° |
| J4 | Memutar lengan bawah | ±170° |
| J5 | Menekuk pergelangan | ±70° |
| J6 | Memutar gripper, **tambahan proyek ini** | ±150° |
| Gripper | Membuka sampai 80 mm | |

## Cara kerjanya

![Diagram bagian-bagian sistem](docs/laporan/img/arsitektur.png)

1. **Node tugas** menentukan urutan: dekati, jepit, angkat, pindahkan, letakkan, lepas.
2. **MoveIt 2** mencari gerakan yang tidak menabrak.
3. **ros2_control** menggerakkan tiap joint mengikuti rencana itu.
4. **Gazebo** menghitung gravitasi, gesekan, dan tabrakan.

| Robot membawa kubus di Gazebo | MoveIt mengenali tiang penghalang (hijau) |
|---|---|
| ![Gripper memegang kubus merah](docs/img/gazebo_membawa_kubus.png) | ![Planning scene dengan tiang](docs/img/phase06_planning_scene.png) |

## Perhitungannya

Torsi, beban, dan ruang kerja dihitung terpisah di MATLAB, lalu dicocokkan dengan Gazebo.

| Ruang kerja | Beban maksimum tiap joint |
|---|---|
| ![Jangkauan lengan dari samping](docs/laporan/img/02_ruang_kerja.png) | ![Joint 5 membatasi beban sekitar 73 g](docs/laporan/img/04_payload.png) |

Kinematikanya juga bisa dilihat bergerak di MATLAB, tanpa toolbox ([cara menjalankan](docs/analisis_matlab.md#animasi-3d-kinematika)):

![Animasi 3D kinematika di MATLAB](docs/img/matlab/animasi_moveo.gif)

Joint 5 membatasi beban menjadi sekitar 73 g. Joint 4 perlu gearbox bila robot fisiknya dibuat, karena motor aslinya tidak cukup kuat. Selengkapnya: [analisis MATLAB](docs/analisis_matlab.md).

## Mencoba sendiri

Diperlukan Linux dengan Docker dan layar X11. ROS 2 tidak perlu dipasang. Proses pertama mengunduh image berukuran besar.

```bash
git clone https://github.com/Customize5773/6-DOF-ARM.git
cd 6-DOF-ARM
docker/moveo.sh build
docker/moveo.sh moveit
```

Setelah robot muncul, buka terminal kedua:

```bash
docker exec -it moveo-sim bash
source /opt/ros/jazzy/setup.bash && source .jazzy/install/local_setup.bash
ros2 run moveo_moveit_config pick_place.py cube -0.12 0.369         # pindahkan kubus
ros2 run moveo_moveit_config pick_place.py cylinder 0.19 0.338      # pindahkan silinder
```

Masing-masing berakhir dengan `Hasil: SUCCESS`. Bila ada masalah, lihat tabel gejala di [dokumen pick-and-place](docs/phase07_pick_and_place.md). Perintah lainnya ada di [Running.md](Running.md).

## Perkembangan

| Phase | Status |
|---|---|
| 01 Analisis mekanik dan desain 6-DOF | [Selesai](docs/phase01_analisis_mekanik.md) |
| 02 Model robot (URDF/Xacro) | [Selesai](docs/phase02_urdf.md) |
| 03 World dan fisika Gazebo | [Selesai](docs/phase03_gazebo.md) |
| 04 ros2_control | [Selesai](docs/phase04_ros2_control.md) |
| 05 Kinematika dan MoveIt 2 | [Selesai](docs/phase05_moveit.md) |
| 06 Perencanaan gerak dan penghindaran tabrakan | [Selesai](docs/phase06_perencanaan_gerak.md) |
| 07 Gripper dan pick-and-place | [Selesai](docs/phase07_pick_and_place.md) |
| 08 Kamera virtual dan deteksi benda | Berikutnya |

Laporan akademik phase 01–07: [docs/laporan](docs/laporan/laporan_phase01-07.md).

## Lisensi

Kode proyek ini: [MIT](LICENSE). Desain mekanik asli: [BCN3D Moveo](https://github.com/BCN3D/BCN3D-Moveo) (MIT, © 2016 BCN3D Technologies). Mesh di `moveo_description/meshes` diturunkan dari desain itu dan tetap memakai [lisensi MIT aslinya](moveo_ros2_ws/src/moveo_description/meshes/LICENSE_BCN3D_MOVEO).
