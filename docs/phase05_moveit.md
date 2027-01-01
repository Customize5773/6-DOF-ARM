# PHASE 05: kinematika dan MoveIt 2

Hasil: robot menerima target pose end-effector, MoveIt menghitung sudut joint dan lintasannya, lalu lengan di Gazebo bergerak ke sana dengan galat di bawah 1 mm dan 1°.

Label: [UJI] diukur di simulasi, [HIT] dihitung.

![RViz dengan lengan di pose target](img/phase05_moveit.png)

Oranye adalah goal di RViz yang belum digeser. Abu-abu adalah posisi lengan sebenarnya.

## Struktur `moveo_moveit_config`

| Berkas | Isi |
|---|---|
| `config/moveo.srdf` | Grup `arm` (base_link → tool0, J1–J6) dan `gripper`, end-effector, pose bernama, matriks tabrakan |
| `config/kinematics.yaml` | Solver IK |
| `config/controllers.yaml` | Menghubungkan MoveIt ke `arm_controller` dan `gripper_controller` |
| `config/ompl_planning.yaml` | Perencana RRTConnect |
| `launch/moveit.launch.py` | Gazebo + MoveIt + RViz. Batas joint dihitung dari `joints.yaml`, tidak ditulis ulang |
| `scripts/move_to_pose.py` | Mengirim target pose dari terminal |
| `test/test_moveit.py` | Uji otomatis |

Batas yang dipakai perencana: posisi 0,02 rad di dalam batas URDF, 90% batas kecepatan, dan batas percepatan dari analisis MATLAB. Kecepatan bawaan separuh dari batas itu.

Pemeriksaan tabrakan hanya dimatikan untuk link yang bertetangga dan bagian gripper yang selalu bersentuhan. Pasangan lain tetap diperiksa.

## Menjalankan

```bash
docker/moveo.sh build
docker/moveo.sh moveit
```

Di terminal kedua:

```bash
docker exec -it moveo-sim bash
source /opt/ros/jazzy/setup.bash && source .jazzy/install/local_setup.bash

# X Y Z [meter, frame world]  ROLL PITCH YAW [derajat]
ros2 run moveo_moveit_config move_to_pose.py 0.38 0 0.22 0 180 0        # depan, gripper ke bawah
ros2 run moveo_moveit_config move_to_pose.py 0 0.388 0.25 0 180 90      # di atas kubus
ros2 run moveo_moveit_config move_to_pose.py 0.35 0.15 0.50 0 90 45     # gripper mendatar
ros2 run moveo_moveit_config move_to_pose.py 0.9 0 0.3                  # di luar jangkauan: harus gagal
```

Tiga yang pertama mencetak `Hasil: SUCCESS`. Yang terakhir mencetak `Hasil: FAILURE` setelah sekitar 5 detik, dan lengan tidak bergerak. Tambahkan `--plan-only` untuk merencanakan tanpa bergerak.

Di RViz: geser bola di ujung lengan, lalu tekan **Plan & Execute**. Pose bernama (`siaga`, `tegak`) ada di **Goal State**.

| Gejala | Penyebab |
|---|---|
| `FAILURE`, log berisi `Unable to sample any valid states for goal tree` | Target di luar jangkauan, sudutnya tidak mungkin, atau menabrak badan sendiri |
| `GOAL_STATE_INVALID` | Target joint menabrak atau di luar batas |
| `CONTROL_FAILED` | Lengan tertinggal lebih dari 0,1 rad, biasanya karena menabrak (lihat [PHASE 04](phase04_ros2_control.md)) |
| `No executable found` | Workspace belum di-build ulang |
| `No 3D sensor plugin(s) defined for octomap updates` | Wajar, robot ini belum punya kamera |

Uji otomatis semua paket: `docker/moveo.sh test`.

## FK dan IK

FK MoveIt dibandingkan dengan FK yang ditulis terpisah dari `joints.yaml`, pada 52 konfigurasi. Selisih terbesar 10⁻¹⁶ m dan 3·10⁻⁸ rad [UJI].

Solver IK diuji pada 300 pose yang pasti terjangkau dan bebas tabrakan, dengan batas waktu 0,1 s [UJI]:

| Solver | Berhasil | Median waktu |
|---|---|---|
| KDL (bawaan MoveIt) | 290/300 | 1,7 ms |
| pick_ik | 272/300 | 13,4 ms |
| TRAC-IK, mode bawaan | 300/300 | 51 ms |
| **TRAC-IK, mode `Speed`** (dipakai) | **300/300** | **0,9 ms** |

Solver lain bisa dicoba dengan `ik:=kdl_kinematics_plugin/KDLKinematicsPlugin`.

Sumbu J4, J5, dan J6 berpotongan di satu titik, jadi IK robot ini juga punya rumus eksak. Rumus itu ada di `test_moveit.py` sebagai pembanding: dengan itu bisa dipastikan apakah sebuah target memang mustahil atau solver yang gagal. Rumus ini tidak berlaku tepat di singularitas (J3 = 0, J5 = 0, pose tegak).

## Jangkauan

Gripper tegak ke bawah hanya bisa dipakai pada cincin sempit di sekitar sumbu J1. Jarak diukur mendatar dari sumbu itu, dengan ujung jari tepat di permukaan [HIT]:

| Tinggi permukaan (world) | Jarak |
|---|---|
| 0,00 m | 0,342–0,404 m |
| 0,04 m (meja) | 0,350–0,424 m |
| 0,08 m (papan) | 0,356–0,420 m |
| 0,12 m | 0,356–0,404 m |

Kubus (0,388 m) dan silinder (0,388 m) berada di dalam cincin. Lebar cincin di meja hanya sekitar 7 cm, jadi **letak benda dan tempat tujuan di PHASE 07 harus dipilih di dalamnya**, atau gripper dimiringkan. Penyebab utamanya batas J5 ±70°.

Dari 1000 konfigurasi acak, 99,1% bebas tabrakan diri [UJI]. Jadi yang membatasi robot ini adalah batas joint, bukan badannya sendiri.

## Singularitas

σ terkecil dari Jacobian (posisi dibagi 0,5 m). Nol berarti robot kehilangan satu arah gerak [HIT]:

| Pose | σ terkecil | Akibat |
|---|---|---|
| Tegak | 0 | J1, J4, dan J6 sesumbu. Jawaban IK untuk J4 berbeda-beda sampai 5,9 rad [UJI] |
| J5 = 0 | 0 | J4 dan J6 sesumbu. J4 berbeda-beda sampai 5,1 rad [UJI] |
| J3 = 0 | 0 | Siku lurus, tidak bisa menjulur lebih jauh |
| J5 = 0,05 rad | 0,018 | Gerak kecil di ujung memerlukan gerak besar di J4 dan J6 |
| **Siaga** | **0,176** | Aman, hanya ada satu jawaban IK |

Solver tetap menemukan jawaban di semua pose itu (30 dari 30 percobaan). Bahayanya ada pada gerak lurus ujung lengan, karena joint bisa harus berputar sangat cepat. Mulailah gerak seperti itu dari pose siaga.

## Hasil uji

| Kriteria | Hasil [UJI] | Status |
|---|---|---|
| FK sesuai model terpisah | Selisih 10⁻¹⁶ m | ✅ |
| IK pada 100 pose terjangkau | 100/100 | ✅ |
| Target terlalu jauh, terlalu dekat, dan jari menembus papan | Ditolak | ✅ |
| Tabrakan diri terdeteksi | Ya | ✅ |
| Lima target pose, termasuk miring dan mendatar | Galat paling besar 0,99 mm dan 0,78° | ✅ |
| Gripper lewat MoveIt | Buka, 30 mm, dan tertutup | ✅ |
| Target mustahil tidak menggerakkan lengan | Ya | ✅ |
| Uji PHASE 02–04 | Semua lulus | ✅ |
| Perintah di atas dan RViz, dijalankan pengguna | | Menunggu |

Uji MoveIt dijalankan tiga kali secara paralel di kontainer terpisah, semuanya lulus. Toleransi target 1 mm dan 0,57° per sumbu, jadi galat di atas berasal dari toleransi itu, bukan dari controller. Semua angka berlaku untuk simulasi: kelenturan dan kelonggaran robot fisik belum termasuk.

## Yang perlu diingat

- **MoveIt belum tahu ada meja, kubus, dan silinder.** Ia hanya menghindari badan robot dan papannya sendiri. Benda luar ditambahkan di PHASE 06. Sampai saat itu, lintasannya bisa saja menembus meja atau benda, jadi pilih target yang cukup tinggi di atasnya dan awasi geraknya.
- **IK yang dipanggil langsung (`/compute_ik`) memakai batas URDF**, bukan batas bermargin 0,02 rad. Jawaban di sela itu ditolak perencana, tetapi program yang mengirim hasil IK langsung ke controller harus memeriksanya sendiri.
- **Log kadang berisi `Command of at least one joint is out of limits`.** Posisi yang diminta masih di dalam batas, jadi kemungkinan yang terpotong adalah kecepatan sesaat akibat siklus controller yang tidak rata (PHASE 04). Ini belum dipastikan. Hasil gerak tidak terpengaruh.
- **ROS dan Gazebo kini dibatasi di dalam kontainer.** Sebelumnya dua kontainer bisa saling mengendalikan robot, dan node ROS di host berpotensi ikut terlihat. Akibatnya perintah ROS harus dijalankan lewat `docker exec` di kontainer yang sama.
