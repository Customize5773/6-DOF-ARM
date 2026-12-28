# PHASE 03: World dan Fisika Gazebo

Hasil: robot berdiri stabil di Gazebo Harmonic (gz-sim 8, mesin fisika DART), menahan beratnya sendiri, dan berhenti saat menabrak papan atau meja. Diuji otomatis oleh `test/test_physics.py`.

![Moveo di Gazebo pada pose siaga](img/phase03_gazebo.png)

Label: [HIT] dihitung, [UJI] diukur di simulasi, [EST] asumsi yang harus diukur di robot fisik.

## Isi package `moveo_gazebo`

| Berkas | Isi |
|---|---|
| `worlds/moveo.sdf` | Lantai, meja, kubus 30 mm (30 g), silinder Ø30×50 mm (40 g), gravitasi, langkah 1 ms |
| `urdf/moveo_gazebo.urdf.xacro` | `moveo_description` ditambah penahan joint, self-collision, dan gesekan jari |
| `config/bridge.yaml` | Jembatan topic Gazebo dan ROS 2 |
| `config/gui.config` | Tampilan GUI dengan kamera dekat robot |
| `launch/sim.launch.py` | Gazebo, spawn robot, robot_state_publisher, bridge |
| `test/test_physics.py` | Sebelas uji fisika tanpa GUI |

Meja diletakkan di sisi kiri robot (+Y) dengan permukaan z = 0,04 m. Papan dasar robot sudah menempati x sampai 0,37 m. Untuk jepitan tegak dari atas pada tinggi itu, jangkauannya hanya cincin radius 0,348–0,428 m [HIT], sehingga kedua benda diletakkan pada radius 0,388 m.

## Parameter fisika

| Parameter | Nilai | Sumber |
|---|---|---|
| Langkah simulasi | 1 ms | Bawaan Gazebo |
| Collision detector | ODE | Dipilih dari perbandingan di bawah |
| Damping joint (N·m·s/rad), J1–J6 | 0,2 / 1,0 / 0,5 / 0,05 / 0,05 / 0,02 | [EST] |
| Gesekan joint (N·m), J1–J6 | 0,2 / 1,0 / 0,4 / 0,05 / 0,03 / 0,02 | [EST] |
| Damping dan gesekan gripper | 0,005 / 0,005 | [EST] |
| Gesekan permukaan: jari / meja dan benda / lantai | 1,0 / 0,6 / 0,8 | [EST] |

Torsi gravitasi terbesar dibanding torsi motor [HIT]:

| Joint | Gravitasi | Effort | Cadangan |
|---|---|---|---|
| J2 | 7,41 N·m | 30,2 N·m | 4,1× |
| J3 | 2,15 N·m | 8,7 N·m | 4,0× |
| J4 | 0,20 N·m | 2,0 N·m (0,216 tanpa gearbox) | 10× (1,09×) |
| J5 | 0,19 N·m | 0,618 N·m | 3,3× |

Angka ini statis, dicari dengan optimasi atas semua joint, dan tanpa beban di gripper.

**J4 dengan motor asli (0,216 N·m) tidak cukup.** Pada pose terburuk, gravitasi ditambah gesekan 0,05 N·m [EST] melebihi torsi motor. Di simulasi, J4 mogok di 1,20 rad saat diminta ke 1,78 rad [UJI], sedangkan versi 2,0 N·m mencapai semua target. Ini mendukung pilihan J4 dengan gearbox.

## Penahan joint sementara

Tanpa penggerak, lengan jatuh. Di phase ini setiap joint ditahan plugin `JointPositionController` milik Gazebo dalam mode kecepatan, yang mirip stepper: posisi ditahan selama beban di bawah effort joint. PHASE 04 menggantinya dengan `gz_ros2_control`. Argumen `hold:=false` mematikan penahan.

DART tidak mendukung joint mimic. Saat robot di-spawn, log menampilkan `[Err] ... does not support mimic constraints`. Pesan ini **sudah diantisipasi**: keenam joint gripper digerakkan dengan perintah yang sama. Akibatnya tiap joint gripper punya torsi 1,27 N·m sendiri, sehingga gaya jepit di simulasi **belum realistis**. Ini harus dibereskan sebelum PHASE 07.

## Self-collision

Self-collision aktif untuk seluruh robot. Yang dikecualikan hanya pasangan gripper yang memang bersinggungan di CAD: gear kiri–gear kanan, serta pivot dengan jari dan gear di sisi yang sama.

Dari 3000 pose acak di seluruh rentang joint, 0,7% bertabrakan, semuanya antara papan dasar dan bagian pergelangan atau gripper [HIT]. Perhitungan ini memakai gripper terbuka, tanpa meja dan lantai. Ini melengkapi PHASE 01, yang baru menguji joint satu per satu.

## Masalah yang ditemukan

**Joint yang berada tepat di batasnya bentrok dengan servo.** Di DART, constraint batas posisi atau kecepatan aktif bersamaan dengan servo pada joint yang sama. Gejalanya tiga:

| Gejala [UJI] | Perbaikan |
|---|---|
| J3 melewati target sampai 0,31 rad, kadang berhenti di batas joint | Perintah kecepatan dibatasi 95% dari batas URDF |
| Pivot gripper macet di posisi terbuka (0 = batas bawah) | Batas bawah gripper menjadi −0,02 rad. 0 tetap berarti terbuka 80 mm |
| J5 bergetar sampai 4 rad/s saat lengan menekan papan dengan target tepat di batas J2 dan J3 | Target dijaga di dalam batas. Getaran turun ke bawah 0,001 rad/s |

**Aturan untuk phase berikutnya: jangan memberi perintah tepat di batas joint, baik posisi maupun kecepatan.** PHASE 04 dan 05 perlu batas controller yang sedikit lebih sempit dari URDF.

**Pemilihan collision detector [UJI]:**

| Detector | Hasil |
|---|---|
| ODE (dipakai) | Berhenti tenang saat menabrak |
| DART | Lengan menembus papan |
| FCL | Terus bergetar dan tidak kembali ke pose tegak |
| Bullet | Jauh lebih lambat, dihentikan sebelum selesai |

**J1 berhenti terlambat.** Setelah melaju 1,9–2 rad/s, J1 melewati target sekitar 0,06 rad. Dugaan penyebabnya torsi 3,57 N·m tidak cukup untuk berhenti seketika: jarak henti terhitung 0,03–0,15 rad tergantung pose [HIT]. Robot fisik akan kehilangan langkah pada kondisi ini, jadi trajectory perlu batas percepatan (PHASE 04–05).

## Menjalankan

```bash
docker/moveo.sh build
docker/moveo.sh sim                 # tambahkan gui:=false untuk tanpa jendela
```

`docker/moveo.sh` membangun ulang image sendiri bila `docker/Dockerfile` berubah. Unduhan Gazebo cukup besar, jadi yang pertama kali perlu beberapa menit.

Yang diharapkan: robot berdiri tegak dan diam, meja di sisinya dengan kubus merah dan silinder hijau, real-time factor mendekati 100%.

Untuk menggerakkan robot, jalankan ini di terminal kedua:

```bash
docker exec -it $(docker ps -qf name=moveo-sim) bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /moveo/joint_2/cmd std_msgs/msg/Float64 "data: 0.52"
ros2 topic pub --once /moveo/joint_3/cmd std_msgs/msg/Float64 "data: 1.05"
ros2 topic pub --once /moveo/joint_5/cmd std_msgs/msg/Float64 "data: 1.05"
ros2 topic pub --once /moveo/gripper_joint/cmd std_msgs/msg/Float64 "data: 1.0"
```

Uji otomatis, sekitar satu menit:

```bash
docker/moveo.sh test
```

| Gejala | Penyebab |
|---|---|
| `package 'moveo_gazebo' not found` | `docker/moveo.sh build` belum dijalankan |
| Robot langsung jatuh | `hold:=false`, atau plugin penahan gagal dimuat. Baca log Gazebo |
| Robot tidak terlihat, tetapi ada di Entity Tree | Mesh tidak ditemukan. `GZ_SIM_RESOURCE_PATH` diatur oleh launch file, jadi jangan menjalankan `gz sim` langsung |
| Jendela 3D hitam atau sangat lambat | Akselerasi GPU tidak sampai ke container. Cek `/dev/dri` |

## Acceptance criteria

| Kriteria | Hasil [UJI] | Status |
|---|---|---|
| Diam di pose tegak, siaga, dan mendatar | Galat dan getaran di bawah 10⁻¹² rad | ✅ |
| Torsi motor cukup menahan gravitasi | Cadangan minimal 3,3× untuk konfigurasi default. J4 tanpa gearbox tidak memenuhi | ✅ |
| Massa dan inersia yang dimuat Gazebo | Total 12,295 kg sama dengan URDF, `gripper_base` menyatu ke `link_6`, semua inersia valid | ✅ |
| Kontrol negatif: tanpa penahan, gravitasi miring 45° | Lengan jatuh, berhenti, tetap dalam batas joint | ✅ |
| Keenam joint gripper bergerak bersama | Galat di bawah 0,005 rad pada empat gerakan buka-tutup | ✅ |
| Menabrak papan dasar (self-collision) | Tertahan 0,50 rad dari target, diam, lalu kembali normal | ✅ |
| Menabrak meja | Tertahan 0,25 rad dari target, diam, lalu kembali normal | ✅ |
| Benda diam di meja selama semua uji | Bergeser 0,000 mm | ✅ |
| Real-time factor | Sekitar 1,0 | ✅ |
| Tampil di komputer ini dengan GUI | Robot stabil di layar komputer ini | ✅ Dikonfirmasi pengguna |

Saat lengan menabrak, J5 yang mengalah karena torsinya paling kecil. Di robot fisik itu berarti motor J5 kehilangan langkah.
