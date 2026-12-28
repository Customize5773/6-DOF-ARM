# PHASE 04: ros2_control

Hasil: enam joint lengan dan gripper dikendalikan lewat controller ROS 2 standar di Gazebo. Trajectory diikuti tanpa melewati target, perintah di luar batas dipotong, dan gerak yang menabrak dibatalkan sendiri.

Label: [UJI] diukur di simulasi, [HIT] dihitung, [EST] asumsi.

## Struktur

| Berkas | Isi |
|---|---|
| `moveo_control/urdf/moveo_control.xacro` | Interface tiap joint dan batas perintah. Plugin hardware adalah parameter |
| `moveo_control/config/controllers.yaml` | Tiga controller, 500 Hz |
| `moveo_control/launch/controllers.launch.py` | Mengaktifkan controller |
| `moveo_gazebo/urdf/moveo_gazebo.urdf.xacro` | Memasang plugin `gz_ros2_control`. Penahan sementara PHASE 03 sudah dihapus |
| `moveo_gazebo/test/test_control.py` | Uji controller |

Untuk robot fisik, plugin `gz_ros2_control/GazeboSimSystem` diganti plugin driver motor. Controller dan phase berikutnya tidak perlu berubah.

| Controller | Tugas | Antarmuka |
|---|---|---|
| `joint_state_broadcaster` | Umpan balik posisi, kecepatan, effort | topic `/joint_states` |
| `arm_controller` (JointTrajectoryController) | J1–J6 | action `/arm_controller/follow_joint_trajectory` |
| `gripper_controller` (ParallelGripper) | Gripper | action `/gripper_controller/gripper_cmd` |

Yang dipakai adalah perintah **posisi**, karena stepper dan servo Moveo memang dikendalikan dengan posisi. Interface kecepatan dideklarasikan agar batas kecepatannya terbaca, tetapi tidak dipakai controller. Effort hanya umpan balik, dan batasnya diterapkan mesin fisika.

## Batas

| Batas | Nilai | Cara kerja |
|---|---|---|
| Posisi | 0,02 rad di dalam batas URDF (gripper 0,01) | Dipotong controller manager |
| Kecepatan | 95% batas URDF | Dipotong controller manager |
| Effort | Batas URDF | Mesin fisika |
| Percepatan | J1 7,0 dan lainnya 9,0 rad/s² [HIT] | **Tidak dipotong.** Harus dipatuhi pembuat trajectory |
| Tertinggal dari trajectory | 0,1 rad | Goal dibatalkan dengan kode −4, lengan ditahan di tempat |

Batas percepatan berasal dari [analisis MATLAB](analisis_matlab.md), disimpan di `joints.yaml`, dan akan dipakai MoveIt di PHASE 05.

## Menjalankan

```bash
docker/moveo.sh build
docker/moveo.sh sim
```

Pertama kali, image dibangun ulang karena ada paket baru. Di terminal kedua:

```bash
docker exec -it moveo-sim bash
source /opt/ros/jazzy/setup.bash

ros2 control list_controllers        # tiga controller, semuanya active

# Lengan ke pose siaga dalam 3 detik
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], points: [{positions: [0, 0.52, 1.05, 0, 1.05, 0], velocities: [0, 0, 0, 0, 0, 0], time_from_start: {sec: 3}}]}}"

# Gripper menutup sampai bukaan 30 mm (0 = terbuka 80 mm)
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand \
  "{command: {name: [gripper_joint], position: [1.19]}}"
```

Kedua goal harus berakhir dengan `Goal finished with status: SUCCEEDED`. Sertakan `velocities` nol di titik akhir: tanpa itu controller memakai garis lurus yang mulai dan berhenti mendadak.

Uji otomatis: `docker/moveo.sh test`.

| Gejala | Penyebab |
|---|---|
| Goal lengan `ABORTED`, `error_code: -4` | Lengan tertinggal lebih dari 0,1 rad: menabrak, durasi terlalu singkat, torsi kurang, atau target di luar batas posisi |
| Goal lengan `ABORTED`, `error_code: -5` | Titik akhir meleset lebih dari 0,01 rad, misalnya target sedikit di luar batas |
| `ros2 control` menunggu `/controller_manager` | Gazebo belum siap, atau dijalankan dengan `control:=false` |
| Lengan jatuh saat start | Controller gagal aktif. Cari `spawner` di log |

## Hasil uji

| Kriteria | Hasil [UJI] | Status |
|---|---|---|
| Tiga controller aktif, semua joint ada di `/joint_states` | Ya | ✅ |
| Enam joint mengikuti gerak besar bersamaan | Galat akhir di bawah 0,0004 rad, tidak melewati target | ✅ |
| Trajectory 24 titik tanpa berhenti, sampai 90% batas kecepatan | Tertinggal sampai 0,030 rad (jeda sekitar 20 ms), bentuk lintasan meleset 0,0003 rad | ✅ |
| J1 tidak lagi melewati target (PHASE 03: 0,06 rad) | Selesai dengan batas percepatan | ✅ |
| Umpan balik effort J2 pada lengan mendatar | 7,35 N·m, hitungan 7,33 N·m | ✅ |
| Batas posisi: J1 diminta ke 3,0 rad | Berhenti di 1,899 rad, goal gagal | ✅ |
| Batas kecepatan: J3 diminta 1 rad dalam 0,3 s | Puncak 0,83 rad/s dari batas 0,9, goal gagal | ✅ |
| Batas effort: gerak yang sama ke pose J4 terberat | 2,0 N·m sampai, motor asli 0,216 N·m dibatalkan | ✅ |
| Menabrak papan dan meja | Goal dibatalkan, lengan diam, lalu bisa kembali tegak | ✅ |
| Gripper buka-tutup, keenam joint-nya serempak | Selisih antar-joint di bawah 10⁻⁹ rad | ✅ |
| Uji fisika PHASE 03 dengan controller baru | Semua lulus | ✅ |
| Perintah lengan dan gripper di atas, dijalankan pengguna | Keduanya `SUCCEEDED` | ✅ |

## Yang perlu diingat

- **Effort kadang melonjak satu sampel**, di J1 bisa sampai batas torsi 3,57 N·m. Pemicunya siklus controller yang tidak rata (lihat butir jeda di bawah). Bentuk lintasan tidak terpengaruh, tetapi effort perlu difilter bila dipakai untuk mendeteksi kontak.
- **Abaikan `effort` pada jawaban action gripper.** Nilainya bisa ngawur, misalnya 1,3·10²¹³. Pakai `/joint_states`.
- **`effort` di `/joint_states` bukan torsi motor penuh.** Perbandingan dengan model MATLAB menunjukkan isinya hanya gravitasi + Coriolis. Percepatan, gesekan, dan redaman tidak ikut.
- **Lengan tertinggal sekitar 20 ms dari trajectory.** Jeda ini sama untuk semua joint, jadi bentuk lintasannya terjaga. Menaikkan `position_proportional_gain` plugin Gazebo memang memperkecilnya, tetapi memunculkan sentakan sampai 1,4× batas kecepatan. Pemicunya siklus controller yang tidak rata (0–4 ms, seharusnya 2 ms) karena waktu simulasi dikirim lewat topic `/clock` [UJI]. Jadi nilai bawaan 0,1 dipertahankan.
- **Gaya jepit masih belum realistis.** Tiap joint gripper mengikuti `gripper_joint` dengan torsi 1,27 N·m sendiri-sendiri. Ini urusan PHASE 07, dengan pembanding 17 N per jari dari analisis MATLAB.
- **Batas percepatan hanya untuk simulasi:** dihitung dari torsi tahan dan tanpa beban. Dengan benda di gripper, J5 yang paling dulu kewalahan.
