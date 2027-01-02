# Cara menjalankan

Semua perintah dijalankan di Linux dari folder repo:

```bash
cd ~/6-DOF-ARM
```

Jangan memakai `ros2` atau `colcon` langsung di terminal biasa. Jazzy berjalan di Docker, terpisah dari ROS 2 Humble di komputer ini.

## 1. Build

Jalankan sekali di awal, lalu setiap kali kode berubah:

```bash
docker/moveo.sh build
```

## 2. Pilih yang ingin dijalankan

Jalankan **satu saja**, di terminal pertama. Tutup dengan Ctrl+C sebelum menjalankan yang lain.

| Perintah | Yang terbuka |
|---|---|
| `docker/moveo.sh display` | RViz dan slider joint, tanpa fisika |
| `docker/moveo.sh sim` | Gazebo dan controller |
| `docker/moveo.sh moveit` | Gazebo, MoveIt, dan RViz |
| `docker/moveo.sh moveit obstacle:=true` | Sama, ditambah tiang penghalang |

Tambahkan `gui:=false` pada `sim` atau `moveit` agar jendela Gazebo tidak dibuka dan laptop lebih ringan.

## 3. Buka terminal kedua

Semua perintah di bagian 4–6 dijalankan di sini, saat `sim` atau `moveit` masih berjalan:

```bash
docker exec -it moveo-sim bash
source /opt/ros/jazzy/setup.bash && source .jazzy/install/local_setup.bash
```

## 4. Pick-and-place (perlu `moveit`)

```bash
ros2 run moveo_moveit_config pick_place.py cube -0.10 0.375                  # pindahkan kubus
ros2 run moveo_moveit_config pick_place.py cube 0 0.388 --cycles 4           # bolak-balik empat kali
ros2 run moveo_moveit_config pick_place.py cylinder 0.19 0.338 --cycles 2    # silinder, pergi dan kembali
```

Angkanya adalah X dan Y tujuan dalam meter. Jaraknya dari sumbu J1 harus 0,36–0,39 m dan letaknya di atas meja. Hasil yang benar: `Hasil: SUCCESS`.

## 5. Gerakkan ujung lengan (perlu `moveit`)

```bash
# X Y Z [meter]  ROLL PITCH YAW [derajat]
ros2 run moveo_moveit_config move_to_pose.py 0.38 0 0.22 0 180 0       # depan, gripper ke bawah
ros2 run moveo_moveit_config move_to_pose.py 0.38 0 0.17 --linear      # turun lurus 5 cm
ros2 run moveo_moveit_config move_to_pose.py 0.35 0.15 0.50 0 90 45    # gripper mendatar
```

## 6. Gerakkan joint langsung (`sim` atau `moveit`)

Perintah ini **tidak menghindari tabrakan**.

Lengan ke pose siaga dalam 3 detik:

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], points: [{positions: [0, 0.52, 1.05, 0, 1.05, 0], velocities: [0, 0, 0, 0, 0, 0], time_from_start: {sec: 3}}]}}"
```

Gripper menutup sampai bukaan 30 mm (0 = terbuka 80 mm):

```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand \
  "{command: {name: [gripper_joint], position: [1.19]}}"
```

Keduanya berakhir dengan `SUCCEEDED`. Untuk melihat sudut joint: `ros2 topic echo /joint_states --once`.

## 7. Uji otomatis

Tutup semua simulasi dulu, karena beban komputer bisa membuat uji gagal:

```bash
docker/moveo.sh test
```

Hasil yang benar: `0 errors, 0 failures`. Lamanya sekitar 4 menit.

## 8. MATLAB (Windows atau Linux)

Dari folder repo, di Command Window MATLAB:

```matlab
cd matlab
animasi_moveo                % robot 3D bergerak, tabel DH
animasi_moveo('simpan')      % sama, sekaligus disimpan sebagai MP4
hasil = analisis_moveo();    % torsi, ruang kerja, payload; grafik ke docs/img/matlab
```

Tanpa MATLAB, grafik analisis bisa dibuat di Linux dengan `docker/moveo.sh analisis`. Animasi 3D perlu MATLAB.

## 9. Kirim perubahan ke GitHub

```bash
git status
git push
```

## Bila ada masalah

| Gejala | Yang dilakukan |
|---|---|
| `No module named 'rclpy._rclpy_pybind11'` | Perintah dijalankan di luar Docker. Ulangi dari bagian 3 |
| `container name "/moveo-sim" is already in use` | Simulasi lama masih terbuka. Tutup dengan Ctrl+C di terminalnya |
| `No such container: moveo-sim` | `sim` atau `moveit` belum berjalan |
| `package ... not found` atau `No executable found` | Jalankan `docker/moveo.sh build` |
| Gerak sangat lambat atau `CONTROL_FAILED` | Tutup program lain, atau pakai `gui:=false` |
| Node pick-and-place dihentikan saat memegang benda | Mulai ulang simulasi |
