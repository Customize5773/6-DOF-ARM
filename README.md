# 6-DOF-ARM

Simulator BCN3D Moveo yang dikembangkan menjadi 6-DOF + gripper, dengan ROS 2 Jazzy, Gazebo Harmonic, ros2_control, dan MoveIt 2.

Desain mekanik asli: [BCN3D Moveo](https://github.com/BCN3D/BCN3D-Moveo) (MIT, © 2016 BCN3D Technologies). Versi asli 5-DOF. Joint keenam adalah modifikasi proyek ini.

| Phase | Status |
|---|---|
| 01 Analisis mekanik dan desain 6-DOF | [Selesai](docs/phase01_analisis_mekanik.md) |
| 02 URDF/Xacro | [Selesai, lulus uji di container Jazzy](docs/phase02_urdf.md) |
| 03 World dan fisika Gazebo | [Selesai](docs/phase03_gazebo.md) |
| 04 ros2_control | [Selesai](docs/phase04_ros2_control.md) |
| 05 Kinematika dan MoveIt 2 | [Selesai](docs/phase05_moveit.md) |
| 06 Perencanaan gerak dan penghindaran tabrakan | [Selesai](docs/phase06_perencanaan_gerak.md) |
| 07 Gripper dan pick-and-place | [Berfungsi, menunggu uji penuh](docs/phase07_pick_and_place.md) |
| 08 | Belum dimulai |

Perhitungan dan grafik: [analisis MATLAB](docs/analisis_matlab.md).

## Lisensi

Kode proyek ini: [MIT](LICENSE). Mesh di `moveo_description/meshes` diturunkan dari BCN3D Moveo dan tetap memakai [lisensi MIT aslinya](moveo_ros2_ws/src/moveo_description/meshes/LICENSE_BCN3D_MOVEO).
