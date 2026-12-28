# PHASE 02: URDF/Xacro

Package: [moveo_description](../moveo_ros2_ws/src/moveo_description). Dasar angkanya ada di [PHASE 01](phase01_analisis_mekanik.md), dengan label asal data yang sama.

![Pose nol dan pose siaga di RViz 2](img/phase02_rviz.png)

Kiri: pose nol. Kanan: pose siaga, J2 = 30°, J3 = 60°, J5 = 60°.

## Isi package

| File | Fungsi |
|---|---|
| `config/joints.yaml` | Satu-satunya sumber origin, sumbu, batas, effort, dan velocity joint. Ubah di sini |
| `config/inertials.yaml` | Massa dan inersia. Dibuat script, jangan diedit |
| `urdf/moveo.urdf.xacro` | Titik masuk |
| `urdf/common.xacro` | Pembaca YAML, warna, dan macro link |
| `urdf/arm.xacro` | Enam joint lengan dan `tool0` |
| `urdf/gripper.xacro` | Gripper: satu joint aktif, lima mimic |
| `meshes/visual`, `meshes/collision` | STL dalam meter, sudah di frame link. Lisensi MIT dari BCN3D |
| `scripts/build_meshes.py` | Membuat semua mesh dan inersia dari repo Moveo |
| `launch/display.launch.py` | robot_state_publisher, slider joint, RViz |
| `test/test_description.py` | Uji otomatis |

Folder `xacro/` dari rancangan awal digabung ke `urdf/`, karena isinya satu kesatuan.

## Keputusan yang diterapkan

- **J6:** smart servo koaksial, spacer 5 mm.
- **Pose nol:** tegak lurus, semua `rpy` nol.
- **J4:** default 2,0 N·m. Motor asli tersedia lewat `j4_geared:=false` (0,216 N·m). Massa `link_3` selalu memakai motor ber-gearbox.
- **Arah depan (+X):** menjauhi kotak elektronik, sejajar tepi papan. `world` berada di lantai, 80 mm di bawah permukaan papan.
- **NEMA 23:** panjang 112 mm sesuai BOM, bukan 54 mm seperti di CAD.

## Massa

| Link | Massa [kg] |
|---|---|
| `base_link` (diam) | 4,80 |
| `link_1` | 4,08 |
| `link_2` | 1,71 |
| `link_3` | 0,99 |
| `link_4` | 0,42 |
| `link_5` | 0,18 |
| `link_6` | 0,03 |
| Gripper lengkap | 0,10 |

Volume part berasal dari [CAD]. Semua massa berlabel **[EST]**: part cetak dianggap 50% padat dan homogen, dan sebagian massa motor diperkirakan dari volumenya. Yang paling berpengaruh adalah dua NEMA 23, masing-masing dianggap 1,5 kg. Bila sudah punya data asli, ubah `--fill` atau tabel `BODIES` di script, lalu jalankan ulang.

Beberapa STL punya celah kecil. Volumenya tetap sama saat mesh digeser 1 m, jadi celah itu tidak merusak hitungan massa dan inersia.

## Collision

Tiap link dipotong per daerah, lalu tiap potongan dibuat convex hull. Celah garpu di `link_1`, `link_2`, dan `link_4` dengan begitu tetap terbuka. Jumlahnya 200–1.550 segitiga per link, dari hingga 125 ribu di mesh visual.

- Mesh visual keluar dari collision paling jauh sekitar 4 mm, di area kecil `link_1`.
- Setiap joint disapu sepanjang rentangnya dengan joint lain di nol, dan tidak ada tabrakan. **Kombinasi beberapa joint belum diuji**, itu tugas MoveIt di PHASE 05.
- Pasangan yang memang menempel tidak diuji: `base_link`–`link_1`, `link_5`–`link_6`, `link_6`–`gripper_base`, serta gear dan pivot arm.

## Gripper

- Rentang 0–1,53 rad. Pada 0 bukaan 80 mm, pada 1,53 rad sekitar 3 mm. Ujung jari baru bersentuhan di 91° [HIT].
- Sumbu kiri dan kanan dibuat berlawanan, sehingga semua `multiplier` mimic bernilai 1. PHASE 01 menuliskannya sebagai −1, hasil geraknya sama.
- Pivot arm hanya mengikuti dan tidak menahan jari, karena URDF tidak mendukung rantai tertutup.

## Memasang ROS 2 Jazzy

Komputer ini berisi 402 paket Humble untuk Ubuntu 22.04 yang tidak bisa berjalan di 24.04. Langkah 1 menghapusnya. Simulasi `apt` pada 29 Desember 2026 menunjukkan hanya 402 paket `ros-humble-*` itu yang terhapus, tetapi tetap periksa daftarnya sebelum menjawab `Y`.

```bash
# 1. Hapus Humble yang rusak
sudo apt remove 'ros-humble-*'
sed -i 's#^source /opt/ros/humble/setup.bash#source /opt/ros/jazzy/setup.bash#' ~/.bashrc

# 2. Arahkan repository ke Ubuntu 24.04
sudo sed -i 's/ jammy main/ noble main/' /etc/apt/sources.list.d/ros2.list
sudo apt update

# 3. Pasang Jazzy
sudo apt install ros-jazzy-desktop ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  liburdfdom-tools python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
```

## Build dan jalankan

Dari `~/6-DOF-ARM/moveo_ros2_ws`:

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch moveo_description display.launch.py
```

Yang diharapkan: RViz menampilkan robot tegak dengan *Global Status: Ok*, dan jendela slider berisi **tujuh** joint, yaitu `joint_1` sampai `joint_6` dan `gripper_joint`. Slider J2, J3, dan J5 ke arah positif mencondongkan lengan ke +X.

Pengujian:

```bash
colcon test && colcon test-result --verbose
ros2 run tf2_ros tf2_echo world tool0     # saat launch berjalan, pose nol: z = 0,842
```

| Gejala | Penyebab |
|---|---|
| `No module named 'rclpy._rclpy_pybind11'` | Terminal masih memakai Humble. Buka terminal baru setelah langkah 1 |
| `package 'moveo_description' not found` | `source install/setup.bash` belum dijalankan |
| Robot tidak muncul, "No transform" | `joint_state_publisher` tidak berjalan |

## Acceptance criteria

Diuji di container resmi `ros:jazzy`, karena Jazzy belum terpasang di komputer ini.

| Kriteria | Status |
|---|---|
| Xacro dan `check_urdf` lolos | ✅ |
| Tepat enam joint lengan independen, ditambah satu gripper | ✅ |
| FK cocok dengan pose CAD | ✅ < 0,01 mm, tanpa offset lateral CAD |
| Spherical wrist: memutar J4–J6 tidak memindahkan wrist center | ✅ |
| Jari tetap sejajar, bukaan 80·cos(q) mm | ✅ |
| Inersia semua link valid secara fisik | ✅ |
| Model collision bebas tabrakan di rentang tiap joint | ✅ |
| Tampil benar di RViz 2 dengan TF yang sesuai | ✅ Tangkapan layar di atas |
| Jalan di komputer ini dengan slider | ⏳ Setelah Jazzy dipasang |

Catatan: di RViz, bodi motor dan papan tampil hampir hitam walau materialnya cokelat. Penyebabnya belum ditemukan dan hanya memengaruhi tampilan.

## Untuk PHASE 03

- Friction dan damping belum diisi.
- Gear, pivot arm, dan jari hanya 1–6 g. Benda seringan ini bisa membuat simulasi Gazebo bergetar, jadi harus diuji lebih dulu.
