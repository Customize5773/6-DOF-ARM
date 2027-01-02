---
title: "Pengembangan Simulator Robot Lengan 6-DOF Berbasis BCN3D Moveo dengan ROS 2, Gazebo, dan MoveIt 2 untuk Tugas Pick-and-Place"
subtitle: "Laporan Kemajuan: Tahap 1 sampai 7"
author:
  - "[Nama Penulis]"
  - "[NIM]"
  - "[Program Studi, Perguruan Tinggi]"
  - "[Dosen Pembimbing]"
date: "Januari 2027"
lang: id-ID
---

# ABSTRAK

BCN3D Moveo adalah robot lengan sumber terbuka dengan lima derajat kebebasan (DOF). Laporan ini membahas pengembangan simulatornya menjadi robot 6-DOF dengan gripper yang dikendalikan terpisah. Geometri sumbu diambil dari berkas CAD resmi, lalu dimodelkan dalam URDF/Xacro dan disimulasikan di Gazebo Harmonic. Pengendalian memakai ros2_control, sedangkan kinematika balik dan perencanaan gerak memakai MoveIt 2 pada ROS 2 Jazzy. Model dinamika dihitung secara terpisah di MATLAB untuk memeriksa torsi, kapasitas beban, dan batas percepatan.

Joint keenam yang sesumbu dengan alat membentuk pergelangan sferis. Analisis statis menunjukkan motor asli joint 4 (0,216 N·m) tidak memadai setelah modifikasi, sehingga simulator memakai torsi 2,0 N·m yang mengasumsikan penambahan gearbox. Torsi gravitasi dan Coriolis dari MATLAB cocok dengan Gazebo, dengan selisih median paling besar 0,02% torsi motor. TRAC-IK menyelesaikan 300 dari 300 pose uji dengan median 0,9 ms. Pada pengujian pick-and-place, kubus berhasil dipindahkan 5 dari 5 kali dengan galat letak 0,1–1,4 mm, dan silinder 4 dari 4 kali dengan galat 1,0–2,8 mm. Benda dipegang hanya oleh gaya gesek. Seluruh 66 kasus uji otomatis lulus. Hasil ini berlaku untuk simulasi; massa, gesekan, dan batas sudut masih memuat asumsi yang harus diukur pada robot fisik.

**Kata kunci:** robot lengan 6-DOF, BCN3D Moveo, ROS 2, Gazebo, MoveIt 2, pick-and-place

# ABSTRACT

BCN3D Moveo is an open-source robotic arm with five degrees of freedom (DOF). This report describes the development of a simulator that extends it to six DOF with a separately controlled gripper. Joint axes were extracted from the official CAD files, modelled in URDF/Xacro, and simulated in Gazebo Harmonic. The arm is controlled through ros2_control, while inverse kinematics and motion planning use MoveIt 2 on ROS 2 Jazzy. An independent dynamic model in MATLAB was used to examine torque, payload, and acceleration limits.

The sixth joint is coaxial with the tool and forms a spherical wrist. Static analysis shows that the original joint 4 motor (0.216 N·m) is insufficient after the modification, so the simulator uses 2.0 N·m, which assumes an added gearbox. Gravity and Coriolis torques from MATLAB agree with Gazebo to within a median difference of 0.02% of motor torque. TRAC-IK solved 300 of 300 test poses with a median time of 0.9 ms. In pick-and-place tests, a cube was transferred in 5 of 5 attempts with placement errors of 0.1–1.4 mm, and a cylinder in 4 of 4 attempts with errors of 1.0–2.8 mm. Objects were held by friction alone. All 66 automated test cases passed. These results apply to simulation only; masses, friction, and joint limits include assumptions that must be measured on a physical robot.

**Keywords:** 6-DOF robotic arm, BCN3D Moveo, ROS 2, Gazebo, MoveIt 2, pick-and-place

# BAB 1 PENDAHULUAN

## 1.1 Latar Belakang

Robot lengan sumber terbuka memungkinkan pembelajaran robotika dengan biaya lebih rendah daripada robot industri. BCN3D Moveo adalah salah satunya: bagian strukturnya dicetak 3D, dan berkas CAD, daftar komponen, serta firmware-nya tersedia untuk umum [1]. Robot ini memiliki lima DOF. Posisi dan orientasi sembarang di ruang tiga dimensi memerlukan enam DOF, sehingga Moveo asli tidak dapat mencapai semua orientasi alat pada posisi yang terjangkau.

Penambahan joint keenam mengubah beban pada joint lain. Menguji perubahan itu langsung pada robot fisik berisiko merusak komponen dan menyulitkan pengulangan percobaan. Simulator memungkinkan rancangan, pengendali, dan algoritma perencanaan diperiksa lebih dulu. Agar hasilnya berguna, simulator harus dibangun dari parameter yang jelas asalnya dan diperiksa terhadap perhitungan yang terpisah.

## 1.2 Rumusan Masalah

1. Bagaimana merancang joint keenam pada BCN3D Moveo, dan apa akibatnya terhadap torsi joint yang sudah ada?
2. Bagaimana membangun model simulasi yang konsisten dengan data CAD dan perhitungan dinamika?
3. Bagaimana mengendalikan dan merencanakan gerak robot agar mencapai pose target tanpa menabrak lingkungan?
4. Seberapa berhasil dan seberapa teliti simulator menjalankan tugas pick-and-place?

## 1.3 Tujuan

1. Menghasilkan rancangan kinematika 6-DOF beserta analisis torsinya.
2. Membangun model robot dan lingkungan di Gazebo, serta memeriksanya terhadap model MATLAB.
3. Menerapkan pengendalian joint, kinematika balik, dan perencanaan gerak bebas tabrakan.
4. Menjalankan dan mengukur tugas pick-and-place yang dapat diulang.

## 1.4 Batasan Masalah

- Seluruh pengujian dilakukan dalam simulasi. Robot fisik belum dibuat.
- Massa, gesekan, redaman, dan sebagian batas sudut masih berupa estimasi.
- Backlash, kelenturan belt, dan kelenturan struktur tidak dimodelkan.
- Posisi benda dibaca langsung dari Gazebo, belum dari kamera.
- Benda uji adalah kubus 30 mm dan silinder berdiameter 30 mm setinggi 50 mm, dijepit tegak dari atas pada satu ketinggian meja.

## 1.5 Manfaat

Simulator ini menyediakan tempat menguji algoritma sebelum diterapkan pada robot fisik. Analisis torsinya juga menunjukkan bagian mekanik yang harus diubah bila versi 6-DOF dibangun.

# BAB 2 DASAR TEORI

## 2.1 Kinematika Maju

Kinematika maju menentukan pose alat dari sudut joint. Dengan transformasi homogen $T_i$ dari link $i-1$ ke link $i$, pose alat adalah [2], [3]

$$T_{0,tool}(q)=T_1(q_1)\,T_2(q_2)\cdots T_6(q_6)\,T_{tool} \qquad (2.1)$$

Pada pose nol robot ini, semua frame sejajar dan lengan tegak lurus ke atas. Orientasi alat menjadi

$$R=R_z(q_1)\,R_y(q_2+q_3)\,R_z(q_4)\,R_y(q_5)\,R_z(q_6) \qquad (2.2)$$

## 2.2 Kinematika Balik dan Pergelangan Sferis

Kinematika balik mencari sudut joint untuk pose alat tertentu. Bila tiga sumbu terakhir berpotongan di satu titik (*wrist center*), soal posisi dan orientasi dapat dipisahkan sehingga tersedia solusi analitik [3]. Cara lain adalah solusi numerik. TRAC-IK menjalankan dua metode numerik secara bersamaan, yaitu metode berbasis Newton dan optimasi kuadratik berurutan, lalu mengambil hasil yang lebih dulu memenuhi syarat [4].

## 2.3 Jacobian dan Singularitas

Jacobian $J(q)$ menghubungkan kecepatan joint dengan kecepatan alat:

$$\dot{x}=J(q)\,\dot{q} \qquad (2.3)$$

Pada konfigurasi singular, $\det J=0$ dan robot kehilangan sedikitnya satu arah gerak. Di dekatnya, gerak alat yang kecil dapat menuntut kecepatan joint yang sangat besar.

## 2.4 Dinamika Robot

Persamaan gerak robot dengan gesekan dinyatakan sebagai [2]

$$\tau=M(q)\,\ddot{q}+C(q,\dot{q})\,\dot{q}+g(q)+B\,\dot{q}+f_c\,\mathrm{sgn}(\dot{q}) \qquad (2.4)$$

dengan $M$ matriks inersia, $C$ suku Coriolis dan sentrifugal, $g$ torsi gravitasi, $B$ redaman, dan $f_c$ gesekan Coulomb.

## 2.5 Perencanaan Gerak

RRT-Connect menumbuhkan dua pohon acak dari konfigurasi awal dan tujuan sampai keduanya bertemu [5]. Algoritma ini tersedia dalam Open Motion Planning Library (OMPL) [6]. Hasilnya berupa lintasan geometris tanpa informasi waktu. *Time-Optimal Trajectory Generation* (TOTG) kemudian menentukan waktunya dengan mematuhi batas kecepatan dan percepatan [7].

## 2.6 Gaya Jepit

Benda yang dijepit dua jari tertahan oleh gesekan bila

$$2\,\mu\,N \ge m\,g \qquad (2.5)$$

dengan $N$ gaya normal tiap jari, $\mu$ koefisien gesek, dan $m$ massa benda. Syarat ini berlaku untuk benda diam. Percepatan lengan menambah gaya yang dibutuhkan.

## 2.7 Perangkat Lunak

ROS 2 menyediakan komunikasi antarproses untuk sistem robot [8]. Gazebo menyimulasikan robot beserta lingkungannya [9], dalam proyek ini dengan mesin fisika DART [10]. Kerangka ros_control memisahkan pengendali dari perangkat keras sehingga pengendali yang sama dapat dipakai pada simulasi dan robot fisik [11]; ros2_control adalah penerusnya untuk ROS 2. MoveIt 2 menggabungkan kinematika, pemeriksaan tabrakan, perencanaan, dan eksekusi gerak.

# BAB 3 METODOLOGI

## 3.1 Tahapan Pengembangan

Pekerjaan dibagi menjadi beberapa tahap. Setiap tahap memiliki kriteria keberhasilan dan harus lulus uji sebelum tahap berikutnya dimulai.

**Tabel 3.1** Tahapan pengembangan

| Tahap | Pekerjaan | Keluaran |
|---|---|---|
| 1 | Analisis mekanik dan rancangan 6-DOF | Parameter kinematika, pilihan joint 6 |
| 2 | Pemodelan URDF/Xacro | Model robot, massa, inersia, mesh tabrakan |
| 3 | Lingkungan dan fisika Gazebo | Simulasi stabil dengan meja dan benda uji |
| 4 | ros2_control | Pengendali lengan dan gripper |
| 5 | Kinematika dan MoveIt 2 | Gerak menuju pose target |
| 6 | Perencanaan gerak | Penghindaran tabrakan dan gerak lurus |
| 7 | Gripper dan pick-and-place | Node tugas yang dapat diulang |

Analisis MATLAB dikerjakan setelah tahap 3, sebelum tahap 4. Hasilnya menjadi batas percepatan pada tahap 4 sampai 7.

## 3.2 Arsitektur Sistem

![Arsitektur sistem](img/arsitektur.png)

**Gambar 3.1** Arsitektur sistem dan aliran data

Node tugas mengirim pose target ke MoveIt 2. MoveIt merencanakan trajectory, ros2_control menjalankannya, dan Gazebo menghitung fisikanya. Posisi benda dan sudut joint dikirim kembali sebagai umpan balik. Seluruh perangkat lunak berjalan di kontainer Docker agar lingkungannya dapat dibuat ulang.

**Tabel 3.2** Perangkat lunak

| Komponen | Yang dipakai |
|---|---|
| Sistem operasi dan kontainer | Ubuntu 24.04, Docker |
| Kerangka robot | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic (gz-sim 8), DART, pendeteksi kontak ODE, langkah 1 ms |
| Pengendali | ros2_control, 500 Hz |
| Perencana gerak | MoveIt 2: TRAC-IK, RRTConnect, TOTG |
| Analisis | MATLAB, diperiksa ulang dengan GNU Octave |

## 3.3 Sumber dan Keandalan Data

Geometri diambil dari repositori resmi BCN3D Moveo [1]. Setiap parameter diberi label asal agar hasil ukur tidak tercampur dengan asumsi.

**Tabel 3.3** Asal parameter utama

| Parameter | Asal | Keterangan |
|---|---|---|
| Posisi dan arah sumbu J1–J5, panjang link | CAD | Diperiksa ulang dengan skrip |
| Jumlah gigi dan tipe motor | CAD dan daftar komponen | |
| Torsi joint | Dihitung | Torsi tahan motor × rasio transmisi, tanpa rugi |
| Massa dan inersia | Estimasi | Volume CAD, PLA 1240 kg/m³, part cetak 50% padat |
| Gesekan dan redaman | Estimasi | Harus diukur pada robot fisik |
| Batas sudut | Dihitung dan estimasi | Terkecil dari sapuan tabrakan dan panjang belt; J4 dan J6 dari perkiraan kabel |
| Panjang modul J6 | Estimasi | Bergantung pada servo yang dipilih |

## 3.4 Rancangan Joint Keenam

Lima opsi dibandingkan: smart servo koaksial, NEMA 14 langsung, NEMA 17 tipis, motor di link 4 dengan belt melewati J5, dan joint di luar sumbu alat. Kriterianya adalah terjaganya pergelangan sferis, tambahan massa dan panjang, beban J4, serta kesulitan pembuatan. Opsi pertama dipilih karena mempertahankan pergelangan sferis, hanya memerlukan satu kabel, dan memberi beban J4 terkecil di antara opsi yang dihitung.

## 3.5 Parameter Kinematika

**Tabel 3.4** Parameter joint

| Joint | Sumbu | Jarak dari joint sebelumnya (mm) | Batas sudut | Torsi (N·m) | Kecepatan (rad/s) | Percepatan (rad/s²) |
|---|---|---|---|---|---|---|
| J1 | Z | 0 | ±110° | 3,57 | 2,0 | 7,0 |
| J2 | Y | 231,5 | ±85° | 30,2 | 2,0 | 9,0 |
| J3 | Y | 221,12 | ±75° | 8,7 | 0,9 | 9,0 |
| J4 | Z | 223,0 | ±170° | 2,0 | 2,0 | 9,0 |
| J5 | Y | 0 | ±70° | 0,618 | 2,0 | 9,0 |
| J6 | Z | 41,0 | ±150° | 1,4 | 2,0 | 9,0 |

Jarak diukur sepanjang Z pada pose nol, dimulai dari permukaan papan dasar. Frame `tool0` berada 45 mm setelah J6.

![Pose nol dan titik joint](../img/phase01_pose_nol.png)

**Gambar 3.2** Pose nol dan posisi joint dari data CAD

Parameter yang sama dinyatakan dalam konvensi Denavit-Hartenberg standar pada Tabel 3.5. Setiap transformasi adalah $T_i=R_z(\theta_i)\,D_z(d_i)\,D_x(a_i)\,R_x(\alpha_i)$. Nilai $d_6$ sudah termasuk jarak J6 ke `tool0`.

**Tabel 3.5** Parameter Denavit-Hartenberg standar

| i | θ | d (mm) | a (mm) | α |
|---|---|---|---|---|
| 1 | q1 | 231,5 | 0 | -90° |
| 2 | q2 - 90° | 0 | 221,12 | 0° |
| 3 | q3 + 90° | 0 | 0 | +90° |
| 4 | q4 | 223,0 | 0 | -90° |
| 5 | q5 | 0 | 0 | +90° |
| 6 | q6 | 86,0 | 0 | 0° |

Posisi *wrist center* $(x_w, y_w, z_w)$ terhadap permukaan papan, dengan $L_1=231{,}5$ mm, $L_2=221{,}12$ mm, dan $L_3=223$ mm, adalah

$$r=L_2\sin q_2+L_3\sin(q_2+q_3) \qquad (3.1)$$

$$z_w=L_1+L_2\cos q_2+L_3\cos(q_2+q_3) \qquad (3.2)$$

$$x_w=r\cos q_1,\qquad y_w=r\sin q_1 \qquad (3.3)$$

Untuk kinematika balik, dengan $s=z_w-L_1$:

$$\cos q_3=\frac{r^2+s^2-L_2^2-L_3^2}{2L_2L_3} \qquad (3.4)$$

$$q_2=\mathrm{atan2}(r,s)-\mathrm{atan2}(L_3\sin q_3,\;L_2+L_3\cos q_3) \qquad (3.5)$$

Sudut $q_4$, $q_5$, dan $q_6$ diperoleh dari $R_z(q_4)R_y(q_5)R_z(q_6)=R_{03}^{T}R$. Simulator memakai TRAC-IK, sedangkan solusi analitik dipakai dalam pengujian untuk memastikan apakah suatu target memang tidak terjangkau.

## 3.6 Pemodelan dan Pengendalian

Mesh tabrakan disederhanakan menjadi gabungan *convex hull* dengan 200–1.550 segitiga per link. Gripper memiliki satu joint aktif dan lima joint pengikut. Bukaannya adalah $w=80\cos q_g$ mm.

Lengan dikendalikan dengan perintah posisi karena motor stepper dan servo pada Moveo memang dikendalikan dengan posisi. Gerak dibatalkan bila suatu joint tertinggal lebih dari 0,1 rad dari trajectory, misalnya karena menabrak. Batas percepatan dihitung dengan syarat semua joint dipercepat bersamaan pada arah yang paling merugikan dengan paling banyak 80% torsi motor.

## 3.7 Perencanaan Gerak

Setiap gerak melalui urutan berikut: pose target, kinematika balik, pencarian lintasan bebas tabrakan, pengaturan waktu, pemeriksaan ulang, lalu eksekusi. Benda di lingkungan dibaca dari berkas dunia Gazebo sehingga ukurannya hanya ditulis di satu tempat. Jarak aman terhadap benda luar adalah 5 mm.

## 3.8 Alur Pick-and-Place

**Tabel 3.6** Urutan tugas dan pemeriksaannya

| Langkah | Tindakan | Pemeriksaan |
|---|---|---|
| Persiapan | Membaca posisi benda, membuka gripper | Tujuan kosong, terjangkau, dan jalur turunnya bebas |
| *Approach* | Menuju 8 cm di atas benda, lalu turun lurus | Seluruh garis lurus bebas tabrakan |
| *Grasp* | Menutup gripper | Bukaan jari sesuai lebar benda (±4 mm) |
| *Lift* | Benda didaftarkan sebagai bagian robot, lalu diangkat | Benda ikut terangkat |
| *Transfer* | Menuju atas tujuan, benda ikut diperhitungkan | Benda masih di antara jari |
| *Place* | Turun lurus ke meja | Seluruh garis lurus bebas tabrakan |
| *Release* | Membuka gripper dan naik | Posisi akhir benda diukur |

Benda dipegang hanya oleh kontak dan gesekan. Tidak ada sambungan buatan antara benda dan gripper di Gazebo. Bila satu pemeriksaan gagal, tugas berhenti dan langkah yang gagal dilaporkan.

## 3.9 Metode Pengujian

Pengujian dilakukan secara otomatis dengan `pytest` melalui `colcon test`. Galat letak adalah jarak mendatar antara posisi akhir benda dan tujuan. Beberapa uji memakai kontrol negatif, misalnya lengan tanpa penggerak harus jatuh dan gerak tanpa MoveIt harus menabrak tiang. Dengan cara ini, uji terbukti mampu mendeteksi kegagalan.

# BAB 4 HASIL DAN PEMBAHASAN

## 4.1 Analisis Mekanik dan Torsi

Kinematika maju dari parameter rancangan cocok dengan pose di CAD dengan selisih kurang dari 0,01 mm, setelah memperhitungkan pergeseran lateral 1,00 mm pada lengan bawah. Pergeseran itu dinilai sebagai kesalahan penempatan di CAD karena menyebabkan dua part saling menembus, sehingga model memakai nilai nol.

**Tabel 4.1** Torsi gravitasi terburuk dari model MATLAB

| Joint | Tanpa beban (N·m) | Beban 100 g (N·m) | Torsi motor (N·m) | Pemakaian pada 100 g |
|---|---|---|---|---|
| J2 | 7,39 | 7,99 | 30,2 | 26% |
| J3 | 2,16 | 2,54 | 8,7 | 29% |
| J4, dengan gearbox | 0,198 | 0,353 | 2,0 | 18% |
| J4, motor asli | 0,198 | 0,353 | 0,216 | 164% |
| J5 | 0,188 | 0,354 | 0,618 | 57% |
| J6 | 0,016 | 0,016 | 1,4 | 1% |

J1 tidak menahan gravitasi karena sumbunya tegak. Motor asli J4 tidak mampu menahan beban 100 g. Tanpa beban pun cadangannya hampir habis setelah gesekan diperhitungkan. Model MATLAB memperkirakan J4 berhenti di 1,22 rad, sedangkan di Gazebo joint itu berhenti di 1,20 rad. Karena itu versi fisik memerlukan gearbox pada J4.

![Torsi J4 tanpa gearbox](img/07_j4_mogok.png)

**Gambar 4.1** Torsi gravitasi J4 terhadap kemampuan motor asli

Kapasitas beban pada 50% torsi tahan dibatasi oleh J5, yaitu sekitar 73 g. Kubus uji 30 g dan silinder 40 g berada di bawah batas ini.

![Kapasitas beban](img/04_payload.png)

**Gambar 4.2** Kapasitas beban tiap joint pada 50% torsi tahan

Batas percepatan J1 adalah 7,1 rad/s² dan joint lain 9,4 rad/s². Perhitungan di MATLAB dan Octave berbeda sekitar 0,3 rad/s² karena memakai sampel acak. Simulator memakai nilai 7,0 dan 9,0 rad/s².

## 4.2 Ruang Kerja dan Singularitas

![Ruang kerja](img/02_ruang_kerja.png)

**Gambar 4.3** Ruang kerja pada bidang samping

Dengan gripper tegak ke bawah, ujung jari hanya mencapai permukaan meja pada cincin berjarak 0,350–0,424 m dari sumbu J1. Penyebab utamanya adalah batas J5 sebesar ±70°. Untuk pick-and-place, posisi 8 cm di atas benda juga harus terjangkau, sehingga rentangnya menyempit menjadi 0,354–0,397 m.

Determinan Jacobian di *wrist center* memenuhi

$$\left|\det J\right|=L_2L_3\left|\sin q_3\,\sin q_5\right|r \qquad (4.1)$$

Singularitas terjadi saat $q_3=0$, $q_5=0$, atau *wrist center* berada di atas sumbu J1. Pose tegak termasuk singular. Karena itu dipakai pose siaga ($q_2=30°$, $q_3=60°$, $q_5=60°$) dengan nilai singular terkecil 0,176.

![Peta singularitas](img/06_singularitas.png)

**Gambar 4.4** Peta manipulabilitas terhadap sudut J3 dan J5

## 4.3 Model dan Fisika Simulasi

![Robot di Gazebo](../img/phase03_gazebo.png)

**Gambar 4.5** Robot, meja, dan benda uji di Gazebo

Massa total robot di Gazebo adalah 12,295 kg, sama dengan URDF. Robot diam pada pose tegak, siaga, dan mendatar dengan galat di bawah 10⁻¹² rad. Saat menabrak papan atau meja, lengan berhenti lalu dapat kembali bergerak normal.

Untuk memeriksa dinamika, satu gerak enam joint direkam dari Gazebo dan torsinya dihitung ulang di MATLAB. Selisih mediannya paling besar 0,02% dari torsi motor. Nilai `effort` dari Gazebo ternyata hanya memuat gravitasi dan Coriolis. Dengan demikian, perbandingan ini membuktikan kedua suku tersebut, tetapi bukan suku percepatan. Suku percepatan diperiksa secara terpisah melalui keseimbangan energi.

![MATLAB dan Gazebo](img/11_model_vs_gazebo.png)

**Gambar 4.6** Torsi model MATLAB dibandingkan dengan Gazebo

Pemilihan pendeteksi tabrakan berpengaruh besar. Pada pendeteksi bawaan DART lengan menembus papan, FCL menyebabkan getaran terus-menerus, dan Bullet terlalu lambat. ODE dipilih karena lengan berhenti tanpa bergetar.

## 4.4 Pengendalian

**Tabel 4.2** Hasil uji pengendali

| Pengujian | Hasil |
|---|---|
| Gerak enam joint bersamaan | Galat akhir di bawah 0,0004 rad |
| Trajectory 24 titik, sampai 90% batas kecepatan | Tertinggal paling besar 0,030 rad; bentuk lintasan meleset 0,0003 rad |
| J1 diminta ke 3,0 rad (di luar batas) | Berhenti di 1,899 rad dan perintah dinyatakan gagal |
| J3 diminta bergerak terlalu cepat | Puncak 0,83 rad/s dari batas 0,9 rad/s |
| Effort J2 pada lengan mendatar | 7,35 N·m, hasil hitungan 7,33 N·m |
| Menabrak papan dan meja | Gerak dibatalkan, lengan diam |

Keterlambatan terhadap trajectory setara jeda sekitar 20 ms dan sama untuk semua joint. Akibatnya bentuk lintasan tetap terjaga walaupun waktunya sedikit bergeser.

## 4.5 Kinematika Balik

**Tabel 4.3** Perbandingan solver pada 300 pose terjangkau, batas waktu 0,1 s

| Solver | Berhasil | Median waktu |
|---|---|---|
| KDL | 290/300 (96,7%) | 1,7 ms |
| pick_ik | 272/300 (90,7%) | 13,4 ms |
| TRAC-IK, mode bawaan | 300/300 (100%) | 51 ms |
| TRAC-IK, mode *Speed* (dipakai) | 300/300 (100%) | 0,9 ms |

Kinematika juga diperiksa dengan skrip MATLAB yang dijalankan di GNU Octave. Pada 200 konfigurasi acak, tabel DH menghasilkan pose yang sama dengan model URDF (selisih di bawah 10⁻¹²). Kinematika balik analitik mengembalikan sudut semula dengan selisih di bawah 10⁻⁹ rad pada konfigurasi yang jauh dari singularitas. Hasilnya ditampilkan sebagai animasi 3D yang menggerakkan keenam joint satu per satu, lalu menjalankan urutan pick-and-place.

![Animasi kinematika](img/animasi_matlab.png)

**Gambar 4.7** Animasi kinematika 3D: bentuk robot dari CAD, kerangka dengan frame DH, dan sudut joint

TRAC-IK mode *Speed* dipilih karena paling andal sekaligus tercepat. Pada lima pose target di Gazebo, termasuk pose miring dan mendatar, galat terbesarnya 0,99 mm dan 0,78°. Galat ini terutama berasal dari toleransi target yang ditetapkan, yaitu 1 mm dan 0,57° per sumbu.

![MoveIt](img/phase05_moveit.png)

**Gambar 4.8** Lengan pada pose target di RViz. Warna oranye adalah penanda tujuan yang belum digeser

## 4.6 Penghindaran Tabrakan

![Planning scene](img/phase06_planning_scene.png)

**Gambar 4.9** Benda lingkungan yang dikenal perencana (hijau), termasuk tiang penghalang

**Tabel 4.4** Hasil uji perencanaan gerak

| Pengujian | Hasil |
|---|---|
| 20 rencana melewati tiang | 20 berhasil, tidak ada yang bertabrakan |
| Empat gerak memutari tiang di Gazebo | Tiang bergeser kurang dari 0,5 mm |
| Pembanding: gerak joint langsung tanpa MoveIt | Menabrak tiang |
| Gerak lurus 5 cm | Menyimpang 0,04 mm |
| Gerak lurus menembus tiang | Hanya 22% lintasan yang bebas; tanpa pemeriksaan tabrakan 100% |
| Target di dalam kubus, meja, dan tiang | Ditolak |

Penyimpangan bentuk lintasan saat dijalankan adalah 1,9 mm di ujung lengan, lebih kecil dari jarak aman 5 mm. Karena RRT-Connect bersifat acak, sebagian kecil rencana ditolak pada pemeriksaan akhir. Program mengatasinya dengan merencanakan ulang sebelum lengan bergerak.

## 4.7 Pick-and-Place

![Kubus dibawa](img/phase07_pick_place.png)

**Gambar 4.10** Kubus yang sedang dibawa (ungu) diperhitungkan sebagai bagian robot

**Tabel 4.5** Hasil uji pick-and-place

| Pengujian | Hasil |
|---|---|
| Kubus 30 mm, 30 g | 5 dari 5 berhasil, galat letak 0,1–1,4 mm |
| Silinder Ø30 × 50 mm, 40 g | 4 dari 4 berhasil, galat letak 1,0–2,8 mm |
| Kubus ditahan 5 detik | Bergeser paling besar 0,4 mm |
| Kubus setelah digoyang | Bergeser 0,8 mm |
| Benda lain dan tiang | Bergeser kurang dari 1 mm |
| Tujuan di luar jangkauan atau sudah ditempati | Ditolak sebelum lengan bergerak |
| Posisi benda yang dilaporkan salah | Kegagalan menjepit terdeteksi |

Pada putaran uji sebelumnya dengan versi program yang hampir sama, geseran setelah digoyang mencapai 2,3 mm dan galat silinder 3,0 mm. Karena itu ketelitian letak dinyatakan sekitar 3 mm. Jumlah percobaan masih kecil sehingga hasil ini belum cukup untuk menyimpulkan tingkat keberhasilan secara statistik.

Gaya jepit ideal diturunkan dari prinsip kerja virtual, dengan $\tau_g=1{,}27$ N·m dan panjang lengan jari $a=0{,}04$ m:

$$N=\frac{\tau_g}{2\,a\,\sin q_g} \qquad (4.2)$$

Untuk benda selebar 30 mm, $q_g=1{,}19$ rad sehingga $N=17{,}1$ N. Sensor kontak di Gazebo mengukur 15,8 N per jari saat gripper diperintah menutup penuh, dan median 15,4 N saat benda ditahan oleh node tugas. Menurut persamaan (2.5) dengan $\mu=0{,}6$, kubus 30 g hanya memerlukan sekitar 0,25 N per jari. Kedekatan nilai ukur dan nilai ideal tidak membuktikan bahwa mekanismenya sama: di simulasi setiap joint gripper memiliki torsinya sendiri, sedangkan gripper asli memakai satu servo untuk dua jari.

## 4.8 Kendala dan Penyelesaian

**Tabel 4.6** Kendala utama

| Kendala | Penyebab | Penyelesaian |
|---|---|---|
| Joint bergetar atau macet tepat di batasnya | Batas joint dan penggerak di DART aktif bersamaan | Batas perintah dibuat sedikit lebih sempit dari batas URDF |
| J1 melewati target 0,06 rad | Torsi tidak cukup untuk berhenti mendadak | Batas percepatan dari analisis MATLAB |
| Gripper tidak pernah dinyatakan selesai menjepit | Jari bergetar halus setelah kontak | Ambang kecepatan berhenti disesuaikan dengan hasil ukur |
| Silinder meleset sampai 9,9 mm | Silinder menggelinding di antara jari yang bergetar | Perintah gripper dibatasi 0,01 rad melewati kontak dan geseran dikoreksi |
| Jalur turun terhalang di tujuan | Konfigurasi pergelangan tidak sesuai untuk turun | Konfigurasi dihitung dari titik bawah ke atas |

## 4.9 Rekapitulasi Pengujian

**Tabel 4.7** Hasil uji otomatis penuh, 2 Januari 2027

| Kelompok uji | Jumlah kasus | Lulus |
|---|---|---|
| Model robot | 11 | 11 |
| Fisika | 10 | 10 |
| Pengendali | 14 | 14 |
| Kinematika dan MoveIt | 14 | 14 |
| Perencanaan gerak | 10 | 10 |
| Pick-and-place | 7 | 7 |
| **Total** | **66** | **66** |

Waktu pengujian 3 menit 38 detik. Ringkasan `colcon` menampilkan 72 karena turut menghitung enam berkas uji sebagai entri CTest.

Hasil pengujian bergantung pada beban komputer. Pada satu pengujian sebelumnya, saat simulasi lain masih berjalan dan frekuensi CPU turun, kecepatan simulasi hanya 0,28 kali waktu nyata dan uji perencanaan melewati batas waktu. Kedua uji lulus setelah simulasi lain ditutup. Batas waktu uji perencanaan juga dinaikkan dari 240 menjadi 600 detik, meskipun pada pengujian akhir kelompok itu selesai dalam 107 detik.

## 4.10 Keterbatasan

1. **Parameter belum terukur.** Massa, gesekan, redaman, dan batas sudut masih memuat asumsi. Kapasitas beban dan batas percepatan akan berubah bila nilainya berubah.
2. **Torsi motor terlalu optimistis.** Perhitungan memakai torsi tahan, padahal torsi stepper menurun saat berputar.
3. **Mekanisme gripper berbeda.** DART tidak mendukung joint pengikut, sehingga enam joint gripper digerakkan dengan perintah yang sama.
4. **Posisi benda ideal.** Galat kamera belum diperhitungkan.
5. **Cakupan jepitan terbatas.** Benda yang roboh, orientasi lain, dan ketinggian meja lain belum diuji.

# BAB 5 PENUTUP

## 5.1 Kesimpulan

1. Joint keenam koaksial mempertahankan pergelangan sferis, tetapi meningkatkan beban J4. Motor asli J4 terpakai 164% pada beban 100 g, sehingga robot fisik memerlukan gearbox. Dengan gearbox itu, J5 menjadi pembatas beban pada sekitar 73 g.
2. Model simulasi konsisten dengan data CAD (selisih kinematika di bawah 0,01 mm) dan dengan model MATLAB untuk suku gravitasi dan Coriolis (selisih median paling besar 0,02% torsi motor).
3. Robot mencapai pose target dengan galat paling besar 0,99 mm dan 0,78°. Dari 20 rencana melewati tiang, tidak ada yang bertabrakan.
4. Pick-and-place berhasil pada seluruh sembilan pemindahan dengan ketelitian letak sekitar 3 mm, hanya dengan gaya gesek.

## 5.2 Saran dan Rencana Lanjutan

1. Menambahkan kamera virtual dan deteksi benda dengan OpenCV sebagai pengganti posisi dari Gazebo, lalu mengukur pengaruh galatnya terhadap keberhasilan menjepit.
2. Memperbanyak percobaan pick-and-place dengan posisi acak agar tingkat keberhasilannya dapat dinyatakan secara statistik.
3. Mengukur massa, gesekan, kurva torsi motor, dan batas sudut pada komponen asli.
4. Merancang ulang dudukan J4 agar dapat memuat motor dengan gearbox.

# DAFTAR PUSTAKA

[1] BCN3D Technologies, "BCN3D Moveo," repositori GitHub, 2016. Tersedia: <https://github.com/BCN3D/BCN3D-Moveo>

[2] K. M. Lynch dan F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press, 2017. doi: 10.1017/9781316661239

[3] B. Siciliano, L. Sciavicco, L. Villani, dan G. Oriolo, *Robotics: Modelling, Planning and Control*. London: Springer, 2009. doi: 10.1007/978-1-84628-642-1

[4] P. Beeson dan B. Ames, "TRAC-IK: An open-source library for improved solving of generic inverse kinematics," dalam *Proc. IEEE-RAS 15th Int. Conf. Humanoid Robots*, 2015, hlm. 928–935. doi: 10.1109/HUMANOIDS.2015.7363472

[5] J. J. Kuffner dan S. M. LaValle, "RRT-Connect: An efficient approach to single-query path planning," dalam *Proc. IEEE Int. Conf. Robotics and Automation*, 2000, hlm. 995–1001. doi: 10.1109/ROBOT.2000.844730

[6] I. A. Sucan, M. Moll, dan L. E. Kavraki, "The Open Motion Planning Library," *IEEE Robotics & Automation Magazine*, vol. 19, no. 4, hlm. 72–82, 2012. doi: 10.1109/MRA.2012.2205651

[7] T. Kunz dan M. Stilman, "Time-optimal trajectory generation for path following with bounded acceleration and velocity," dalam *Robotics: Science and Systems VIII*, 2012. doi: 10.15607/RSS.2012.VIII.027

[8] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, dan W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, vol. 7, no. 66, 2022. doi: 10.1126/scirobotics.abm6074

[9] N. Koenig dan A. Howard, "Design and use paradigms for Gazebo, an open-source multi-robot simulator," dalam *Proc. IEEE/RSJ Int. Conf. Intelligent Robots and Systems*, 2004, hlm. 2149–2154. doi: 10.1109/IROS.2004.1389727

[10] J. Lee dkk., "DART: Dynamic Animation and Robotics Toolkit," *The Journal of Open Source Software*, vol. 3, no. 22, hlm. 500, 2018. doi: 10.21105/joss.00500

[11] S. Chitta dkk., "ros_control: A generic and simple control framework for ROS," *The Journal of Open Source Software*, vol. 2, no. 20, hlm. 456, 2017. doi: 10.21105/joss.00456

# LAMPIRAN A. CARA MENGULANG PENGUJIAN

Kode sumber: <https://github.com/Customize5773/6-DOF-ARM>

```bash
docker/moveo.sh build
docker/moveo.sh test        # uji otomatis, tanpa simulasi lain yang berjalan
docker/moveo.sh moveit      # simulasi dengan Gazebo dan RViz
```

Pick-and-place dari terminal kedua:

```bash
docker exec -it moveo-sim bash
source /opt/ros/jazzy/setup.bash && source .jazzy/install/local_setup.bash
ros2 run moveo_moveit_config pick_place.py cube -0.10 0.375
ros2 run moveo_moveit_config pick_place.py cylinder 0.19 0.338 --cycles 2
```

Dari folder `matlab`, analisis dijalankan dengan `hasil = analisis_moveo();` dan animasi kinematika dengan `animasi_moveo`.

Rincian teknis tiap tahap tersedia di folder `docs` pada repositori.
