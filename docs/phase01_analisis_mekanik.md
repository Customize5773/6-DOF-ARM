# PHASE 01: Analisis Mekanik dan Desain 6-DOF

Status: **menunggu persetujuan** desain J6 dan pose nol (bagian 9). Belum ada URDF.

Sumber: [BCN3D/BCN3D-Moveo](https://github.com/BCN3D/BCN3D-Moveo), commit `0866a92` (3 Okt 2016), lisensi MIT.

Setiap angka diberi label asalnya:

| Label | Arti |
|---|---|
| **[CAD]** | Dibaca dari transformasi komponen `.SLDASM` atau diukur dari STL |
| **[BOM]** / **[MAN]** | Tertulis di BOM / manual |
| **[HIT]** | Dihitung dari data di atas |
| **[EST]** | Estimasi atau asumsi, harus diganti sebelum dipakai untuk robot fisik |
| **[TBD]** | Belum diketahui |

Angka [CAD] untuk sumbu, panjang link, dan jumlah gigi bisa diulang dengan [phase01_verify.py](phase01_verify.py).

## 1. Ringkasan

1. Moveo asli adalah lengan **5-DOF** dengan urutan yaw, pitch, pitch, roll, pitch. J1 berpotongan dengan J2, J3 dengan J4, dan J4 dengan J5.
2. Gripper sudah terpusat pada garis yang melewati titik potong J4 dan J5. J6 yang sesumbu dengan garis itu menghasilkan **spherical wrist**, sehingga IK punya solusi analitik.
3. **Rekomendasi J6:** smart servo koaksial antara flange 4M2 dan gripper, dengan spacer minimal 5 mm.
4. **Hambatan utama adalah J4, bukan J6.** J4 digerakkan langsung 1:1 oleh motor 0,216 N·m. Dengan payload 100 g, versi 5-DOF asli sudah memakai sekitar 91% torsi itu. Dengan J6, kebutuhannya menjadi sekitar 162%. Robot fisik memerlukan J4 dengan gearbox.
5. Repositori tidak memuat batas sudut joint, massa, atau inersia.

## 2. Audit repositori

| Sumber | Isi | Kegunaan |
|---|---|---|
| `CAD files/` | Part dan assembly SolidWorks | Posisi dan arah semua sumbu. Dibaca tanpa SolidWorks dari component tree di dalam file |
| `STL files/` | 32 file part cetak | Bentuk, volume, jumlah gigi. Satuan mm, origin digeser per part, jadi **bukan** frame joint |
| `BOM/` | Motor, bearing, pulley, baut | Tipe motor dan transmisi |
| `USER MANUAL/` | Langkah perakitan, 45 halaman | Bagian mana yang diam dan mana yang berputar |
| `FIRMWARE/` | Marlin untuk RAMPS 1.4 | Terbatas, lihat bawah |

Firmware **tidak bisa dijadikan acuan kinematika**:

- Batas 0–205 dan 0–200 adalah nilai printer 3D, dan software endstop dimatikan.
- Hanya 4 sumbu (X, Y, Z, E) yang aktif.
- `DEFAULT_AXIS_STEPS_PER_UNIT` = 128,5 / 45,5 / 206,8. Nilai ini tidak cocok persis dengan langkah per derajat hasil hitungan pada 1/16 microstep (J1 89,8; J2 48,9; J3 201). Pemetaan sumbu ke joint juga tidak didokumentasikan.

Ketidakcocokan antar-sumber:

| Hal | CAD | BOM / manual | Dampak |
|---|---|---|---|
| Panjang bodi NEMA 23 (J2) | 54 mm | 112 mm | Motor asli menonjol sekitar 58 mm lebih jauh di tiap sisi. Collision dan massa link 1 ikut berubah |
| Poros J2 | 140 mm | 134 mm | Kecil |
| Poros J3 | 121 mm | 114 mm | Kecil |
| Poros J4 | Polos 50 mm | Batang ulir M8 42 mm | Kecil |
| Servo gripper | Futaba S3003 | Servo 55 g, 13 kg·cm | Dimensi servo perlu diukur |
| Posisi lateral forearm | Meleset 1,00 mm | Tidak disebut | Salah posisi di CAD, lihat bagian 4 |

## 3. Struktur link dan joint asli

| Link | Part cetak | Aktuator yang menempel |
|---|---|---|
| `base_link` (diam) | Papan kayu, 1M2, 1M3, kotak elektronik | Motor J1 |
| `link1` | 1M1, 2M1, tensioner T2M1D dan T2M1I, Tapa 2M1 | Dua motor J2 |
| `link2` (lengan atas) | 2M2H, 2M2M, 3M1, tensioner T3M1, Tapa 3M1 | Motor J3 |
| `link3` (forearm) | 3M2, 3M2C | Motor J4 |
| `link4` | 4M1, tensioner T4M1, Tapa 4M1, Tapa TBB | Motor J5 |
| `link5` | 4M2, 4M2C | Tidak ada |
| Gripper | Top/Bottom Plate, 2 gear arm, 2 pivot arm, 2 jari | Servo gripper |

Nama file CAD bisa menyesatkan: "Rotary Plate" (1M2) justru **diam**, dibaut ke papan. Yang berputar adalah 1M1 (manual hal. 33–35).

Bearing [BOM][MAN]:

- Setiap joint J1–J5 ditumpu dua 608ZZ (total 10).
- J1 juga ditopang delapan rol 625ZZ di tepi 1M2, yang menahan momen guling lengan.
- Tensioner memakai 624ZZ (J2, J3) dan 623ZZ (J5).

### Transmisi

| Joint | Motor [BOM] | Transmisi | Rasio | Torsi tahan ideal di joint [HIT] |
|---|---|---|---|---|
| J1 | NEMA 17, 3600 g·cm | Belt T5, 10T ke 101T | 10,1 | 3,57 N·m |
| J2 | 2 × NEMA 23, 28 kg·cm | Belt T5, 14T ke 77T | 5,5 | 30,2 N·m |
| J3 | NEMA 17 + planetary, 2 N·m | Belt T5, 14T ke 61T | 4,36 setelah gearbox (total 22,6) | 8,7 N·m |
| J4 | NEMA 17 pendek, 2200 g·cm | Kopling kaku 5–8 mm | **1,0** | **0,216 N·m** |
| J5 | NEMA 14, 1400 g·cm | Belt T5, 10T ke 45T | 4,5 | 0,618 N·m |

- Jumlah gigi roda besar adalah [CAD], gigi pulley kecil [BOM].
- Planetary dijual sebagai "5:1", tetapi [beberapa penjual](https://www.omc-stepperonline.com/nema-17-stepper-motor-bipolar-l-48mm-w-gear-ratio-5-1-planetary-gearbox-17hs19-1684s-pg5) mencantumkan 5,18:1. BOM menulis step 0,35°, yang setara 5,14:1. Hitung gigi atau ukur pada unit asli.
- Torsi tahan ideal belum dikurangi efisiensi dan penurunan torsi saat motor berputar.

**Perlakuan di simulasi:** setiap joint dimodelkan sebagai joint langsung dengan aktuator ekuivalen, dan rasio dimasukkan ke batas effort serta velocity. Belt tidak disimulasikan. Konsekuensinya, backlash, kelenturan belt, dan inersia rotor yang terefleksi tidak muncul. Untuk stepper dengan rasio besar (J2, J3), inersia rotor nanti bisa ditambahkan sebagai armature atau damping.

## 4. Geometri terukur

![Pose nol dengan titik joint](img/phase01_pose_nol.png)

| Besaran | Nilai | Label |
|---|---|---|
| J1 ⟂ J2 | 90,000°, berpotongan | [CAD] |
| J2 ∥ J3 | 0,000° | [CAD] |
| J3 ⟂ J4, J4 ⟂ J5 | 90,000°, berpotongan | [CAD] |
| Tinggi J2 dari permukaan papan | 231,50 mm | [CAD] |
| J2 ke J3 | 221,12 mm | [CAD] |
| J3 ke wrist center (J4 ∩ J5) | 223,00 mm | [CAD] |
| Wrist center ke flange 4M2 | 41,0 mm | [CAD] |
| Wrist center ke ujung jari, gripper terbuka | 132,6 mm | [CAD] |

Pemeriksaan silang yang sudah dilakukan:

- Tinggi J2 cocok dengan tumpukan part: 66 (sisi bawah 1M1) + 25,5 + 140 = 231,5 mm.
- J2 ke J3 cocok dengan STL: 78,52 + 142,60 = 221,12 mm.
- FK dengan panjang link di atas, pada sudut pose CAD (J2 = 42,49°, J3 = 26,78°, J4 = 8,17°, J5 = 52,77°), menghasilkan elbow, wrist center, dan arah tool yang sama dengan CAD. Selisihnya di bawah 0,01 mm **bila offset lateral 1 mm ikut dimasukkan**. Model usulan memakai offset 0, jadi wrist center-nya berbeda 1,00 mm dari CAD.

**Offset 1 mm.** Di CAD, bidang tengah forearm meleset 1,00 mm ke samping. Akibatnya 3M2 menembus dinding 3M1 sebesar 0,25 mm. Bila digeser 1 mm ke tengah, tabrakan hilang dan celah menjadi 0,75 mm per sisi. Ini kesalahan penempatan di CAD, jadi model memakai offset **0**.

### Rentang gerak

Ada dua pembatas yang dihitung terpisah:

- **Tabrakan part padat:** sapuan STL, dengan bodi motor disederhanakan menjadi kotak.
- **Belt:** roda besar punya sektor tanpa gigi, dan BOM mencantumkan belt potongan 1,8 m. Bila ujung belt dijepit di tepi sektor itu, belt mulai lepas dari roda setelah sudut tertentu. Estimasi ini mengabaikan tensioner, dan posisi klem adalah asumsi.

| Joint | Bebas tabrakan [HIT] | Estimasi belt [EST] | Usulan batas simulasi [EST] |
|---|---|---|---|
| J1 | 360°, dengan catatan di bawah | ±115° | ±110° |
| J2 | −115° … +116° | ±85° | ±85° |
| J3 | −126° … +126° | ±75° | ±75° |
| J4 | Tidak disapu | Tanpa belt, dibatasi kabel | ±170° |
| J5 (asli) | −109° … +117° | ±70° | ±70° |
| J6 (desain) | Bebas berputar bila ada spacer, lihat bagian 6 | Tanpa belt, dibatasi kabel servo gripper | ±150° |

Pada J2, J3, dan J5, sektor tanpa gigi berada tepat di seberang pulley motor saat pose nol, jadi rentangnya simetris.

Catatan J1:

- Estimasi belt J1 paling lemah. Roda J1 punya satu sektor tanpa gigi selebar 13,8°, dan posisinya pada pose CAD tidak cocok dengan asumsi klem di atas. Titik tengah rentang J1 terhadap papan harus diukur.
- Kotak elektronik (disederhanakan menjadi balok) menyentuh tepi 1M1 dengan selisih sekitar 0,2 mm. Jarak sebenarnya perlu dicek saat perakitan.
- Motor J2 lewat sekitar 13 mm di atas motor J1 dan kotak elektronik.

Skrip sapuan tabrakan dan pengukuran sektor hanya sekali pakai dan tidak disimpan di repo. Tabrakan akan diuji ulang di PHASE 05 lewat MoveIt.

## 5. Gripper

Gripper terpisah dari enam DOF lengan. Mekanismenya satu servo, dua gear arm yang bertautan, dan dua pivot arm.

- Jarak antar-poros gear arm dan pivot arm sama-sama 40 mm. Titik tetap dan titik geraknya bergeser dengan vektor yang sama (7, 20 mm), jadi tiap sisi adalah **parallelogram** dan jari bergeser tanpa berputar. [CAD]
- Bukaan sekitar 80·cos θ mm dan ujung jari maju 40·sin θ mm, dengan θ = 0 saat lengan jari tegak lurus sumbu tool. [HIT] Sudut tutup maksimum sebenarnya masih [TBD].

URDF tidak mendukung rantai tertutup. Rencananya satu joint aktif (`gripper_joint`), dan joint lain dibuat **mimic** (gear lawan −1, jari −1 agar tetap sejajar).

## 6. Opsi joint keenam

Yang membatasi desain:

- J6 harus sesumbu garis tool agar spherical wrist terjaga.
- Panjang modul menambah lengan beban pada J4 dan J5.
- Enam driver TB6560 di BOM sudah habis untuk enam motor (J2 memakai dua). Stepper J6 perlu driver ketujuh.
- Celah garpu 4M1 sempit. Bila gripper diputar J6 langsung di flange tanpa spacer, pelatnya menabrak 4M1 mulai J5 = −45°.

| | A. Smart servo koaksial | B. NEMA 14 langsung | C. NEMA 17 pancake | D. Motor di 4M1, belt melewati J5 | E. J6 di luar sumbu tool |
|---|---|---|---|---|---|
| Struktur | Modul di antara 4M2 dan gripper | Sama, lebih panjang | Sama, pendek dan lebar | Rombak 4M1 dan 4M2 | Braket samping |
| Tambahan massa [EST] | ±0,11 kg | ±0,25 kg | ±0,19 kg | Kecil di ujung | ±0,11 kg |
| Tambahan panjang [EST] | 45 mm | 58 mm | 36 mm | ±10 mm | ±15 mm |
| Spherical wrist | Ya | Ya | Ya | Ya, tetapi J5 dan J6 terkopel | **Tidak** |
| Beban J4, payload 0 / 100 g | 85% / 162% | 135% / 218% | 100% / 173% | Tidak dihitung | Tidak dihitung |
| Kabel | Satu kabel bus | 4 kabel motor | 4 kabel motor | Tidak ada di ujung | Satu kabel bus |
| Kontrol | Ada umpan balik posisi | Open-loop, driver ke-7, perlu homing | Sama dengan B | Perlu matriks kopling | IK numerik |
| Kesulitan | Rendah | Rendah | Sedang | Tinggi | Rendah |

Opsi B bukan hal baru: [pencarian](https://www.printables.com/model/33547-axis-6-for-moveo-modified-robot-arm-with-openbuild) menunjukkan modifikasi komunitas dengan NEMA 14. File desainnya belum saya periksa.

### Anggaran torsi

Kasus terburuk statis: tool mendatar, lengan beban penuh terhadap J4 dan J5. Asumsi [EST]: PLA 1240 kg/m³, part cetak 50% padat, payload 125 mm dari wrist center ditambah panjang modul. Baut tidak dihitung.

| Konfigurasi | Payload | Torsi J4 = J5 | J4 (0,216) | J5 (0,618) | J3 (8,7) | J2 (30,2) |
|---|---|---|---|---|---|---|
| 5-DOF asli | 0 | 0,074 N·m | 34% | 12% | 18% | 20% |
| 5-DOF asli | 100 g | 0,197 N·m | 91% | 32% | 22% | 21% |
| **A** | 0 | 0,183 N·m | 85% | 30% | 22% | 21% |
| **A** | 100 g | 0,350 N·m | **162%** | 57% | 27% | 23% |
| **A** | 200 g | 0,517 N·m | **240%** | 84% | 31% | 25% |
| B | 100 g | 0,471 N·m | **218%** | 76% | 31% | 26% |
| C | 100 g | 0,373 N·m | **173%** | 60% | 29% | 25% |

Rincian untuk opsi A dengan payload 100 g, agar bisa dihitung ulang (torsi = 9,81 × Σ massa × jarak):

| Komponen | Massa [g] | Jarak dari wrist center [mm] |
|---|---|---|
| 4M2 + 4M2C | 97 | 4 |
| Modul J6 (servo 57, adaptor 40, bearing 12) | 109 | 63 |
| Pelat gripper | 19,5 | 104 |
| Gear arm | 6 | 110 |
| Servo gripper | 55 | 122 |
| Pivot arm | 2 | 130 |
| Jari | 13 | 141 |
| Payload | 100 | 170 |

Bila part cetak 100% padat, J4 pada opsi A dengan payload 100 g naik ke 186%. Saat gripper menutup, jari maju hingga 40 mm sehingga beban sebenarnya sedikit lebih besar lagi.

Persentase memakai torsi **tahan**. Torsi saat bergerak lebih rendah, jadi target desain yang wajar adalah di bawah 50%.

### Rekomendasi

1. **J6: opsi A.** Contoh aktuator: DYNAMIXEL XL430-W250-T, [57,2 g, 28,5 × 46,5 × 34 mm, 1,4 N·m pada 11,1 V](https://www.digitec.ch/en/s1/product/robotis-dynamixel-xl430-w250-t-robotics-kit-16255601) menurut penjual. Servo bus lain dengan ukuran serupa juga bisa.
2. **Spacer minimal 5 mm** antara flange 4M2 dan bodi servo. Tanpa spacer, bodi servo menabrak 4M1 di J5 = −42°. Dengan spacer 5 mm, baru menabrak di −114° dan +132°. Posisi poros servo di dalam bodi masih asumsi.
3. **Bearing tersendiri** di sisi output, agar poros servo tidak menahan momen gripper.
4. **J4 perlu gearbox** untuk robot fisik. Planetary yang sama dengan J3 (2 N·m) membuat beban opsi A dengan payload 100 g turun ke sekitar 18%. Ruang motor di 3M2 dirancang untuk motor 34 mm, jadi part itu harus didesain ulang.

Di simulasi, J4 dibuat dengan batas effort yang bisa diganti: 0,216 N·m (asli) atau 2,0 N·m (dengan gearbox). Dengan begitu, simulator tidak menyembunyikan masalah ini.

## 7. Rantai kinematika target

```
base_link
 └─ J1 base      (+Z) ─ link1
     └─ J2 shoulder (+Y) ─ link2
         └─ J3 elbow    (+Y) ─ link3
             └─ J4 wrist 1  (+Z) ─ link4 ┐
                 └─ J5 wrist 2  (+Y) ─ link5 ├ ketiga sumbu berpotongan di satu titik
                     └─ J6 wrist 3  (+Z) ─ link6 ┘   ◄ TAMBAHAN, tidak ada di Moveo asli
                         └─ tool0 (fixed)
                             └─ gripper_base (fixed)
                                 ├─ gripper_joint (aktif, satu servo)
                                 └─ joint mimic (gear lawan, pivot arm, jari)
```

**Pose nol yang diusulkan:** lengan tegak lurus ke atas, semua sudut 0. X ke depan, Z ke atas. Sudut positif J2, J3, dan J5 mencondongkan lengan ke arah +X. Pada pose nol semua frame sejajar dengan `base_link`, sehingga seluruh `rpy` di URDF bernilai 0.

| Joint | Parent ke child | Origin xyz [m] | Axis | Label origin |
|---|---|---|---|---|
| J1 | base_link ke link1 | 0, 0, 0 | 0 0 1 | Definisi: permukaan papan |
| J2 | link1 ke link2 | 0, 0, 0,2315 | 0 1 0 | [CAD] |
| J3 | link2 ke link3 | 0, 0, 0,22112 | 0 1 0 | [CAD] |
| J4 | link3 ke link4 | 0, 0, 0,2230 | 0 0 1 | [CAD] |
| J5 | link4 ke link5 | 0, 0, 0 | 0 1 0 | [CAD] |
| J6 | link5 ke link6 | 0, 0, 0,041 | 0 0 1 | Flange [CAD], joint = desain |
| tool0 | link6 | 0, 0, 0,045 | fixed | [EST], panjang modul J6 |

Pose nol adalah **singularitas** (siku lurus, J4 sejajar J6). Planning memerlukan pose siaga yang berbeda, misalnya J2 = 30°, J3 = 60°, J5 = 60°.

## 8. Parameter yang belum lengkap

| Parameter | Status | Cara mendapatkan |
|---|---|---|
| Massa part cetak | Volume [CAD], massa [EST] | Timbang, atau baca massa dari slicer dengan infill sebenarnya |
| Massa NEMA 23 112 mm | [TBD], datasheet tidak ditemukan | Timbang atau minta datasheet penjual |
| Massa motor lain | [EST]. NEMA 14 180 g memakai [motor setara](https://www.pololu.com/product/1209) | Sama |
| Center of mass dan inersia | Belum dihitung | PHASE 02, dari STL dan massa motor. Beberapa STL tidak tertutup rapat dan harus diperbaiki dulu |
| Kecepatan maksimum joint | [TBD] | Kurva torsi–kecepatan motor, atau uji pada unit |
| Batas sudut karena kabel dan belt | Belt [EST], kabel [TBD] | Ukur pada unit |
| Friction, damping, backlash | [TBD] | Uji pada unit. Nilai sementara di PHASE 03 |
| Dimensi modul J6 | [EST] | Gambar teknik aktuator yang dipilih |
| Sudut tutup gripper | [TBD] | Ukur, atau sapuan tabrakan di PHASE 02 |

## 9. Risiko dan acceptance criteria

| Risiko | Dampak | Mitigasi |
|---|---|---|
| Torsi J4 kurang | Robot fisik kehilangan langkah, padahal simulasi terlihat baik | Batas effort asli sebagai opsi, gearbox J4 |
| NEMA 23 asli dua kali lebih panjang dari CAD | Collision terlalu optimistis | Pakai panjang 112 mm untuk collision |
| Batas sudut belum diukur | Kabel atau belt rusak di unit fisik | Ukur sebelum sim-to-real |
| STL punya hingga 240 ribu segitiga | Gazebo dan MoveIt lambat | Sederhanakan mesh collision di PHASE 02 |
| Grasp dengan kontak murni sering tidak stabil | Pick-and-place gagal | Putuskan metode grasp di PHASE 07 |
| **ROS belum siap** | PHASE 02 tidak bisa diuji | Lihat bawah |

**Lingkungan.** Komputer ini memakai Ubuntu 24.04, tetapi yang terpasang ROS 2 **Humble** untuk 22.04, dan `ros2` gagal berjalan (`No module named 'rclpy._rclpy_pybind11'`). `ros2.list` juga masih menunjuk ke `jammy`. Paket Jazzy untuk `noble` sudah saya cek tersedia: `desktop`, `moveit`, `ros-gz`, `gz-ros2-control`, `ros2-controllers`. Pasangan Jazzy dan Harmonic [didukung resmi oleh gz_ros2_control](https://github.com/ros-controls/gz_ros2_control/tree/jazzy). Tidak ada yang saya ubah di sistem.

| Kriteria PHASE 01 | Status |
|---|---|
| Lima sumbu asli punya posisi dan arah dari CAD | ✅ `phase01_verify.py` |
| FK rantai usulan cocok dengan pose CAD | ✅ < 0,01 mm, di luar koreksi lateral 1,00 mm yang disengaja |
| Rasio transmisi J1–J5 diketahui | ✅ Rasio planetary perlu konfirmasi di unit |
| Setiap part cetak lengan dipetakan ke satu link | ✅ Bagian 3 |
| Opsi J6 dibandingkan dengan perhitungan beban dan celah | ✅ Opsi A, B, C. Opsi D dan E hanya kualitatif |
| Parameter tanpa sumber ditandai | ✅ Bagian 8 |
| **Desain J6 dan pose nol disetujui** | ⏳ Menunggu keputusan |

Cara menguji, dari root repo ini:

```bash
git clone --depth 1 https://github.com/BCN3D/BCN3D-Moveo.git /tmp/BCN3D-Moveo
sudo apt install python3-numpy python3-olefile
python3 docs/phase01_verify.py /tmp/BCN3D-Moveo
```

Baris terakhir yang diharapkan: `SEMUA CEK LULUS`. Bila muncul `AssertionError`, pesannya menyebut besaran yang tidak cocok. Bila muncul `FileNotFoundError`, path repo Moveo salah.

### Keputusan yang diperlukan

1. Desain J6: opsi A, B, atau C?
2. Pose nol tegak lurus ke atas?
3. J4 di simulasi: torsi asli 0,216 N·m atau versi gearbox 2,0 N·m sebagai default?
