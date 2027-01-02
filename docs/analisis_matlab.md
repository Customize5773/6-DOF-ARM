# Analisis MATLAB: Kinematika, Torsi, dan Percepatan

Skrip: [`matlab/analisis_moveo.m`](../matlab/analisis_moveo.m). Data dibaca langsung dari `joints.yaml` dan `inertials.yaml` yang juga dipakai URDF. Kalau data robot diubah, jalankan ulang skrip dan grafiknya ikut berubah. Rekaman Gazebo juga perlu dibuat ulang (bagian 7), kalau tidak skrip memberi peringatan.

```matlab
cd matlab
hasil = analisis_moveo();
```

Di Windows, ambil dulu repo-nya, lalu jalankan dua baris di atas dari folder `6-DOF-ARM`:

```bat
git clone https://github.com/Customize5773/6-DOF-ARM.git
```

Seluruh repo diperlukan, bukan hanya file `.m`, karena data robot dibaca dari `moveo_ros2_ws`. Skrip menimpa PNG di `docs/img/matlab`.

Tidak perlu toolbox. Tanpa MATLAB, jalankan lewat GNU Octave dari folder repo:

```bash
docker/moveo.sh analisis
```

Skrip ini berjalan di Octave dan di MATLAB (Windows), dengan temuan yang sama. Batas percepatan bisa bergeser sekitar 0,3 rad/s² antar-program karena memakai sampel acak.

Label: [HIT] dihitung, [UJI] diukur di Gazebo, [EST] asumsi. Semua massa, gesekan, dan redaman masih [EST], jadi hasil di bawah ikut berubah bila robot fisik sudah ditimbang dan diukur.

## Animasi 3D kinematika

![Animasi kinematika Moveo](img/matlab/animasi_moveo.gif)

Skrip: [`matlab/animasi_moveo.m`](../matlab/animasi_moveo.m). Bentuk robotnya dari mesh CAD yang juga dipakai Gazebo. Keenam joint digerakkan satu per satu, lalu robot mengambil dan memindahkan kubus.

```matlab
cd matlab
animasi_moveo                % tampilkan
animasi_moveo('simpan')      % simpan juga sebagai matlab/animasi_moveo.mp4
```

Tidak perlu toolbox. Setiap kali dijalankan, skrip memeriksa tabel DH terhadap `joints.yaml` dan kinematika balik terhadap kinematika maju pada 200 pose acak, lalu mencetak tabelnya:

| i | θ | d [mm] | a [mm] | α |
|---|---|---|---|---|
| 1 | q1 | 231,5 | 0 | −90° |
| 2 | q2 − 90° | 0 | 221,12 | 0° |
| 3 | q3 + 90° | 0 | 0 | +90° |
| 4 | q4 | 223,0 | 0 | −90° |
| 5 | q5 | 0 | 0 | +90° |
| 6 | q6 | 86,0 (sampai `tool0`) | 0 | 0° |

Ini DH standar. Untuk gripper tegak ke bawah dipakai kinematika balik analitik dengan siku ke atas dan J5 positif.

**Animasi ini murni kinematika.** Kubus mengikuti gripper karena diprogram begitu. Gaya jepit, gravitasi, dan tabrakan disimulasikan di [Gazebo](phase07_pick_and_place.md).

GIF di atas dirender dengan GNU Octave. Skripnya memakai fungsi dasar MATLAB, tetapi belum diuji di MATLAB Windows.

## Temuan utama

| Temuan [HIT] | Akibat |
|---|---|
| **J5 membatasi payload: sekitar 73 g** pada 50% torsi tahan | Kubus uji 30 g aman. Benda 100 g memakai 57% torsi J5, 200 g memakai 84% |
| J4 motor asli mogok di 1,22 rad. Gazebo: 1,20 rad [UJI] | Dua hitungan terpisah cocok, jadi gearbox J4 memang perlu |
| **J1 membatasi percepatan: 7,1 rad/s²** | Dipakai di PHASE 04 |
| Pose tegak dan J5 = 0 adalah singularitas | MoveIt (PHASE 05) perlu mulai dari pose siaga, bukan pose tegak |
| Torsi model cocok dengan Gazebo: selisih median ≤ 0,02% torsi motor | Massa, pusat massa, dan kinematika di simulator benar terhadap model |
| Gaya jepit ideal kubus 30 mm: 17 N per jari | Pembanding untuk PHASE 07. Ini torsi stall tanpa rugi gesekan |

## 1. Pose dan ruang kerja

![Pose nol dan siaga](img/matlab/01_pose.png)
![Ruang kerja](img/matlab/02_ruang_kerja.png)

Wrist center tidak bisa mendekat ke badan robot karena J3 terbatas ±75°. Itulah sebabnya jangkauan jepit di PHASE 03 berbentuk cincin.

## 2. Torsi gravitasi dan payload

Kasus terburuk dicari di seluruh rentang joint. Payload dianggap titik massa 170 mm dari wrist center, sama dengan PHASE 01.

![Torsi gravitasi](img/matlab/03_torsi_gravitasi.png)
![Payload](img/matlab/04_payload.png)
![Peta torsi J2 dan J3](img/matlab/05_peta_torsi.png)

## 3. Singularitas

Determinan Jacobian di wrist center: |det J| = L₂·L₃·|sin J3 · sin J5|·r, dengan r jarak wrist center dari sumbu J1. Nilainya nol (warna paling terang) saat J3 = 0, J5 = 0, atau wrist center tepat di atas sumbu J1. Di sana sebagian arah gerak hilang.

![Peta singularitas](img/matlab/06_singularitas.png)

## 4. J4 tanpa gearbox

![J4 mogok](img/matlab/07_j4_mogok.png)

## 5. Batas percepatan

Syarat yang dipakai: semua joint dipercepat bersamaan, tanda paling merugikan, pada 80% torsi motor, dengan plafon 10 rad/s². Hasilnya diuji ulang dengan dinamika lengkap pada 2000 kondisi acak: torsi puncak 81%, tanpa beban di gripper.

Angka ini berlaku untuk simulasi. Hitungannya memakai torsi **tahan**, padahal torsi stepper turun saat berputar. Untuk robot fisik, kurva torsi-kecepatan motor harus dicek dulu.

![Batas percepatan](img/matlab/08_percepatan.png)
![Torsi sepanjang gerak](img/matlab/09_torsi_gerak.png)

Grafik terakhir adalah satu gerak besar enam joint bersamaan selama 3,5 detik dengan profil quintic.

## 6. Gripper

![Bukaan dan gaya jepit](img/matlab/10_gripper.png)

## 7. Model dibandingkan dengan Gazebo

Satu gerak enam joint direkam dari Gazebo ke `matlab/gerak_gazebo.csv`, lalu torsinya dihitung ulang dengan model MATLAB pada posisi dan kecepatan yang sama.

![Model terhadap Gazebo](img/matlab/11_model_vs_gazebo.png)

`effort` yang dilaporkan Gazebo ternyata hanya gravitasi + Coriolis. Ini terlihat karena model dengan suku gesekan atau percepatan meleset 1–12%, sedangkan tanpa keduanya keenam joint cocok sekaligus. Jadi grafik ini membuktikan gravitasi dan Coriolis, **bukan** suku percepatan. Suku itu baru diperiksa lewat keseimbangan energi di dalam skrip.

Pada rekaman ulang, `effort` bisa melonjak satu sampel, terutama di J1. Penyebabnya ada di [PHASE 04](phase04_ros2_control.md), dan karena itu yang dibandingkan adalah median.

Rekaman ulang:

```bash
docker/moveo.sh bash -c 'python3 src/moveo_gazebo/test/record_motion.py' > matlab/gerak_gazebo.csv
```

## Cara hitungan diperiksa

Skrip berhenti dengan error bila salah satu dari lima pemeriksaan pertama gagal. Dua yang terakhir hanya memberi peringatan.

- FK pose nol sama dengan tinggi `tool0` di URDF.
- Torsi gravitasi sama dengan turunan energi potensial.
- Daya aktuator sama dengan laju energi total, yang juga menguji suku Coriolis.
- Matriks inersia simetris dan definit positif.
- Determinan Jacobian numerik sama dengan rumus analitis.
- Torsi model selisih kurang dari 0,5% terhadap rekaman Gazebo.
- Sudut mogok J4 selisih kurang dari 0,03 rad dari hasil Gazebo di PHASE 03 (1,199 rad).
