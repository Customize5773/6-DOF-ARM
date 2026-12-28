# Analisis MATLAB: Kinematika, Torsi, dan Percepatan

Skrip: [`matlab/analisis_moveo.m`](../matlab/analisis_moveo.m). Data dibaca langsung dari `joints.yaml` dan `inertials.yaml` yang juga dipakai URDF. Kalau data robot diubah, jalankan ulang skrip dan grafiknya ikut berubah.

```matlab
cd matlab
hasil = analisis_moveo();
```

Tidak perlu toolbox. Skrip ini **dijalankan dan diuji di GNU Octave**, karena MATLAB tidak terpasang di komputer pengembangan. Di MATLAB sendiri belum dicoba.

Label: [HIT] dihitung, [UJI] diukur di Gazebo, [EST] asumsi. Semua massa, gesekan, dan redaman masih [EST], jadi hasil di bawah ikut berubah bila robot fisik sudah ditimbang dan diukur.

## Temuan utama

| Temuan [HIT] | Akibat |
|---|---|
| **J5 membatasi payload: sekitar 73 g** pada 50% torsi tahan | Kubus uji 30 g aman. Benda 100 g memakai 57% torsi J5, 200 g memakai 84% |
| J4 motor asli mogok di 1,22 rad. Gazebo: 1,20 rad [UJI] | Dua hitungan terpisah cocok, jadi gearbox J4 memang perlu |
| **J1 membatasi percepatan: 7,1 rad/s²** | Dipakai di PHASE 04 |
| Pose tegak dan J5 = 0 adalah singularitas | MoveIt (PHASE 05) perlu mulai dari pose siaga, bukan pose tegak |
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

![Batas percepatan](img/matlab/08_percepatan.png)
![Torsi sepanjang gerak](img/matlab/09_torsi_gerak.png)

Grafik terakhir adalah satu gerak besar enam joint bersamaan selama 3,5 detik dengan profil quintic.

## 6. Gripper

![Bukaan dan gaya jepit](img/matlab/10_gripper.png)

## Cara hitungan diperiksa

Skrip berhenti dengan error bila salah satu ini gagal:

- FK pose nol sama dengan tinggi `tool0` di URDF.
- Torsi gravitasi sama dengan turunan energi potensial.
- Daya aktuator sama dengan laju energi total, yang juga menguji suku Coriolis.
- Matriks inersia simetris dan definit positif.
- Determinan Jacobian numerik sama dengan rumus analitis.
- Sudut mogok J4 selisih kurang dari 0,03 rad dari Gazebo.
