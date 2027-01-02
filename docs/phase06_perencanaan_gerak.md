# PHASE 06: perencanaan gerak dan penghindaran tabrakan

Hasil: MoveIt mengenal meja, kubus, silinder, lantai, dan tiang penghalang. Lengan bergerak memutari tiang di Gazebo tanpa menyentuhnya, dan ujung lengan bisa digerakkan lurus.

Label: [UJI] diukur di simulasi, [HIT] dihitung, [EST] asumsi.

![RViz dengan planning scene](img/phase06_planning_scene.png)

Hijau adalah benda yang dikenal MoveIt. Oranye adalah goal di RViz yang belum digeser.

## Yang ditambahkan

| Berkas | Isi |
|---|---|
| `moveo_moveit_config/scripts/load_scene.py` | Membaca berkas world Gazebo dan memasukkan bendanya ke planning scene. Ukuran benda hanya ditulis di satu tempat |
| `moveo_moveit_config/scripts/move_to_pose.py` | Opsi `--linear` untuk gerak lurus |
| `moveo_moveit_config/config/ompl_planning.yaml` | Ketelitian periksa tabrakan dan pengaturan waktu lintasan |
| `moveo_moveit_config/launch/moveit.launch.py` | Opsi `obstacle:=true` dan `world:=`, jarak aman 5 mm |
| `moveo_gazebo/worlds/obstacle.sdf` | Tiang 4 × 4 × 35 cm, 0,2 kg [EST], berdiri bebas di papan |
| `moveo_moveit_config/test/test_planning.py` | Uji otomatis |

Urutan kerja satu gerak: target pose → IK → RRTConnect mencari lintasan bebas tabrakan → TOTG mengatur waktunya agar batas kecepatan dan percepatan dipatuhi → lintasan diperiksa ulang → `arm_controller`.

## Pengaturan penting

| Pengaturan | Nilai | Alasan |
|---|---|---|
| Jarak antar-titik periksa tabrakan | 0,023 rad (jumlah semua joint), di bawah 14 mm di ujung [HIT] | Nilai PHASE 05 setara 0,115 rad, beberapa cm di ujung. Benda tipis bisa terlewat |
| `totg.path_tolerance` | 0,01 rad | Bawaan 0,1 rad boleh memotong tikungan beberapa cm |
| `totg.resample_dt` | 0,02 s | Bawaan 0,1 s terlalu renggang untuk pemeriksaan ulang |
| Jarak aman ke benda luar | 5 mm [EST] | Gerak nyata hanya meleset sekitar 1–2 mm dari rencana. Lebih besar akan menyulitkan penjepitan di meja |

Ketelitian dua kali lebih halus juga dicoba. Dalam percobaan awal, perencanaan melambat dari sekitar 0,3 s menjadi 2,4 s, dan pada keduanya tidak ada rencana yang bertabrakan [UJI]. Dengan pengaturan akhir, mediannya 0,4–0,8 s, tergantung beban komputer.

## Menjalankan

Di terminal pertama, dari folder repo:

```bash
docker/moveo.sh build
docker/moveo.sh moveit obstacle:=true
```

Di terminal kedua:

```bash
docker exec -it moveo-sim bash
source /opt/ros/jazzy/setup.bash && source .jazzy/install/local_setup.bash

ros2 run moveo_moveit_config move_to_pose.py 0.38 0 0.22               # 1. ke depan
ros2 run moveo_moveit_config move_to_pose.py 0.38 0 0.17 --linear      # 2. turun lurus 5 cm
ros2 run moveo_moveit_config move_to_pose.py 0.38 0 0.22 --linear      # 3. naik lurus
ros2 run moveo_moveit_config move_to_pose.py 0.36 0.15 0.22 0 180 45   # 4. ke samping tiang
ros2 run moveo_moveit_config move_to_pose.py 0.15 0.36 0.22 0 180 45 --linear   # 5. lurus menembus tiang: ditolak
ros2 run moveo_moveit_config move_to_pose.py 0 0.388 0.25 0 180 90     # 6. ke atas kubus, memutari tiang
ros2 run moveo_moveit_config move_to_pose.py 0 0.388 0.13 0 180 90     # 7. di dalam kubus: ditolak
```

Yang diharapkan: nomor 1–4 dan 6 mencetak `Hasil: SUCCESS`. Nomor 5 mencetak sekitar 22% dan lengan diam. Nomor 7 mencetak `Hasil: FAILURE`. Tiang tetap berdiri sampai akhir.

Uji otomatis semua paket: `docker/moveo.sh test`.

| Gejala | Penyebab |
|---|---|
| `FAILURE` setelah sekitar 5 detik | Target mustahil, di dalam benda, atau lebih dekat dari 5 mm ke benda |
| `FAILURE` cepat saat menekan **Plan** di RViz | Lintasan acaknya menyerempet jarak aman. Tekan **Plan** lagi. `move_to_pose.py` mengulang sendiri |
| Garis lurus di bawah 100% | Terhalang, di luar jangkauan, atau melewati singularitas. Coba tanpa `--linear` |
| Lengan menabrak benda yang sudah bergeser | Planning scene memakai posisi awal benda (lihat di bawah) |
| `CONTROL_FAILED` padahal tidak ada yang tersentuh | Komputer kelebihan beban, lihat catatan di bawah. Ulangi perintahnya |
| Benda tidak muncul di RViz | Cari `load_scene` di log terminal pertama |

## Hasil uji

| Kriteria | Hasil [UJI] | Status |
|---|---|---|
| Posisi benda di MoveIt sama dengan di Gazebo | Selisih di bawah 2 mm | ✅ |
| Gerak ke target joint | Galat di bawah 0,005 rad | ✅ |
| Waktu lintasan | Batas kecepatan dipatuhi, percepatan dalam toleransi 5%. Siaga: 2,7 s pada 50%, 5,3 s pada 25% | ✅ |
| Gerak lurus 5 cm turun dan naik | Menyimpang 0,04 mm | ✅ |
| Gerak lurus menembus tiang | Hanya 22% yang bisa dilalui. Tanpa pemeriksaan tabrakan 100%, jadi tiang memang penyebabnya | ✅ |
| Target di dalam kubus, meja, dan tiang | Terjangkau, tetapi ditolak karena tabrakan | ✅ |
| 20 rencana melewati tiang | Semua dapat, tidak ada yang bertabrakan | ✅ |
| Empat gerak memutari tiang di Gazebo | Tiang tidak bergeser (di bawah 0,5 mm) | ✅ |
| Pembanding: gerak joint langsung tanpa MoveIt | Menabrak tiang | ✅ |
| Uji PHASE 02–05 | Semua lulus | ✅ |
| Perintah di atas dengan jendela Gazebo, dijalankan pengguna | Tiang tetap berdiri | ✅ |

## Rencana dibanding gerak nyata

Diukur pada gerak memutari tiang, kecepatan 50% [UJI]:

| Ukuran | Nilai terbesar |
|---|---|
| Galat sesaat terhadap rencana | 0,017 rad, hampir seluruhnya jeda sekitar 20 ms (PHASE 04) |
| Galat bentuk lintasan setelah jeda dihilangkan | 0,003 rad, 1,9 mm di ujung |
| Galat posisi akhir | 0,99 mm, sesuai toleransi target 1 mm |

Yang menentukan aman tidaknya lengan adalah galat bentuk, dan itu lebih kecil dari jarak aman 5 mm. Pada robot fisik jarak aman perlu diperbesar, karena kelenturan dan kelonggaran belum dimodelkan.

## Yang perlu diingat

- **Posisi benda di MoveIt tidak ikut bergerak.** Bila kubus tersenggol, MoveIt tetap memakai posisi awalnya. Pembaruan posisi dan kubus yang terbawa gripper dikerjakan di PHASE 07.
- **Gripper belum boleh menyentuh kubus.** Semua kontak dianggap tabrakan. Izin kontak untuk menjepit juga bagian PHASE 07.
- **Lintasan tidak selalu sama.** RRTConnect bekerja acak: memutari tiang makan 2,2–4,3 detik. Kira-kira satu dari beberapa puluh sampai seratusan rencana ditolak pemeriksa akhir karena menyerempet jarak aman. Lengan tidak bergerak saat itu terjadi, dan `move_to_pose.py` merencanakan ulang sampai dua kali. Node PHASE 07 perlu melakukan hal yang sama.
- **Komputer yang kelebihan beban bisa membatalkan gerak.** Jam simulasi tersendat, joint tertinggal 0,10–0,11 rad, dan controller berhenti dengan `CONTROL_FAILED` karena batasnya 0,1 rad. Terjadi 2 kali dari 60 perintah saat empat simulasi berjalan bersamaan, dan 0 dari 25 dengan satu simulasi tanpa jendela [UJI]. Batas itu dipertahankan karena juga menghentikan lengan saat menabrak. Bila sering muncul, tutup RViz atau jalankan dengan `gui:=false`.
- **Gerak lurus tidak mencari jalan memutar.** Pakai untuk mendekat dan mengangkat benda, bukan untuk berpindah jauh.
- **Percepatan berubah mendadak** di awal dan akhir gerak, karena TOTG tidak membatasi sentakan. Di simulasi tidak bermasalah. Untuk stepper fisik mungkin perlu dihaluskan.
