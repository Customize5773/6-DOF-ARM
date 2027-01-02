# PHASE 07: gripper dan pick-and-place

Hasil: satu perintah membuat robot mengambil kubus atau silinder dari meja, memindahkannya, dan mengulanginya bolak-balik. Benda dipegang hanya oleh gesekan jari, tanpa trik menempelkan benda ke gripper di Gazebo.

Label: [UJI] diukur di simulasi, [HIT] dihitung, [CAD] dari model asli, [EST] asumsi.

![RViz saat kubus dibawa](img/phase07_pick_place.png)

Ungu adalah kubus yang sedang dibawa, kini dihitung sebagai bagian robot.

## Yang ditambahkan

| Berkas | Isi |
|---|---|
| `moveo_moveit_config/scripts/pick_place.py` | Node tugas: urutan ambil dan letak, pemeriksaan tiap langkah |
| `moveo_gazebo/worlds/moveo.sdf` | Kubus dan silinder kini mengirim posisinya |
| `moveo_gazebo/launch/sim.launch.py` | Meneruskan posisi itu ke ROS sebagai `/objects/<nama>/pose` |
| `moveo_control/config/controllers.yaml` | Cara mendeteksi jari yang berhenti karena menjepit |
| `moveo_moveit_config/test/test_pick_place.py` | Uji otomatis |

Node hanya mengenal topik `/objects/<nama>/pose`. Di PHASE 08 topik itu bisa diisi kamera tanpa mengubah node.

## Urutan kerja

| Langkah | Yang dilakukan | Yang diperiksa |
|---|---|---|
| Persiapan | Membaca posisi benda, membuka gripper | Tujuan kosong, terjangkau, dan jalur turunnya bebas |
| Approach | Ke 8 cm di atas benda, lalu turun lurus | Garis lurus 100% bebas |
| Grasp | Menutup gripper | Bukaan jari cocok dengan lebar benda (±4 mm) |
| Lift | Benda didaftarkan sebagai bagian robot, naik lurus | Benda ikut naik |
| Transfer | MoveIt mencari jalan, benda yang dibawa ikut dihitung | Benda masih di antara jari. Geseran kecil diukur lalu dikoreksi |
| Place | Turun lurus ke meja | Garis lurus 100% bebas |
| Release | Membuka, benda dilepas dari robot, naik lurus | Posisi akhir benda diukur |

Bila satu pemeriksaan gagal, node berhenti, menyebut langkahnya, dan lengan diam di tempat.

## Menjalankan

Tutup simulasi lama dulu. Di terminal pertama, dari folder repo:

```bash
docker/moveo.sh build
docker/moveo.sh moveit
```

Di terminal kedua:

```bash
docker exec -it moveo-sim bash
source /opt/ros/jazzy/setup.bash && source .jazzy/install/local_setup.bash

ros2 run moveo_moveit_config pick_place.py cube -0.10 0.375                   # 1. pindahkan kubus
ros2 run moveo_moveit_config pick_place.py cube 0 0.388 --cycles 4            # 2. bolak-balik empat kali
ros2 run moveo_moveit_config pick_place.py cylinder 0.19 0.338 --cycles 2     # 3. silinder, pergi dan kembali
ros2 run moveo_moveit_config pick_place.py cube 0.13 0.366                    # 4. tempat silinder: ditolak
```

Nomor 1–3 mencetak galat letak tiap siklus lalu `Hasil: SUCCESS`. Nomor 4 mencetak `GAGAL tujuan sudah ditempati cylinder`. Tambahkan `obstacle:=true` pada terminal pertama untuk memakai tiang.

Tujuan harus berjarak 0,36–0,39 m dari sumbu J1, di atas meja (y mulai sekitar 0,32). Batas hitungannya 0,354–0,397 m [HIT], lebih sempit dari cincin PHASE 05 karena posisi 8 cm di atasnya juga harus terjangkau. Semua uji memakai sekitar 0,388 m. Beri jarak sekitar 7 cm dari benda lain agar jari bisa membuka.

Uji otomatis semua paket: `docker/moveo.sh test`.

| Gejala | Penyebab |
|---|---|
| `tujuan di luar jangkauan, atau terlalu dekat dengan benda lain` | Di luar cincin jangkauan, atau lengan menabrak benda di sana. Di tepi batas, selisih 3 mm sudah menentukan |
| `menjepit: ... Benda tidak terjepit` | Benda tidak berada di posisi yang dilaporkan |
| `lepas dari gripper` | Benda jatuh atau bergeser lebih dari 1 cm |
| `posisi ... tidak diterima` | Simulasi tidak berjalan, atau nama benda salah |
| Node berhenti atau dihentikan (Ctrl+C) saat benda dipegang | Mulai ulang simulasi. MoveIt masih menganggap benda menempel, dan menjalankan node lagi akan membuka gripper sehingga benda jatuh |
| Gerak sangat lambat | Laptop kepanasan atau ada simulasi lain. Tutup yang tidak dipakai. Saat menjepit simulasi memang lebih berat: 0,2–0,35× dibanding sekitar 0,5× saat terbuka, diukur dengan simulasi lain berjalan |

## Gaya jepit

| | Gaya per jari |
|---|---|
| Diukur sensor kontak pada kubus, perintah tutup penuh [UJI] | 15,8 N |
| Sama, saat ditahan dan diangkat oleh node (0,01 rad melewati kontak) [UJI] | median 15,4 N, sesekali turun sesaat sampai 0,7 N |
| Ideal dari analisis MATLAB, torsi servo 1,27 N·m [HIT] | 17,1 N |

Angkanya berdekatan, tetapi **mekanismenya berbeda**. Pada gripper asli satu servo dibagi ke dua jari, dan pivot menahan jari tetap sejajar. Di simulasi tiap joint punya 1,27 N·m sendiri, tetapi tanpa pivot yang menahan, torsinya juga terpakai melawan momen di ujung jari. Dugaan saya, kedua selisih itu kebetulan hampir saling meniadakan untuk benda selebar 30 mm. Ini belum diuji. Untuk lebar lain gayanya perlu diukur lagi.

Gaya ini jauh di atas kebutuhan: dengan gesekan 0,6 [EST], kubus 30 g hanya perlu sekitar 0,25 N per jari [HIT].

## Masalah yang ditemukan dan diperbaiki

| Masalah | Penyebab | Perbaikan |
|---|---|---|
| Gripper tidak pernah dinyatakan selesai menjepit | Jari bergetar halus setelah menyentuh benda, sampai 0,8 rad/s, sedangkan ambang berhenti 0,01 rad/s | Ambang 0,1 rad/s selama 0,2 s. Kecepatan menutup 1,9 rad/s, jadi tidak tertukar |
| Silinder menggelinding di antara jari dan meleset sampai 9,9 mm | Getaran yang sama | Setelah menjepit, perintah gripper hanya 0,01 rad melewati titik kontak. Geseran yang tersisa dikoreksi sebelum diletakkan |
| Jalur turun terhalang di tujuan | Pose atas dicapai dengan konfigurasi pergelangan yang menabrak saat turun | Konfigurasi dihitung dari titik bawah ke atas, sebelum lengan berangkat |

## Hasil uji

Semua dengan tiang penghalang terpasang.

| Kriteria | Hasil [UJI] | Status |
|---|---|---|
| Kubus dijepit, ditahan 5 s, lalu digoyang | Bergeser paling besar 0,4 mm saat ditahan dan 0,8 mm setelah digoyang | ✅ |
| Kubus dipindahkan lima kali berturut-turut | 5 dari 5, galat letak 0,1–1,4 mm | ✅ |
| Silinder dipindahkan empat kali berturut-turut | 4 dari 4, galat letak 1,0–2,8 mm | ✅ |
| Benda lain dan tiang tidak tersentuh | Bergeser di bawah 1 mm | ✅ |
| Benda yang dibawa ikut dihitung saat menghindar | Ya | ✅ |
| Tujuan di luar jangkauan atau sudah ditempati | Ditolak sebelum lengan bergerak | ✅ |
| Posisi benda yang dilaporkan salah | Gagal menjepit terdeteksi, tidak lanjut memindahkan | ✅ |
| Uji penuh PHASE 02–07 | 72 tes, 0 gagal, 3 menit 38 detik | ✅ |
| Perintah di atas dengan jendela Gazebo, dijalankan pengguna | Dari log: 41 gerakan lengan berhasil, tidak ada yang dibatalkan. Posisi akhir meleset 1,4 mm (kubus) dan 1,5 mm (silinder) | ✅ |

**Jalankan uji penuh tanpa simulasi lain yang terbuka.** Pada satu uji sebelumnya, saat simulasi lain terbuka dan CPU turun ke sekitar 0,9 GHz, kecepatan simulasi hanya 0,28× waktu nyata (syaratnya 0,8×) dan `test_planning` melewati batas 240 detik. Batas itu kini 600 detik. Setelah simulasi lain ditutup, kedua bagian lulus.

**Pesan `Command of at least one joint is out of limits` untuk `gripper_joint` adalah normal.** Node langsung meminta sudut akhir, lalu ros2_control membatasi lajunya sesuai batas kecepatan joint. Pesan ini muncul sekitar tiga kali per pemindahan.

Pada putaran uji sebelumnya dengan versi yang hampir sama, geseran setelah digoyang pernah 2,3 mm dan galat silinder 3,0 mm. Anggap ketelitian letak sekitar 3 mm.

## Yang perlu diingat

- **Posisi benda berasal langsung dari Gazebo**, jadi sempurna. Kamera di PHASE 08 akan punya galat sendiri. Jari terbuka 80 mm untuk benda 30 mm, jadi masih ada ruang sekitar 2 cm di tiap sisi.
- **Kedua benda selalu dijepit tegak dari atas**, dan hanya di meja yang tingginya sama. Benda yang roboh tidak ditangani.
- **Posisi benda di MoveIt diperbarui tiap awal ambil dan sesudah letak**, tidak terus-menerus.
- **Massa dan gesekan benda masih asumsi** [EST]. Untuk robot fisik, ukur gesekan jari dan gaya servo lebih dulu, dan jangan menahan servo pada torsi penuh terlalu lama.
