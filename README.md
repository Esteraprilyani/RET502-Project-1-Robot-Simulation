# obstacle_sim

Simulasi **Gazebo Harmonic + RViz2** (ROS 2 Jazzy): robot kotak berkamera lewat di **tengah** bola pimpong hijau/merah.

## Jalankan

```bash
cd ~/ros2_ws/src && cp -r <folder>/obstacle_sim .
cd ~/ros2_ws && colcon build --packages-select obstacle_sim && source install/setup.bash

ros2 launch obstacle_sim sim.launch.py                    # area kiri (CCW)
ros2 launch obstacle_sim sim.launch.py side:=right        # area kanan (CW, cermin)
ros2 launch obstacle_sim sim.launch.py autostart:=false   # robot diam dulu
ros2 topic pub --once /avoider/enable std_msgs/msg/Bool "{data: true}"
```

### Restart robot tanpa menjalankan ulang launch

Tombol Retry/Reset Gazebo tidak cocok di sini (robot di-spawn lewat ROS; odom dan plugin perlu dibuat ulang). Pakai:

```bash
ros2 run obstacle_sim reset_robot                # robot kembali ke kotak start dan jalan lagi
ros2 run obstacle_sim reset_robot --side right   # samakan dengan side saat launch
ros2 run obstacle_sim reset_robot --hold         # reset saja, robot diam
```

Isinya: reset state avoider -> hapus robot di Gazebo -> spawn ulang di start -> aktifkan avoider. Kalau gagal, cukup Ctrl+C lalu launch ulang.

Dependensi: `ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-rviz2 ros-jazzy-robot-state-publisher python3-opencv`.

## Isi

| File | Fungsi |
|---|---|
| `obstacle_sim/field_layout.py` | Posisi bola/jalur/penanda dari denah (meter) + pembangkit `worlds/lapangan.sdf` |
| `worlds/lapangan.sdf` | World Gazebo: 2 lapangan 3x3 m, 20 bola (r = 2 cm), garis hitam, penanda lantai |
| `urdf/robot_kotak.urdf` | Robot kotak SAMPEL 10x5x5 cm, diff-drive, kamera 320x240 FOV 100° |
| `obstacle_sim/avoider_core.py` | Deteksi HSV + perencana gerbang (tanpa ROS, bisa diuji offline) |
| `obstacle_sim/avoider_node.py` | Node ROS: `/camera/image_raw` + `/odom` -> `/cmd_vel` |
| `obstacle_sim/field_markers.py` | Marker lapangan di RViz (fixed frame `world`) |
| `test/sim_offline.py` | Uji tanpa Gazebo: `python3 test/sim_offline.py left --png hasil.png` |

Topik: `/cmd_vel`, `/odom`, `/camera/image_raw`, `/camera/camera_info`, `/avoider/debug_image`, `/avoider/state`, `/avoider/enable`.

## Asumsi dari denah (cek, ubah di `field_layout.py`)

- Satuan gambar = **desimeter**: lapangan 6 x 3 m, jarak baris hijau-merah di atas = 20 cm.
- Posisi bola diukur dari piksel gambar (akurasi ~2 cm); gerbang samping lebarnya ~17-18 cm (celah bersih ~13-14 cm).
- Jarak hijau-merah semua gerbang dibuat **20 cm** (angka 2 dm di denah; ukuran piksel denah tidak persis berskala dan memberi 17,9 cm). Ubah `GATE_SEP` di `field_layout.py` (None = ukuran piksel) lalu `python3 -m obstacle_sim.field_layout > worlds/lapangan.sdf`.
- Hijau = sisi luar, merah = sisi dalam. Robot CCW (area kiri): hijau di kanan robot. Area kanan: kebalikannya.
- Garis hitam hanya visual (tidak dipakai robot).
- Tag biru/hijau = checkpoint (datar, tanpa tabrakan). Area kiri: **biru** dilewati di sisi kanan tag (tag di kiri robot), **hijau** di sisi kiri tag. Area kanan kebalikannya. Dideteksi lewat kamera (hijau dibedakan dari bola karena bentuknya lebar/gepeng).
- Posisi kotak dan gerbang dari `field_layout.py` juga dipakai sebagai **peta di frame odom** (odom berawal di titik start). Gunanya: (1) blob di sekitar kotak tidak dianggap bola, (2) gerbang dihitung juga lewat odometri, (3) fase pulang tetap jalan walau kamera tidak melihat kotak. Matikan dengan `map_hints:=false`.
- Start di kotak biru bawah, menghadap +y. Setelah gerbang terakhir robot **kembali ke kotak start dan berhenti di tengahnya**: biru -> hijau -> pulang.

## Capture kotak biru & hijau

Di fase kembali robot **tidak cuma lewat**: mendekat ke kotak biru, berhenti 20 cm di depannya, putar di tempat sampai menghadap pusat kotak (toleransi 3 derajat), diam 0,6 s, lalu **capture gambar kamera** (`~/ros2_ws/captures/blue_<waktu>.png`, juga dipublish ke `/avoider/capture`). Setelah itu lanjut lewat kotak di sisi yang benar, lalu kotak hijau dengan urutan yang sama, lalu pulang **mengikuti jalur hitam** (`HOME_PATH`, pure pursuit sepanjang jalur dari kotak hijau sampai pusat kotak biru; parameter `path_look`, `path_end`). Jalur dari peta dikoreksi memakai garis hitam yang terlihat kamera (`detect_line`, parameter `line_*`), jadi tetap menempel walau odom drift; dekat kotak biru pindah ke pendekatan visual. `use_map_hints:=false` mengembalikan ke garis lurus. Folder ganti: `--ros-args -p capture_dir:=/path`. Parameter di `Params`: `cap_dist`, `cap_tol`, `cap_w_min`, `cap_settle`, `cap_timeout`. Log `CAPTURE kotak <warna>: tersimpan ...` menyebut kotak terdeteksi kamera atau hanya dari peta.

## Finish: bola di ujung (tanpa garis)

Lomba tidak ada garis, jadi **arah gerak murni dari kamera**. Setelah capture kotak hijau, robot mencari bola finish (3 bola berjajar di sisi kotak biru; `detect_finish`, kuning) dan menuju bola terdekat. Sebelum bola terlihat, arahnya dari peta odom (hanya cadangan arah); bila peta bilang sudah dekat tapi kamera belum lihat -> `FINISH_SEARCH` (putar mencari). Berhenti saat pusat robot 10 cm dari pusat bola (`fin_stop`), menghadap bola. Deteksi garis hitam dan `HOME_PATH` tidak dipakai lagi (`wants_line()` = False).
- Warna bola finish tidak jelas di denah -> dipakai **kuning** (`COL["yellow"]` di `field_layout.py` dan HSV di `detect_finish`). Ganti keduanya bila beda, lalu `python3 -m obstacle_sim.field_layout > worlds/lapangan.sdf`.
- Posisi bola: `FINISH_PX`. Uji offline default tanpa garis jalur (`BLACK=1` untuk menggambarnya).

## Cara kerja singkat

1. Kamera -> HSV -> blob bulat hijau/merah -> posisi di lantai (kamera miring 0.45 rad, tinggi 9 cm; lantai terlihat sampai ~3 cm di depan hidung robot).
2. Pasangan (merah, hijau) dengan jarak 12-23.5 cm = gerbang; sisi warna harus benar.
3. Pure pursuit ke titik di garis normal gerbang, jadi robot lurus saat lewat tengah.
4. Fase kembali: setelah gerbang terakhir, lewati tag biru lalu hijau, lalu menuju titik awal odom (= tengah kotak start, karena odom mulai di sana). Saat kotak biru terlihat, posisi berhenti disetel dari tepi kotak; berhenti di tengahnya.
5. Pengaman: bola di koridor depan hidung robot menggeser titik arah menjauh; lebih pelan 35 cm sebelum gerbang; bila gerbang yang sama > 15 detik tanpa lewat (tertahan bola) robot mundur sebentar lalu mencari ulang (`RECOVER`).
6. Gerbang diingat lewat odom saat bola keluar dari FOV; dianggap lewat bila pusat robot 7 cm melewatinya.

## Kalau robot berhenti / berputar di tempat

Node mencatat tiap perubahan state dan juga ringkasan tiap 2 detik (state, v, w, odom, jumlah bola merah/hijau, bola terdekat) di terminal launch, mis. `GATE fase=GATES/BLUE gerbang=4 v=0.14 w=0.10 odom=(...)`. Status juga di `ros2 topic echo /avoider/state`. Kirim baris terakhir sebelum robot berhenti: `SINGLE`/`SEARCH` yang lama = gerbang tidak ketemu pasangannya; `RET_SEARCH_*` = kotak tidak terlihat (hanya terjadi tanpa peta); `HOME_*` = sedang pulang.

## Ke robot asli (ESP32 + RTOS + mini PC)

`avoider_node` hanya mengeluarkan `/cmd_vel`. Di robot asli node `controller` menerima `/cmd_vel` dan menghitung PWM per roda (PID dari `encoder`), `motor` menggerakkan driver, `main` menjadwalkan task RTOS. `avoider_core.py` tidak bergantung ROS, jadi bisa dipakai ulang di mini PC.

## Batas yang perlu diketahui

- Diuji offline (kamera sintetis + kinematika): 10/10 gerbang berurutan, tanpa tabrakan, jarak aman minimum sekitar 1 cm, sisi tag biru/hijau benar, berhenti dalam 2 cm dari pusat kotak start, kedua sisi, 3 seed noise.
- Penyebab robot berhenti di sekitar kotak yang ditemukan di simulasi offline: (a) kotak hijau terbaca sebagai bola hijau bila didekati dari arah memanjang (12-20 cm), robot lalu mengitarinya; (b) hitungan gerbang visual meleset sehingga fase pulang tidak pernah mulai. Keduanya diperbaiki lewat peta (lihat atas). Perbaikan ini belum dikonfirmasi di Gazebo.
- Kotak start terlalu datar untuk terlihat dari jauh (kamera 9 cm di atas lantai); perjalanan pulang memakai odometri, jadi drift roda/encoder memengaruhi ketepatan berhenti. **Belum dijalankan di Gazebo/ROS sungguhan** (tidak tersedia di lingkungan pembuatan); kemungkinan perlu tuning ambang HSV dan gain `kp` karena pencahayaan dan dinamika Gazebo.
- Celah gerbang sempit: bersih 16 cm antar permukaan bola, robot sampel selebar 6,8 cm (roda luar). Jarak aman di simulasi offline ~2,3 cm per sisi; kalau desain asli lebih lebar, uji ulang.
- Mode uji `REAL=1 python3 test/sim_offline.py left` memodelkan delay 0,1 s, lag motor, slip, dan bola sebagai penghalang padat.
- Bila robot menabrak: kurangi `v_max`, naikkan resolusi kamera, atau periksa `/avoider/debug_image`.

---

## Anggota Kelompok

1. Muhammad Akbar Iqvi (4222401006)
2. Prhayogo Eko Sumitro (4222401016)
3. Ester Aprilyani Pandiangan

## Dokumentasi Simulasi

File simulasi proyek dapat diakses melalui Google Drive:

[Klik di sini untuk melihat simulasi](https://drive.google.com/file/d/1Pcfxbb8E8uyDmcZfL8BiRzr33I5SLmbF/view?usp=drive_link)

---

## Anggota Kelompok

1. Muhammad Akbar Iqvi        (4222401006)
2. Prhayogo Eko Sumitro       (4222401016)
3. Ester Aprilyani Pandiangan (4222401026)

## Dokumentasi Simulasi

File simulasi proyek dapat diakses melalui Google Drive:

[Klik di sini untuk melihat simulasi](https://drive.google.com/file/d/1Pcfxbb8E8uyDmcZfL8BiRzr33I5SLmbF/view?usp=drive_link)
