# Menjalankan Simulasi ECOFLEET dari Awal

Simulasi satu AMR di Gazebo dengan Nav2, fleet manager ECOFLEET, dan dashboard web.
Konsep sistemnya ada di [README_ECOFLEET.md](README_ECOFLEET.md).

| Package | Isi |
|---|---|
| `arena_ide` | Model robot, arena, peta, dan launch navigasi |
| `ecofleet` | Fleet manager, dashboard web, skrip demo |
| `interface_ide` | Message `TransportTask` dan `MotionCommand` |

## 1. Kebutuhan

Ubuntu 22.04 dengan ROS 2 Humble.

```bash
sudo apt update
sudo apt install \
  python3-colcon-common-extensions python3-yaml xterm \
  ros-humble-gazebo-ros-pkgs ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-robot-localization ros-humble-laser-filters \
  ros-humble-topic-tools ros-humble-rviz2 ros-humble-teleop-twist-keyboard \
  ros-humble-rmw-cyclonedds-cpp
```

## 2. Setup sekali saja

Letakkan ketiga package di `~/inndia_ws/src`, lalu:

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
source ~/.bashrc

cd ~/inndia_ws
colcon build --symlink-install
echo 'source ~/inndia_ws/install/setup.bash' >> ~/.bashrc
```

Lewati baris `echo` yang sudah ada di `~/.bashrc`.

Build ulang hanya perlu kalau ada file baru, atau perubahan di `interface_ide`
atau `CMakeLists.txt`.

## 3. Menjalankan

Buka terminal baru untuk tiap langkah.

**Terminal 1: Gazebo, RViz, dan Nav2**

```bash
ros2 launch arena_ide navigation.launch.py localization:=truth
```

Tunggu sampai muncul `Managed nodes are active` dari
`lifecycle_manager_navigation`.

**Terminal 2: ECOFLEET dan dashboard**

```bash
ros2 launch ecofleet ecofleet.launch.py
```

**Browser:** buka <http://localhost:8080>, pilih mode, lalu kirim tugas.

Tugas juga bisa dikirim dari terminal:

```bash
ros2 topic pub --once /fleet/task_request interface_ide/msg/TransportTask \
  "{pickup: gudang_a, dropoff: assembly_b, priority: 0}"
```

Untuk berhenti, tekan Ctrl+C di tiap terminal dan tunggu sampai selesai.

### Pilihan lokalisasi

| `localization:=` | Cara kerja | Catatan |
|---|---|---|
| `truth` | Posisi asli dari Gazebo | Hanya untuk simulasi. Dipakai untuk demo. |
| `static` | Roda dan IMU saja | Posisi makin lama makin geser |
| `amcl` (default) | AMCL dengan lidar | Posisi pernah berhenti ter-update |

### Dashboard dari HP

```bash
ros2 launch ecofleet ecofleet.launch.py web_host:=0.0.0.0
```

Sambungkan HP ke jaringan yang sama, lalu buka `http://<IP-laptop>:8080`
(cek IP dengan `hostname -I`). Dashboard tidak memakai password, jadi siapa pun
di jaringan itu bisa mengirim tugas.

## 4. Stasiun

| Nama | x | y |
|---|---|---|
| `gudang_a` (spawn dan standby) | -3.0 | 4.0 |
| `assembly_b` | -3.0 | 1.5 |
| `gudang_c` | -3.0 | -1.0 |
| `assembly_d` | -3.0 | -3.25 |

Ubah di `ecofleet/config/stations.yaml`, lalu restart terminal 2.

## 5. Demo perbandingan

| Mode | Setelah mengantar |
|---|---|
| ECOFLEET | Menunggu di tempat terakhir, mengambil pickup yang paling menguntungkan |
| Biasa (`baseline`) | Kembali ke `gudang_a`, mengerjakan tugas sesuai urutan datang |

1. Jalankan terminal 1 dan 2.
2. Di dashboard pilih **Biasa**, lalu di terminal 3:
   ```bash
   ros2 run ecofleet demo.py
   ```
3. Setelah selesai, pilih **ECOFLEET** di dashboard. Tunggu robot sampai di
   `gudang_a`.
4. Jalankan `ros2 run ecofleet demo.py` lagi.

Skenarionya dua tugas: `gudang_a → assembly_b`, lalu `assembly_b → gudang_c`.

Contoh hasil satu kali uji di simulasi (`localization:=truth`):

| | Biasa | ECOFLEET |
|---|---|---|
| Jarak bermuatan | 30,7 m | 30,7 m |
| Jarak kosong | 48,6 m | 0 m |
| Waktu | 234 detik | 94 detik |

Rute ini sengaja bersambung (titik antar sama dengan titik ambil berikutnya),
jadi merupakan kondisi terbaik untuk ECOFLEET, bukan hasil umum.

Hasil tersimpan di `~/ecofleet_hasil.json`, rincian per tugas di
`~/ecofleet_log.csv`.

## 6. Kendali manual (tanpa Nav2)

```bash
ros2 launch arena_ide bringup.launch.py                    # keyboard, sambil mapping
ros2 launch arena_ide bringup.launch.py control:=motion    # perintah jarak/sudut
```

Mode `motion` menerima `[perintah, nilai]`: 1 maju, 2 mundur, 3 belok kanan,
4 belok kiri, 5 putar kanan, 6 putar kiri, 0 berhenti. Nilai dalam cm atau derajat.

```bash
ros2 topic pub --once /amr/command interface_ide/msg/MotionCommand "{data: [1, 100]}"
```

## 7. Kalau bermasalah

| Gejala | Yang dilakukan |
|---|---|
| `Nav2 bilang sukses tapi robot tidak di ...` atau `Transform data too old` | Posisi di Nav2 beku. Penyebabnya belum diketahui. Matikan semua launch dan jalankan ulang. |
| Peta atau RViz kosong saat startup | Matikan semua, jalankan `ros2 daemon stop`, lalu ulangi |
| Goal gagal di titik dekat rak | Robot butuh jarak dari rak. Pakai titik di tengah lorong. |
| Gazebo tidak mau start | Pastikan tidak ada Gazebo lama: `pgrep -af gzserver` |
| `Package ... not found` | `source ~/inndia_ws/install/setup.bash` |
=======
# TIDC-DX
TMMIN TIDC DX
