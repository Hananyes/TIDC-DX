# ecofleet

Implementasi awal README_ECOFLEET.md: antrean tugas, task chaining/backhaul,
pembanding baseline, dan log jarak. Untuk satu AMR.

## Build

    cd ~/inndia_ws
    colcon build --symlink-install --packages-select interface_ide arena_ide ecofleet

## Jalankan (tiap terminal: source ~/inndia_ws/install/setup.bash)

    ros2 launch arena_ide navigation.launch.py
    ros2 launch ecofleet ecofleet.launch.py                     # strategy:=baseline untuk pembanding

Kirim tugas:

    ros2 topic pub --once /fleet/task_request interface_ide/msg/TransportTask "{pickup: gudang_a, dropoff: assembly_b, priority: 0}"

Pantau: `ros2 topic echo /fleet/status`. Hasil per tugas: `~/ecofleet_log.csv`.

## Membandingkan strategi

Kirim daftar tugas yang sama ke `ecofleet` dan `baseline`, mulai dari posisi
yang sama, lalu bandingkan total `jarak_kosong_m`. Perjalanan pulang ke
standby (baseline) tidak masuk baris tugas; lihat `empty_m` di /fleet/status.

## Belum ada

Multi-robot, baterai, tenggat pengiriman, OR-Tools, dashboard.
Nilai energi di config/stations.yaml adalah asumsi, bukan hasil ukur.

## Dashboard web

Ikut jalan bersama `ecofleet.launch.py`. Buka http://localhost:8080
(default hanya dari komputer yang sama).

Dari HP di jaringan yang sama: `ros2 launch ecofleet ecofleet.launch.py web_host:=0.0.0.0`,
lalu buka `http://<IP-laptop>:8080`. Tidak ada password.

## Demo perbandingan

Hanya `baseline` yang kembali ke standby. Untuk tiap strategi: restart semua
launch, jalankan `ecofleet.launch.py strategy:=...`, lalu

    ros2 run ecofleet demo.py

Hasil kedua strategi disimpan di `~/ecofleet_hasil.json` dan dibandingkan.
