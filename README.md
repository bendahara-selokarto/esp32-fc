# ESP32 FC: flight controller belajar (C++17)

Proyek "Jalur C" dari `persiapan-cpp-drone.pdf`: flight controller quadcopter X yang ditulis
sendiri dengan ESP32 + MPU6050. Tujuannya **belajar**, bukan menggantikan PX4/ArduPilot.
Uji di rig atau ditambatkan dulu, jangan langsung diterbangkan bebas.

> **LEPAS PROPELLER** setiap kali menguji di meja, termasuk saat uji motor via serial.

## Struktur

```
esp32-fc/
├─ platformio.ini
├─ include/config.h          pin, rate loop, batas, gain PID  <- yang paling sering diubah
├─ lib/flight/src/           logika murni (tanpa Arduino), bisa diuji di PC
│   ├─ pid.h                 PID + anti wind-up + D dari pengukuran + low-pass D
│   ├─ attitude.h            complementary filter roll/pitch
│   └─ mixer.h               mixer quad X dengan penanganan saturasi
├─ src/
│   ├─ main.cpp              loop 250 Hz, arm/failsafe, perintah serial
│   ├─ imu_mpu6050.*         driver I2C MPU6050 + kalibrasi gyro
│   ├─ rc_ppm.*              pembaca PPM berbasis interrupt
│   └─ motors.*              PWM 400 Hz ke ESC (LEDC)
└─ test/test_flight/         unit test (pio test -e native)
```

Alur kontrol per siklus (4 ms):
`IMU → complementary filter → RC/failsafe → P sudut → PID rate → mixer → ESC`

Roll dan pitch memakai mode **angle** (self-level). Yaw memakai mode **rate** karena tidak ada
magnetometer.

## Hardware & kabel

| Komponen | Pin ESP32 | Catatan |
|---|---|---|
| MPU6050 SDA / SCL | 21 / 22 | VCC 3.3 V, I2C 400 kHz |
| Receiver PPM | 34 | Sinyal PPM 3.3 V (pakai pembagi tegangan kalau 5 V) |
| ESC motor 0..3 | 25, 26, 32, 33 | Hanya kabel sinyal + GND. **Jangan** sambung kabel 5 V BEC dari 4 ESC sekaligus |
| LED status | 2 | nyala = armed, kedip lambat = disarmed, kedip cepat = error |

Tata letak motor (dilihat dari atas, depan di atas). Arah putar sama dengan default Betaflight:

```
   3 (CW)     1 (CCW)
        \  ^  /
         [FC]
        /     \
   2 (CCW)    0 (CW)
```

Pasang MPU6050 dengan panah **X ke depan**, **Y ke kiri**, chip menghadap atas. Kalau dipasang
lain, ubah `IMU_AXIS_IDX` / `IMU_AXIS_SIGN` di `config.h`.

Kanal RC (AETR): 1 roll, 2 pitch, 3 throttle, 4 yaw, 5 saklar arm.

## Cara build

1. Pasang VS Code + ekstensi **PlatformIO IDE**.
2. Buka folder `esp32-fc`.
3. Upload: `pio run -t upload`, lalu monitor: `pio device monitor` (115200).
4. Unit test di PC (butuh gcc, mis. dari MSYS2): `pio test -e native`.

## Urutan uji (wajib berurutan, semua TANPA propeller)

1. **IMU.** Ketik `t` untuk telemetri. Miringkan sayap kanan ke bawah: `r` harus **positif**.
   Angkat hidung: `p` harus **positif**. Putar hidung ke kanan: `gz` harus **positif**.
   Kalau tanda terbalik, perbaiki pemetaan sumbu dulu.
2. **RC.** Ketik `rc`. Gerakkan stik dan pastikan kanal yang berubah sesuai, nilai ~1000..2000.
   Stik roll ke kanan, yaw ke kanan, dan pitch ke depan harus **menaikkan** nilai (atur reverse
   di remote bila perlu).
3. **Motor.** `m 0 1150`, `m 1 1150`, dst. Cocokkan posisi dan arah putar dengan gambar di atas.
4. **Failsafe.** Arm (throttle bawah, lalu saklar arm OFF→ON), lalu matikan remote: motor
   harus berhenti dalam 0,25 detik.
5. **Arah koreksi.** Armed, throttle sedikit di atas idle, miringkan drone ke kanan dengan
   tangan: motor **kanan** (0, 1) harus makin cepat untuk menegakkan kembali. Cek juga pitch.
6. Baru setelah itu: pasang propeller di **rig satu sumbu** (drone diikat pada batang yang hanya
   bisa berputar roll atau pitch), lalu tuning.

## Tuning singkat

Gain di `config.h` hanya titik awal. Di rig satu sumbu:
1. Set `ki` dan `kd` = 0. Naikkan `kp` rate sampai mulai berosilasi, lalu turunkan ~30%.
2. Tambah `kd` sedikit demi sedikit untuk meredam overshoot.
3. Tambah `ki` sampai drone tidak "melayang" pelan ke satu sisi.
4. Atur `ANGLE_KP` untuk kecepatan kembali ke datar.
Ketik `stat` untuk memastikan loop tidak overrun.

## Fitur keselamatan yang sudah ada

- Arm hanya pada transisi saklar OFF→ON, throttle di bawah, drone datar, IMU dan RC sehat.
- Disarm otomatis: sinyal RC hilang > 250 ms, IMU gagal dibaca, kemiringan > 60°.
- Perintah serial `k` = kill seketika.
- Uji motor dibatasi 1300 µs, 2 detik, dan hanya saat disarmed.
- ESC menerima sinyal stop sejak awal boot.

## Batasan (sengaja dibuat sederhana)

- Tidak ada baterai monitor, GPS, barometer, magnetometer, atau DShot.
- Estimasi sudut memakai pendekatan sudut kecil, cukup untuk mode angle tapi tidak untuk akrobatik.
- Failsafe hanya mematikan motor (drone jatuh). Untuk terbang bebas, pakai PX4/ArduPilot.

Langkah lanjut yang masuk akal: monitor tegangan baterai (ADC), loop di task FreeRTOS terpisah
di core 1, DShot lewat RMT, lalu ganti ke IMU SPI (ICM42688) untuk loop 1 kHz.
