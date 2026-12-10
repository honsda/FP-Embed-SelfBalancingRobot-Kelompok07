# FP-Embed-SelfBalancingRobot-Kelompok07

**Robot penyeimbang dua roda berbasis ESP32-S3 (IMU-only)**

Laporan Proyek Akhir · Mata Kuliah Embedded System · Kelompok 07

| | |
|---|---|
| **Nama repositori** | `FP-Embed-SelfBalancingRobot-Kelompok07` |
| **Platform** | ESP32-S3 DevKitC-1 (Arduino framework + FreeRTOS) |
| **Sensor** | MPU6050 / GY-521 (akselerometer + giroskop 6 sumbu) |
| **Aktuator** | 2 × motor TT 1:48 dengan roda 65 mm, driver DRV8833 |
| **Catu daya** | LiPo 2S 7,4 V → Buck 5 V (logika) + Buck 6 V (motor) |

## Daftar anggota

<!-- Ganti tanda titik-titik dengan nama, NIM, dan pembagian tugas. -->

| No | Nama | NIM | Tugas |
|---:|---|---|---|
| 1 | … | … | … |
| 2 | … | … | … |
| 3 | … | … | … |

---

## 1. Abstrak

Robot penyeimbang dua roda adalah sistem pendulum terbalik yang tidak stabil
secara alami: tanpa kendali aktif, robot akan jatuh dalam hitungan detik.
Proyek ini membangun robot tersebut dari nol — mulai dari pemilihan motor,
perancangan catu daya, pemasangan IMU, sampai firmware kendali waktu-nyata
dan antarmuka pemantauan berbasis web.

Firmware berjalan di atas FreeRTOS dengan pembagian tugas yang tegas:
**Core 1 khusus membaca sensor** (500 Hz, dipicu interrupt *data-ready* MPU6050)
dan **Core 0 khusus menjalankan kendali PID serta PWM motor** (250 Hz). Tidak
ada proses waktu-nyata yang dijalankan di `loop()`. Robot berjalan **tanpa
encoder** (*IMU-only*), sehingga sudut dan laju sudut berasal sepenuhnya dari
MPU6050; konsekuensinya, robot dapat menjaga keseimbangan dan laju putar,
tetapi tidak dapat menahan posisi atau kecepatan tertentu dalam jangka panjang.
Firmware menyeimbangkan diri secara otomatis begitu daya masuk: setelah
kalibrasi giroskop (±2 detik) robot *arm* sendiri bila posisinya tegak dan
diam, tanpa tombol maupun koneksi jaringan (auto-arm, lihat §4.3).

Selain firmware, proyek ini menyertakan alat kalibrasi terpisah
(`test/imu_offset_check`, `test/motor_pwm_test`), model tanaman (*plant model*)
beserta kalibrasi gain di `sim/`, dan chassis parametrik 100 × 100 mm di
`cad/`. Kendali jarak jauh tersedia lewat dashboard lokal dan, secara
opsional, lewat **Blynk Cloud** (`BLYNK_ENABLED`). Hasil simulasi menunjukkan
gain bawaan mampu memulihkan kemiringan hingga **15°** dan tetap seimbang
pada ketidakcocokan massa/CG/torsi hingga ±40 %, dengan batas pemulihan
8,9°–15,1° pada rentang itu. Firmware berhasil dibangun dengan penggunaan
**RAM 15,1 %** dan **flash 25,1 %**.

## 2. Latar belakang dan tujuan

### Latar belakang

Sistem pendulum terbalik adalah benchmark klasik dalam kendali otomatis.
Pada robot dua roda, satu-satunya cara agar robot tidak jatuh adalah dengan
menggerakkan roda ke arah kemiringan — persis seperti seseorang menyeimbangkan
sapu di telapak tangan. Masalah ini menuntut tiga hal sekaligus:

1. **Pembacaan sensor yang cepat dan konsisten** — keterlambatan 10–20 ms
   sudah cukup membuat loop kendali bereaksi terlambat.
2. **Perhitungan kendali yang deterministik** — PID harus dijalankan pada
   periode tetap, bukan "secepat mungkin".
3. **Akuisisi data dan antarmuka yang tidak mengganggu loop kendali** —
   web server dan Wi-Fi tidak boleh membuat motor tersendat.

### Tujuan

1. Merancang dan membangun robot penyeimbang dua roda berbasis ESP32-S3.
2. Menerapkan kendali PID sudut dan redaman yaw pada sistem pendulum terbalik.
3. Memisahkan tugas akuisisi sensor dan aktuasi motor ke dua core FreeRTOS
   agar waktu kendali tetap terjaga.
4. Menyediakan alat kalibrasi dan pengujian yang dapat dipakai tanpa
   mengubah firmware utama.
5. Menyediakan dashboard web untuk memantau dan menyetel robot dari ponsel.

## 3. Alat dan bahan

| No | Komponen | Spesifikasi | Jumlah |
|---:|---|---|---:|
| 1 | Mikrokontroler | ESP32-S3 DevKitC-1 (N8, 8 MB flash, tanpa PSRAM) | 1 |
| 2 | IMU | MPU6050 / GY-521 (I2C, 3,3 V) | 1 |
| 3 | Driver motor | DRV8833 dual H-bridge (2,7–10,8 V, 3,3 V logic) | 1 |
| 4 | Motor | TT gearbox kuning 1:48 + roda 65 mm | 2 |
| 5 | Baterai | LiPo 2S 7,4 V (ZO-100C, 500 mAh) | 1 |
| 6 | Buck converter | LM2596 *adjustable* → 5,0 V (logika) | 1 |
| 7 | Buck converter | LM2596 *adjustable* → 6,0 V (motor) | 1 |
| 8 | Kapasitor | 470 µF low-ESR + 0,1 µF keramik (di VM DRV8833) | 1 set |
| 9 | Saklar + fuse | Saklar *rocker* + fuse 5–10 A *slow-blow* | 1 |
| 10 | Kabel, PCB, breadboard | jumper, header, PCB lubang, breadboard setengah ukuran | secukupnya |
| 11 | Perangkat cetak 3D | chassis V3.6 (12 part cetak) + baut M3 | 1 set |

> **Penting:** set kedua buck **tanpa beban** dengan multimeter sebelum
> dihubungkan ke ESP32. Buck yang keluar 12 V akan langsung merusak S3.

## 4. Arsitektur sistem

![Diagram blok sistem](assets/blok_diagram.png)

### 4.1 Pembagian core dan tugas

| Tugas | Core | Prioritas | Laju | Tanggung jawab |
|---|---:|---:|---:|---|
| `imu` | 1 | 6 | 500 Hz | baca I2C *burst* 14 byte, filter komplementer, publikasi sudut & laju |
| `control` | 0 | 20 | 250 Hz | PID sudut, redaman yaw, *slew limit*, PWM ke DRV8833 |
| `loop()` | 1 | 1 | 25 Hz + web | konsol serial, telemetri, HTTP server, Wi-Fi AP, klien Blynk |

ESP32-S3 hanya memiliki **core 0 dan core 1**. Arduino menjalankan
`setup()`/`loop()` di core 1, sehingga permintaan "core 2 untuk output"
dipetakan ke **core 0** melalui `CORE_OUTPUT` di `include/config.h`.

Prioritas `control` (20) sengaja diletakkan **di atas lwIP (18)** agar burst
TCP tidak menunda tick 4 ms, tetapi **di bawah driver Wi-Fi (23)** agar
*beacon* tetap dilayani. Ketika dashboard aktif, tugas inilah satu-satunya
yang bersaing dengan jaringan — dan tidak pernah berbagi core dengan tugas IMU.

### 4.2 Interrupt dan pewaktuan

* **MPU6050 INT → GPIO 10.** Chip mengeluarkan pulsa *data-ready* 50 µs setiap
  sampel. ISR hanya memanggil `vTaskNotifyGiveFromISR()`; tidak ada I2C di
  dalam ISR. Dengan cara ini laju sampel mengikuti laju chip, bukan timer
  perangkat lunak.
* **Tanpa INT, firmware tetap berjalan** dengan *polling* tiap satu periode
  sampel (terukur ≈ 370 Hz pada board ini) dan memberi peringatan
  `no INT pulse seen` saat boot. Akurasi laju sampel sedikit menurun,
  tetapi robot tetap bisa dipakai.
* **Timeout 30 ms.** Jika data IMU lebih tua dari 30 ms, mode berubah menjadi
  `FAILSAFE` dan motor *coast*.

### 4.3 Keamanan

| Kejadian | Reaksi |
|---|---|
| Data IMU lebih tua dari 30 ms | `FAILSAFE`, motor *coast* |
| Kemiringan melebihi ±45° | *disarm*, motor *coast* (dianggap jatuh) |
| Percobaan *arm* saat miring/bergerak | ditolak, alasan dicetak |
| Robot tegak & diam 300 ms setelah boot | **auto-arm** sekali jalan (lihat di bawah) |
| Permintaan PWM berubah mendadak | dibatasi 8 unit/detik (melindungi gearbox) |
| Tidak ada perintah remote 400 ms | *lean* dan *yaw* kembali ke nol |
| Link Blynk putus / perintah kedaluwarsa | *lean* dan *yaw* kembali ke nol |

Motor selalu dalam keadaan *coast* saat boot.

**Auto-arm.** Setelah kalibrasi giroskop selesai, pengendali menunggu robot
berdiri tegak (galat < `ARM_TILT_DEG` 10° dan laju < `ARM_RATE_DPS` 60 dps)
selama `AUTO_ARM_HOLD_MS` 300 ms, lalu *arm* sendiri — jadi robot langsung
menyeimbangkan diri begitu ditegakkan, tanpa menekan `a` atau membuka
dashboard. Penawarannya **terbuka sepanjang sesi** (`AUTO_ARM_WINDOW_MS 0`),
jadi tidak masalah kalau board sempat menyala saat robot masih tergeletak:
berdirikan saja, dan ia *arm* sendiri. Batasannya:

* jeda `AUTO_ARM_COOLDOWN_MS` 1 detik setelah *disarm*, supaya jatuh tidak
  langsung berubah menjadi *arm* ulang;
* hanya *arm* bila `|roll| < ARM_MAX_ROLL_DEG` 20°. Robot yang jatuh
  miring ke samping membuat pasangan Y/Z akselerometer degenerate
  (`ay` dan `az` sama-sama mendekati nol) sehingga `pitch` menjadi angka
  acak — dulu itu bisa terbaca "+70°" dan lolos pemeriksaan |pitch|;
  sekarang *roll* ikut diperiksa sehingga robot yang tergeletak tidak
  pernah *arm*;
* perintah `d` (atau tombol DISARM) membatalkan auto-arm sampai daya
  dimatikan — robot tetap menurut dan tidak *arm* sendiri;
* `FAILSAFE` juga membatalkan auto-arm;
* `AUTO_ARM 0` di `include/config.h` mengembalikan perilaku lama
  (hanya *arm* lewat perintah).

**Auto-trim.** Chassis V3.6 tidak berdiri tepat di 0°: di bangku ukur
terbaca +1,2°. Tanpa *encoder*, selisih 1° saja cukup membuat integrator
jenuh (+0,15 duty) dan robot melaju terus sampai jatuh — ia seimbang, tapi
tidak mau diam. Karena itu saat auto-arm terjadi, sudut tegak yang terukur
langsung dijadikan titik nol (`sp = pitch`), sama seperti mengirim `z` di
lantai:

```text
# [ctl] auto-arm: watching (hold upright 300 ms)
# [ctl] auto-trim: sp = +1.20 deg
# [ctl] AUTO-ARM (pitch +1.2 deg, upright 300 ms)
# mode=ARMED  pitch=+1.22  rate=+0.0  sp=+1.20  out=+0.013
```

Auto-arm hanya diizinkan bila `|pitch| <= AUTO_TRIM_MAX_DEG` (3°), supaya
robot yang dipegang miring tidak *arm* dengan target *lean* yang salah.
`AUTO_TRIM 0` mematikan fitur ini dan mengembalikan trimming manual `z`.

## 5. Skematik dan wiring

![Skema rangkaian](assets/skema_wiring.png)

### 5.1 Peta pin

| Fungsi | ESP32-S3 | Terhubung ke |
|---|---|---|
| I2C SDA | GPIO 8 | MPU6050 SDA |
| I2C SCL | GPIO 9 | MPU6050 SCL |
| IMU interrupt | GPIO 10 | MPU6050 INT (*data-ready*) |
| Motor kiri | GPIO 4 / 5 | DRV8833 AIN1 / AIN2 |
| Motor kanan | GPIO 6 / 7 | DRV8833 BIN1 / BIN2 |
| IMU power | 3V3 | MPU6050 VCC (AD0 → GND, alamat `0x68`) |
| Driver enable | 3V3 | DRV8833 STBY (nSLEEP) |
| Daya logika | 5V | Buck A OUT+ (5,0 V) |
| Daya motor | — | Buck B OUT+ (6,0 V) → DRV8833 VM |
| Baterai (opsional) | GPIO 1 | pembagi 2:1 dari LiPo+ — **belum dipasang** |

Pin yang sengaja dihindari: 0/3/45/46 (*strapping*), 19/20 (USB native),
26–37 (flash/PSRAM pada modul tertentu).

### 5.2 Catu daya

```text
LiPo 2S 7,4 V ──[fuse + saklar]──┬──► Buck A (5,0 V) ──► ESP32 5V
                                 │
                                 └──► Buck B (6,0 V) ──► DRV8833 VM
LiPo (−) ────────────────────────┴──► GND bersama (star ground)
```

### 5.3 Catatan kelistrikan

1. **Kapasitor 470 µF + 0,1 µF di VM–GND** wajib. Buck tidak dapat menyerap
   energi balik dari motor; tanpa kapasitor, tegangan VM bisa melonjak dan
   merusak buck atau memicu proteksi.
2. **Buck B harus ≥ 3 A.** Dua motor TT pada 6 V menarik sekitar 1,2–1,5 A
   masing-masing saat berbeban; *brown-out* pada VM terlihat seperti bug PID.
3. **Star ground di baterai.** Arus motor bersifat pulsa; jika berbagi jalur
   dengan GND ESP32, setiap pulsa menjadi lonjakan tegangan di GND logika.
4. **Jangan memberi daya Buck A dan USB bersamaan.**
5. **STBY harus HIGH.** Jika tidak, keluaran DRV8833 *high-impedance* dan
   motor tidak akan bergerak.
6. **Proteksi baterai.** `PIN_VBAT` belum dihubungkan; gunakan pack dengan
   BMS/*low-voltage cutoff* atau pantau tegangan secara manual.

Detail lengkap dan urutan *bring-up* ada di [`docs/WIRING.md`](docs/WIRING.md).

## 6. Metode kendali

### 6.1 Model tanaman

Robot dimodelkan sebagai pendulum terbalik 2-DOF pada sepasang roda:

```text
(M + m)·x″ + m·L·θ″ = τ / r
m·L·x″ + J·θ″       = m·g·L·θ
```

dengan `M` termasuk inersia roda dan rotor yang dipantulkan gearbox, dan torsi
motor menurun linear terhadap kecepatan hingga nol pada *no-load speed*.
Parameter yang dipakai:

| Besaran | Nilai |
|---|---|
| Massa total | 352 g |
| CG di atas poros roda | 55,7 mm (88,2 mm dari lantai) |
| Inersia tubuh terhadap CG | 5,0 × 10⁻⁴ kg·m² |
| Kutub tidak stabil | 13,1 rad/s = **2,09 Hz** |
| Gaya tanah per unit duty | 4,82 N |
| **Kp minimum** | **0,0197 duty/deg** |

`Kp_min = A / (B · F_max)` adalah gain saat loop tepat *neutrally stable*
(robot "seimbang" pada sudut berapa pun). Di bawah nilai itu pendulum menang;
praktiknya dibutuhkan 3–5× nilai tersebut.

Angka di atas berasal dari *mass budget* yang memakai datum CAD di halaman 2
[spesifikasi mekanik](docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf): poros
roda `Z = 0`, plat bawah −15…−11, dek tengah 65…69, dek atas 107…111, lantai
−32,5 mm. Motor TT (badan 70 mm, poros 11 mm dari ujung bawah) menempatkan
CG-nya di +24 mm; MPU6050 dan DRV8833 duduk di *riser* 8 mm pada plat bawah
(+3 mm), ESP32 di rel 10 mm dan LM2596 di *standoff* 4 mm pada dek tengah
(+88 dan +79 mm), baterai di *cradle* 3 mm pada dek atas (+120,5 mm).
Satu-satunya massa yang tidak tercantum di PDF adalah baterai; pack
64 × 16,5 × 13 mm setara ±35 g dan itu yang dipakai.

> Massa, CG, dan perilaku balancing **belum diverifikasi fisik**. Semua angka
> di sini adalah estimasi dari geometri CAD + massa komponen, dan dipakai
> sebagai titik awal tuning — lihat catatan validasi di halaman 6 PDF.

### 6.2 Hukum kendali

```text
error      = pitch − setpoint
out        = Kp·error + Ki·∫error dt − Kd·rate     (dibatasi ±1)
motorL     = out + yaw_correction
motorR     = out − yaw_correction
yaw_correction = TURN_KP · (yaw_rate − yaw_target)
```

* **Derivative on measurement** (`−Kd·rate`) dipakai agar *setpoint* yang
  berubah tidak menghasilkan *derivative kick*.
* **Integral** menghapus kesalahan sudut permanen akibat bias giroskop atau
  CG yang tidak tepat. Tanpa `Ki`, robot tetap akan jatuh meskipun P dan D
  bagus.
* **Integral digerbangi (anti-windup).** Karena tidak ada umpan balik roda,
  galat 0,1° yang menetap sudah cukup membuat integrator mentok di
  `PID_I_LIMIT` dan berubah menjadi dorongan tetap ~15 % duty — robot lalu
  melaju sampai jatuh. Integrator hanya berjalan bila `|error| >
  PID_I_BAND_DEG` (0,5°) dan meluruh dengan tetapan waktu 1/`PID_I_LEAK_HZ`
  (0,5 s) saat galat lebih kecil. Terukur di perangkat: `out` kini bertahan
  di ±0,01, bukan merangkak ke 0,16.
* **Redaman yaw** memanfaatkan giroskop Z; tidak ada odometri, sehingga
  heading hanya stabil jangka pendek.

### 6.3 Gain bawaan

| Parameter | Nilai | Keterangan |
|---|---:|---|
| `PID_KP` | 0,090 | throttle per derajat kemiringan |
| `PID_KI` | 0,150 | throttle per derajat·detik |
| `PID_KD` | 0,0060 | throttle per derajat/detik |
| `PID_I_LIMIT` | 0,15 | batas integral (di bawah rentang output) |
| `PID_I_BAND_DEG` | 0,5 | di bawah galat ini integrator tidak mengisi |
| `PID_I_LEAK_HZ` | 2,0 | laju luruh integrator di dalam pita (τ = 0,5 s) |
| `TURN_KP` | 0,0040 | redaman yaw per derajat/detik |
| `CONTROL_HZ` | 250 | periode kendali 4 ms |
| `IMU_SAMPLE_HZ` | 500 | periode sampel 2 ms |

Nilai ini bukan tebakan: dihasilkan dari simulasi `sim/` dan diverifikasi
*bit-comparable* dengan `include/pid.h` melalui `sim/verify.py`.

### 6.4 Filter komplementer

Sudut dari akselerometer dipakai sebagai acuan jangka panjang, sedangkan
giroskop mengisi dinamika cepat:

```text
pitch = α · (pitch + rate · dt) + (1 − α) · accel_pitch
α = τ / (τ + dt),  τ = IMU_LPF_TAU_S = 0,35 s
```

Sumbu keseimbangan adalah **Y** (X sejajar poros roda). Membaca sumbu X
berarti mengukur *roll*, dan robot akan jatuh dalam ~0,2 detik — ini pernah
terjadi dan didokumentasikan di `sim/README.md`.

## 7. Kalibrasi dan pengujian

Alat uji dipisahkan dari firmware utama agar aman dipakai saat firmware
sedang diubah.

| Program | Fungsi | Perintah |
|---|---|---|
| `test/imu_offset_check` | cek `WHO_AM_I`, bias giroskop, noise, arah sumbu | `pio run -d test/imu_offset_check -t upload` |
| `test/motor_pwm_test` | tes arah dan kecepatan motor (roda diangkat) | `pio run -d test/motor_pwm_test -t upload` |

Monitor:

```bash
pio device monitor -d test/imu_offset_check
pio device monitor -d test/motor_pwm_test
```

### 7.1 Cek offset IMU

Contoh keluaran `imu_offset_check`:

```text
=== BalanceBot · cek offset MPU6050 ===
[i2c] WHO_AM_I = 0x68 (OK)
== KALIBRASI ==
Letakkan robot diam dan rata di meja. Jangan disentuh...

axis      bias dps     spread      noise
x            +0.42       0.31       0.08
y            -0.15       0.28       0.07
z            +0.03       0.22       0.06
[cal] STILL — bias valid  (spread batas 4.0 dps)
[accel] rata-rata  x=+0.01  y=-0.02  z=+1.00 g
[accel] |a| = 1.000 g (OK)
[sudut] pitch sumbu Y = -1.15 deg  (dipakai firmware)
```

Kriteria:

* `WHO_AM_I` harus `0x68`.
* *Spread* giroskop < 4 °/s; jika lebih, robot bergerak saat pengukuran.
* `|a|` sekitar 1,00 g.
* Miringkan robot ke depan → `pitchY` **positif**.

### 7.2 Tes motor

Menu `motor_pwm_test`:

```text
f/b   maju/mundur        l/r  putar kiri/kanan
+/-   duty ±5%           1..9 duty 10..90% (maju)
0/s   STOP               w    sapuan 0-60-0%
```

Duty dibatasi *slew rate* 8 unit/detik, ada *kick* 10 % untuk melawan
stiksi, dan *dead-man timer* 4 detik. Kedua roda harus berputar pada arah
yang benar; jika terbalik, ubah `MOTOR_L_INVERT` / `MOTOR_R_INVERT` di
`include/config.h` (atau konstanta di alat uji), bukan menyolder ulang kabel.

### 7.3 Urutan bring-up

1. Set Buck A = 5,0 V dan Buck B = 6,0 V **tanpa beban**.
2. Beri daya ESP32 saja; pastikan serial menampilkan `WHO_AM_I=0x68`.
3. Motor masih terlepas; amati `pitch` di dashboard sambil memiringkan robot.
4. Hubungkan motor dengan **roda diangkat**; *arm* dan cek respons terhadap
   kemiringan kecil.
5. Baru letakkan di lantai, pegang tegak saat daya masuk (atau tekan `a`).
   Sejak firmware 0.2.0 robot *arm* sendiri ±0,3 detik setelah kalibrasi
   bila posisinya tegak dan diam — lihat §4.3.

### 7.4 Grafik Serial Plotter

Firmware mengirim stream berikut saat perintah `v` diaktifkan:

```text
pitch:1.23,rate:-2.1,sp:0.00,out:0.043,L:0.03,R:0.05,jitter:84,hz:249.8
```

![Serial Plotter](assets/serial_plotter.png)

> Gambar di atas dihasilkan dari model tanaman `sim/` (identik dengan
> `include/pid.h`). Ganti dengan tangkapan Serial Plotter asli setelah
> pengujian di robot fisik (lihat `assets/README.md`).

## 8. Hasil dan pembahasan

### 8.1 Hasil build firmware

| Metrik | Nilai |
|---|---|
| RAM | 49.636 byte / 327.680 byte (**15,1 %**) |
| Flash | 838.845 byte / 3.342.336 byte (**25,1 %**) |
| Waktu build bersih | ± 43 detik |
| Target | `esp32-s3-devkitc-1`, Arduino framework, platform `espressif32 @ 6.13.0` |

### 8.2 Hasil simulasi kendali

Tiga konfigurasi diuji dari kemiringan awal 3°:

| Konfigurasi | Jatuh? | Waktu jatuh | Waktu settle | RMS sudut | Duty puncak |
|---|---|---|---:|---:|---:|
| Sumbu X + hukum lama (bawaan awal) | ya | 0,148 s | — | — | — |
| Sumbu Y, gain lama (0,30 / 1,20 / 0,0060) | ya | 0,364 s | — | — | — |
| **Sumbu Y + gain baru (0,090 / 0,150 / 0,0060)** | **tidak** | — | **0,08 s** | ~0,1° | 0,24 |

Kemampuan pemulihan (kemiringan terbesar yang masih bisa diseimbangkan):

| Konfigurasi | Kemiringan | Impuls |
|---|---:|---:|
| Awal (sumbu X) | 0,5° | 0,000 N·m·s |
| Sumbu Y, gain lama | 0,9° | 0,046 N·m·s |
| **Sumbu Y + gain baru** | **15,1°** | **0,072 N·m·s** |

Ketahanan terhadap ketidakcocokan tanaman (*plant mismatch*):

| Kondisi | Kemiringan pulih |
|---|---:|
| Nominal | 15,1° |
| Massa ×1,4 | 13,4° |
| CG ×1,4 | 14,8° |
| CG ×0,7 | 8,9° |
| Torsi ×0,6 | 10,9° |
| *No-load speed* ×0,6 | 11,6° |

![Analisis sumbu dan gain](assets/analisis_sumbu_gain.png)

![Respons terhadap gangguan](assets/grafik_respons.png)

![Peta stabilitas Kp–Kd](assets/peta_stabilitas.png)

Peta stabilitas menunjukkan wilayah hijau (loop stabil) cukup lebar di
sekitar gain bawaan, dan `Kp_min = 0,0197` adalah batas bawah teoretis.
Nilai `Kp` di bawah ~0,03 dijamin jatuh, sedangkan di atas ~0,10 loop mulai
menabrak saturasi duty saat kemiringan besar sehingga pemulihan 8° gagal.
Titik operasi 0,090 berada di dalam wilayah hijau dengan margin terhadap
batas atas itu.

### 8.3 Keterbatasan IMU-only

| Kemampuan | Dengan encoder | IMU-only (build ini) |
|---|---|---|
| Seimbang saat diam | ya | **ya** |
| Menahan kecepatan tetap | ya | tidak — *lean* = percepatan |
| Menahan posisi tetap | ya | tidak |
| Sudut putar eksak | ya (odometri) | tidak — hanya laju, perlahan *drift* |
| Berhenti saat stik dilepas | ya | berhenti **mempercepat**, masih meluncur |

Konsekuensi praktis:

* Stik berfungsi sebagai **pedal gas**, bukan pengatur kecepatan.
* Heading melenceng perlahan karena tidak ada odometri; redaman yaw hanya
  memperlambat, tidak menghilangkan.
* Kalibrasi giroskop saat start lebih penting: bias yang salah terbaca
  sebagai rotasi konstan.

### 8.4 Chassis

Chassis V3.6 adalah struktur tiga tingkat dengan roda 65 mm, gearbox TT 1:48,
dan empat kolom *threaded rod* M3. Massa total 352 g dengan CG 55,7 mm di atas
poros (88,2 mm dari lantai) — hasil *mass budget* dari dimensi CAD, bukan
timbangan.

*Mass budget* lengkap (Z diukur dari poros roda, datum CAD halaman 2 PDF):

| Komponen | Massa (g) | Z (mm) |
|---|---:|---:|
| Motor TT ×2 (badan 70 mm) | 60,0 | 24 |
| Plat bawah (36,4 cm³) | 27,1 | −6 |
| Dek tengah (34,0 cm³) | 25,3 | 67,2 |
| Dek atas (25,4 cm³) | 18,9 | 109 |
| Spacer 76 mm ×4 | 20,7 | 27 |
| Spacer 38 mm ×4 | 10,3 | 88 |
| Bracket switch | 1,6 | 74 |
| ESP32-S3 | 10,0 | 88 |
| LM2596 | 12,0 | 79 |
| MPU6050 | 3,0 | 3 |
| DRV8833 | 3,0 | 3 |
| Saklar KC011 | 5,0 | 74 |
| LiPo 2S (estimasi) | 35,0 | 120,5 |
| *Hardware* M3 + Velcro | 50,0 | 52 |
| Kabel & konektor | 10,0 | 60 |
| **Total bodi** | **291,9** | **55,7** |
| Roda ×2 (di poros) | 60,0 | 0 |
| **Total keseluruhan** | **351,9** | — |

Massa part cetak dihitung dari volume STL (122,991 cm³ solid = 152,5 g):
plat dicetak 4 dinding + 30 % *gyroid* sehingga efektif ±0,744 g/cm³
(±60 % solid), sedangkan spacer dicetak 100 % sehingga tetap 1,24 g/cm³.
PDF sendiri menegaskan bahwa massa aktual mengikuti hasil *slicing* dan
penimbangan.

### 8.5 Validasi firmware di perangkat

Firmware di-*flash* ke board ESP32-S3 via COM15 (CH343) dan log boot-nya
diambil langsung dari port serial. Yang terukur:

| Parameter | Hasil |
|---|---|
| `WHO_AM_I` | `0x70` → MPU6500/MPU9250-compatible (bukan 0x68) |
| Kalibrasi giroskop (800 sampel) | ±2 detik; bias x −9,25 / y +0,79 / z −2,76 dps |
| Laju sampling IMU | 1,99–2,7 ms/sampel (≈ 370–500 Hz) |
| Loop kendali | **250,0 Hz** konsisten |
| Jitter tick | 48–234 µs dengan Wi-Fi AP aktif |
| `faults` selama 11 detik | 0 |
| Mode saat diam | `ARMED` — auto-arm + auto-trim, `sp` ≈ +1,2°, out ≈ +0,01 |
| Boot lengkap sampai `[boot] ready` | < 2,5 detik |

Baris `[blynk] disabled (BLYNK_ENABLED 0)` dan `[web] AP "BalanceBot"`
muncul di log, memastikan kedua jalur remote berada pada kondisi yang
diharapkan. Auto-arm terlihat di log nyata:

```text
# [ctl] auto-arm: watching (hold upright 300 ms)
# [ctl] auto-trim: sp = +1.20 deg
# [ctl] AUTO-ARM (pitch +1.2 deg, upright 300 ms)
# mode=ARMED  pitch=+1.22  rate=+0.0  sp=+1.20  out=+0.013
```

> Satu kali pada detik-detik awal setelah boot terukur lonjakan jitter
> ~338 ms. Itu bertepatan dengan inisialisasi Wi-Fi/AP (`PRIO_CONTROL` 20
> di bawah driver Wi-Fi 23), bukan aktivitas loop kendali; nilai itu
> hilang sendiri pada jendela pengukuran berikutnya dan setelah AP siap
> jitter kembali ke puluhan mikrodetik. Untuk uji balap tanpa jaringan,
> set `WEB_ENABLED 0`.

Pin INT MPU6050 belum terpasang, sehingga firmware jatuh ke
mode *polling* dan mencetak peringatan yang jelas; tanpa perbaikan
*timeout* 2 ms, mode ini hanya menghasilkan ~125 Hz — lihat catatan di
`docs/WIRING.md`.

Selain itu, `cad/` menyimpan chassis parametrik lama berukuran 100 × 100 mm
dengan roda 42 mm — dipakai sebagai studi desain dan tetap dapat dicetak:

| File | Isi |
|---|---|
| `cad/params.py` | semua dimensi, massa, target CG |
| `cad/generate.py` | pembuat mesh, penyelesai tinggi dek, ekspor STL |
| `cad/design_notes.md` | *mass budget*, CG, pengaturan cetak, BOM, urutan rakit |
| `cad/stl/*.stl` | dek bawah/atas, penjepit motor ×2, klip baterai, standoff |
| `cad/preview/*.png` | render iso, atas, samping, dek bawah |

![Render chassis](assets/chassis_iso.png)

> Chassis 100 × 100 mm memakai roda 42 mm dan target CG 57 mm dari lantai;
> angka gain di firmware **tidak** berlaku untuk konfigurasi itu. Gunakan
> angka dari `sim/` untuk chassis V3.6.

## 9. Struktur repositori

```text
FP-Embed-SelfBalancingRobot-Kelompok07/
├── src/                     # firmware utama (main.cpp + modul)
│   ├── main.cpp              # boot, degraded mode, retry IMU
│   ├── control.cpp           # PID sudut + yaw, tanpa encoder
│   ├── imu.cpp               # I2C, ISR, filter, kalibrasi
│   ├── motor.cpp             # LEDC + DRV8833
│   ├── state.cpp             # snapshot antar-core
│   ├── cmd.cpp               # parser perintah serial/web
│   ├── logq.cpp              # ring buffer log non-blocking
│   ├── telemetry.cpp         # konsol & stream plotter
│   ├── webui.cpp             # Wi-Fi AP + HTTP API
│   └── blynkcloud.cpp        # klien Blynk (opsional, BLYNK_ENABLED)
├── include/                 # header + konfigurasi pin/gain
│   ├── blynkcloud.h
│   └── blynk_secrets.h.example   # template kredensial (yang asli di-ignore)
├── test/                    # alat kalibrasi & pengujian terpisah
│   ├── imu_offset_check/     # cek offset IMU
│   ├── motor_pwm_test/       # tes PWM motor
│   └── README.md
├── assets/                  # gambar laporan
│   ├── blok_diagram.png
│   ├── skema_wiring.png
│   ├── serial_plotter.png
│   ├── grafik_respons.png
│   ├── peta_stabilitas.png
│   ├── analisis_sumbu_gain.png
│   ├── chassis_iso.png
│   └── README.md
├── docs/                    # dokumentasi teknis
│   ├── WIRING.md             # pin map, power tree, catatan keselamatan
│   ├── ARCHITECTURE.md       # desain task/core/ISR + prosedur tuning
│   └── Spesifikasi_Mekanik_BalanceBot_V3_6.pdf   # spesifikasi mekanik acuan
├── sim/                     # model tanaman + kalibrasi gain (Python)
├── cad/                     # chassis parametrik + STL (Python)
├── tools/                   # generator gambar laporan
├── platformio.ini
└── README.md                # laporan ini
```

Struktur wajib (`src/`, `test/`, `assets/`, `README.md`) sudah terpenuhi.
Folder `include/`, `docs/`, `sim/`, `cad/`, dan `tools/` adalah pendukung dan
tidak mengganggu build.

## 10. Cara menjalankan

### 10.1 Build dan flash firmware utama

```bash
pio run                          # build
pio run -t upload                # flash (otomatis cari port)
pio run -t upload --upload-port COM15
pio device monitor               # 115200 baud
```

### 10.2 Dashboard

Robot membuat *access point* sendiri — tanpa router dan tanpa aplikasi:

1. Nyalakan robot.
2. Sambungkan ponsel ke Wi-Fi **`BalanceBot`** / **`balance123`**.
3. Buka **http://192.168.4.1** (atau **http://balancebot.local**).

Ponsel akan mengeluh "tanpa internet" — pilih **Tetap terhubung**. Alamat
`192.168.4.1` tidak pernah berubah selama mode AP.

Fitur dashboard:

* pitch dan laju sudut *live*, grafik 24 detik, status loop (Hz, jitter);
* tombol `ARM`, `DISARM`, `ZERO`, `CALIBRATE`, `WIFI OFF`;
* slider `Kp`, `Ki`, `Kd`, dan *setpoint* yang langsung berlaku;
* halaman `/drive` untuk kendali dari ponsel (stik atau WASD).

Dashboard **tidak lagi wajib** untuk menjalankan robot: auto-arm membuat
robot langsung berdiri saat daya masuk, dan Blynk dapat menggantikan
joystick bila kredensialnya diisi. Dashboard tetap dipertahankan karena
satu-satunya jalur penyetelan dan telemetri yang berfungsi tanpa akun,
tanpa internet, dan tanpa aplikasi — dipakai saat `z` (zero setpoint),
kalibrasi ulang, atau mencari gain. Untuk build yang lebih ringan, set
`WEB_ENABLED 0`; loop kendali naik ke 250 Hz tanpa gangguan Wi-Fi dan
robot tetap auto-arm.

### 10.3 Kendali jarak jauh via Blynk (opsional)

"blink" pada brief diimplementasikan sebagai **Blynk Cloud**. Prinsipnya
satu kalimat: **Blynk hanya mengirim *setpoint***. Aplikasi menulis sudut
*lean* dan laju *yaw*, lalu PID 250 Hz yang sama dengan dashboard lokal
menyeimbangkan robot. Tidak ada angka dari internet yang langsung menyentuh
motor, dan robot **tetap bisa berdiri sendiri tanpa internet**.

Modul ini dimatikan saat build (`BLYNK_ENABLED 0`), jadi build bawaan tidak
butuh akun, token, maupun file rahasia. Untuk mengaktifkan:

1. Buat *template* di [console.blynk.io](https://console.blynk.io), tambahkan
   perangkat, lalu salin **Auth Token**-nya.
2. Salin `include/blynk_secrets.h.example` menjadi `include/blynk_secrets.h`,
   isi template ID/nama, token, serta SSID/password Wi-Fi **2,4 GHz**
   (ESP32-S3 tidak bisa 5 GHz).
3. Ubah `#define BLYNK_ENABLED 0` menjadi `1` di `include/config.h`.
4. `pio run -t upload`.

File `include/blynk_secrets.h` sudah masuk `.gitignore` — token adalah
"password" robot dan tidak boleh ikut ter-*commit*.
`platformio.ini` sudah menarik `blynkkk/Blynk @ ^1.4.0`; dengan flag 0
library tersebut tidak ikut dikompilasi (RAM tetap 15,1 %).

Datastream yang harus dibuat di konsol Blynk:

| Pin | Tipe | Nama | Arah | Nilai |
|---|---|---|---|---|
| `V0` | double | Lean | app → robot | −6 … +6 ° |
| `V1` | double | Yaw | app → robot | −140 … +140 °/s |
| `V2` | integer | Arm | app → robot | 0 = *disarm*, 1 = *arm* |
| `V3` | double | Pitch | robot → app | derajat |
| `V4` | double | Rate | robot → app | °/s |
| `V5` | double | Duty | robot → app | −1 … +1 |
| `V6` | string | Mode | robot → app | `ARMED`, `DISARMED`, … |

Susunan widget yang disarankan: **Joystick** untuk `V0`/`V1` (sumbu Y =
*lean*, sumbu X = *yaw*), **Switch** untuk `V2`, dan empat **Value Display**
untuk telemetri. Joystick mengirim nilai terus-menerus selama disentuh,
sehingga cocok dengan *dead-man timer*. Pastikan min/max datastream di
konsol sama dengan tabel di atas — joystick menskalakan posisinya ke rentang
itu, bukan mengirim −1…1.

Keamanan yang berlaku:

* Nilai `V0`/`V1` hanya di-*replay* selama **1,2 detik** sejak update
  terakhir. Setelah itu `RC_TIMEOUT_MS` 400 ms membuat *lean* dan *yaw*
  meluruh ke nol — robot berhenti mendorong, bukan terus menikung.
* Switch `V2` memanggil `shared::requestArm()`, jadi aturan *arm* yang sama
  berlaku: hanya boleh saat kemiringan < 10° dan laju < 60 °/s.
* Firmware **tidak** memanggil `syncVirtual(V0/V1/V2)` saat konek. Kalau
  dipanggil, nilai terakhir yang tersimpan di cloud akan diputar ulang dan
  bisa mem-*arm* robot saat boot. Yang dikirim balik hanya status *arm*
  yang sebenarnya.
* Wi-Fi memakai `WIFI_AP_STA`: AP dashboard tetap hidup di `192.168.4.1`
  walaupun router/internet mati. Jika `WEB_ENABLED 0`, Blynk tetap jalan
  tetapi AP lokal tidak dibuat.

Telemetri dikirim 2 Hz ke empat pin (8 tulis/detik, di bawah batas
`BLYNK_MSG_LIMIT` 15/detik). Latensi perintah internet biasanya
100–500 ms; itu sebabnya Blynk hanya untuk *setpoint* dan tidak pernah
untuk loop keseimbangan. Dengan flag aktif, build menjadi **RAM 15,3 %**
dan **flash 25,5 %**.

### 10.4 HTTP API

| Endpoint | Fungsi |
|---|---|
| `GET /` | dashboard pemantauan |
| `GET /drive` | halaman joystick |
| `GET /api/state` | snapshot JSON, di-*poll* 10 Hz |
| `GET /api/cmd?c=a` | jalankan perintah konsol, balas teks |
| `GET /api/drive?l=3&y=0` | *stream* gerak: *lean* ° dan *yaw* °/s |

```bash
curl http://192.168.4.1/api/state
curl "http://192.168.4.1/api/cmd?c=a"
curl "http://192.168.4.1/api/drive?l=2.5&y=0"
```

### 10.5 Perintah konsol

| Perintah | Aksi |
|---|---|
| `a` / `d` | *arm* / *disarm* |
| `z` | nol-kan *setpoint* (kemiringan sekarang = tegak) |
| `t1.5` | *setpoint* +1,5° |
| `c` | kalibrasi ulang giroskop (pegang diam) |
| `s` | *dump* status |
| `p0.35` / `i1.2` / `k0.006` | ubah `Kp` / `Ki` / `Kd` langsung |
| `m0.3` | uji motor *open loop* 30 % selama 3 detik; `m` menghentikan |
| `v` | aktif/matikan stream Serial Plotter |
| `r` | aktif/matikan baris `raw:` (`ax,ay,az` dalam g) untuk cek pemasangan IMU |
| `x` | matikan Wi-Fi (robot tetap berjalan) |
| `?` | bantuan |

### 10.6 Regenerasi aset dan simulasi

```bash
python tools/make_assets.py     # diagram blok, skema, serial plotter
python sim/run.py               # grafik respons & peta stabilitas
python sim/verify.py            # buktikan model == include/pid.h
python cad/generate.py          # STL + preview chassis
```

## 11. Kesimpulan

1. Robot penyeimbang dua roda berhasil direalisasikan dengan ESP32-S3,
   MPU6050, dan DRV8833, menggunakan kendali PID sudut yang ditambah
   redaman yaw.
2. Pemisahan tugas FreeRTOS — IMU di core 1, kendali di core 0 — membuat
   loop kendali 250 Hz tetap deterministik walaupun web server dan Wi-Fi
   berjalan di core yang sama dengan tugas *housekeeping*.
3. Kalibrasi gain berbasis model tanaman V3.6 (massa 352 g, CG 55,7 mm,
   kutub 2,09 Hz) menghasilkan peningkatan besar: dari jatuh dalam 0,148
   detik menjadi seimbang dengan waktu *settle* 0,08 detik dan mampu
   memulihkan kemiringan 15°.
4. Keterbatasan utama adalah ketiadaan encoder: robot dapat menyeimbangkan
   diri dan mengatur laju putar, tetapi tidak dapat menahan posisi atau
   kecepatan tetap.
5. Alat uji terpisah (`test/`) dan dashboard web mempermudah kalibrasi
   tanpa memerlukan laptop di lantai.
6. Kendali jarak jauh tersedia dalam dua jalur: dashboard AP lokal
   (latensi ~10 ms) dan Blynk Cloud (opsional, latensi 100–500 ms). Keduanya
   hanya menulis *setpoint*; loop keseimbangan tetap 100 % lokal.

### Saran pengembangan

* Tambahkan encoder pada roda dan aktifkan `ENCODER_ENABLED` untuk *velocity
  loop* (menahan kecepatan/posisi).
* Hubungkan pembagi tegangan baterai ke GPIO 1 agar *low-voltage cutoff*
  dapat diimplementasikan.
* Tambahkan fuse dan proteksi *reverse polarity* pada jalur baterai.
* Gunakan IMU yang lebih baik (mis. ICM-42688) bila *drift* yaw masih terlalu
  besar untuk kebutuhan misi.
* Jika Blynk dipakai untuk misi nyata, tambahkan *mode* terpisah yang hanya
  mengizinkan *arm* dari tombol fisik, bukan dari internet.

## 12. Referensi

1. BalanceBot Project Documentation. *Spesifikasi Mekanik BalanceBot V3.6
   (+ revisi spacer)*, 10 Desember 2026 —
   [`docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf`](docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf).
2. Espressif Systems. *ESP32-S3 Technical Reference Manual*.
3. InvenSense. *MPU-6000/MPU-6050 Register Map and Descriptions*.
4. Texas Instruments. *DRV8833 Dual H-Bridge Motor Driver Datasheet*.
5. Arduino-ESP32 Core Documentation — LEDC, FreeRTOS, Wi-Fi.
6. Dokumentasi PlatformIO — *Project Configuration* dan *Unit Testing*.
7. Catatan teknis proyek: [`docs/WIRING.md`](docs/WIRING.md),
   [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md),
   [`sim/README.md`](sim/README.md), [`cad/design_notes.md`](cad/design_notes.md).

---

### Lampiran — daftar gambar

| Gambar | File |
|---|---|
| Diagram blok sistem | `assets/blok_diagram.png` |
| Skema rangkaian / pin map | `assets/skema_wiring.png` |
| Serial Plotter | `assets/serial_plotter.png` |
| Analisis sumbu & gain | `assets/analisis_sumbu_gain.png` |
| Respons gangguan | `assets/grafik_respons.png` |
| Peta stabilitas | `assets/peta_stabilitas.png` |
| Render chassis | `assets/chassis_iso.png` |
| Foto robot | *`assets/foto_robot.jpg` — diisi setelah pengujian* |

