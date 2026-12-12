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

| No | Nama | NIM | Tugas |
|---:|---|---|---|
| 1 | Muhammad Abdullah | 5024241002 | Pemrograman, tuning, laporan |
| 2 | Abdullah Faqiih Fadhlurrahman | 5024241092 | Elektronika, mekanik |
| 3 | Dien Fadillah Prihardini | 5024241051 | Elektronika, mekanik |

---

## 1. Abstrak

Robot penyeimbang dua roda adalah sistem pendulum terbalik yang tidak stabil
secara alami: tanpa kendali aktif, robot akan jatuh dalam hitungan detik.
Proyek ini membangun robot tersebut dari nol, mulai dari pemilihan motor,
perancangan catu daya, pemasangan IMU, sampai firmware kendali waktu-nyata
dan antarmuka pemantauan berbasis web.

Firmware berjalan di atas FreeRTOS dengan pembagian tugas yang tegas:
**Core 1 khusus membaca sensor** (target 500 Hz, build ini memakai *polling*
tanpa kabel INT, terukur ≈ 376 Hz) dan **Core 0 khusus menjalankan kendali
PID serta PWM motor** (250 Hz). Tidak ada proses waktu-nyata yang dijalankan
di `loop()`. Robot berjalan **tanpa encoder** (*IMU-only*), sehingga sudut
dan laju sudut berasal sepenuhnya dari MPU6050. Konsekuensinya, robot dapat
menjaga keseimbangan dan laju putar, tetapi tidak dapat menahan posisi atau
kecepatan tertentu dalam jangka panjang.

Build bawaan **di-*arm* lewat perintah** (`a`, tombol dashboard, atau Blynk).
Fitur *auto-arm* + *auto-trim* tetap tersedia (§4.3) tetapi dimatikan dengan
`AUTO_ARM 0` / `AUTO_TRIM 0`, karena robot lebih aman tidak bergerak sendiri
saat diletakkan di bangku. Setelah *arm*, trim dan gain dapat disimpan ke NVS
sehingga bertahan setelah listrik mati.

Selain firmware, proyek ini menyertakan alat kalibrasi terpisah
(`test/imu_offset_check`, `test/motor_pwm_test`), pemeriksa pemasangan sumbu
(`check_axes.py`), *auto-tuner* lewat Wi-Fi (`autotune.py`), model tanaman
(*plant model*) beserta kalibrasi gain di `sim/`, dan chassis parametrik
100 × 100 mm di `cad/`. Kendali jarak jauh tersedia lewat dashboard lokal dan,
secara opsional, lewat **Blynk Cloud** (`BLYNK_ENABLED`). Hasil simulasi
(gain 0,090 / 0,150 / 0,0060, sebelum tuning akhir di robot) menunjukkan
pemulihan kemiringan hingga **15°** dan tetap seimbang pada ketidakcocokan
massa/CG/torsi hingga ±40 %, dengan batas pemulihan 8,9°–15,1° pada rentang
itu. Lihat catatan sinkronisasi model di §6.3 dan §8.2. Firmware berhasil
dibangun dengan penggunaan **RAM 30,0 %** dan **flash 26,8 %**.

## 2. Latar belakang dan tujuan

### Latar belakang

Sistem pendulum terbalik adalah benchmark klasik dalam kendali otomatis.
Pada robot dua roda, satu-satunya cara agar robot tidak jatuh adalah dengan
menggerakkan roda ke arah kemiringan, persis seperti seseorang menyeimbangkan
sapu di telapak tangan. Masalah ini menuntut tiga hal sekaligus:

1. **Pembacaan sensor yang cepat dan konsisten.** Keterlambatan 10–20 ms
   sudah cukup membuat loop kendali bereaksi terlambat.
2. **Perhitungan kendali yang deterministik.** PID harus dijalankan pada
   periode tetap, bukan "secepat mungkin".
3. **Akuisisi data dan antarmuka yang tidak mengganggu loop kendali.**
   Web server dan Wi-Fi tidak boleh membuat motor tersendat.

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
| `imu` | 1 | 6 | target 500 Hz, ≈ 376 Hz saat *polling* | baca I2C *burst* 14 byte, filter komplementer, publikasi sudut & laju |
| `control` | 0 | 20 | 250 Hz | PID sudut, redaman yaw, *slew limit*, PWM ke DRV8833 |
| `loop()` | 1 | 1 | 25 Hz + web | konsol serial, telemetri, HTTP server, Wi-Fi AP, klien Blynk, NVS/LittleFS |

ESP32-S3 hanya memiliki **core 0 dan core 1**. Arduino menjalankan
`setup()`/`loop()` di core 1, sehingga permintaan "core 2 untuk output"
dipetakan ke **core 0** melalui `CORE_OUTPUT` di `include/config.h`.

Prioritas `control` (20) sengaja diletakkan **di atas lwIP (18)** agar burst
TCP tidak menunda tick 4 ms, tetapi **di bawah driver Wi-Fi (23)** agar
*beacon* tetap dilayani. Ketika dashboard aktif, tugas inilah satu-satunya
yang bersaing dengan jaringan, dan tidak pernah berbagi core dengan tugas IMU.

### 4.2 Interrupt dan pewaktuan

* **Build ini memakai *polling*.** `IMU_USE_INT 0` karena modul GY-521 yang
  dipakai tidak membawa pin INT. Tugas IMU bangun tiap satu periode sampel
  (timeout notifikasi) lalu membaca register output. Laju terukur ≈ 376 Hz,
  cukup untuk loop 250 Hz. Tidak ada I2C di dalam ISR.
* **INT tetap didukung.** Bila pin INT disambungkan ke GPIO 10, set
  `IMU_USE_INT 1`. Chip lalu mengeluarkan pulsa *data-ready* 50 µs dan ISR
  hanya memanggil `vTaskNotifyGiveFromISR()`. Jangan biarkan flag 1 tanpa
  kabel: pin mengambang, menerima derau, dan memicu interrupt palsu sehingga
  sampel yang sama terbaca dua kali.
* **Timeout 120 ms.** Jika data IMU lebih tua dari 120 ms (mis. saat satu
  penulisan flash menahan kedua inti), mode berubah menjadi `FAILSAFE` dan
  motor *coast*. Nilai 30 ms terlalu pendek: flush LittleFS saja bisa
  memblokir ~50 ms.

### 4.3 Keamanan

| Kejadian | Reaksi |
|---|---|
| Data IMU lebih tua dari 120 ms | `FAILSAFE`, motor *coast* |
| Kemiringan melebihi ±45° dari *setpoint* | *disarm*, motor *coast* (dianggap jatuh) |
| Percobaan *arm* saat miring | ditolak, alasannya dicetak dan dikirim ke HTTP |
| `z` saat robot benar-benar bergerak | ditolak (`HOLD_MAX_*`) |
| *Auto-arm* saat tegak & diam 300 ms | hanya bila `AUTO_ARM 1` (bawaan **0**) |
| Permintaan PWM berubah mendadak | dibatasi 25 unit/detik (melindungi gearbox) |
| Tidak ada perintah remote 400 ms | *lean* dan *yaw* kembali ke nol |
| Link Blynk putus / perintah kedaluwarsa | *lean* dan *yaw* kembali ke nol |
| Penulisan NVS/LittleFS | hanya dari `loop()`, tidak pernah dari *control task* 250 Hz |

Motor selalu dalam keadaan *coast* saat boot.

**Auto-arm (opsional, mati secara bawaan).** Build yang dikirim memakai
`AUTO_ARM 0` dan `AUTO_TRIM 0`: robot **tidak** bergerak sampai operator
menekan `a`, tombol ARM di dashboard, atau sakelar Blynk. Ini disengaja:
Robot yang *arm* sendiri saat diletakkan di meja adalah mode kegagalan yang
mahal. Bila fitur diaktifkan, pengendali menunggu robot berdiri tegak
(galat < `ARM_TILT_DEG` 10° dan laju < `ARM_RATE_DPS` 8 dps), sumbu atas
benar-benar menghadap ke atas (`az > ARM_MIN_AZ_G` 0,5 g), dan robot lolos
gerbang "benar-benar diam" selama `AUTO_ARM_HOLD_MS` 300 ms, lalu *arm*.
Penawarannya **terbuka sepanjang sesi** (`AUTO_ARM_WINDOW_MS 0`), jadi board
boleh menyala saat robot masih tergeletak. Batasannya:

* jeda `AUTO_ARM_COOLDOWN_MS` 1 detik setelah *disarm*, supaya jatuh tidak
  langsung berubah menjadi *arm* ulang.
* robot yang jatuh miring ke samping membuat pasangan akselerometer
  degenerate dan `az` mendekati nol. Gerbang `az` itulah yang mencegah
  `pitch` acak ("+70°") lolos pemeriksaan.
* perintah `d` (atau tombol DISARM) membatalkan auto-arm sampai daya
  dimatikan.
* `FAILSAFE` juga membatalkan auto-arm.

Gerbang "benar-benar diam" sama dengan `z`, dan diukur atas **jendela 2 detik**,
**bukan** sesaat: simpangan baku sudut pitch dikali dua < `HOLD_MAX_SPREAD_DEG`
4°, sudut bergeser < `HOLD_MAX_TREND_DEG` 1,2° antara paruh lama dan paruh baru
jendela, dan
**`|a|` berada di pita `ARM_AMAG_MIN..MAX`** (0,70–1,30 g; untuk `z` lebih ketat,
0,85–1,15 g).

> **Kenapa `|a|`, bukan selisih sudut.** Gerbang ini dulu membandingkan sudut
> hasil filter dengan sudut akselerometer, dan itu salah dengan cara yang
> kejam: sudut akselerometer rusak oleh gaya apa pun selain gravitasi. Jadi
> begitu robot disandarkan ke sesuatu supaya tidak goyang, gerbangnya menolak
> **lebih keras**. "Tahan lebih diam" justru memperburuk.
>
> `|a|` adalah uji sentuhan yang jujur: di bawah gravitasi saja nilainya
> 1,00 g pada kemiringan apa pun, dan tangan atau dinding menggesernya. Uji ini
> tidak tahu arah kemiringan, jadi tidak mungkin tertukar dengan sudut.
>
> **Kenapa 2σ, bukan rentang puncak-ke-puncak.** Ukuran lama adalah separuh
> rentang puncak-ke-puncak, dan itu ditentukan oleh **satu** sampel terburuk
> dalam jendela. Tangan yang memegang robot selalu menghasilkan satu: pada
> tremor Gaussian 1,5° rentang puncak-ke-puncaknya sekitar 6σ, sehingga
> "sebaran" terukur 3,2° dan robot yang praktis diam **ditolak**. Dua kali
> simpangan baku kira-kira 1,4× amplitudo sinusoida, jadi ambangnya tetap
> berarti sama, tetapi satu lonjakan tidak lagi menentukan hasil.
>
> Uji selisih sudut itu juga **mematikan diri sendiri**: *zero-rate update*
> yang seharusnya menarik sudut filter kembali ke akselerometer ikut digerbangi
> oleh uji yang sama. Selisih besar mematikan satu-satunya mekanisme yang bisa
> memperkecilnya — terkunci permanen. Sekarang `ok` hanya berarti "sudutnya
> tidak berayun", dan `amagOk()` dipakai terpisah oleh pemanggil.

> Tangan manusia tidak bisa menahan robot 0,5 kg diam-diam: *tremor* memuncak
> di 8–20 °/s. Gerbang lama memakai laju **sesaat** dengan batas 3 °/s,
> sehingga `z` dan `a` **selalu** ditolak selama robot dipegang — tombol ZERO
> dan ARM jadi seperti mati. Karena *tremor* berosilasi di sekitar nol,
> yang benar adalah menilai **sebaran sudut** selama 2 detik, dan mengunci
> **rata-ratanya**. Nilai yang dikunci diambil dari separuh jendela terbaru,
> supaya tangan yang melayang pelan tidak membuat trim tertinggal.
>
> Gerbang ini **tidak** memakai laju giroskop sama sekali, dan itu disengaja.
> Giroskop menyimpan **bias sisa** yang muncul sebagai laju konstan walau robot
> benar-benar diam. Terukur di build ini: sebaran sudut 0,2° sementara
> `rate` membaca **+4,6 °/s** — mustahil secara fisika, karena 4,6 °/s akan
> menggeser sudut 9° dalam 2 detik. Itu bias, bukan gerakan, dan uji laju
> tidak bisa membedakan keduanya. Sudut bisa.

**Auto-trim (ikut `AUTO_TRIM`, bawaan 0).** Chassis V3.6 tidak berdiri tepat
di 0°: di bangku ukur terbaca +1,2°. Tanpa *encoder*, selisih 1° saja cukup
membuat integrator jenuh dan robot melaju terus sampai jatuh. Ia seimbang,
tapi tidak mau diam. Bila `AUTO_TRIM 1`, saat auto-arm terjadi sudut tegak
yang terukur langsung dijadikan titik nol (`sp = pitch`), sama seperti
mengirim `z` di lantai:

```text
# [ctl] auto-arm: watching (hold upright 300 ms)
# [ctl] auto-trim: sp = +1.20 deg (accel +1.18)
# [ctl] AUTO-ARM (pitch +1.2 deg, upright 300 ms)
# mode=ARMED  pitch=+1.22  rate=+0.0  sp=+1.20  out=+0.013
```

Auto-trim hanya diizinkan bila `|pitch| <= AUTO_TRIM_MAX_DEG` (3°) dan lolos
gerbang diam yang sama, supaya robot yang dipegang miring tidak *arm* dengan
target *lean* yang salah. Pada build manual, lakukan hal yang sama dengan `z`.
Hasilnya **otomatis disimpan ke NVS** sehingga tidak perlu diulang tiap
power-on.

## 5. Skematik dan wiring

![Skema rangkaian](assets/skema_wiring.png)

### 5.1 Peta pin

| Fungsi | ESP32-S3 | Terhubung ke |
|---|---|---|
| I2C SDA | GPIO 8 | MPU6050 SDA |
| I2C SCL | GPIO 9 | MPU6050 SCL |
| IMU interrupt (opsional) | GPIO 10 | MPU6050 INT (*data-ready*), tidak dipakai pada build ini (`IMU_USE_INT 0`) |
| Motor kiri | GPIO 4 / 5 | DRV8833 AIN1 / AIN2 |
| Motor kanan | GPIO 6 / 7 | DRV8833 BIN1 / BIN2 |
| IMU power | 3V3 | MPU6050 VCC (AD0 → GND, alamat `0x68`) |
| Driver enable | 3V3 | DRV8833 STBY (nSLEEP) |
| Daya logika | 5V | Buck A OUT+ (5,0 V) |
| Daya motor | - | Buck B OUT+ (6,0 V) → DRV8833 VM |
| Baterai (opsional) | GPIO 1 | pembagi 2:1 dari LiPo+, **belum dipasang** |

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
   energi balik dari motor. Tanpa kapasitor, tegangan VM bisa melonjak dan
   merusak buck atau memicu proteksi.
2. **Buck B harus ≥ 3 A.** Dua motor TT pada 6 V menarik sekitar 1,2–1,5 A
   masing-masing saat berbeban. *Brown-out* pada VM terlihat seperti bug PID.
3. **Star ground di baterai.** Arus motor bersifat pulsa. Jika berbagi jalur
   dengan GND ESP32, setiap pulsa menjadi lonjakan tegangan di GND logika.
4. **Jangan memberi daya Buck A dan USB bersamaan.**
5. **STBY harus HIGH.** Jika tidak, keluaran DRV8833 *high-impedance* dan
   motor tidak akan bergerak.
6. **Proteksi baterai.** `PIN_VBAT` belum dihubungkan. Gunakan pack dengan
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
(robot "seimbang" pada sudut berapa pun). Di bawah nilai itu pendulum menang.
Praktiknya dibutuhkan 3–5× nilai tersebut.

Angka di atas berasal dari *mass budget* yang memakai datum CAD di halaman 2
[spesifikasi mekanik](docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf): poros
roda `Z = 0`, plat bawah −15…−11, dek tengah 65…69, dek atas 107…111, lantai
−32,5 mm. Motor TT (badan 70 mm, poros 11 mm dari ujung bawah) menempatkan
CG-nya di +24 mm. MPU6050 dan DRV8833 duduk di *riser* 8 mm pada plat bawah
(+3 mm), ESP32 di rel 10 mm dan LM2596 di *standoff* 4 mm pada dek tengah
(+88 dan +79 mm), baterai di *cradle* 3 mm pada dek atas (+120,5 mm).
Satu-satunya massa yang tidak tercantum di PDF adalah baterai. Pack
64 × 16,5 × 13 mm setara ±35 g dan itu yang dipakai.

> Massa, CG, dan perilaku balancing **belum diverifikasi fisik**. Semua angka
> di sini adalah estimasi dari geometri CAD + massa komponen, dan dipakai
> sebagai titik awal tuning. Lihat catatan validasi di halaman 6 PDF.

### 6.2 Hukum kendali

```text
error      = pitch − setpoint
out        = Kp·error + Ki·∫error dt + Kd·rate      (dibatasi ±1)
yaw_correction = clamp(TURN_KP · (yaw_target − yaw_rate), ±TURN_MAX)
base       = clamp(out, −(1−|yaw_correction|), 1−|yaw_correction|)
motorL     = base − yaw_correction
motorR     = base + yaw_correction
```

* **Derivative on measurement** (`+Kd·rate`, dengan `rate` dari giroskop)
  dipakai agar *setpoint* yang berubah tidak menghasilkan *derivative kick*.
  Tandanya positif karena `rate` dan `error` memakai konvensi yang sama
  (pada frame terpasang, keduanya **positif** saat robot miring ke depan),
  sehingga semua gain kendali tetap positif. `MOTOR_L_INVERT` /
  `MOTOR_R_INVERT` yang membalik arah PWM, bukan tanda `error`.
* **Integral** menghapus kesalahan sudut permanen akibat bias giroskop atau
  CG yang tidak tepat. Tanpa `Ki`, robot tetap akan jatuh meskipun P dan D
  bagus.
* **Integral digerbangi (anti-windup).** Karena tidak ada umpan balik roda,
  galat kecil yang menetap sudah cukup membuat integrator mentok di
  `PID_I_LIMIT` (0,05) dan berubah menjadi dorongan tetap, robot lalu
  melaju sampai jatuh. Integrator hanya berjalan bila
  `|error| > PID_I_BAND_DEG` (0,5°) dan meluruh dengan tetapan waktu
  1/`PID_I_LEAK_HZ` (0,5 s) saat galat lebih kecil. Batas integral dapat
  diubah *live* dengan `n<v>` atau dari dashboard. `0,15–0,25` memberi
  integrator "gigi" bila robot menahan *lean* kecil terus-menerus, tetapi
  terlalu besar membuatnya berburu.
* **Redaman yaw** memanfaatkan giroskop Z. Tidak ada odometri, sehingga
  heading hanya stabil jangka pendek. Koreksi ini **dibatasi** `TURN_MAX`
  karena tanpa batas, ayunan yaw besar dapat menghapus seluruh perintah
  balancing pada satu roda (roda itu berhenti, roda lain mendorong) dan robot
  berputar lalu jatuh. Tanda giroskop Z dapat dibalik *live* dengan `Y!`;
  gain dan batasnya dengan `g<v>` dan `G<v`.
* **Basis menyisakan ruang untuk diferensial.** Sebelum dijumlahkan, `base`
  dibatasi ke `±(1 − |yaw_correction|)`. Kalau tiap roda di-*clamp*
  sendiri-sendiri, saat `base` sudah mentok satu roda ikut mentok sehingga
  hanya sebagian koreksi yaw yang sampai ke motor — tepat ketika robot sedang
  melaju cepat. Mengorbankan sedikit dorongan demi `2·turn` penuh membuat
  loop kemudi tetap punya kuasa saat loop balancing jenuh.

### 6.3 Gain bawaan

| Parameter | Nilai | Keterangan |
|---|---:|---|
| `PID_KP` | 0,280 | throttle per derajat kemiringan |
| `PID_KI` | 0,050 | throttle per derajat·detik |
| `PID_KD` | 0,008 | throttle per derajat/detik |
| `PID_I_LIMIT` | 0,05 | batas integral (di bawah rentang output) |
| `PID_I_BAND_DEG` | 0,5 | di bawah galat ini integrator tidak mengisi |
| `PID_I_LEAK_HZ` | 2,0 | laju luruh integrator di dalam pita (τ = 0,5 s) |
| `TURN_KP` | 0,0018 | redaman yaw per derajat/detik |
| `TURN_MAX` | 0,25 | batas koreksi yaw (duty) |
| `CONTROL_HZ` | 250 | periode kendali 4 ms |
| `IMU_SAMPLE_HZ` | 500 | periode target 2 ms. *Polling* terukur ≈ 2,7 ms (376 Hz) |
| `MOTOR_DEADBAND` | 0,008 | di bawah ini dianggap berhenti |
| `MOTOR_KICK` | 0,045 | duty minimum untuk melawan stiksi |
| `MOTOR_SLEW_PER_S` | 25 | batas slew duty/detik |
| `IMU_LPF_TAU_S` | 0,35 | tetapan waktu filter komplementer |

> Tabel ini mengikuti `include/config.h`. Gain 0,120 / 0,030 / 0,012 adalah
> hasil tuning tangan di robot. Set simulasi lama (0,090 / 0,150 / 0,0060)
> yang menghasilkan angka di §8.2 **tidak** sama. `sim/model.py` juga masih
> memakai model sensor lama (`atan2(ay,az)` untuk sumbu Y, tanpa gerbang
> integrator) dan *deadband/kick/slew* lama, jadi `sim/run.py` saat ini
> menggambarkan kendali yang berbeda. `sim/verify.py` hanya membuktikan
> matematika `Pid` identik dengan port Python, bukan bahwa gain atau model
> sensor-nya cocok. Untuk menilai tuning sekarang, pakai `autotune.py` atau
> rekam `trace.csv` dari robot.

### 6.4 Filter komplementer

Sudut dari akselerometer dipakai sebagai acuan jangka panjang, sedangkan
giroskop mengisi dinamika cepat:

```text
pitch = α · (pitch + rate · dt) + (1 − α) · accel_pitch
α = τ / (τ + dt),  τ = IMU_LPF_TAU_S = 0,35 s
```

`τ` mengatur seberapa besar akselerometer boleh mengoreksi. Terlalu pendek:
akselerometer ikut merasakan percepatan kereta sendiri (`ay = g·sin θ +
a·cos θ`), sehingga output kendali masuk kembali ke estimasi sudut. Terlalu
panjang: bias giroskop yang tersisa menjadi *lean* tetap sebesar
`offset = bias × τ`. Di board ini bias sumbu keseimbangan ≈ +1,1 °/s, jadi
`τ` 0,35 s memberi offset ≈ 0,39°, masih bisa dihapus integrator, sedangkan
`τ` 1,0 s memberi ≈ 1,11° dan robot melaju. Kalau `τ` dinaikkan, kalibrasi
giroskop dulu (`c`) dan jaga `bias × τ` di bawah ≈ 0,5°.

Sumbu keseimbangan **bukan** sumbu gambar mekanik: pengukuran
`check_axes.py` menunjukkan poros roda sejajar **chip Y**, sehingga gravitasi
berayun di bidang X–Z dan firmware memakai `pitch = atan2(−ax, az)` dengan
laju `gy`. Membaca pasangan roll (sumbu X) membuat sudut dan laju 90° berbeda,
tetapi robot masih bisa "seimbang" karena filter didominasi giroskop,
referensi gravitasinya hilang dan bias giroskop menentukan *lean*-nya. Itu
sebabnya dulu robot selalu butuh trim permanen.

## 7. Kalibrasi dan pengujian

Alat uji dipisahkan dari firmware utama agar aman dipakai saat firmware
sedang diubah.

| Program | Fungsi | Perintah |
|---|---|---|
| `test/imu_offset_check` | cek `WHO_AM_I`, bias giroskop, noise, arah sumbu | `pio run -d test/imu_offset_check -t upload` |
| `test/motor_pwm_test` | tes arah dan kecepatan motor (roda diangkat) | `pio run -d test/motor_pwm_test -t upload` |
| `check_axes.py` | ukur pemasangan IMU: sumbu sudut vs sumbu laju | `python check_axes.py --port COM15` |
| `autotune.py` | cari gain otomatis lewat Wi-Fi + rekaman 100 Hz | `python autotune.py --ping` / `python autotune.py` |
| `observe_yaw.py` | monitor yaw/diferensial langsung lewat Wi-Fi (robot berputar) | `python observe_yaw.py --plot` |
| `analyze_flight.py` | ringkas loop pitch dari rekaman 100 Hz (`pitch` sd, puncak DFT, *accel leak*, saturasi) | `python analyze_flight.py trace.csv --tau 0.35` |

Monitor:

```bash
pio device monitor -d test/imu_offset_check
pio device monitor -d test/motor_pwm_test
```

### 7.1 Robot berputar: lihat loop yaw lewat Wi-Fi

Sambungkan PC ke AP `BalanceBot` (`balance123`), lalu:

```bash
python observe_yaw.py --plot
python observe_yaw.py --duration 30 --csv yaw_run.csv
python observe_yaw.py --duration 20 --csv yaw_armed.csv --flightlog trace_armed.csv \
                      --clear-log --hz 10
python observe_yaw.py --flip          # balik tanda yaw saat DISARMED
```

Skrip membaca `/api/state` dan menampilkan `gz` mentah, `turn` yang benar-benar
dikirim ke mixer, `L`/`R`, selisih `R-L`, suku integral, dan heading hasil
integrasi. Flag `SPIN`, `YAWD`, `ONE`, `SAT`, `CLAMP`, `I-SAT`, `RAIL`, `ROLL`,
`TILT`, dan `LAG` menunjukkan robot berputar, yaw rata-rata satu arah, satu
roda di-nol-kan, duty mentok, koreksi yaw kena batas, integrator menahan *lean*,
`base` balancing menyentuh rel (sehingga diferensial terpotong), kemiringan
samping, sudut ekstrem, atau loop kendali tertunda Wi-Fi. `--flightlog`
mengunduh rekaman 100 Hz setelah berhenti. `Ctrl-C` mengirim `d` secara default
supaya motor tidak tertinggal dalam keadaan ARMED.

Kalau robot berputar makin cepat sementara `turn` mentok di arah yang
seharusnya melawan, berarti umpan balik yaw masih terbalik: disarm, jalankan
`--flip`, arm lagi, dan bandingkan. Ini setara dengan menukar konektor kanal
kiri/kanan; jangan membalik kedua `MOTOR_*_INVERT` karena itu membalik loop
balancing.

Build ini sudah memakai `IMU_YAW_SIGN = -1.0f`, diukur dari rekaman 100 Hz
(`d(yawRate)/dt` versus `turn`), bukan dari sketsa sumbu. Kalau kabel motor
atau dudukan IMU diubah, ulangi tes puntir di `docs/WIRING.md` sebelum
mempercayai tanda itu lagi.

### 7.2 Cek offset IMU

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
[cal] STILL - bias valid  (spread batas 4.0 dps)
[accel] rata-rata  x=+0.01  y=-0.02  z=+1.00 g
[accel] |a| = 1.000 g (OK)
[sudut] pitch sumbu Y = -1.15 deg  (dipakai firmware)
```

Kriteria:

* `WHO_AM_I` harus salah satu ID MPU6050/MPU6500 yang dikenal:
  `0x68`, `0x70`, `0x71`, atau `0x73`. Board uji di proyek ini membaca
  `0x70` (MPU6500-compatible) dan tetap berfungsi normal.
* *Spread* giroskop < 4 °/s. Jika lebih, robot bergerak saat pengukuran.
* `|a|` sekitar 1,00 g.
* Sumbu sudah dicek dengan `python check_axes.py` (lihat §7.2 langkah 1).
  Miringkan robot ke depan: `pitch` harus **positif dan besar** (bukan ~0).
  `~0` berarti sumbu sudut salah. **Negatif** berarti tandanya salah.

> **Arah loop ditentukan oleh `IMU_PITCH_SIGN`, dan itu saklar runtime.**
> Konstanta itu mengalikan sudut akselerometer **dan** laju giroskop sekaligus,
> jadi nilainya konsisten di kedua pilihan; yang berubah hanya **arah** loop.
> Nilai yang dipakai build ini adalah **`-1.0f`**: sudut mentah
> `atan2(-ax, az)` untuk miring ke depan bernilai negatif, sehingga pitch
> terbit menjadi **positif** — sesuai konvensi `pid.h` (positif = roda maju).
> Itu bukan pilihan konvensi, itu hasil pengukuran dudukan.
>
> Jangan menebak nilainya dari analisis sumbu. Tanda `ax` saat robot miring ke
> depan bergantung pada orientasi fisik modul, dan tidak ada kode yang bisa
> mengetahuinya. Gunakan perintah **`y`**:
>
> ```text
> y      -> pitch sign = -1
> y!     -> flip (trim otomatis di-reset, lalu tekan `z` lagi)
> S      -> simpan supaya bertahan setelah power-off
> ```
>
> Cara mengujinya, roda **diangkat**: miringkan robot ke depan. Kalau roda
> berputar ke **belakang** (menjauhi arah jatuh), berarti loop terbalik —
> tekan `y!`, lalu `z`, lalu `a`.
>
> Gejala yang perlu dibedakan:
>
> * pitch depan **~0** → sumbu salah (`IMU_BALANCE_AXIS_Y` / `axisTilt()`);
>   `y!` tidak akan menolong.
> * robot **melaju menjauhi arah jatuh dan makin cepat** → arah loop salah;
>   tekan `y!`.
> * robot **bergetar lalu jatuh** saat miring kecil → bukan tanda, tapi
>   `kd` terlalu kecil atau `i_limit` terlalu kecil.
>
> Ada jebakan ketiga yang lebih licin, dan itu yang pernah menjatuhkan build
> ini: sudut dan laju bisa **sepakat secara label** tetapi **berlawanan arah**.
> Filter komplementer mengintegrasikan laju dan hanya perlahan percaya
> akselerometer; pada `tau` 0,35 porsinya **99 % integrasi giroskop**. Jadi
> kalau pasangan `atan2` dan sumbu giroskop berbeda tanda, filter berhenti di
> **−θ** sementara akselerometer melaporkan **+θ**, dan pengendali menerima
> sudut yang tandanya terbalik. Robot langsung tidak bisa dikendalikan.
> Aturannya simetris dan mudah diperiksa: pasangan roll sudah benar, yaitu
> `atan2(+ay, az)` dengan `+gx`, karena turunan `atan2(ay,az)` memang `+gx`.
> Maka pasangan pitch adalah `atan2(-ax, az)` dengan `+gy` (tanda X berbeda
> karena `R_y` membawa tanda minus yang tidak dimiliki `R_x`).
>
> Tanda yang salah **bukan** masalah tuning: loop jadi umpan balik positif,
> perintah langsung jenuh 100 %, robot berayun ±10° beberapa detik lalu jatuh,
> dan tidak ada gain yang bisa menyelamatkannya. Tanda yang benar memberi
> `corr(err, rate) < 0` pada flight log. Tanda yang salah memberi **positif**.

### 7.3 Tes motor

Menu `motor_pwm_test`:

```text
f/b   maju/mundur        l/r  putar kiri/kanan
+/-   duty ±5%           1..9 duty 10..90% (maju)
0/s   STOP               w    sapuan 0-60-0%
```

Alat uji ini memakai *deadband* 3 %, *kick* 10 %, dan *slew* 8 unit/detik
(lebih konservatif daripada firmware utama: 0,8 %, 4,5 %, 25 unit/detik),
serta *dead-man timer* 4 detik. Kedua roda harus berputar pada arah yang
benar. Jika terbalik, ubah `MOTOR_L_INVERT` / `MOTOR_R_INVERT` di
`include/config.h` (atau konstanta di alat uji), bukan menyolder ulang kabel.

### 7.4 Urutan bring-up

1. Set Buck A = 5,0 V dan Buck B = 6,0 V **tanpa beban**.
2. Beri daya ESP32 saja. Pastikan serial menampilkan `WHO_AM_I` yang dikenal
   (`0x68`, `0x70`, `0x71`, atau `0x73`, board ini `0x70`).
3. Motor masih terlepas. Amati `pitch` di dashboard sambil memiringkan robot.
   Jalankan `python check_axes.py` sekali untuk memastikan sumbu sudut dan
   sumbu laju cocok (`IMU_BALANCE_AXIS_Y`). Pada frame ini sumbu roda
   sejajar chip **Y**, jadi pitch = `atan2(-ax, az)` dengan laju `gy`, dan
   `IMU_PITCH_SIGN = -1.0f` pada build ini. Yang wajib benar adalah sudut dan
   laju **searah**; arah absolutnya ditentukan perintah `y` (lihat §7.2).
   Miringkan ke depan: catat tanda `pitch`. Lalu putar roda dengan `m0.3` —
   keduanya harus menuju arah yang sama dengan kemiringan itu.
4. Hubungkan motor dengan **roda diangkat**. *Arm* dan cek respons terhadap
   kemiringan kecil.
5. Baru letakkan di lantai, pegang tegak **diam selama ~4 detik**, lalu tekan
   `a` (atau tombol ARM). Build bawaan **tidak** *arm* sendiri (`AUTO_ARM 0`).
   Bila ingin robot *arm* otomatis saat ditegakkan, set `AUTO_ARM 1` (dan
   `AUTO_TRIM 1` untuk langsung memakai sudut tegak sebagai *setpoint*).
   Lihat §4.3.

> **Kenapa harus menunggu ~4 detik?** Firmware mempelajari **bias sisa
> giroskop** selama robot *disarmed* dan tidak berputar. Kalibrasi saat boot
> hanya sekali, 1,6 detik, dan offset MPU6500 bergeser terhadap suhu. Sisa
> bias `b` menjadi kemiringan tetap sebesar `b × IMU_LPF_TAU_S`; terukur di
> robot ini sisa +4,6 °/s pada tau 0,35 memberi **+1,6°** — persis angka
> "kenapa `pitch` +1,6 saat saya pegang tegak". Setelah ~4 detik bias turun
> ke <0,1 °/s dan kemiringannya <0,05°, lalu `z` boleh mengunci trim.
> Selama itu `z` menjawab `gyro bias still settling`. Lihat `bias_y` dan
> `lean_from_bias` pada perintah `s`.

### 7.5 Loop pitch: satu perubahan, satu rekaman 100 Hz

Setelah tanda yaw benar, sisa masalah biasanya osilasi pitch cepat (~4–6 Hz)
yang membuat `out` menyentuh rel. Jangan menilai loop ini dari tabel Wi-Fi:
satu `/api/state` butuh ~56 ms dan link bisa putus beberapa detik saat motor
berbeban. Rekaman *on-board* 100 Hz adalah satu-satunya alat yang cukup cepat.

**Penting:** rekaman menumpuk antar sesi arm. Hapus dulu (`l0` atau
`/api/log?erase=1`), kalau tidak blok lama dari boot sebelumnya ikut terbaca
dan terlihat seperti putaran 300 °/s yang sudah diperbaiki.

Urutan satu putaran uji:

```bash
# 1. Kalibrasi dan biarkan DISARMED ~4 s supaya bias sisa dipelajari.
#    `s` menampilkan lean_from_bias = bias_y x tau; harus mendekati 0.
#    (ketik lewat monitor serial atau --cmd)
c
s

# 2. Ubah SATU hal saja, lalu arm dan jalankan ~15-20 s.
f1.0        # naikkan tau filter (0.35 -> 1.0), atau
p0.20       # turunkan Kp (0.280 -> 0.20), atau
k0.006      # turunkan Kd (0.008 -> 0.006), atau
j0.04       # turunkan kick (0.080 -> 0.04)

# 3. Disarm, lalu unduh dan analisis.
curl "http://192.168.4.1/api/log?erase=1"          # sebelum run berikutnya
curl -o trace.csv "http://192.168.4.1/api/log"
python analyze_flight.py trace.csv --tau 1.0
```

Atau sekaligus lewat skrip (yang menghapus rekaman sebelum *arm*):

```bash
python observe_yaw.py --duration 20 --hz 5 --clear-log \
                      --flightlog trace_clean.csv --arm
```

Yang dibandingkan antar baris: `sd_p` (pitch sd), puncak `peaks(>2Hz)`,
`sat`/`rail`, dan `lean_from_bias` dari `s`.

Catatan `tau`: menaikkan tau menekan kebocoran sudut akselerometer
(`accPitch` bergoyang ±20° saat robot mengerem/maju), tetapi setiap 1 °/s bias
giroskop sisa menjadi `1 x tau` derajat *lean*. Kalau `lean_from_bias` tidak
mendekati 0 setelah menunggu disarmed, jangan pakai tau besar — perbaiki bias
dulu (`c`), baru naikkan tau. Ubah satu parameter per run supaya penyebab
perubahan `sd_p` jelas.

### 7.6 Grafik Serial Plotter

Firmware mengirim stream berikut saat perintah `v` diaktifkan:

```text
pitch:1.23,rate:-2.1,sp:0.00,out:0.043,L:0.03,R:0.05,jitter:84,hz:249.8
```

![Serial Plotter](assets/serial_plotter.png)

> Gambar di atas adalah **ilustrasi dari model tanaman `sim/`**, dibuat
> memakai gain firmware saat ini (0,120 / 0,030 / 0,012), bukan tangkapan
> robot fisik. `sim/model.py` masih memakai asumsi sensor lama
> (`atan2(ay,az)`, tanpa gerbang pita integrator), jadi gambar ini
> menggambarkan *bentuk* respons, bukan validasi tuning di robot. Ganti
> dengan tangkapan Serial Plotter asli setelah pengujian (lihat
> `assets/README.md`).

## 8. Hasil dan pembahasan

### 8.1 Hasil build firmware

| Metrik | Nilai |
|---|---|
| RAM | 98.356 byte / 327.680 byte (**30,0 %**) |
| Flash | 894.301 byte / 3.342.336 byte (**26,8 %**) |
| Waktu build bersih | ± 43 detik |
| Target | `esp32-s3-devkitc-1`, Arduino framework, platform `espressif32 @ 6.13.0` |

### 8.2 Hasil simulasi kendali

Tiga konfigurasi diuji dari kemiringan awal 3°:

| Konfigurasi | Jatuh? | Waktu jatuh | Waktu settle | RMS sudut | Duty puncak |
|---|---|---|---:|---:|---:|
| Sumbu X + hukum lama (bawaan awal) | ya | 0,148 s | - | - | - |
| Sumbu Y, gain lama (0,30 / 1,20 / 0,0060) | ya | 0,364 s | - | - | - |
| **Sumbu Y + gain hasil simulasi (0,090 / 0,150 / 0,0060)** | **tidak** | - | **0,08 s** | ~0,1° | 0,24 |

> Seluruh angka §8.2 adalah **hasil simulasi historis**, bukan pengukuran
> robot dan bukan tuning yang dikirim di `config.h` (0,120 / 0,030 / 0,012).
> `sim/model.py` masih memakai model sensor lama (`atan2(ay,az)`) dan belum
> punya gerbang pita integrator, jadi hasil ini tidak boleh dipakai untuk
> mengklaim performa build sekarang.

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
| Menahan kecepatan tetap | ya | tidak, *lean* = percepatan |
| Menahan posisi tetap | ya | tidak |
| Sudut putar eksak | ya (odometri) | tidak, hanya laju, perlahan *drift* |
| Berhenti saat stik dilepas | ya | berhenti **mempercepat**, masih meluncur |

Konsekuensi praktis:

* Stik berfungsi sebagai **pedal gas**, bukan pengatur kecepatan.
* Heading melenceng perlahan karena tidak ada odometri. Redaman yaw hanya
  memperlambat, tidak menghilangkan.
* Kalibrasi giroskop saat start lebih penting: bias yang salah terbaca
  sebagai rotasi konstan.

### 8.4 Chassis

Chassis V3.6 adalah struktur tiga tingkat dengan roda 65 mm, gearbox TT 1:48,
dan empat kolom *threaded rod* M3. Massa total 352 g dengan CG 55,7 mm di atas
poros (88,2 mm dari lantai), hasil *mass budget* dari dimensi CAD, bukan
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
| **Total keseluruhan** | **351,9** | - |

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
| Kalibrasi giroskop (800 sampel) | ±2 detik. Bias x −9,25 / y +0,79 / z −2,76 dps |
| Laju sampling IMU | 1,99–2,7 ms/sampel (≈ 370–500 Hz) |
| Loop kendali | **250,0 Hz** konsisten |
| Jitter tick | 48–234 µs dengan Wi-Fi AP aktif |
| `faults` selama 11 detik | 0 |
| Mode saat diam | `DISARMED` pada build bawaan. Setelah `a`, `ARMED` dengan `sp` hasil `z`/trim |
| Boot lengkap sampai `[boot] ready` | < 2,5 detik |

Baris `[blynk] disabled (BLYNK_ENABLED 0)` dan `[web] AP "BalanceBot"`
muncul di log, memastikan kedua jalur remote berada pada kondisi yang
diharapkan. Cuplikan berikut berasal dari sesi ketika `AUTO_ARM 1`. Build
bawaan mencetak `DISARMED` sampai operator menekan `a`:

```text
# [ctl] auto-arm: watching (hold upright 300 ms)
# [ctl] auto-trim: sp = +1.20 deg
# [ctl] AUTO-ARM (pitch +1.2 deg, upright 300 ms)
# mode=ARMED  pitch=+1.22  rate=+0.0  sp=+1.20  out=+0.013
```

> Satu kali pada detik-detik awal setelah boot terukur lonjakan jitter
> ~338 ms. Itu bertepatan dengan inisialisasi Wi-Fi/AP (`PRIO_CONTROL` 20
> di bawah driver Wi-Fi 23), bukan aktivitas loop kendali. Nilai itu
> hilang sendiri pada jendela pengukuran berikutnya dan setelah AP siap
> jitter kembali ke puluhan mikrodetik. Untuk uji balap tanpa jaringan,
> set `WEB_ENABLED 0`.

Pin INT MPU6050 tidak dipasang pada build ini (`IMU_USE_INT 0`), sehingga
tugas IMU berjalan dengan *polling* satu periode sampel. Laju terukur
**≈ 376 Hz**, masih di atas loop kendali 250 Hz, dengan jitter timestamp
sedikit lebih besar daripada mode INT. Bila pin INT disambungkan ke GPIO 10,
set `IMU_USE_INT 1`. Jangan membiarkan flag 1 tanpa kabel karena pin
mengambang dan dapat memicu interrupt palsu. Detail di `docs/WIRING.md`.

Selain itu, `cad/` menyimpan chassis parametrik lama berukuran 100 × 100 mm
dengan roda 42 mm, dipakai sebagai studi desain dan tetap dapat dicetak:

| File | Isi |
|---|---|
| `cad/params.py` | semua dimensi, massa, target CG |
| `cad/generate.py` | pembuat mesh, penyelesai tinggi dek, ekspor STL |
| `cad/design_notes.md` | *mass budget*, CG, pengaturan cetak, BOM, urutan rakit |
| `cad/stl/*.stl` | dek bawah/atas, penjepit motor ×2, klip baterai, standoff |
| `cad/preview/*.png` | render iso, atas, samping, dek bawah |

![Render chassis](assets/chassis_iso.png)

> Chassis 100 × 100 mm memakai roda 42 mm dan target CG 57 mm dari lantai.
> Angka gain di firmware **tidak** berlaku untuk konfigurasi itu. Gunakan
> angka dari `sim/` untuk chassis V3.6.

## 9. Struktur repositori

```text
FP-Embed-SelfBalancingRobot-Kelompok07/
├── src/                     # firmware utama (main.cpp + modul)
│   ├── main.cpp              # boot, degraded mode, retry IMU
│   ├── control.cpp           # PID sudut + yaw, auto-arm/trim, tanpa encoder
│   ├── imu.cpp               # I2C, polling/ISR opsional, filter, kalibrasi
│   ├── motor.cpp             # LEDC + DRV8833, deadband/kick/slew
│   ├── state.cpp             # snapshot antar-core
│   ├── cmd.cpp               # parser perintah serial/web
│   ├── logq.cpp              # ring buffer log non-blocking
│   ├── persist.cpp           # simpan trim/gain ke NVS
│   ├── flightlog.cpp         # perekam CSV LittleFS
│   ├── telemetry.cpp         # konsol & stream plotter
│   ├── webui.cpp             # Wi-Fi AP + HTTP API
│   └── blynkcloud.cpp        # klien Blynk (opsional, BLYNK_ENABLED)
├── include/                 # header + konfigurasi pin/gain
│   ├── config.h              # sumber kebenaran gain, laju, pin, timeout
│   ├── pid.h                 # hukum PID + gerbang integrator
│   ├── dashboard_html.h      # halaman monitor (PROGMEM)
│   ├── drive_html.h          # halaman joystick (PROGMEM)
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
├── tools/                   # generator gambar + preview HTML
│   ├── make_assets.py        # diagram blok, wiring, serial plotter
│   ├── make_preview.js       # ekstrak HTML PROGMEM → preview/
│   └── preview_mock.js       # telemetri palsu untuk preview
├── preview/                 # index.html & drive.html untuk dilihat di browser
├── autotune.py              # auto-tuner gain lewat Wi-Fi
├── check_axes.py            # cek pemasangan sumbu IMU
├── capture_armed.py         # rekam trace hanya saat ARMED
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

Robot membuat *access point* sendiri, tanpa router dan tanpa aplikasi:

1. Nyalakan robot.
2. Sambungkan ponsel ke Wi-Fi **`BalanceBot`** / **`balance123`**.
3. Buka **http://192.168.4.1** (atau **http://balancebot.local**).

Ponsel akan mengeluh "tanpa internet", pilih **Tetap terhubung**. Alamat
`192.168.4.1` tidak pernah berubah selama mode AP.

Fitur dashboard:

* `pitch`, laju sudut, `ACC TILT` (sudut akselerometer), `ROLL`, dan
  `YAW RATE` *live*, grafik 60 detik (240 sampel @ 4 Hz), status loop
  (Hz, jitter, `faults`).
* tombol `ARM`, `DISARM`, `ZERO`, `SAVE`, `CALIBRATE`, `WIFI OFF`.
* slider `Kp`, `Ki`, `Kd`, *setpoint*, serta `KICK`, `SLEW`, dan `FILTER`
  (τ) yang langsung berlaku.
* halaman `/drive` untuk kendali dari ponsel (stik atau WASD).

Halaman mem-*poll* `/api/state` pada **4 Hz** (satu permintaan dalam
penerbangan), bukan 10 Hz: respons AP bisa memakan puluhan milidetik, dan
polling cepat hanya menumpuk antrean sehingga angka yang tampil justru
tertinggal. Dashboard **tidak wajib** untuk menjalankan robot. Build
bawaan *arm* lewat perintah, dan Blynk dapat menggantikan joystick bila
kredensialnya diisi. Dashboard tetap dipertahankan karena satu-satunya
jalur penyetelan dan telemetri yang berfungsi tanpa akun, tanpa internet,
dan tanpa aplikasi: dipakai saat `z` (*zero setpoint*), `SAVE`,
kalibrasi ulang, atau mencari gain. Untuk build yang lebih ringan, set
`WEB_ENABLED 0`. Loop kendali 250 Hz tetap berjalan tanpa gangguan Wi-Fi
dan robot tetap dapat di-*arm* lewat `a` atau Blynk.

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

File `include/blynk_secrets.h` sudah masuk `.gitignore`. Token adalah
"password" robot dan tidak boleh ikut ter-*commit*.
`platformio.ini` sudah menarik `blynkkk/Blynk @ ^1.4.0`. Dengan flag 0
library tersebut tidak ikut dikompilasi, sehingga build bawaan tetap
sekitar 30,0 % RAM / 26,8 % flash.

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
konsol sama dengan tabel di atas, joystick menskalakan posisinya ke rentang
itu, bukan mengirim −1…1.

Keamanan yang berlaku:

* Nilai `V0`/`V1` hanya di-*replay* selama **1,2 detik** sejak update
  terakhir. Setelah itu `RC_TIMEOUT_MS` 400 ms membuat *lean* dan *yaw*
  meluruh ke nol, robot berhenti mendorong, bukan terus menikung.
* Switch `V2` memanggil `shared::requestArm()`, jadi aturan *arm* yang sama
  berlaku: rata-rata kemiringan atas jendela 2 detik < `ARM_TILT_DEG` 10°,
  sebaran sudut < `HOLD_MAX_SPREAD_DEG` 3°, dan tidak ada gaya selain
  gravitasi (`ARM_AMAG_MIN..MAX` 0,70–1,30 g).
* Firmware **tidak** memanggil `syncVirtual(V0/V1/V2)` saat konek. Kalau
  dipanggil, nilai terakhir yang tersimpan di cloud akan diputar ulang dan
  bisa mem-*arm* robot saat boot. Yang dikirim balik hanya status *arm*
  yang sebenarnya.
* Wi-Fi memakai `WIFI_AP_STA`: AP dashboard tetap hidup di `192.168.4.1`
  walaupun router/internet mati. Jika `WEB_ENABLED 0`, Blynk tetap jalan
  tetapi AP lokal tidak dibuat.

Telemetri dikirim 2 Hz ke empat pin (8 tulis/detik, di bawah batas
`BLYNK_MSG_LIMIT` 15/detik). Latensi perintah internet biasanya
100–500 ms. Itu sebabnya Blynk hanya untuk *setpoint* dan tidak pernah
untuk loop keseimbangan. Dengan flag aktif, build sedikit lebih besar
daripada build bawaan karena pustaka Blynk ikut dikompilasi. Ukur ulang
dengan `pio run` bila angka RAM/flash perlu dilaporkan.

### 10.4 HTTP API

| Endpoint | Fungsi |
|---|---|
| `GET /` | dashboard pemantauan |
| `GET /drive` | halaman joystick |
| `GET /api/state` | snapshot JSON, di-*poll* 4 Hz oleh dashboard |
| `GET /api/log` | unduh `trace.csv` dari LittleFS. `?erase=1` menghapus setelah unduh |
| `GET /api/scan` | pindai bus I2C, balas alamat yang menjawab |
| `GET /api/cmd?c=a` | jalankan perintah konsol, balas teks |
| `GET /api/drive?l=3&y=0` | *stream* gerak: *lean* ° dan *yaw* °/s |

```bash
curl http://192.168.4.1/api/state
curl "http://192.168.4.1/api/cmd?c=a"
curl "http://192.168.4.1/api/drive?l=2.5&y=0"
```

`/api/state` juga memuat `yaw_sign`, `turn_kp`, `turn_max`, dan `turn` (diferensial yang benar-benar dikirim ke mixer), sehingga `observe_yaw.py` bisa memisahkan masalah *balancing* dari masalah *steering*.

### 10.5 Perintah konsol
| Perintah | Aksi |
|---|---|
| `a` / `d` | *arm* / *disarm* |
| `y` | tampilkan arah loop; `y!` membaliknya. Ini saklar yang memperbaiki "robot melaju menjauhi arah jatuh". Trim otomatis di-reset. **Tersimpan ke flash lewat `S`** |
| `Y` | tampilkan tanda yaw; `Y!` membalik tanda giroskop Z. Hanya saat *disarmed*. Ini runtime saja — nilai permanen ada di `IMU_YAW_SIGN` |
| `g0.0018` / `G0.25` | ubah gain redaman yaw / batas diferensial langsung. Tanpa argumen = query |
| `z` | nol-kan *setpoint* (kemiringan sekarang = tegak). Ditolak bila robot benar-benar bergerak; dinilai atas jendela 2 detik, bukan sesaat. Lihat `HOLD_MAX_SPREAD_DEG` / `HOLD_MAX_TREND_DEG`. **Otomatis tersimpan ke flash** |
| `t1.5` | *setpoint* +1,5°. `t` tanpa argumen hanya menanyakan nilai sekarang |
| `c` | kalibrasi ulang giroskop (pegang diam) |
| `s` | *dump* status (mode, pitch, gain, `i_limit`, jitter) |
| `p0.35` / `i1.2` / `k0.006` | ubah `Kp` / `Ki` / `Kd` langsung. `p`/`i`/`k` tanpa argumen = query |
| `j0.045` / `w25` / `f0.35` | ubah *kick* / *slew* / τ filter. Tanpa argumen = query |
| `m0.3` | uji motor *open loop* 30 % selama 3 detik. `m` menghentikan |
| `n0.05` | ubah batas integral langsung (*live*), `PID_I_LIMIT`. Tanpa argumen = query |
| `l` / `l0` | *dump* flight log dari LittleFS / hapus rekaman |
| `S` | simpan *trim* + seluruh gain ke flash (NVS). Bertahan setelah listrik mati |
| `!` | hapus pengaturan tersimpan. Reboot untuk kembali ke bawaan `config.h` |
| `v` | aktif/matikan stream Serial Plotter |
| `r` | aktif/matikan baris `raw:` (`ax,ay,az` dalam g) untuk cek pemasangan IMU |
| `x` | matikan Wi-Fi (robot tetap berjalan) |
| `?` | bantuan |

#### 10.5.1 Nilai yang bertahan setelah listrik mati

Sebelumnya `s_trim` dan seluruh gain hanya hidup di RAM: setiap siklus daya
mengembalikan *setpoint* ke `0`, sehingga robot dengan titik seimbang +1,6°
selalu memegang galat 1,6°, pada `Kp` 0,22 itu berarti dorongan maju tetap
sebesar 0,35 *duty*. Operator men-`z` ulang, berhasil, mematikan robot, dan
besoknya salah lagi.

Sekarang disimpan di NVS (`src/persist.cpp`), satu blob berversi:

| Disimpan | Tidak disimpan (sengaja) |
|---|---|
| *trim* / *setpoint*, `Kp`, `Ki`, `Kd`, `i_limit`, *kick*, *slew*, *tau* | bias giroskop (diukur ulang tiap boot, MPU6500 *drift* terhadap suhu) |
| | `s_lean` (offset joystick): *lean* yang tersimpan akan menjalankan robot sebelum ada yang menyentuh kendali |

- `z` dan `t` **langsung** menyimpan. `z` ditunda ~150 ms karena *control
task* yang memegang `s_trim` baru menyatukannya pada *tick* berikutnya,
menyimpan seketika akan mencatat nilai **sebelum** di-nol-kan.
- `S` menyimpan eksplisit. Gain **tidak** disimpan otomatis per perubahan:
  *auto-tuner* menulis ketujuh knob sebelum tiap percobaan, jadi itu berarti
  ~150 penulisan flash dalam empat menit untuk nilai yang hampir semuanya
  akan segera dibuang. `autotune.py` mengirim `S` sekali di akhir.
- `!` menghapus blob. Sengaja bukan `R`: huruf kecil `r` sudah dipakai untuk
  *dump* akselerasi mentah, jadi `R` hanya berjarak satu tombol Shift dari
  menghapus kalibrasi saat operator bermaksud mendiagnosis.
- Nilai yang gagal validasi (di luar rentang aman) **ditolak**, bukan
dipasang: blob rusak jauh lebih mungkin daripada *kick* 50 *duty* yang
disarankan, dan mode kegagalan bila diterima adalah robot yang meluncur
sendiri saat boot.

Penulisan flash **tidak pernah** terjadi di *control task* 250 Hz.
`persist::service()` dipanggil dari `telemetry::poll()` di *loop task*,
karena satu penulisan flash mencabut *cache* dari kedua inti.

### 10.5.2 Laju pembaruan dasbor

Kontroler berjalan 250 Hz dari IMU 376 Hz, tetapi dasbor **tidak**, dan itu
disengaja. `poll()` sekarang satu permintaan dalam penerbangan pada satu
waktu, 4 Hz (`POLL_MS` 250), berhenti saat tab disembunyikan, dan mundur ke
1 detik setelah gagal.

Sebelumnya `setInterval(poll, 100)` tanpa penjaga: satu `/api/state` biayanya
~56 ms di AP ini (hingga ~190 ms saat penulisan flash mendarat), sehingga
pada interval 100 ms permintaan **tumpang tindih dan mengantre**, dan angka
yang tampil berasal dari respons dua atau tiga permintaan sebelumnya. Karena
itu tampilan terasa lambat dan bergetar walaupun *loop* kontrolnya tidak
pernah tertinggal. 4 Hz lebih lambat dari 10 Hz justru supaya tiap nilai
sudah mutakhir saat dilukis.

### 10.5.3 Perekam jejak (flight log) di atas Wi-Fi

Tidak perlu USB untuk mengambil data: rekaman disimpan di LittleFS dan
diunduh lewat HTTP.

```bash
curl -o trace.csv "http://192.168.4.1/api/log"            # unduh
curl "http://192.168.4.1/api/log?erase=1"                  # unduh lalu hapus
```

Format 12 kolom: `t_ms,pitch,accPitch,rate,sp,out,L,R,yaw,roll,gx,mode`.
`mode` `B`/`C`/`D`/`A`/`F` = boot / calibrating / disarmed / armed / failsafe.

**Hanya direkam saat ARMED.** Ini bukan penghematan, ini perbaikan: dulu
perekam juga menulis saat DISARMED, dan hasilnya dua kali buruk.

1. Barisnya tidak berguna. Satu dump pernah berisi 9758 baris dan
   **semuanya** mode `D`, tidak ada satu pun yang menunjukkan robot
   benar-benar menyeimbang.
2. Setiap flush LittleFS mematikan *cache* flash untuk **kedua** inti,
   jadi loop task berhenti ~450 ms setiap 500 ms. `handleClient()` hidup
   di loop task yang sama, sehingga `/api/state` butuh ~0,45 s pada robot
   yang cuma diparkir, sementara loop kontrol tetap 250 Hz dan tidak
   pernah terlambat. Yang kelaparan adalah web server, bukan kendali.

Sekarang: rekam saat ARMED/FAILSAFE, tambah ekor `FLIGHTLOG_TAIL_MS`
(1,5 s) supaya jatuh atau *disarm* ikut terekam, lalu berhenti. Saat
idle file tetap 0 byte. Pengurasan buffer tetap berjalan sampai habis
(dengan cadence 100 ms bila ada tumpukan, 500 ms bila tidak). Tanpa itu
trial panjang akan kehilangan paruh keduanya, karena 48 kB butuh ~3 s
untuk turun sedangkan jendela ekornya hanya 1,5 s.

## 10.6 Regenerasi aset dan simulasi

```bash
python tools/make_assets.py     # diagram blok, skema, serial plotter
node tools/make_preview.js      # preview/index.html + preview/drive.html
python sim/run.py               # grafik respons & peta stabilitas (model lama)
python sim/verify.py            # buktikan matematika Pid == port Python
python cad/generate.py          # STL + preview chassis
```

## 11. Kesimpulan

1. Robot penyeimbang dua roda berhasil direalisasikan dengan ESP32-S3,
   MPU6050, dan DRV8833, menggunakan kendali PID sudut yang ditambah
   redaman yaw.
2. Pemisahan tugas FreeRTOS, IMU di core 1, kendali di core 0, membuat
   loop kendali 250 Hz tetap deterministik walaupun web server dan Wi-Fi
   berjalan di core yang sama dengan tugas *housekeeping*.
3. Pada **simulasi historis** berbasis model tanaman V3.6 (massa 352 g,
   CG 55,7 mm, kutub 2,09 Hz), perbaikan sumbu dan gain lama meningkatkan
   hasil dari jatuh dalam 0,148 detik menjadi seimbang dengan *settle*
   0,08 detik serta pemulihan 15°. Angka itu bukan pengukuran robot dan
   model `sim/` belum disinkronkan dengan gain firmware sekarang
   (0,120 / 0,030 / 0,012). Tuning akhir dilakukan di robot.
4. Keterbatasan utama adalah ketiadaan encoder: robot dapat menyeimbangkan
   diri dan mengatur laju putar, tetapi tidak dapat menahan posisi atau
   kecepatan tetap.
5. Alat uji terpisah (`test/`) dan dashboard web mempermudah kalibrasi
   tanpa memerlukan laptop di lantai.
6. Kendali jarak jauh tersedia dalam dua jalur: dashboard AP lokal
   (latensi ~10 ms) dan Blynk Cloud (opsional, latensi 100–500 ms). Keduanya
   hanya menulis *setpoint*. Loop keseimbangan tetap 100 % lokal.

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
   (+ revisi spacer)*, 10 Desember 2026.
   [`docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf`](docs/Spesifikasi_Mekanik_BalanceBot_V3_6.pdf).
2. Espressif Systems. *ESP32-S3 Technical Reference Manual*.
3. InvenSense. *MPU-6000/MPU-6050 Register Map and Descriptions*.
4. Texas Instruments. *DRV8833 Dual H-Bridge Motor Driver Datasheet*.
5. Arduino-ESP32 Core Documentation: LEDC, FreeRTOS, Wi-Fi.
6. Dokumentasi PlatformIO: *Project Configuration* dan *Unit Testing*.
7. Catatan teknis proyek: [`docs/WIRING.md`](docs/WIRING.md),
   [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md),
   [`sim/README.md`](sim/README.md), [`cad/design_notes.md`](cad/design_notes.md).

---

### Lampiran: daftar gambar

| Gambar | File |
|---|---|
| Diagram blok sistem | `assets/blok_diagram.png` |
| Skema rangkaian / pin map | `assets/skema_wiring.png` |
| Serial Plotter | `assets/serial_plotter.png` |
| Analisis sumbu & gain | `assets/analisis_sumbu_gain.png` |
| Respons gangguan | `assets/grafik_respons.png` |
| Peta stabilitas | `assets/peta_stabilitas.png` |
| Render chassis | `assets/chassis_iso.png` |
| Foto robot | *`assets/foto_robot.jpg`, diisi setelah pengujian* |

