# test/ — kalibrasi dan pengujian terpisah

Dua program *standalone* di folder ini **tidak** memakai `include/` atau
`src/` milik firmware utama. Keduanya punya `platformio.ini` sendiri, jadi
tidak akan ikut ter-build saat `pio run` di root. Ini disengaja: alat ukur
harus tetap bisa dipakai walaupun firmware sedang diubah.

| folder | untuk apa | perintah |
|---|---|---|
| `imu_offset_check/` | cek `WHO_AM_I`, offset/bias giroskop, noise akselerometer, dan arah sumbu IMU | `pio run -d test/imu_offset_check -t upload` |
| `motor_pwm_test/` | tes arah & kecepatan tiap motor lewat DRV8833 (roda diangkat) | `pio run -d test/motor_pwm_test -t upload` |

Monitor serial:

```bash
pio device monitor -d test/imu_offset_check
pio device monitor -d test/motor_pwm_test
```

> Ganti port kalau perlu: `pio run -d test/imu_offset_check -t upload --upload-port COM15`

---

## 1. `imu_offset_check`

Wiring-nya sama persis dengan robot: SDA GPIO8, SCL GPIO9, VCC 3V3, GND,
AD0 → GND, INT GPIO10 (opsional untuk alat ini).

Yang dilakukan:

1. Reset + konfigurasi MPU6050: DLPF 44 Hz, 500 Hz, giroskop ±500 °/s,
   akselerometer ±4 g — sama dengan `src/imu.cpp`.
2. Mengambil 600 sampel (1,2 detik) saat robot **diam**.
3. Mencetak bias giroskop per sumbu (derajat/detik), spread, noise, dan
   sudut yang dibentuk akselerometer.
4. Masuk ke mode *stream* yang bisa langsung dibaca Arduino IDE Serial
   Plotter:

```
pitch:0.42,roll:-0.31,gx:0.02,gy:0.01,gz:-0.03
```

Cara pakai:

1. Letakkan robot rata di meja, jangan dipegang.
2. Upload, buka Serial Monitor 115200.
3. Tunggu sampai muncul `STILL - bias valid`.
4. Miringkan robot **ke depan** dan perhatikan sumbu mana yang bergerak.
   Pada frame terpasang di proyek ini, poros roda sejajar chip **Y**,
   sehingga `pitch` (dari `atan2(+ax, az)`) terbaca **positif** saat
   miring ke depan, dan `gy` juga positif. Itu benar: sudut dan laju
   harus searah, karena filter komplementer mengintegrasikan laju. Kalau
   sudutnya `atan2(-ax, az)` tetapi lajunya `+gy`, filter berhenti di
   `-theta` sementara akselerometer melaporkan `+theta`, dan loop kendali
   terbalik. Jalankan `python check_axes.py` di root
   proyek untuk memastikan sumbu sudut dan sumbu laju cocok; kalau modul
   terpasang berputar 90°, ubah `IMU_BALANCE_AXIS_Y`.
5. Tekan `c` untuk mengukur ulang kapan saja.

Bias yang dicetak hanya untuk verifikasi. Firmware utama tetap mengukur
biasnya sendiri saat boot (dan lewat perintah `c`), jadi tidak ada angka
yang perlu disalin ke `config.h`.

## 2. `motor_pwm_test`

**Angkat robot / ganjal supaya kedua roda tidak menyentuh lantai.** Buck B
harus sudah di-set 6 V dan `STBY` DRV8833 terhubung ke 3V3.

| tombol | aksi |
|---|---|
| `f` / `b` | maju / mundur dengan duty saat ini (default 40 %) |
| `l` / `r` | putar kiri / kanan (roda berlawanan arah) |
| `+` / `-` | duty +/− 5 % |
| `1`..`9` | duty 10 %..90 % (maju) |
| `0` / `s` / spasi | STOP |
| `w` | sapuan otomatis 0 → 60 % → 0 (3 detik naik, 3 detik turun) |
| `h` / `?` | bantuan |

Perilaku yang sama dengan firmware utama:

* duty di bawah 3 % dianggap berhenti, dan begitu bergerak ada *kick* 10 %
  supaya lepas dari stiksi gearbox;
* perubahan duty dibatasi 8 unit/detik (slew limit);
* jika 4 detik tidak ada tombol, motor otomatis berhenti (dead-man timer);
* motor selalu mulai dalam keadaan berhenti saat boot.

Kalau satu roda berputar terbalik, jangan tukar kabel — ubah `L_INVERT` /
`R_INVERT` di bagian atas `motor_pwm_test/src/main.cpp` (atau
`MOTOR_L_INVERT` / `MOTOR_R_INVERT` di `include/config.h` untuk firmware
utama).

---

## Urutan pengujian yang disarankan

1. `imu_offset_check` — pastikan IMU terbaca dan arah sumbu benar.
2. `motor_pwm_test` — pastikan kedua motor berputar dan arahnya benar.
3. Firmware utama: upload, buka dashboard, `CALIBRATE` → `ZERO`.
4. Arm dengan roda diangkat, lalu taruh di lantai.
5. Baru lakukan tuning `Kp` / `Ki` / `Kd` dari dashboard.

Lihat [`../docs/WIRING.md`](../docs/WIRING.md) untuk urutan *bring-up*
kelistrikan dan [`../docs/ARCHITECTURE.md`](../docs/ARCHITECTURE.md) untuk
prosedur tuning.
