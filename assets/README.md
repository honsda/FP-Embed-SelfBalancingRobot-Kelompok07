# assets/ — gambar laporan

Semua gambar di folder ini dipakai oleh `README.md`.

| file | isi | dibuat oleh |
|---|---|---|
| `blok_diagram.png` | diagram blok sistem + pembagian core | `python tools/make_assets.py` |
| `skema_wiring.png` | skema pin map ESP32-S3 ↔ MPU6050 ↔ DRV8833 + power | `python tools/make_assets.py` |
| `serial_plotter.png` | ilustrasi Serial Plotter (pitch/rate/duty) | `python tools/make_assets.py` |
| `grafik_respons.png` | respons sudut & posisi terhadap gangguan | `python sim/run.py` |
| `peta_stabilitas.png` | peta kestabilan Kp–Kd | `python sim/run.py` |
| `analisis_sumbu_gain.png` | perbandingan sumbu X/Y dan gain lama/baru | `python sim/run.py` |
| `chassis_iso.png` | render chassis parametrik 100 × 100 mm (`cad/`) | `python cad/generate.py` |

## Yang masih harus ditambahkan manual

Gambar berikut **tidak bisa dibuat otomatis** karena harus berupa hasil
pengujian/alat asli:

| file | keterangan |
|---|---|
| `foto_robot.jpg` | foto robot jadi, tampak depan/samping, latar polos |
| `foto_rangkaian.jpg` | foto wiring asli di robot (opsional, pelengkap skema) |
| `serial_plotter_asli.png` | tangkapan Serial Plotter saat robot benar-benar berjalan |

Setelah file-file itu ada, ganti rujukan `serial_plotter.png` di README
dengan `serial_plotter_asli.png` (atau timpa file dengan nama yang sama).

## Regenerasi

```bash
python tools/make_assets.py     # diagram blok, skema, serial plotter
python sim/run.py               # grafik respons, peta stabilitas, analisis sumbu
python cad/generate.py          # render chassis
```

> Catatan: `serial_plotter.png` dibuat dari model tanaman di `sim/` dengan
> **gain firmware saat ini** (0,120 / 0,030 / 0,012), bukan dari robot
> fisik. `sim/verify.py` hanya membuktikan matematika `Pid` identik dengan
> port Python; `sim/model.py` masih memakai model sensor lama
> (`atan2(ay,az)`) dan belum punya gerbang pita integrator, jadi gambar ini
> adalah ilustrasi bentuk respons, bukan validasi tuning. Ganti dengan
> tangkapan asli setelah pengujian.
