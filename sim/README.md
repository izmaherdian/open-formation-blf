# sim (open-formation-blf)

Simulasi Python untuk paper baru berbasis **Barrier Lyapunov Function (BLF)** (target: 6 halaman, IEEE L-CSS + CDC 2027), mengikuti alur kerja dan standar struktur `open-formation-safety-dwellfree/sim/`.

- **Temuan, hasil per folder, parameter, log penyesuaian:** `CATATAN.md`
- **Pembanding & kode asli KTH:** `baselines/README.md`

## Aturan kerja `sim/`

- Nama folder, file, dan fungsi dalam **Bahasa Inggris**; komentar dalam **Bahasa Indonesia**.
- Setiap penyesuaian kode, parameter, atau hasil wajib dicatat di `CATATAN.md` Bagian 4.
- Submodule `baselines/sekercioglu` (kode asli KTH `constrained_omrs`) bersifat **read-only** — jangan dimodifikasi langsung; ekstensi/adapter dibuat di luar submodule.
- Semua hasil di `results/<folder>/` menyertakan gambar (PNG + PDF vektor, lebar kolom IEEE) dan `log.md` ("rumus vs numerik").
- Rumus target dan sifat teori diverifikasi sebagai tes otomatis di `tests/` dengan `pytest`.

## Struktur target (dibangun bertahap saat mulai implementasi)

| Folder / File | Isi | Status |
|---|---|---|
| `baselines/sekercioglu/` | Submodule kode asli KTH ([KTH-DHSG/constrained_omrs](https://github.com/KTH-DHSG/constrained_omrs), BSD-3, commit `cb87f91`), tidak diubah | tersedia |
| `baselines/README.md` | Daftar dan catatan pembanding | tersedia |
| `pytest.ini` | Batasi `pytest` hanya ke `tests/` (tidak menyentuh tes submodule) | tersedia |
| `CATATAN.md` | Temuan, ringkasan hasil per folder, tabel parameter, dan log penyesuaian | tersedia |
| `config/` | Berkas YAML parameter; tiap besaran punya `nominal`, `source`, `status` | menyusul |
| `core/` | Mesin simulasi, satu file per komponen (tidak menulis hasil); rumus mengacu `../derivasi/laporan-derivasi-vN.tex` | menyusul |
| `run/` | Satu folder per skenario (`01_…` dst., urut dari sederhana ke kompleks, lalu pembanding), plus `_common.py` (gaya gambar IEEE & tabel) dan `_anim.py` (GIF/MP4) | menyusul |
| `tests/` | Rumus target, kendala BLF, dan properti kestabilan sebagai pernyataan otomatis `pytest` | menyusul |
| `results/` | Gambar (PNG + PDF vektor) dan `log.md` per skenario (nomor sama dengan `run/`) | menyusul |

## Cara menjalankan (setelah `.venv` dan skenario siap)

```bash
# Submodule KTH (sekali saat clone baru)
git submodule update --init

# Buat venv lokal (tidak di-commit)
cd sim
python3 -m venv .venv && .venv/bin/python -m pip install numpy scipy matplotlib pyyaml pytest pillow

# env -u PYTHONPATH perlu kalau ROS 2 ada di PYTHONPATH
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 env -u PYTHONPATH .venv/bin/python -m pytest -q
```
