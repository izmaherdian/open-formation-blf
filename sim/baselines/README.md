# Pembanding & Acuan Kode (`sim/baselines/`)

| Metode | Lokasi | Sumber | Status |
|---|---|---|---|
| **KTH** (Şekercioğlu, De Carli, Dimarogonas, arXiv:2609.29939, 2026) | `sekercioglu/` (submodule) | **kode asli** [KTH-DHSG/constrained_omrs](https://github.com/KTH-DHSG/constrained_omrs) (BSD-3), commit `cb87f91`, tidak diubah | terpasang; tahap studi kode |

## Aturan submodule

- `sekercioglu/` bersifat **read-only** sebagai acuan murni dan pembanding (jangan modifikasi file di dalam submodule).
- Adapter, ekstensi metode baru, dan skrip perbandingan diletakkan di luar submodule (`../core/` atau `../run/`).
- Inisialisasi di mesin baru: `git submodule update --init`.
