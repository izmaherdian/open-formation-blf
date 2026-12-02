# Pembanding & Acuan Kode (`sim/baselines/`)

| Metode | Lokasi | Sumber | Status |
|---|---|---|---|
| **KTH** (Şekercioğlu, De Carli, Dimarogonas, arXiv:2609.29939, 2026) | `sekercioglu/` (submodule) | **kode asli** [KTH-DHSG/constrained_omrs](https://github.com/KTH-DHSG/constrained_omrs) (BSD-3), commit `cb87f91`, tidak diubah | terpasang; terhubung via `run/baseline_sekercioglu_adapter.py` & teruji kesetiaan $< 10^{-9}\text{ m}$ di `tests/test_baselines.py` |

## Aturan submodule

- `sekercioglu/` bersifat **read-only** sebagai acuan murni dan pembanding (jangan modifikasi file di dalam submodule).
- Adapter (`../run/baseline_sekercioglu_adapter.py`), ekstensi metode baru (`../core/`), dan skrip perbandingan (`../run/07_baselines/`) diletakkan di luar submodule.
- Inisialisasi di mesin baru: `git submodule update --init`.
