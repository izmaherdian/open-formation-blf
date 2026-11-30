# CATATAN sim (open-formation-blf)

Format mengikuti `open-formation-safety-dwellfree/sim/CATATAN.md`. Nomor folder di Bagian 2 sama dengan `results/`.

**Aturan:** setiap penyesuaian kode, parameter, atau hasil wajib ditambahkan ke tabel Bagian 4.

1. [Temuan](#1-temuan)
2. [Hasil per folder results](#2-hasil-per-folder-results)
3. [Parameter](#3-parameter)
4. [Log penyesuaian](#4-log-penyesuaian)

---

## 1. Temuan

*(Belum ada — diisi setelah ruang lingkup dikunci bersama dosen dan simulasi mulai dijalankan.)*

| No | Topik | Temuan | Angka kunci | Laporan |
|---|---|---|---|---|

---

## 2. Hasil per folder results

*(Belum ada — setiap folder `results/01_…` sampai `results/NN_…` didokumentasikan di sini.)*

---

## 3. Parameter

*(Belum ada — disinkronkan dengan `config/*.yaml` setelah model dan *case* tambahan dikunci.)*

| Simbol | Nilai nominal | Satuan | Sumber | Status |
|---|---|---|---|---|

---

## 4. Log penyesuaian

| Tanggal | Bagian | Perubahan | Alasan |
|---|---|---|---|
| 30 Nov 2026 | `baselines/sekercioglu`, `sim/` | Memasang submodule kode asli KTH (`KTH-DHSG/constrained_omrs`, commit `cb87f91`) dan menyiapkan kerangka dokumentasi (`README.md`, `CATATAN.md`, `pytest.ini`, `baselines/README.md`) mengikuti alur `open-formation-safety-dwellfree` | Inisialisasi repo `open-formation-blf` untuk tahap studi kode KTH sebelum ruang lingkup dikunci ke dosen |
