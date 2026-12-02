# Skenario 07 — Perbandingan Head-to-Head: Kita (v1, Bebas Kecepatan) vs KTH 2026 (v0)

Kode asli Şekercioğlu et al. [1] dijalankan melalui submodule read-only `sim/baselines/sekercioglu` (commit `cb87f91`) via `baseline_sekercioglu_adapter.py` (teruji kesetiaan < 1e-9 m).
Pada 6-DoF `quadrotor_rotor`, kedua metode menggunakan model rigid-body + alokasi 4 rotor + motor lag 45 ms yang identik (`quadrotor.py` KTH). Metode kita memakai kp_scale=0.50 (penskalaan potensial BLF untuk kompensasi motor lag 45 ms) dan fase takeoff-approach bebas kecepatan (sejajar `physical_service` KTH).

| Metrik / Properti | KTH 2026 (v0) | Kita (v1) | Catatan |
| --- | --- | --- | --- |
| Sensor kecepatan diri sendiri (v_i) | Wajib | **Tidak perlu (0)** | Hemat sensor |
| Komunikasi kecepatan tetangga (v_j) | Wajib | **Tidak perlu (0)** | Hemat bandwidth |
| Evaluasi Hessian H_k online | Wajib | **Tidak perlu (0)** | Hemat komputasi |
| Laju jarak d_dot di Formation Manager | Wajib | **Tidak perlu (0)** | 100% bebas kecepatan |
| Faktor lonjakan TDADT Omega | 2.000 | **1.587 (< 2)** | Lebih ketat |
| [point_mass] Rentang d_edge aktif | [0.7245, 1.5699] m | [0.7245, 1.5980] m | Keduanya 0 pelanggaran |
| [point_mass] Min jarak seluruh pasangan | 0.5121 m | 0.4744 m | Keduanya > 0.45 m |
| [point_mass] Join & Leave tuntas | [5, 6] / [2, 1, 3] | [5, 6] / [2, 1, 3] | 100% tuntas |
| [point_mass] Puncak usaha kontrol max||u_i|| | 49.96 m/s^2 | **9.90 m/s^2** | Kita 5.0x lebih kecil |
| [point_mass] Error akhir |e_x(123s)| | 3.22e-10 m | 3.71e-04 m | Keduanya konvergen |
| [point_mass] Waktu komputasi kontroler | 0.6694 ms/step | **0.1257 ms/step** | Kita 5.32x lebih cepat |

## Validasi 6-DoF Quadrotor + Aktuator Rotor (123 s)

| Metrik 6-DoF | KTH 2026 (v0) | Kita (v1, kp=0.50) | Catatan |
| --- | --- | --- | --- |
| Rentang d_edge aktif (0.45, 1.65) | [0.7245, 1.6024] m | [0.7245, 1.6005] m | Keduanya 0 pelanggaran |
| Min jarak seluruh pasangan tim | 0.7245 m | 0.7245 m | Keduanya > 0.45 m |
| Konektivitas graf sepanjang 123 s | True | True | 100% terhubung |
| Join & Leave tuntas | [5, 6] / [2, 1, 3] | [5, 6] / [2, 1, 3] | 100% tuntas |
| Puncak usaha kontrol max||u_i|| | 3.98 m/s^2 | 2.78 m/s^2 | Takeoff bebas v (sejajar KTH) |
| Error attitude maksimum | 8.91 deg | 16.13 deg | Di bawah batas tilt 35 deg |
| Fraksi saturasi alokasi rotor | 0.00 % | 0.00 % | 0% saturasi |
| Error akhir |e_x(123s)| | 6.06e-09 m | 1.51e-02 m | Konvergen akurat |
| Waktu komputasi kontroler | 0.6925 ms/step | **0.1185 ms/step** | Kita 5.84x lebih cepat |

## Sapuan 12 Kondisi Awal Deterministik (30 s, mencakup Join Robot 5)

| KTH v0 Aman | KTH v0 Rentang d_edge | Kita v1 Aman | Kita v1 Rentang d_edge |
| --- | --- | --- | --- |
| 12 / 12 (100%) | [0.6168, 1.5699] m | 12 / 12 (100%) | [0.6168, 1.5443] m |
