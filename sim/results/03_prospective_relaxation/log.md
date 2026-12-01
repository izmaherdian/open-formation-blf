# Skenario 03 — Hukum Relaksasi Prospective Edge Bebas Kecepatan

Parameter: c=1.5, v_bar_c=2.4495 m/s, c_rho=0.25 m/s, lambda_rho=50.0 s^-1, eps_rho=0.18 m.
Target jarak b=1.25 m, d_min=0.45 m, d_max=1.65 m, syarat minimum lambda_rho > 6.124 s^-1.

| Besaran / Sifat Teori | Target / Rumus | Hasil Numerik | Status |
| --- | --- | --- | --- |
| Hukum 3.1: syarat lambda_rho > v_bar_c/(d_max-b) | > 6.124 s^-1 | 50.00 s^-1 | LULUS |
| Pers. (3.1): max|d_dot| <= v_bar_c (d0=2.20 m) | <= 2.449 m/s | 0.6813 m/s | LULUS |
| Pers. (3.1): max|d_dot| <= v_bar_c (d0=2.80 m) | <= 2.449 m/s | 1.0124 m/s | LULUS |
| Lema 5.3(a): s_k(t) >= s_k(0)e^{-lambda t} > 0 (d0=2.20) | Semua t | min s_k=0.1670 m, ok=True | LULUS |
| Lema 5.3(a): s_k(t) >= s_k(0)e^{-lambda t} > 0 (d0=2.80) | Semua t | min s_k=0.1713 m, ok=True | LULUS |
| Lema 5.3(b): waktu aktif rho_k = 0 (d0=2.20 / 2.80) | < inf | 2.92 s / 5.32 s | LULUS |
| Keselamatan d_min < d_k < d_max + rho_k | 0 pelanggaran | 2.20: True, 2.80: True | LULUS |
| Konvergensi akhir |d_k(T) - b| (2.20 / 2.80) | < 1e-2 m | 2.654e-10 / 2.856e-09 | LULUS |

## Sensitivitas lambda_rho pada d0 = 2.20 m [* = nominal]

| lambda_rho (1/s) | Syarat min | t_aktif (rho=0) | min s_k (m) | Status |
| --- | --- | --- | --- | --- |
| 6.62 | > 6.12 | 3.81 s | 0.1800 m | LULUS |
| 15.00 | > 6.12 | 2.97 s | 0.1734 m | LULUS |
| 50.00 * | > 6.12 | 2.92 s | 0.1670 m | LULUS |
