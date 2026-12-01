# Skenario 01 — BLF, Filter Pasif Orde-1, Energi V_0, dan Lema 4.1

Parameter: alpha=8.0, beta=8.0, k_d=2.8, d_min=0.45 m, d_max=1.65 m, b=1.25 m, dt=0.005 s.
Level analisis c=1.500 < c_bar_k=1.974; konstanta Lema 4.1: kappa_under=0.00000, kappa_bar=0.54210, M_H=6617649.229.

| Besaran / Sifat Teori | Target / Rumus | Hasil Numerik | Status |
| --- | --- | --- | --- |
| Def. 2.1: W_k(0) = 0 | 0 | 0.000e+00 | LULUS |
| Pers. (2.1): |grad W_k(0)| = 0 | 0 | 0.000e+00 | LULUS |
| Pers. (2.1): c_k(b^2, R) = 0 | 0 | 0.000e+00 | LULUS |
| Pers. (2.1): |grad - grad_FD| | < 1e-7 | 2.203e-11 | LULUS |
| Pers. (2.2): |H - H_FD| | < 1e-6 | 1.090e-10 | LULUS |
| Bab 4.2: level pelana c_bar_k | > c = 1.50 | 1.9738 | LULUS |
| Pers. (4.9): drift V_0 (k_d=0) | < 1e-5 | 9.600e-12 | LULUS |
| Pers. (4.10): max|dV0_num - dV0_an| (dekat d_max) | < 1e-3 | 1.013e-05 | LULUS |
| Pers. (4.10): max|dV0_num - dV0_an| (dekat d_min) | < 1e-3 | 1.502e-04 | LULUS |
| Def. 1.1: rentang d_k (dekat d_max) | (0.45, 1.65) | [1.2500, 1.5404] | LULUS |
| Def. 1.1: rentang d_k (dekat d_min) | (0.45, 1.65) | [0.5604, 1.2500] | LULUS |
| Konvergensi |e_x(10s)| (dekat d_max / d_min) | < 1e-2 m | 4.063e-05 / 5.725e-05 | LULUS |
| Lema 4.1(a): pita [kappa_under, kappa_bar] | [0.0000, 0.5421] | hi=True, lo=True | LULUS |
| Lema 4.1(b): max||H_phi|| <= M_H(c) | <= 6617649.229 | hi=10.162, lo=68.126 | LULUS |
