# Skenario 02 — Strict Lyapunov & Peluruhan Eksponensial (5 Robot 3D)

Parameter nominal: alpha=8.0, beta=8.0, k_d=2.8, dt=0.01 s, durasi=22.0 s.
Konstanta Lema 4.1 (kompak lintasan, W_t<=W_t(0)=0.957): kappa_under=0.09986, kappa_bar=1.2163, M_H=13.009.
Konstanta Lema 5.1-5.2 (kompak lintasan): eps1=2.61986e-02, eps2=8.52025e-02, delta_V=0.22692, gamma_phi=0.00878 s^-1, Omega=1.58707, tau_TDADT=52.62 s.
Catatan batas worst-case global Omega_(c=1.50): M_H_global=1.244e+07, gamma_global=4.845e-14 s^-1 (konservatif karena dinding logaritmik sangat curam saat 100% energi menumpuk di 1 edge).

| Besaran / Sifat Teori | Target / Rumus | Hasil Numerik | Status |
| --- | --- | --- | --- |
| Bab 4.1: lambda_min(L_{e,t}) | > 0 | 0.38197 (l_max=3.61803) | LULUS |
| Pers. (4.1): |q - (E_t kron I) grad W_t| | < 1e-12 | 0.000e+00 | LULUS |
| Bab 4.2: W_t(0) < c < c_bar | < 1.50 < 1.95 | W_t(0)=0.9574 | LULUS |
| Lema 5.1: delta_V < 1/3 (agar Omega < 2) | < 0.3333 | delta_V=0.22692, Omega=1.58707 | LULUS |
| Pers. (5.2): (1-dV)V_0 <= V_phi <= (1+dV)V_0 | Semua t | bawah=True, atas=True | LULUS |
| Pers. (5.4): V_phi(t) <= V_phi(0)e^{-gamma t} | gamma_teori=0.00878 | terpenuhi=True, gamma_emp=0.555 | LULUS |
| Pers. (5.4): max(dV_phi/dt + gamma V_phi) | <= 0 | -9.740e-06 | LULUS |
| Def. 1.1: rentang jarak semua 4 edge | (0.45, 1.65) | [0.7245, 1.5028] | LULUS |
| Konvergensi |e_x(22s)| | < 1e-2 m | 7.681e-03 m | LULUS |

## Sapuan Parameter Filter Pasif (alpha, beta, k_d) [* = nominal]

| (alpha, beta, k_d) | t_95% | |e_x(12s)| | max ||u_i|| | Rentang d_k (m) | gamma_teori (1/s) |
| --- | --- | --- | --- | --- | --- |
| (4.0, 4.0, 1.5) | 4.52 s | 5.817e-03 m | 2.05 m/s^2 | [0.725, 1.503] | 0.00395 |
| (4.0, 4.0, 2.0) | 6.03 s | 1.651e-02 m | 2.05 m/s^2 | [0.725, 1.503] | 0.00470 |
| (6.0, 6.0, 2.5) | 7.54 s | 2.825e-02 m | 2.05 m/s^2 | [0.725, 1.503] | 0.00708 |
| (8.0, 8.0, 2.8) * | 8.46 s | 3.545e-02 m | 2.05 m/s^2 | [0.725, 1.503] | 0.00878 |
| (8.0, 8.0, 3.0) | 9.08 s | 4.030e-02 m | 2.05 m/s^2 | [0.725, 1.503] | 0.00906 |
| (10.0, 10.0, 3.5) | 10.62 s | 5.180e-02 m | 2.05 m/s^2 | [0.725, 1.503] | 0.01074 |
