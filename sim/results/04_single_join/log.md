# Skenario 04 — Protokol Join Tunggal (5 -> 6 Robot, 100% Teori Murni v1)

Parameter: alpha=8.0, beta=8.0, k_d=2.8, c_rho=0.25, lambda_rho=50.0, eps_rho=0.18.
Event: join_start robot 5 pada t=6.00 s (edges ((3, 5), (4, 5))), join_activate pada t=10.36 s.

| Besaran / Sifat Teori | Target / Rumus | Hasil Numerik | Status |
| --- | --- | --- | --- |
| Bab 3.2: ||omega_5(t_a^+)|| = 0 | < 1e-12 | 0.000e+00 | LULUS |
| Bab 3.2: kontinuitas v_i tim bertahan | < 1e-12 | 0.000e+00 | LULUS |
| Bab 3.2: kontinuitas omega_i tim bertahan | < 1e-12 | 0.000e+00 | LULUS |
| Pers. (6.1): lonjakan energi V_0(t_a^- -> t_a^+) | Delta V_0 = 1.8823 | 0.0048 -> 1.8872 | LULUS |
| Pers. (6.2): faktor lonjakan Omega < 2 | < 2.0 | Omega=1.4697 (delta_V=0.1902) | LULUS |
| Pers. (6.2): V_phi^+ <= Omega V_phi^- + Theta | <= 2.2472 | 1.8855 | LULUS |
| Lema 5.3: aktivasi prospective (rho_k=0) | < inf | t_aktif = 10.36 s, min s_k = 0.1728 m | LULUS |
| Def. 1.1: rentang jarak edge aktif | (0.45, 1.65) | [0.7245, 1.5028] m | LULUS |
| Konektivitas graf sepanjang simulasi | 100% terhubung | True | LULUS |
| Konvergensi error akhir |e_x(22s)| | < 0.05 m | 2.9903e-02 m | LULUS |
