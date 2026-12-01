# Skenario 05 — Protokol Leave Make-Before-Break & Akibat 6.1 (5 -> 4 Robot)

Parameter: alpha=8.0, beta=8.0, k_d=2.8, c_rho=0.25, lambda_rho=50.0, eps_rho=0.18.
Event: bridge_start ((1, 3),) pada t=7.00 s, leave_complete robot 2 pada t=8.37 s.

| Besaran / Sifat Teori | Target / Rumus | Hasil Numerik | Status |
| --- | --- | --- | --- |
| Bab 3.2: jembatan otomatis terpasang | edge (1, 3) | ((1, 3),) (t=7.0 s) | LULUS |
| Bab 3.2: aktivasi jembatan + lepas serentak | rho_(1,3) = 0 | t=8.37 s, lepas ((1, 2), (2, 3)) | LULUS |
| Konektivitas graf sepanjang simulasi | 100% terhubung | True (l_min: 0.382 -> 0.586) | LULUS |
| Akibat 6.1: V_{0,phi}^+ <= V_{0,hat_phi}^- | <= 0 (Theta_0=0) | 0.08191 -> 0.05766 (Delta=-0.02425) | LULUS |
| Kontinuitas v_i & omega_i tim bertahan | < 1e-12 | dv=0.00e+00, dom=0.00e+00 | LULUS |
| Def. 1.1: rentang jarak edge aktif | (0.45, 1.65) | [0.7245, 1.5246] m | LULUS |
| Konvergensi error akhir |e_x(26s)| | < 0.05 m | 1.8730e-03 m | LULUS |
