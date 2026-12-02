# `sim/core/` — Mesin Simulasi Inti (`open-formation-blf`)

Seluruh berkas di folder ini murni berisi rumus teori dan integrator numerik (tidak pernah menulis hasil ke disk). Setiap berkas memetakan langsung satu komponen dari `derivation/derivation-report-v1.tex`:

| Berkas | Isi utama | Rujukan `derivation/derivation-report-v1.tex` |
|---|---|---|
| `params.py` | Pemuat `config/omrs.yaml` + konstanta turunan ($\bar v_c$, syarat $\lambda_\rho$) | Bab 1–3, Pers. `(3.1)` & Hukum 3.1 |
| `barrier.py` | *Weighted Recentered BLF* $\tilde W_k$, gradien $\nabla\tilde W_k$, Hessian $H_k$ (analisis saja), level titik pelana $\bar c_k$ | Bab 2.2 (Def. 2.1, Pers. `2.1`–`2.2`), Bab 4.2 (Lema 4.1) |
| `graph.py` | Matriks insidensi $E_\phi$, dekomposisi *spanning tree* $[E_{t,\phi}\ E_{c,\phi}]$, $T_\phi$, *edge-Laplacian* $L_{e,t,\phi}>0$, komponen terhubung | Bab 4.1 (Pers. `4.1`–`4.3`) |
| `controller.py` | Filter pasif orde-1 + hukum kontrol posisi-saja $u_i = -q_i - k_d\omega_i$ (tanpa input $v_i, v_j$, tanpa Hessian) | Bab 2.3 (Hukum Kontrol 2.1, Pers. `2.3`–`2.5`), Bab 3.2 ($\vartheta_r(t_a)=-\beta x_r(t_a)$) |
| `plant.py` | Plant *double integrator* $\dot x_i = v_i,\; \dot v_i = u_i$ + integrator RK4 / Euler | Bab 1.2 (Pers. `1.1`) |
| `lyapunov.py` | Energi mekanik $V_{0,\phi}$, *strict Lyapunov* $V_\phi$, estimasi $(\underline\kappa, \bar\kappa, M_H)$, komputasi $(\varepsilon_1, \varepsilon_2, \delta_V, \gamma_\phi, \Omega)$, dan $\dot\rho_k$ bebas kecepatan | Bab 4.2–4.3 (Pers. `4.4`–`4.10`), Bab 5 (Lema 5.1–5.3, Pers. `5.1`–`5.5`), Bab 3.1 (Pers. `3.2`) |
| `reconfiguration.py` | *Formation Manager* bebas kecepatan (*join* & *make-before-break leave*, saklar opsional *staging*) | Bab 3 (Hukum 3.1, Bab 3.2) |
| `world.py` | Loop simulasi tim terbuka terintegrasi (RK4 serentak $x,v,\vartheta,\rho$ + audit *switch*) | Bab 1–6 |
