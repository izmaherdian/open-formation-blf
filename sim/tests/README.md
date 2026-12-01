# `sim/tests/` — Tes Otomatis Properti Teori (`pytest`)

Jalankan dari direktori `sim/`:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 env -u PYTHONPATH .venv/bin/python -m pytest -q
```

- `test_barrier_and_graph.py`: verifikasi Definisi 2.1, gradien `(2.1)`, Hessian `(2.2)`, titik pelana $\bar c_k$, dan identitas *spanning-tree edge-Laplacian* Bab 4.1.
- `test_controller_and_lyapunov.py`: verifikasi Hukum Kontrol 2.1 bebas kecepatan, kekekalan/disipasi $V_0$ `(4.9)`–`(4.10)`, Lema 4.1, Lema 5.1 `(5.2)`, dan Lema 5.2 `(5.4)`.
- `test_prospective.py`: verifikasi Hukum Kontrol 3.1 `(3.1)`–`(3.2)` dan Lema 5.3 (invariansi margin $s_k$, batas $|\dot d_k| \le \bar v_c$, konvergensi waktu berhingga $\rho_k \to 0$).
- `test_open_team.py`: verifikasi *Formation Manager* bebas kecepatan, protokol *join* ($\omega_r(t_a)=0$, kontinuitas $v,\omega$), *leave* *make-before-break* (konektivitas & Akibat 6.1), dan skenario penuh 7 robot 3D (0 pelanggaran $(d_{\min}, d_{\max})$).
- `test_baselines.py`: verifikasi kesetiaan adapter KTH (`< 1e-9 m` terhadap `simulate()` asli submodule) dan validasi penuh 6-DoF quadrotor + aktuator rotor (`quadrotor_rotor`, 123 s).
