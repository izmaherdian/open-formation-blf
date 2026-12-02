# `sim/run/` — Skrip Skenario Bertahap

Setiap folder `01_…` sampai `07_…` memverifikasi satu lapisan teori pada `derivation/derivation-report-v1.tex` dan menyimpan hasilnya ke `sim/results/<nama_folder>/` (PNG + PDF vektor + `log.md`).

Jalankan dari direktori `sim/` dengan `env -u PYTHONPATH`:

```bash
env -u PYTHONPATH .venv/bin/python run/01_blf_and_filter/run.py
env -u PYTHONPATH .venv/bin/python run/02_fixed_team_lyapunov/run.py
env -u PYTHONPATH .venv/bin/python run/03_prospective_relaxation/run.py
env -u PYTHONPATH .venv/bin/python run/04_single_join/run.py
env -u PYTHONPATH .venv/bin/python run/05_single_leave_bridge/run.py
env -u PYTHONPATH .venv/bin/python run/06_main_scenario/run.py
env -u PYTHONPATH .venv/bin/python run/07_baselines/run.py
# Animasi GIF + MP4 HD:
env -u PYTHONPATH .venv/bin/python run/04_single_join/animate.py
env -u PYTHONPATH .venv/bin/python run/05_single_leave_bridge/animate.py
env -u PYTHONPATH .venv/bin/python run/06_main_scenario/animate.py
env -u PYTHONPATH .venv/bin/python run/07_baselines/animate.py
```

## Peta Skenario

- **Fase 1 (pondasi teori):**
  - `01_blf_and_filter/`: Definisi 2.1, Pers. `(2.1)`–`(2.5)`, Lema 4.1, Pers. `(4.7)`–`(4.10)`.
  - `02_fixed_team_lyapunov/`: *Edge-Laplacian* Bab 4.1, *strict Lyapunov* Lema 5.1 & Lema 5.2, sapuan parameter $(\alpha,\beta,k_d)$.
  - `03_prospective_relaxation/`: Pagar elastis bebas kecepatan Hukum 3.1 Pers. `(3.1)`–`(3.2)` & Lema 5.3.
- **Fase 2 (tim terbuka & animasi):** `04_single_join/`, `05_single_leave_bridge/`, `06_main_scenario/`.
- **Fase 3 (pembanding KTH):** `07_baselines/` (`point_mass`, 6-DoF quadrotor, sapuan kondisi awal).
