# sim (open-formation-blf)

Simulasi Python untuk paper **Velocity-Free Safe Formation Control of Open Multi-Robot Systems via Passive Damping Filter and Barrier Lyapunov Functions** (target: 6 halaman, IEEE L-CSS + CDC 2027), mengikuti standar struktur `open-formation-safety-dwellfree/sim/`.

- **Temuan, hasil per folder, parameter, log penyesuaian:** `NOTES.md`
- **Pembanding & kode asli KTH:** `baselines/README.md`
- **Acuan teori:** `../derivation/derivation-report-v1.pdf` (dan bedah KTH di `../derivation/derivation-report-v0.pdf`)

## Aturan kerja `sim/`

- Nama folder, file, kelas, dan fungsi dalam **Bahasa Inggris**; komentar dalam **Bahasa Indonesia**.
- Setiap penyesuaian kode, parameter, atau hasil wajib dicatat di `NOTES.md` Bagian 4.
- Submodule `baselines/sekercioglu` (kode asli KTH `constrained_omrs`) bersifat **read-only** — jangan dimodifikasi langsung; adapter (`run/baseline_sekercioglu_adapter.py`) berada di luar submodule.
- Semua hasil di `results/<folder>/` menyertakan gambar (**PNG + PDF vektor**, lebar kolom IEEE) dan `log.md` ("rumus vs numerik").
- Rumus target, kendala BLF, sifat *strict Lyapunov*, dan kesetiaan adapter KTH (`< 1e-9 m`) diverifikasi sebagai tes otomatis di `tests/` dengan `pytest`.

## Struktur

| Folder / File | Isi | Status |
|---|---|---|
| `baselines/sekercioglu/` | Submodule kode asli KTH ([KTH-DHSG/constrained_omrs](https://github.com/KTH-DHSG/constrained_omrs), BSD-3, commit `cb87f91`), *read-only* | tersedia |
| `baselines/README.md` | Daftar dan catatan pembanding | tersedia |
| `pytest.ini` | Batasi `pytest` hanya ke `tests/` (tidak menyentuh tes submodule) | tersedia |
| `NOTES.md` | Temuan, ringkasan hasil `01`–`07`, tabel parameter, dan log penyesuaian | tersedia |
| `config/omrs.yaml` | Parameter simulasi (`nominal`, `source`, `status`) | tersedia |
| `core/` | Mesin simulasi inti (`params`, `barrier`, `graph`, `controller`, `plant`, `lyapunov`, `reconfiguration`, `world`) | tersedia |
| `run/` | Skrip bertahap `01_blf_and_filter` s.d. `07_baselines`, plus `_common.py`, `_anim.py`, dan `baseline_sekercioglu_adapter.py` | tersedia |
| `tests/` | Suite tes otomatis `pytest` (properti teori + kesetiaan adapter KTH + validasi 6-DoF) | tersedia |
| `results/` | Gambar PNG + PDF vektor, `log.md`, serta animasi GIF + MP4 HD per skenario | tersedia |

## Cara menjalankan

```bash
# 1. Submodule KTH (sekali saat clone baru)
git submodule update --init

# 2. Buat venv lokal (tidak di-commit)
cd sim
env -u PYTHONPATH python3 -m venv .venv
env -u PYTHONPATH .venv/bin/python -m pip install numpy scipy matplotlib pyyaml pytest pillow

# 3. Jalankan seluruh suite tes otomatis (env -u PYTHONPATH menghindari bentrok ROS 2)
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 env -u PYTHONPATH .venv/bin/python -m pytest -q

# 4. Jalankan skenario bertahap 01..07
env -u PYTHONPATH .venv/bin/python run/01_blf_and_filter/run.py
env -u PYTHONPATH .venv/bin/python run/02_fixed_team_lyapunov/run.py
env -u PYTHONPATH .venv/bin/python run/03_prospective_relaxation/run.py
env -u PYTHONPATH .venv/bin/python run/04_single_join/run.py
env -u PYTHONPATH .venv/bin/python run/05_single_leave_bridge/run.py
env -u PYTHONPATH .venv/bin/python run/06_main_scenario/run.py
env -u PYTHONPATH .venv/bin/python run/07_baselines/run.py

# 5. Render animasi GIF + MP4 HD (membutuhkan ffmpeg untuk MP4)
env -u PYTHONPATH .venv/bin/python run/04_single_join/animate.py
env -u PYTHONPATH .venv/bin/python run/05_single_leave_bridge/animate.py
env -u PYTHONPATH .venv/bin/python run/06_main_scenario/animate.py
env -u PYTHONPATH .venv/bin/python run/07_baselines/animate.py
```
