# CATATAN sim (open-formation-blf)

Format mengikuti `open-formation-safety-dwellfree/sim/CATATAN.md`. Nomor folder di Bagian 2 sama dengan `results/`.

**Aturan:** setiap penyesuaian kode, parameter, atau hasil wajib ditambahkan ke tabel Bagian 4.

1. [Temuan](#1-temuan)
2. [Hasil per folder results](#2-hasil-per-folder-results)
3. [Parameter](#3-parameter)
4. [Log penyesuaian](#4-log-penyesuaian)

---

## 1. Temuan

| No | Topik | Temuan | Angka kunci | Laporan |
|---|---|---|---|---|
| 1 | BLF & filter pasif nol-overshoot (`01`) | Tanpa filter ($k_d=0$), $V_0$ kekal (drift $9{,}6\times 10^{-12}$); dengan tuning nol-overshoot $(\alpha,\beta,k_d)=(8{,}0,\,8{,}0,\,2{,}8)$ pada rumus asli v1 ($k_p=1$), kedua lintasan (dekat $d_{\max}$ & dekat $d_{\min}$) mendarat tepat ke $b=1{,}2500\text{ m}$ dengan **0,0000 m overshoot** dan $\Delta V_0/\Delta t$ cocok dengan $-\frac{k_d\alpha}{\beta}\|\omega\|^2$ hingga $1{,}5\times 10^{-4}$ | Overshoot $= 0{,}00\text{ cm}$; $\|e_x(10\text{ s})\| \le 5{,}7\times 10^{-5}\text{ m}$ | `derivation/derivation-report-v1.pdf` Bab 2.2–2.3, 4.3 |
| 2 | *Strict Lyapunov* & trade-off nol-overshoot (`02`) | Pada 5 robot 3D, menaikkan $(\alpha,\beta,k_d)$ dari $(4,4,1{,}5)\to(8,8,2{,}8)$ menghapus overshoot dari $17{,}8\text{ cm}$ menjadi **$0{,}00\text{ cm}$** dengan puncak percepatan identik ($2{,}05\text{ m/s}^2$) dan laju teori $\gamma_\phi$ meningkat 2,2x ($0{,}0039\to 0{,}00878\text{ s}^{-1}$, $\tau_{\text{TDADT}}: 79{,}6\to 52{,}6\text{ s}$), dengan *trade-off* waktu *settling* lebih halus ($t_{95\%}=8{,}46\text{ s}$, $\|e_x(22\text{ s})\|=7{,}68\times 10^{-3}\text{ m}$) | Overshoot $= 0{,}00\text{ cm}$; $\delta_V = 0{,}2269$, $\Omega = 1{,}587 < 2$, $\gamma_\phi = 0{,}00878\text{ s}^{-1}$, $\hat\gamma = 0{,}555\text{ s}^{-1}$ | `derivation/derivation-report-v1.pdf` Bab 4.1–4.2, Bab 5.1–5.2 |
| 3 | Ketajaman syarat $\lambda_\rho$ di Hukum 3.1 (`03`–`06`) | Pada skenario 7 robot 3D, *edge* *join* `(0,6)` sepanjang $1{,}512\text{ m}$ dan konflik segitiga sementara saat jembatan `(0,3)` ($d_{\text{eq}}\approx 1{,}59\text{ m}$) hanya menyisakan celah $\approx 0{,}06\text{ m}$ dari $d_{\max}=1{,}65\text{ m}$. Memilih $\lambda_\rho = 50{,}0\text{ s}^{-1}$ memberi rasio $\bar v_c/\lambda_\rho = 0{,}049\text{ m} < 0{,}06\text{ m}$ (stabil RK4: $\lambda_\rho\Delta t = 0{,}50$) sehingga seluruh 2 *join* dan 3 *leave* mencapai $\rho_k=0$ mulus | $\bar v_c/\lambda_\rho = 0{,}049\text{ m}$; $\min s_k = 0{,}0511\text{ m} > 0$ | `derivation/derivation-report-v1.pdf` Bab 3.1, Lema 5.3 |
| 4 | *Join* & *make-before-break leave* (`04`, `05`) | Dengan $(8,8,2{,}8)$, *undershoot* saat *join* di `04` turun 100x dari $\sim 29\text{ cm}$ menjadi hanya **$0{,}29\text{ cm}$**. Inisialisasi $\vartheta_r(t_a)=-\beta x_r(t_a)$ menghasilkan $\|\omega_r(t_a^+)\|=0$ eksak dan kontinuitas $v_i,\omega_i=0$. Saat *leave*, Akibat 6.1 terpenuhi ketat ($V_{0,\phi}^+ < V_{0,\hat\phi}^-$) dan konektivitas graf terjaga 100% | `04`: $\Omega=1{,}470 < 2$, *undershoot* $0{,}29\text{ cm}$; `05`: $\Delta V_0 = -0{,}0242 \le 0$ | `derivation/derivation-report-v1.pdf` Bab 3.2, Bab 6.1, Akibat 6.1 |
| 5 | Tim terbuka penuh 7 robot 3D (`06`) | Dengan **100% teori murni v1** (`non_edge_collision=False`, `asymmetric_join_staging=False`, tanpa $v_i,v_j$, tanpa Hessian), misi 123 s tuntas dengan 0 pelanggaran jarak *edge* maupun non-*edge*, 100% graf terhubung, dan kurva jauh lebih tenang tanpa riak percepatan | $d_{\text{edge}}\in[0{,}725,\,1{,}598]\text{ m}$; $\min d_{\text{all}}=0{,}474\text{ m} > 0{,}45\text{ m}$; $\|e_x(123\text{ s})\|=3{,}71\times 10^{-4}\text{ m}$ | `derivation/derivation-report-v1.pdf` Teorema 6.1 |
| 6 | *Head-to-head* vs KTH asli (`07`, `point_mass` & 6-DoF) | Melawan kode asli KTH (`constrained_omrs` commit `cb87f91`, kesetiaan adapter $< 10^{-9}\text{ m}$): tanpa sensor $v_i$, tanpa komunikasi $v_j$, tanpa Hessian $H_k$, dan tanpa $\dot d_k$, metode kita sama-sama 0 pelanggaran (12/12 kondisi awal + 123 s penuh), **5,41–5,84x lebih cepat** per langkah kontrol, **5,0x lebih rendah puncak percepatan** di `point_mass` (`9.90` vs `49.96 m/s²`), dan **bebas *chattering*** pada 6-DoF `quadrotor_rotor` (`kp_scale=0.50`, `0%` saturasi rotor, `att_max=16.1°`) | `point_mass`: `0.124` vs `0.670 ms/step` (5.41x), `9.90` vs `49.96 m/s²`; 6-DoF: `0.113` vs `0.658 ms/step` (5.84x), `0%` saturasi, `12/12` aman | `derivation/derivation-report-v1.pdf` Bab 7 |

---

## 2. Hasil per folder results

### `results/01_blf_and_filter/`
- **Tujuan:** Verifikasi Definisi 2.1, Pers. `(2.1)`–`(2.2)`, sistem tertutup & energi $V_0$ `(4.7)`–`(4.10)`, dan Lema 4.1 pada 2 robot (1 *edge*).
- **Keluaran:** `fig_01_blf_profile.{png,pdf}`, `fig_02_filter_vs_nodamp.{png,pdf}`, `log.md`.
- **Ringkasan:** 14/14 kriteria lulus ($(\alpha,\beta,k_d)=(8{,}0,\,8{,}0,\,2{,}8)$). Overshoot tepat **0,0000 m** (`[1.2500, 1.5404]` & `[0.5604, 1.2500]`); $\dot V_0$ cocok hingga $1{,}50\times 10^{-4}$; $\|e_x(10\text{ s})\|\le 5{,}73\times 10^{-5}\text{ m}$.

### `results/02_fixed_team_lyapunov/`
- **Tujuan:** Verifikasi *edge-Laplacian* Bab 4.1, *strict Lyapunov* Lema 5.1–5.2, dan sapuan parameter $(\alpha,\beta,k_d)$ pada 5 robot rantai 3D.
- **Keluaran:** `fig_01_fixed_team_state.{png,pdf}`, `fig_02_strict_lyapunov.{png,pdf}`, `fig_03_param_sweep.{png,pdf}`, `log.md`.
- **Ringkasan:** 9/9 kriteria lulus (durasi 22 s). Overshoot **0,00 cm**; $\lambda_{\min}(L_{e,t})=0{,}38197>0$; pada kompak lintasan $\delta_V=0{,}22692$, $\Omega=1{,}58707 < 2$, $\gamma_\phi=0{,}00878\text{ s}^{-1}$ ($\hat\gamma_{\text{emp}}=0{,}555\text{ s}^{-1}$), $\max(\dot V_\phi + \gamma_\phi V_\phi) = -9{,}74\times 10^{-6} \le 0$; error akhir $\|e_x(22\text{ s})\|=7{,}68\times 10^{-3}\text{ m}$.

### `results/03_prospective_relaxation/`
- **Tujuan:** Verifikasi Hukum Kontrol 3.1 Pers. `(3.1)`–`(3.2)` dan Lema 5.3 pada 1 *prospective edge* dari jarak awal $d_0 = 2{,}20\text{ m}$ dan $2{,}80\text{ m} > d_{\max}=1{,}65\text{ m}$.
- **Keluaran:** `fig_01_elastic_fence.{png,pdf}`, `fig_02_margin_and_lambda.{png,pdf}`, `log.md`.
- **Ringkasan:** 8/8 kriteria lulus ($\lambda_\rho=50{,}0\text{ s}^{-1}$). $\max|\dot d_k| = 0{,}681 / 1{,}012\text{ m/s} \le \bar v_c = 2{,}449\text{ m/s}$; margin $s_k \ge 0{,}167\text{ m} > s_k(0)e^{-\lambda_\rho t} > 0$; $\rho_k=0$ tercapai pada $t=2{,}92\text{ s}$ dan $5{,}32\text{ s}$; error akhir $\le 2{,}86\times 10^{-9}\text{ m}$.

### `results/04_single_join/`
- **Tujuan:** Verifikasi protokol *join* tunggal 5 $\to$ 6 robot (Bab 3.2 & Pers. 6.1–6.2), 100% teori murni v1.
- **Keluaran:** `fig_01_single_join.{png,pdf}`, `fig_02_filter_and_error.{png,pdf}`, `anim_04_single_join.{gif,mp4}`, `log.md`.
- **Ringkasan:** 10/10 kriteria lulus. Robot 5 mulai *join* $t=6{,}00\text{ s}$, aktif resmi $t=10{,}36\text{ s}$; *undershoot* hanya $0{,}29\text{ cm}$; $\|\omega_5(t_a^+)\|=0$, kontinuitas $v,\omega=0$; $\Omega=1{,}4697 < 2$, $V_\phi^+ = 1{,}8855 \le 2{,}2472$; jarak aktif $[0{,}725,\,1{,}503]\text{ m}$; error akhir $2{,}99\times 10^{-2}\text{ m}$.

### `results/05_single_leave_bridge/`
- **Tujuan:** Verifikasi protokol *leave make-before-break* 5 $\to$ 4 robot (*articulation vertex* robot 2) dan Akibat 6.1, 100% teori murni v1.
- **Keluaran:** `fig_01_leave_make_before_break.{png,pdf}`, `fig_02_connectivity_and_error.{png,pdf}`, `anim_05_single_leave_bridge.{gif,mp4}`, `log.md`.
- **Ringkasan:** 7/7 kriteria lulus. Jembatan `(1,3)` mulai $t=7{,}00\text{ s}$ dan robot 2 dilepas serentak pada $t=8{,}37\text{ s}$; graf 100% terhubung ($\lambda_{\min}: 0{,}382\to 0{,}586$); Akibat 6.1 terpenuhi ($V_0: 0{,}08191 \to 0{,}05766$, $\Delta V_0 = -0{,}02425 \le 0$); error akhir $1{,}87\times 10^{-3}\text{ m}$.

### `results/06_main_scenario/`
- **Tujuan:** Verifikasi Teorema 6.1 pada skenario penuh 7 robot 3D KTH (123 s), 100% teori murni v1.
- **Keluaran:** `fig_01_main_metrics.{png,pdf}`, `fig_02_3d_snapshots.{png,pdf}`, `anim_06_main_scenario.{gif,mp4}`, `log.md`.
- **Ringkasan:** Seluruh kriteria lulus. Join `[5, 6]` aktif pada `17.07 s, 31.93 s`; leave `[2, 1, 3]` tuntas pada `52.23 s, 76.77 s, 97.84 s` (ketiganya memenuhi Akibat 6.1); jarak *edge* aktif $[0{,}7245,\,1{,}5980]\text{ m}$; jarak min semua pasangan non-*edge* $= 0{,}4744\text{ m} > 0{,}45\text{ m}$; graf 100% terhubung; error akhir $3{,}71\times 10^{-4}\text{ m}$; waktu komputasi `0.1249 ms/langkah`.

### `results/07_baselines/`
- **Tujuan:** Perbandingan *head-to-head* Kita (v1) vs kode asli KTH (v0) pada `point_mass` (123 s), 6-DoF `quadrotor_rotor` (123 s), dan 12 kondisi awal deterministik (30 s).
- **Keluaran:** `fig_01_point_mass_comparison.{png,pdf}`, `fig_02_quadrotor_6dof.{png,pdf}`, `fig_03_init_sweep.{png,pdf}`, `anim_07_sekercioglu_vs_ours.{gif,mp4}`, `log.md`.
- **Ringkasan:** Keduanya 0 pelanggaran pada `point_mass`, 6-DoF `quadrotor_rotor`, dan 12/12 kondisi awal (rentang Kita `[0.6168, 1.5443] m` lebih ketat dari KTH `[0.6168, 1.5699] m`). Kita unggul pada 0 sensor $v_i$/$v_j$/Hessian/$\dot d_k$, rasio TDADT lebih ketat ($\Omega=1{,}587$ vs $2{,}0$), komputasi **5,41–5,84x lebih cepat**, puncak kontrol **5,0x lebih kecil** di `point_mass` (`9.90` vs `49.96 m/s²`), dan bebas *chattering* di 6-DoF `quadrotor_rotor` (`kp_scale=0.50`, `0%` saturasi rotor, *attitude error* maks `16.13° < 35°`).

---

## 3. Parameter

Disinkronkan dengan `config/omrs.yaml` (final nol-overshoot):

| Simbol | Nilai nominal | Satuan | Sumber | Status |
|---|---|---|---|---|
| $d_{\min}$ | `0.45` | m | `Sekercioglu2026` (`scenario.py` 3D) | `verified` |
| $d_{\max}$ | `1.65` | m | `Sekercioglu2026` (`scenario.py` 3D) | `verified` |
| $\alpha$ | `8.0` | $\text{s}^{-1}$ | Tuning nol-overshoot v1 (*phase lag* filter kecil) | `design` |
| $\beta$ | `8.0` | $\text{s}^{-1}$ | Tuning nol-overshoot v1 ($\beta/\alpha = 1$) | `design` |
| $k_d$ | `2.8` | $\text{s}^{-1}$ | Tuning nol-overshoot v1 dengan rumus asli $k_p=1$ (`0.00 cm` di `01`/`02`) | `design` |
| $c$ (`c_level`) | `1.50` | J | Desain aman $c < \bar c \approx 1{,}95\text{ J}$ | `design` |
| $\bar v_c = 2\sqrt c$ | `2.4495` | m/s | Turunan Pers. `(3.1)` v1 | `design` |
| $c_\rho$ | `0.25` | m/s | Laju penyusutan nominal pagar elastis v1 | `design` |
| $\lambda_\rho$ | `50.0` | $\text{s}^{-1}$ | Memenuhi Hukum 3.1 untuk seluruh 7-robot + jembatan segitiga ($\bar v_c/\lambda_\rho=0{,}049\text{ m}$) | `design` |
| $\epsilon_\rho$ | `0.18` | m | `Sekercioglu2026` (`rho_initial_margin` 3D) | `verified` |
| `activation_margin` | `0.08` | m | `Sekercioglu2026` (`edge_activation_margin` 3D) | `verified` |
| `kp_scale` (khusus 6-DoF) | `0.50` | `-` | Penskalaan potensial BLF untuk kompensasi *motor lag* `45 ms` pada 6-DoF quadrotor | `design` |
| $\Delta t$ | `0.01` | s | `Sekercioglu2026` (`scenario.py` 3D, 100 Hz) | `verified` |
| `non_edge_collision` | `false` | bool | Teori murni v1 (Bab 2–6) | `assumption` |
| `asymmetric_join_staging` | `false` | bool | Teori murni v1 (Bab 3.2) | `assumption` |

---

## 4. Log penyesuaian

| Tanggal | Bagian | Perubahan | Alasan |
|---|---|---|---|
| 30 Nov 2026 | `baselines/sekercioglu`, `sim/` | Memasang submodule kode asli KTH (`KTH-DHSG/constrained_omrs`, commit `cb87f91`) dan menyiapkan kerangka dokumentasi (`README.md`, `NOTES.md`, `pytest.ini`, `baselines/README.md`) mengikuti alur `open-formation-safety-dwellfree` | Inisialisasi repo `open-formation-blf` untuk tahap studi kode KTH sebelum ruang lingkup dikunci ke dosen |
| 1 Des 2026 | `sim/.venv`, `config/omrs.yaml`, `core/`, `tests/`, `run/01..03` | Membangun Fase 1 lengkap: virtual environment lokal, `config/omrs.yaml`, 6 modul inti (`params`, `barrier`, `graph`, `controller`, `plant`, `lyapunov`), `_common.py`, 9 unit test `pytest`, serta skenario `01_blf_and_filter`, `02_fixed_team_lyapunov`, dan `03_prospective_relaxation` | Verifikasi bertahap Lema 4.1, Pers. `(4.7)`–`(4.10)`, Lema 5.1–5.2, dan Hukum 3.1 / Lema 5.3 sesuai rencana implementasi |
| 1 Des 2026 | `run/01_blf_and_filter/run.py`, `run/02_fixed_team_lyapunov/run.py` | (1) Merapatkan grid radial dekat dinding $(d_{\min}, d_{\max})$ pada `fig_01_blf_profile`; (2) melaporkan dua set konstanta Lema 4.1–5.2 di `02` (global *worst-case* vs selubung kompak lintasan) dan menambah `(4.0, 4.0, 1.5)` pada sapuan parameter | Pada `02`, $M_{H,\text{global}} \approx 1{,}24\times 10^7$ membuat pita $\delta_V$ dan amplop $\gamma_\phi$ tampak rata secara visual, padahal pada selubung kompak lintasan aktual $M_H=13{,}01$ |
| 1 Des 2026 | `config/omrs.yaml` | Mengubah `controller.k_d` nominal dari `2.0` menjadi `1.5` dan menyinkronkan ulang `01`–`03` | Disetujui pengguna di Cek Poin 1 berdasarkan sapuan `02` (konvergensi 25% lebih cepat, $t_{95\%}=4{,}52\text{ s}$) |
| 1 Des 2026 | `core/reconfiguration.py`, `core/world.py`, `run/_anim.py`, `run/04..06`, `tests/test_open_team.py` | Membangun Fase 2 lengkap: *Formation Manager* bebas kecepatan, loop RK4 tim terbuka, animasi GIF+MP4 HD, 4 tes `test_open_team.py`, dan skenario `04_single_join`, `05_single_leave_bridge`, `06_main_scenario` | Verifikasi bertahap protokol *join*, *make-before-break leave* (Akibat 6.1), dan skenario penuh 7 robot 3D (Teorema 6.1) |
| 1 Des 2026 | `config/omrs.yaml`, `core/reconfiguration.py` | (1) Menaikkan `lambda_rho` dari `8.5` $\to$ `50.0 s^-1`; (2) menyamakan `activation_margin = 0.08 m` dan memprioritaskan kebijakan *minimal rigid component translation* pada `_start_leave` (selaras KTH) | Membuktikan langsung syarat Hukum Kontrol 3.1: untuk *edge* *join* `(0,6)` ($1{,}512\text{ m}$) dan jembatan segitiga sementara `(0,3)` ($d_{\text{eq}}\approx 1{,}59\text{ m}$), rasio $\bar v_c/\lambda_\rho$ harus $< 0{,}06\text{ m}$ agar $\rho_k$ turun sampai $0$; dengan `50.0`, seluruh 2 *join* + 3 *leave* tuntas 100% dan ketiganya memenuhi Akibat 6.1 |
| 1 Des 2026 | `run/baseline_sekercioglu_adapter.py`, `run/07_baselines/`, `tests/test_baselines.py` | Membangun Fase 3 lengkap: adapter KTH read-only (`< 1e-9 m` fidelity), runner 6-DoF `quadrotor_rotor` bersama (memakai `quadrotor.py` KTH), 3 eksperimen `07_baselines` + animasi berdampingan GIF/MP4, dan 2 tes `test_baselines.py` | Perbandingan adil (*apple-to-apple*) melawan kode asli KTH di `point_mass`, 6-DoF quadrotor + motor lag `45 ms`, dan 12 kondisi awal deterministik |
| 1 Des 2026 | `config/omrs.yaml`, `run/02_…`, `run/07_…`, `tests/test_baselines.py`, `results/01..07` | Menala ulang filter pasif dari `(4.0, 4.0, 1.5)` menjadi **`(8.0, 8.0, 2.8)`** (rumus asli v1 `k_p=1`), mengubah durasi `02` menjadi `22 s` + memperbarui sapuan `02`, menaikkan `kp_scale` 6-DoF dari `0.35` menjadi **`0.50`**, serta menjalankan ulang seluruh `01`–`07`, 4 animasi GIF/MP4, dan 15/15 `pytest` | Atas permintaan pengguna (`/grill-me`) untuk menghilangkan overshoot: overshoot turun dari `25.0 / 17.8 cm` menjadi **`0.00 cm`** di `01` & `02` dan dari `~29 cm` menjadi **`0.29 cm`** di `04`, puncak kontrol tetap sama (`2.05 / 9.90 m/s²`), error akhir 6-DoF membaik 3x (`1.51e-2 m`), dan `gamma_teori` naik 2.2x (`0.00878 s^-1`) |
| 1 Des 2026 | `run/01..07/run.py`, `results/01..07` | Mengubah seluruh label grafik (judul, sumbu, legenda, anotasi) di `sim/run/01..07/run.py` ke Bahasa Inggris standar IEEE dan menjalankan ulang `01`–`07` (komentar Python, `log.md`, dan `NOTES.md` tetap Bahasa Indonesia) | Menyelaraskan seluruh keluaran gambar simulasi dengan bahasa publikasi paper IEEE L-CSS tanpa mengubah satu pun angka hasil |
| 2 Des 2026 | Seluruh repo (`derivation/`, `references/`, `sim/NOTES.md`, `baseline_sekercioglu_adapter.py`, `07_baselines/`) | Merapikan seluruh nama folder & file repo ke Bahasa Inggris (`derivasi/` $\to$ `derivation/`, `laporan-derivasi-v{0,1}` $\to$ `derivation-report-v{0,1}`, `referensi/` $\to$ `references/` + subfolder, `CATATAN.md` $\to$ `NOTES.md`, `baseline_kth_adapter.py` $\to$ `baseline_sekercioglu_adapter.py`, `anim_07_kth_vs_ours` $\to$ `anim_07_sekercioglu_vs_ours`), menyinkronkan `.gitignore`, `refs.bib`, `README.md`, seluruh impor, serta menyamakan label grafik/animasi `07_baselines` ke `Şekercioğlu et al. [1]` | Menyeragamkan seluruh penamaan berkas repo ke Bahasa Inggris dan menamai pembanding secara formal sesuai nama penulis |
