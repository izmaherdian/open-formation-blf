# `sim/run/` — Skrip Skenario Bertahap (v2)

Setiap folder memverifikasi satu langkah bukti `derivation/derivation-report-v2.tex` dan menyimpan hasilnya ke
`sim/results/<nama_folder>/` (PNG + PDF vektor, GIF + MP4, `log.md` rumus vs numerik). Kasus "jelek" hanya di
gambar hasil utama `10`, `11`, `12`; folder lain menaruh pembanding di `log.md`.

Formasi tokoh utama: **zig-zag datar, semua target edge seragam** $\lVert\delta^d_k\rVert=b=1{,}0$ m (`_v2lib.MISSION_TARGETS`),
rantai 7-0-1-2-3-4-5-6, sudut tikungan $73{,}7^\circ$ sehingga jembatan *leave* (lompat-satu) = 1,20 m; ketinggian 1,6 m.
**Kasus terburuk dibuat lewat posisi awal**, bukan lewat target:
- tim tetap: tiga sisi mulai mepet dinding (0,50 / 1,60 / 0,52 m), $V_0(t_0)\approx0{,}95\,\bar c$ (`wall_start`);
- misi dengan event: tim mulai kusut dengan $V_0(t_0)=0{,}9c-\sum\Theta$ (terbesar yang masih memuat semua event,
  `mission_v0_init`), pendatang jauh dan cepat, *leave* diminta saat tim masih kusut.
Geometri dinding mengikuti KTH: $d_{\min}=0{,}45$ m, $d_{\max}=1{,}65$ m.

Manajer v2 memakai **gerbang anggaran** (`budget_gate`): join ditahan dan jembatan leave ditunda bila
$B+\Theta\ge c$ atau calon jembatan belum tenang ($\widetilde W_k>\bar W_\epsilon$); join boleh serentak
(`parallel_joins`); dwell time minimum = 0 s (`min_switch_dwell_time`).

Jalankan dari direktori `sim/`:

```bash
for s in 01_blf_wall 02_filter_energy 03_energy_to_distance 04_near_walls 05_convergence_lasalle \
         06_gain_tuning 07_elastic_fence 08_join_admission 09_leave_bridge 10_full_mission_budget \
         11_dense_events 12_baseline_sekercioglu 13_gap_closing; do
  env -u PYTHONPATH .venv/bin/python run/$s/run.py
done
```

## Peta skenario (urut dari sederhana ke kompleks)

| Folder | Tahap | Langkah bukti |
|---|---|---|
| `01_blf_wall/` | 2 robot | Lema 1: pegas berdinding, interval $[d_{lo},d_{hi}]$ |
| `02_filter_energy/` | tim tetap 6 | S1: $\dot V_0=-\frac{k_d\alpha}{\beta}\lvert\omega\rvert^2$ (mulai mepet dinding) |
| `03_energy_to_distance/` | tim tetap 6 | A1 & A3: energi → jarak & kecepatan (Monte Carlo + 3 kasus adversarial $0{,}98c$ lewat posisi awal) |
| `04_near_walls/` | tim tetap 6 | S1 + S3: mulai mepet $d_{\min}$/$d_{\max}$, $V_0(t_0)<\bar c$ |
| `05_convergence_lasalle/` | tim tetap 6 | S3: LaSalle (pohon; siklus dengan tali 0-2 & 2-4 = 1,20 m) |
| `06_gain_tuning/` | tim tetap 6 | tuning $(\alpha,\beta,k_d)$, overshoot ≤ 10 % (gain ditulis ke config) |
| `07_elastic_fence/` | 2 robot | A2 & Lema 2(b): pagar elastis $\rho_k$ |
| `08_join_admission/` | 6 + 1 / 6 + 14 | Lema 2(c): join dari jauh; join serentak massal dengan gerbang anggaran |
| `09_leave_bridge/` | 6 | Lema 2(c): tiga leave beruntun saat tim kusut, admisi jembatan (menunggu) |
| `10_full_mission_budget/` | 6 + 2 | S2 / Teorema 1(a): misi terburuk penuh (v2 vs v1) — **hasil utama** |
| `11_dense_events/` | 6 + 2 | dwell time & Remark 1 (event rapat sampai serentak, token bucket) — **hasil utama** |
| `12_baseline_sekercioglu/` | 6 + 2 | pembanding KTH pada misi yang sama — **hasil utama** |
| `13_gap_closing/` | 6 | eksperimen merapat setelah leave — **di luar Teorema 1** |

Pustaka bersama: `_common.py` (gaya IEEE, log), `_anim.py` (GIF/MP4), `_v2lib.py` (geometri, skenario, metrik),
`baseline_sekercioglu_adapter.py` (jalur impor kode KTH read-only).
