# 09 — Lema 2(c): leave dengan admisi jembatan (kasus terburuk)

Parameter desain: W_eps=0.002, eps_rho=0.18, c=0.05. Tim kusut V0(t0)=0.0410 (= 0,9c - 2 W_eps); leave beruntun ((3, 0.2), (1, 0.3), (5, 0.4)) (robot, t).
Manajer menunda jembatan robot 3 dari t=0,20 s sampai t=1.12 s (menunggu W_k jembatan 2-4 <= W_eps dan tagihan muat).
Tim selalu terhubung: True; jarak selalu di (d_min, d_max): True; V0(t) <= B(t) < c: True; B akhir = 0.0450. STATUS: LULUS.
Pembanding TANPA admisi jembatan (skenario sama): B akhir = 0.0552 (> c, jaminan keselamatan HILANG); asumsi lonjakan terpenuhi: False. Jarak sim [0.900, 1.200] m (kebetulan aman, tetapi tidak terjamin).

| t (s) | event | robot | edge aktif setelahnya | edge prospektif (rho) | lonjakan V0 | rumus | batas | status |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.20 | leave_wait | 3 | [(0, 1), (1, 2), (2, 3), (3, 4), (4, 5)] | {} | +0.00e+00 | ditunda (belum muat) | 0.0000 | LULUS |
| 1.12 | bridge_start | 3 | [(0, 1), (1, 2), (2, 4), (4, 5)] | {(0, 2): 0.0} | +1.98e-03 | <= n*W_eps (+ M_rho*rho0) | 0.0020 | LULUS |
| 1.13 | leave_complete | 3 | [(0, 2), (2, 4)] | {} | +0.00e+00 | <= 0 | 0.0000 | LULUS |
| 1.13 | bridge_start | 1 | [(0, 2), (2, 4)] | {} | +3.17e-04 | <= n*W_eps (+ M_rho*rho0) | 0.0020 | LULUS |
| 1.14 | leave_complete | 1 | [(0, 2), (2, 4)] | {} | +0.00e+00 | <= 0 | 0.0000 | LULUS |
| 1.14 | leave_complete | 5 | [(0, 2), (2, 4)] | {} | -5.04e-03 | <= 0 | 0.0000 | LULUS |

## Pembanding tanpa admisi jembatan

| t (s) | event | robot | edge aktif setelahnya | edge prospektif (rho) | lonjakan V0 | rumus | batas | status |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.20 | bridge_start | 3 | [(0, 1), (1, 2), (2, 4), (4, 5)] | {} | +1.22e-02 | <= n*W_eps (+ M_rho*rho0) | 0.0020 | GAGAL |
| 0.21 | leave_complete | 3 | [(0, 1), (1, 2), (2, 4), (4, 5)] | {} | -1.56e-02 | <= 0 | 0.0000 | LULUS |
| 0.30 | bridge_start | 1 | [(0, 2), (2, 4), (4, 5)] | {} | +1.15e-03 | <= n*W_eps (+ M_rho*rho0) | 0.0020 | LULUS |
| 0.31 | leave_complete | 1 | [(0, 2), (2, 4), (4, 5)] | {} | -7.38e-03 | <= 0 | 0.0000 | LULUS |
| 0.40 | leave_complete | 5 | [(0, 2), (2, 4)] | {} | -1.05e-02 | <= 0 | 0.0000 | LULUS |
