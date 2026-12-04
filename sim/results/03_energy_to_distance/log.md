# 03 — A1 & A3: energi -> jarak & kecepatan (dengan kasus terburuk)

Zig-zag 6 robot (target seragam b = 1.0 m); c=0.05; durasi 8.0 s.
Monte Carlo 40 lintasan V0(t0) acak di [0,15c, c] + 3 kasus terburuk dengan V0(t0) = 0.98c.
min(W_k - W_rad(d_k)) atas semua sampel = -3.223e-17 (harus >= 0).
Rasio = posisi relatif terhadap batas (<= 1 berarti di dalam batas). Kasus terburuk sengaja dibuat menyentuh batas pada t0 (rasio ~ 1) dan harus tidak pernah melewatinya.

| pemeriksaan | rumus | nilai terburuk | status |
| --- | --- | --- | --- |
| Lema 1(c): W_k >= W_rad(d_k) | selisih >= 0 | -3.223e-17 | LULUS |
| A1: d_k in [d_lo, d_hi](V0(t0)) | rasio <= 1 | 1.0000 | LULUS |
| A3: |v_i| <= sqrt(2 V0(t0)) | rasio <= 1 | 1.0000 | LULUS |

## Kasus terburuk

| kasus | V0(t0) | rasio jarak | rasio kecepatan | celah terdekat ke dinding (m) |
| --- | --- | --- | --- | --- |
| squeezed | 0.0490 | 1.0000 | 0.2825 | 0.3320 |
| stretched | 0.0490 | 1.0000 | 0.2497 | 0.4161 |
| fast robot | 0.0490 | 0.2768 | 1.0000 | 0.4897 |
