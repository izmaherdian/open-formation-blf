# 05 — S3: konvergensi (LaSalle)

Dihitung dari parameter desain (c=0.05): level pelana per panjang edge b=1.0: 1.4081, b=1.2: 1.8478 -> min 1.4081 > c, jadi pelana tak terjangkau.
mu per panjang edge (grid, SLSQP): b=1.0: (0.9946, 0.9945); b=1.2: (0.9975, 0.9974) -> mu = 0.9945 > 0.
Rasio minimum pada sampel lintasan siklus = 1.0000 (harus >= mu).
Kriteria lulus: |e(T)|, max|v(T)|, max|omega(T)| < 1e-3 dengan T = 80.0 s.

| topologi | # | V0(t0) | |e(0)| | |e(T)| | max |v(T)| | max |omega(T)| | status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| pohon (zig-zag) | 1 | 0.0490 | 0.247 | 4.88e-05 | 4.17e-06 | 1.22e-06 | LULUS |
| pohon (zig-zag) | 2 | 0.0188 | 0.159 | 1.79e-05 | 1.75e-06 | 5.13e-07 | LULUS |
| pohon (zig-zag) | 3 | 0.0199 | 0.176 | 1.67e-05 | 1.50e-06 | 4.39e-07 | LULUS |
| pohon (zig-zag) | 4 | 0.0408 | 0.244 | 3.30e-05 | 2.86e-06 | 8.37e-07 | LULUS |
| pohon (zig-zag) | 5 | 0.0310 | 0.201 | 2.18e-05 | 2.13e-06 | 6.24e-07 | LULUS |
| pohon (zig-zag) | 6 | 0.0221 | 0.184 | 4.02e-05 | 3.47e-06 | 1.02e-06 | LULUS |
| siklus (+ tali 0-2, 2-4) | 1 | 0.0490 | 0.253 | 1.49e-09 | 2.71e-10 | 7.98e-11 | LULUS |
| siklus (+ tali 0-2, 2-4) | 2 | 0.0445 | 0.243 | 8.07e-09 | 1.43e-09 | 4.21e-10 | LULUS |
| siklus (+ tali 0-2, 2-4) | 3 | 0.0237 | 0.190 | 4.34e-09 | 7.63e-10 | 2.24e-10 | LULUS |
| siklus (+ tali 0-2, 2-4) | 4 | 0.0373 | 0.236 | 6.46e-09 | 1.16e-09 | 3.40e-10 | LULUS |
| siklus (+ tali 0-2, 2-4) | 5 | 0.0376 | 0.237 | 8.72e-09 | 1.54e-09 | 4.52e-10 | LULUS |
| siklus (+ tali 0-2, 2-4) | 6 | 0.0181 | 0.171 | 2.40e-09 | 4.06e-10 | 1.19e-10 | LULUS |
