# 06 — Tuning gain filter (alpha, beta, k_d): secepat mungkin, overshoot <= 10 %

Uji: zig-zag 6 robot (target seragam b = 1.0 m, jembatan 1.2 m), c=0.05; W0 dekat=0.005, jauh=0.03, mepet dinding = sisi awal (0.5, 1.0, 1.6, 1.0, 0.52) m; durasi 40.0 s.
Jarak tiap edge dicek terhadap interval level V0(t0) edge itu sendiri (Lema 1(c), b_k berbeda per edge).
Batasan tiap evaluasi: S1 monoton, jarak dalam interval, rebound <= 2 %, overshoot jarak per edge <= 10 % (normal) dan <= 10 % (mepet dinding), puncak |u| <= 8.0.
Evaluasi total: 187; layak: 113; waktu 210 s.
Gain lama (17,4; 9,0; 3,5): t95 = 2.97 s, overshoot 40.0 % / 35.9 %. Gain terpilih (32.503, 9.5439, 12.9477): t95 = 4.44 s, overshoot 9.97 % / 1.84 % (normal / mepet dinding).
Kompromi (keputusan user 4 Des 2026): overshoot <= 10 % (normal & mepet dinding) supaya formasi secepat mungkin.
Catatan: gain hanya mempercepat konvergensi; batas kecepatan TERJAMIN |v| <= sqrt(2B) ditentukan c, bukan gain.

| gain | alpha | beta | k_d | t95 dekat (s) | t95 jauh (s) | t95 dinding (s) | overshoot normal (%) | overshoot dinding (%) | rebound (%) | puncak |u| | layak |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| terpilih | 32.5 | 9.54 | 12.95 | 4.42 | 4.44 | 4.84 | 9.97 | 1.84 | 0.00 | 5.399 | ya |
| lama | 17.4 | 9.0 | 3.5 | 2.97 | 2.97 | 3.70 | 40.03 | 35.90 | 16.67 | 5.399 | tidak |
| v1 | 8.0 | 8.0 | 2.8 | 3.22 | 3.24 | 3.73 | 16.96 | 8.17 | 0.00 | 5.399 | tidak |

## Putaran Nelder-Mead

| putaran | t95 (s) | layak | alpha | beta | k_d |
| --- | --- | --- | --- | --- | --- |
| 1 | 4.440 | True | 32.50 | 9.54 | 12.95 |

## Sapuan k_d (alpha, beta terpilih)

| k_d | t95 (s) | overshoot normal (%) | overshoot dinding (%) | puncak |u| | layak |
| --- | --- | --- | --- | --- | --- |
| 2.00 | 9.33 | 85.25 | 92.27 | 5.399 | tidak |
| 3.50 | 5.39 | 65.82 | 68.57 | 5.399 | tidak |
| 6.00 | 3.13 | 41.91 | 38.06 | 5.399 | tidak |
| 9.00 | 3.04 | 23.07 | 14.22 | 5.399 | tidak |
| 14.00 | 4.82 | 8.32 | 1.73 | 5.399 | ya |
| 20.00 | 6.98 | 5.44 | 1.53 | 5.399 | ya |
| 28.00 | 9.82 | 4.83 | 1.46 | 5.399 | ya |

## Sapuan c (Lema 1(c) & A3)

| c | d_lo b=1.0 | d_hi b=1.0 | d_lo b=1.2 | d_hi b=1.2 | sqrt(2c) (m/s) |
| --- | --- | --- | --- | --- | --- |
| 0.02 | 0.857 | 1.150 | 1.042 | 1.357 | 0.200 |
| 0.05 | 0.780 | 1.236 | 0.953 | 1.443 | 0.316 |
| 0.1 | 0.701 | 1.331 | 0.858 | 1.531 | 0.447 |
| 0.2 | 0.609 | 1.455 | 0.737 | 1.617 | 0.632 |
| 0.5 | 0.499 | 1.617 | 0.565 | 1.650 | 1.000 |
