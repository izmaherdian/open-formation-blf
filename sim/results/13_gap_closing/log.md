# 13 — Eksperimen merapat setelah leave (DI LUAR Teorema 1)

Robot 3 keluar pada t=2.0 s; setelah jembatan 2-4 mapan, target b_24 digeser 1.2 -> 1.0 m dengan laju r (slot robot 0-2 digeser kaku).
Batas teori konservatif kerja merapat: M_b * Delta_b = 0.472 x 0.20 = 0.094 > c = 0.05 (TIDAK terjamin oleh Teorema 1).
Kolom 'kenaikan V0' = max V0 sesudah mulai merapat dikurangi V0 tepat sebelumnya (<= 0 = tidak pernah naik).
Catatan jujur: hasil ini hanya bukti numerik untuk skenario ini, bukan jaminan keselamatan.

| laju r (m/s) | mulai merapat (s) | kenaikan V0 nyata | max V0 sesudah mulai | batas teori | V0 < c | jarak di dinding | |e| akhir |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0.02 | 2.02 | 3.40e-03 | 0.0037 | 0.094 | ya | ya | 4.33e-04 |
| 0.1 | 2.02 | 1.59e-02 | 0.0163 | 0.094 | ya | ya | 2.39e-04 |
| 0.5 | 2.02 | 3.47e-02 | 0.0350 | 0.094 | ya | ya | 2.14e-04 |
| instan | 2.02 | 3.72e-02 | 0.0375 | 0.094 | ya | ya | 2.09e-04 |
