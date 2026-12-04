# 04 — Tim tetap mulai dekat dinding

Zig-zag 6 robot (target seragam b = 1,0 m); panjang awal tiap sisi = (0.5, 1.0, 1.6, 1.0, 0.52) m; kecepatan awal nol; 60.0 s.
Keselamatan tim tetap hanya butuh S1 (V0 tidak naik), berapa pun V0(t0) yang terhingga.
Konvergensi (pohon) butuh V0(t0) < c_bar_k; anggaran c hanya diperlukan bila ada join/leave.

| pemeriksaan | nilai | status |
| --- | --- | --- |
| jarak awal edge (m) | 0.50, 1.00, 1.60, 1.00, 0.52 | - |
| V0(t0) vs c_bar_k | 1.3393 < 1.4081 | LULUS |
| jarak min/maks sepanjang waktu (m) | [0.5000, 1.6000] di (0.45, 1.65) | LULUS |
| V0 monoton turun (S1) | ya | LULUS |
| |e(T)| (m) | 3.50e-04 | LULUS |
| V0(t0) vs c (anggaran misi) | 1.339 >> 0.05 | catatan: tanpa join/leave |
