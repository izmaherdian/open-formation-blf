# 12 — Pembanding KTH vs kita (v2) pada misi 10

Misi & posisi awal identik; durasi 40.0 s; gain kita (32.5,9.5,13.5); KTH ControllerConfig bawaan.
Catatan jujur: KTH lebih unggul pada waktu paruh terbukti (event tanpa henti) dan memakai informasi kecepatan;
kita unggul pada kebutuhan sensor (posisi saja), tidak butuh dwell time, dan join beradmisi lebih cepat selesai.
Jembatan ditargetkan b=1,20 m dari x^d; KTH memproyeksikan target jembatan
ke jarak yang lebih pendek.
Definisi |e| TIDAK identik: KTH menghitung pada edge manajernya (termasuk edge prospektif saat join dan
target jembatan terproyeksi), kita hanya pada edge mapan terhadap target formasi. Panel (a) hanya kualitatif.
Waktu total skrip: 272 s.

| metrik | kita (v2) | KTH 2026 |
| --- | --- | --- |
| sensor yang dibutuhkan | posisi relatif saja | posisi + kecepatan sendiri + kecepatan tetangga + Hessian |
| waktu join selesai r6, r7 (s) | 6.65, 7.15 | 8.09, 13.92 |
| waktu leave selesai r3, r1, r6 (s) | 5.01, 5.51, 12.00 | 15.92, 17.92, 18.92 |
| dwell time minimum (desain) | tidak ada | 1,0 s |
| jarak edge min / maks (m) | 0.894 / 1.214 | 0.894 / 1.241 |
| puncak |u| robot aktif (m/s^2) | 0.371 | 1.628 |
| puncak |u| termasuk staging (m/s^2) | 1.500 | 3.344 |
| max |v| robot aktif (m/s) | 0.069 | 0.169 |
| margin minimum ke d_max (m) | 0.436 | 0.409 |
| |e| akhir (m) | 8.12e-04 | 2.67e-08 |
| waktu komputasi kontrol per langkah (ms) | 0.205 | 1.350 |
| waktu paruh energi TERBUKTI (Remark 1) (s) | 129.8 | 4.36 |
