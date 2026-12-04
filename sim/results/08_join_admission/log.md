# 08 — Lema 2(c): join beradmisi + gerbang anggaran (kasus terburuk)

Parameter desain: W_eps=0.002, v_join=0.05 m/s, n=1 edge -> Theta_join = 0.00325 (c=0.05).
A. Tim kusut V0(t0)=0.04175; pendatang mulai 3-4,5 m dari slot dan melaju 1.0 m/s ke arah acak. Kolom |v_6| = kecepatan AKTUAL saat admisi (manajer hanya melihat omega, proksi posisi-saja).
B. Join serentak 14 robot pada t=1 s (tanpa dwell time; beberapa admisi jatuh di langkah yang sama), isi awal B(t0)=0.0050: muat floor((c-B0)/Theta) = 13 robot. Diadmisi 13 (waktu 3.19-5.65 s), ditahan sampai akhir: robot [7]; B akhir = 0.04725 < c. Jarak edge [0.959, 1.031] m. STATUS: LULUS.
Robot yang ditahan boleh masuk setelah anggaran pulih (isi ulang terbukti, Remark 1; lihat 11).

| # | jarak awal ke slot (m) | |v| awal (m/s) | t admisi (s) | edge baru | max W_k saat admisi | |v_6| aktual | lonjakan V0 | Theta_join | status |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 3.51 | 1.0 | 7.10 | [(5, 6)] | 0.00049 | 0.0335 | 0.00105 | 0.00325 | LULUS |
| 2 | 3.80 | 1.0 | 8.61 | [(5, 6)] | 0.00044 | 0.0337 | 0.00101 | 0.00325 | LULUS |
| 3 | 3.39 | 1.0 | 7.54 | [(5, 6)] | 0.00029 | 0.0341 | 0.00087 | 0.00325 | LULUS |
| 4 | 4.61 | 1.0 | 8.87 | [(5, 6)] | 0.00040 | 0.0347 | 0.00100 | 0.00325 | LULUS |

## B. Admisi join serentak (admisi pada langkah yang sama digabung: lonjakan total dicatat di admisi terakhir langkah itu, dibandingkan dengan jumlah Theta)

| robot | t admisi (s) | lonjakan V0 (gabungan langkah) | Theta_join | asumsi |
| --- | --- | --- | --- | --- |
| 9 | 3.19 | +0.00000 | 0.00325 | ya |
| 11 | 3.19 | +0.00000 | 0.00325 | ya |
| 13 | 3.19 | +0.00000 | 0.00325 | ya |
| 15 | 3.19 | +0.00000 | 0.00325 | ya |
| 17 | 3.19 | +0.00000 | 0.00325 | ya |
| 19 | 3.19 | +0.00450 | 0.00325 | ya |
| 8 | 4.91 | +0.00000 | 0.00325 | ya |
| 10 | 4.91 | +0.00000 | 0.00325 | ya |
| 12 | 4.91 | +0.00000 | 0.00325 | ya |
| 14 | 4.91 | +0.00000 | 0.00325 | ya |
| 16 | 4.91 | +0.00000 | 0.00325 | ya |
| 18 | 4.91 | +0.00761 | 0.00325 | ya |
| 6 | 5.65 | +0.00000 | 0.00325 | ya |
