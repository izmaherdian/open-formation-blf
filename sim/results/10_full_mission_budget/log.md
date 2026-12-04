# 10 — S2 / Teorema 1(a): misi penuh terburuk 6 + 2 robot (hasil utama)

v2: c=0.05, admisi join + admisi jembatan, jembatan dari target formasi, gain (32.5,9.5,13.5), dwell time 0.0 s.
v2: max V0 = 0.03450, B akhir = 0.04500 < c = 0.05; jarak [0.894, 1.214] m; max |v| = 0.069 <= sqrt(2B) = 0.300 m/s; V0(t) <= B(t) sepanjang misi: True. STATUS: LULUS.
v1 (pembanding jelek): c=1.5, tanpa admisi, jembatan proyeksi. max V0 = 2.553 > c; jumlah lonjakan positif = 4.871; konstanta pagar tak terdefinisi untuk rho0 besar (B = inf). Jaminan keselamatan HILANG (sesuai harapan). Jarak sim tetap [0.475, 1.445] m (tidak tabrakan karena dinding BLF tetap ada, tetapi tidak lagi terjamin oleh teori); max |v| = 0.62 m/s.
Event pada langkah waktu yang sama digabung (lonjakan per langkah tidak bisa dipisah per event).

| t (s) | event (v2) | lonjakan V0 | batas Theta | kerja pagar M_rho*rho0 | asumsi terpenuhi |
| --- | --- | --- | --- | --- | --- |
| 2.00 | join diminta (staging) r6 | +0.00000 | 0.00000 | 0.00000 | ya |
| 2.50 | join diminta (staging) r7 | +0.00000 | 0.00000 | 0.00000 | ya |
| 5.00 | jembatan dipasang r3 | +0.00016 | 0.00200 | 0.00000 | ya |
| 5.01 | robot keluar r3 | -0.00008 | 0.00000 | 0.00000 | ya |
| 5.50 | jembatan dipasang r1 | +0.00021 | 0.00200 | 0.00000 | ya |
| 5.51 | robot keluar r1 | -0.00013 | 0.00000 | 0.00000 | ya |
| 6.65 | join diadmisi r6 | +0.00098 | 0.00325 | 0.00000 | ya |
| 7.15 | join diadmisi r7 | +0.00099 | 0.00325 | 0.00000 | ya |
| 12.00 | robot keluar r6 | -0.00002 | 0.00000 | 0.00000 | ya |

## Pembanding v1 (kondisi jelek)

| t (s) | event (v1) | lonjakan V0 | batas Theta | kerja pagar | asumsi terpenuhi |
| --- | --- | --- | --- | --- | --- |
| 2.00 | join tanpa admisi r6 | +2.14092 | 0.00000 | 8841540381.94390 | TIDAK |
| 4.96 | edge prospektif aktif r6 + join tanpa admisi r7 | +2.20056 | 0.00000 | 9289470271.58113 | TIDAK |
| 8.07 | edge prospektif aktif r7 + jembatan dipasang r3 | +0.06160 | 0.00200 | 0.00000 | TIDAK |
| 8.08 | robot keluar r3 + jembatan dipasang r1 | +0.46833 | 0.00400 | 1160.51341 | TIDAK |
| 8.62 | robot keluar r1 | -0.14692 | 0.00000 | 0.00000 | ya |
| 12.00 | robot keluar r6 | -0.00995 | 0.00000 | 0.00000 | ya |
