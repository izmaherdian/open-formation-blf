# 11 — Dwell time & Remark 1: event rapat dan tanpa henti

A. Misi 10 dengan jarak antar-leave Delta; gain (32.5,9.5,13.5), c=0.05.
B. Pembukuan multiplikatif (Omega=2.0, tanpa menunggu) melewati c pada event ke-1 (B=0.0723); aditif v2 berakhir di B=0.04500 < c. Untuk Omega=2 dibutuhkan dwell tau >= ln(2)/gamma = 63.9 s per event.
C. Konstanta rigor zig-zag 6 robot (dihitung dari parameter desain): kappa_under=0.0550, kappa_bar=1.888, M_H=11.19; eps2=1.297e-01, delta_V=0.3435, Omega=2.0464, gamma=1.085e-02 1/s.
C. Waktu paruh TERBUKTI: kita 129.8 s vs KTH 4.36 s (k1=0.3, k3=1.25). Catatan jujur: teori kita jauh lebih konservatif untuk event tanpa henti.
C. Event periodik Theta=0.00325 tiap 2.0 s: tanpa menunggu melewati c setelah 13 event; token bucket menyelesaikan 40 event dalam 599 s dengan 4 kali menunggu, B <= c selalu.

| Delta (s) | max V0 | B akhir | min d | max d | max |v| | status |
| --- | --- | --- | --- | --- | --- | --- |
| 8.0 | 0.03450 | 0.04500 | 0.894 | 1.204 | 0.069 | LULUS |
| 2.0 | 0.03450 | 0.04500 | 0.894 | 1.205 | 0.069 | LULUS |
| 0.5 | 0.03450 | 0.04500 | 0.894 | 1.204 | 0.069 | LULUS |
| 0.1 | 0.03450 | 0.04500 | 0.894 | 1.204 | 0.069 | LULUS |
| 0.0 | 0.03450 | 0.04500 | 0.894 | 1.204 | 0.069 | LULUS |

## Anggaran per event (Delta = 0 s, serentak)

| l | Theta_l | B aditif | B x2 tanpa tunggu |
| --- | --- | --- | --- |
| 1 | 0.00325 | 0.03775 | 0.07225 |
| 2 | 0.00325 | 0.04100 | 0.14775 |
| 3 | 0.00200 | 0.04300 | 0.29750 |
| 4 | 0.00200 | 0.04500 | 0.59700 |
