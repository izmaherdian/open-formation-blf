# Skenario 06 — Skenario Utama Tim Terbuka 7 Robot 3D (100% Teori Murni v1)

Parameter: alpha=8.0, beta=8.0, k_d=2.8, c=1.5, c_rho=0.25, lambda_rho=50.0, eps_rho=0.18.
Saklar: non_edge_collision=False, asymmetric_join_staging=False (100% teori murni v1).

| Besaran / Sifat Teori | Target / Rumus | Hasil Numerik | Status |
| --- | --- | --- | --- |
| Def. 1.1: rentang jarak edge aktif | (0.45, 1.65) m | [0.7245, 1.5980] m | LULUS |
| Audit jarak minimum semua pasangan tim (non-edge) | > 0.45 m | 0.4744 m | LULUS |
| Lema 5.3: margin minimum prospective edge | > 0 m | 0.0511 m | LULUS |
| Konektivitas graf sepanjang 123 s | 100% terhubung | True | LULUS |
| Rekonfigurasi tuntas (2 join + 3 leave) | join=[5,6], leave=[2,1,3] | join=[5, 6], leave=[2, 1, 3] | LULUS |
| Teorema 6.1: error akhir |e_x(123s)| | < 0.05 m | 3.7115e-04 m | LULUS |
| Interval minimum antar-switch aktif | audit TDADT | 14.86 s | INFO |
| Puncak usaha kontrol max||u_i|| | audit aktuator | 9.90 m/s^2 | INFO |
| Waktu komputasi kontroler (tanpa Hessian) | ms / langkah | 0.1240 ms | INFO |

## Daftar Lengkap Event Switch (Join & Make-Before-Break Leave)

| Waktu | Jenis Event | Robot | Edge Ditambah | Edge Dilepas | V_0^- -> V_0^+ | Terhubung |
| --- | --- | --- | --- | --- | --- | --- |
| 8.00 s | join_start | 5 | ((3, 5), (4, 5)) | () | 0.003 -> 22.673 | Ya |
| 17.07 s | join_activate | 5 | ((3, 5), (4, 5)) | () | 0.091 -> 0.091 | Ya |
| 25.00 s | join_start | 6 | ((0, 6), (1, 6)) | () | 0.012 -> 16.376 | Ya |
| 31.93 s | join_activate | 6 | ((0, 6), (1, 6)) | () | 0.097 -> 0.097 | Ya |
| 51.00 s | bridge_start | 2 | ((1, 3),) | () | 0.002 -> 0.130 | Ya |
| 52.23 s | leave_complete | 2 | ((1, 3),) | ((1, 2), (2, 3)) | 0.094 -> 0.073 | Ya |
| 73.00 s | bridge_start | 1 | ((0, 3),) | () | 0.000 -> 0.578 | Ya |
| 76.77 s | leave_complete | 1 | ((0, 3),) | ((0, 1), (1, 3), (1, 6)) | 0.351 -> 0.148 | Ya |
| 95.00 s | bridge_start | 3 | ((0, 4),) | () | 0.000 -> 0.403 | Ya |
| 97.84 s | leave_complete | 3 | ((0, 4),) | ((0, 3), (3, 4), (3, 5)) | 0.243 -> 0.129 | Ya |
