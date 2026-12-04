# 07 — A2 & Lema 2(b): pagar elastis

Parameter desain: b=1.48 m, d_max=1.65, eps_rho=0.18, c_rho=0.25, lambda_rho=50.0, c=0.05.
Dihitung dari parameter desain: s_bar=0.0151 m, lambda_min = v_bar_c/s_bar = 29.56 (< lambda_rho=50.0), laju tutup min(c_rho, lambda*s_bar - v_bar_c) = 0.250 m/s.
Catatan: misi v2 memakai jembatan 1,20 m yang dipasang hanya saat tenang, jadi pagar tidak aktif di misi; pagar diuji terpisah di sini (b=1,48, dekat d_max).

| d0 (m) | rho0 (m) | max(d - d_max - rho) | rho monoton | t tutup (s) | batas T_rho (s) | kerja pagar | batas M_rho*rho0 | max V0 | status |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1.60 | 0.130 | -0.0851 | ya | 0.52 | 0.52 | 0.0060 | 0.1682 | 0.0124 | LULUS |
| 1.66 | 0.190 | -0.0699 | ya | 0.77 | 0.76 | 0.0149 | 0.2458 | 0.0242 | LULUS |
| 1.70 | 0.230 | -0.0672 | ya | 0.93 | 0.92 | 0.0210 | 0.2975 | 0.0341 | LULUS |
