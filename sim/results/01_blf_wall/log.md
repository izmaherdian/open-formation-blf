# 01 — Lema 1: pegas berdinding (BLF)

Parameter desain: b=1.0, d_min=0.45, d_max=1.65, c=0.05; gain (alpha,beta,k_d)=(32.5,9.5,13.5).
Interval terjamin untuk c=0.05: [0.7800, 1.2363] m (dihitung dari parameter desain).
Rumus vs numerik: jarak min/maks simulasi harus di dalam interval level V0(t0) (Lema 1(c)).

| kasus | V0(t0) | interval rumus [d_lo,d_hi] | d min sim | d max sim | status |
| --- | --- | --- | --- | --- | --- |
| 1: V0(t0)=0.04 | 0.040 | [0.8015, 1.2115] | 0.9231 | 1.0000 | LULUS |
| 2: V0(t0)=1.5 | 1.500 | [0.4515, 1.6500] | 0.5689 | 1.0000 | LULUS |
