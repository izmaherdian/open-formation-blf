# 02 — S1: disipasi filter

Zig-zag 6 robot (b = 1,0 m) mulai mepet dinding (V0(t0)=1.3393), gain (32.5,9.5,13.5), tim tetap tanpa pagar.
Rumus: dV0/dt = -(k_d*alpha/beta)|omega|^2 (suku silang q^T v dan k_d v^T omega saling hapus).

| pemeriksaan | nilai | status |
| --- | --- | --- |
| dV0/dt numerik vs rumus | galat relatif maks 0.239 % | LULUS |
| V0 = pegas + gerak + filter | |selisih| maks 0.00e+00 | LULUS |
| V0 monoton turun | ya | LULUS |
| |e(T)|/|e(0)| | 2.64e-02 | - |
