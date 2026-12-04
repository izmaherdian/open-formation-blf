"""03 — Klaim A1 & A3: dari energi ke jarak dan kecepatan (dengan kasus terburuk).

A1: W_rad(d_k; b_k) <= W_k <= V0 <= V0(t0)  =>  d_k in [d_lo(b_k, V0(t0)), d_hi(b_k, V0(t0))].
A3: 1/2|v_i|^2 <= V0 <= V0(t0)              =>  |v_i| <= sqrt(2 V0(t0)).
Zig-zag 6 robot (target seragam b = 1,0 m); kasus terburuk dibuat lewat posisi/kecepatan AWAL.
  (a) Monte Carlo: posisi & kecepatan awal acak dengan V0(t0) acak di [0,15c, c].
  (b) Kasus terburuk (adversarial), semua V0(t0) = 0,98c:
      - "squeezed": SELURUH energi di satu sisi yang ditekan ke batas bawah pitanya (dekat d_min);
      - "stretched": seluruh energi di satu sisi yang ditarik ke batas atas pitanya (dekat d_max);
      - "fast robot": seluruh energi = kecepatan satu robot ujung yang melaju ke tetangganya.
Rumus vs numerik: setiap sampel (d_k, W_k) di atas kurva W_rad; jarak & kecepatan sepanjang lintasan di dalam
batas yang dihitung dari V0(t0).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from scipy.optimize import brentq  # noqa: E402

from _v2lib import (  # noqa: E402
    SHORT, chain_edges, fixed_team_scenario, interval_for, params_v2, perturb_to_energy, worst_chain,
)
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.barrier import edge_blf_value_grad  # noqa: E402
from core.lyapunov import edge_radial_energy  # noqa: E402
from core.world import run_open_formation  # noqa: E402

P = params_v2()
N = 6
N_RUNS = 40
DUR = 8.0
LVL_WORST = 0.98


def random_start(des, edg, v0_total: float, rng):
    """Bagi V0(t0) acak antara energi pegas dan energi gerak (filter mulai nol)."""
    share = rng.uniform(0.1, 0.9)
    pos = perturb_to_energy(des, edg, share * v0_total, P.d_min, P.d_max, seed=int(rng.integers(1e9)))
    vel = rng.normal(size=des.shape)
    vel[:, 2] = 0.0
    vel *= np.sqrt(2 * (1 - share) * v0_total) / np.linalg.norm(vel)
    return pos, vel


def split_edge_start(des, k: int, side: str, level: float) -> np.ndarray:
    """Geser kaku robot 0..k (satu sisi rantai) sepanjang edge (k, k+1) sehingga hanya edge itu yang tegang
    dengan W_rad(d) = level. side='lo' -> ditekan (dekat d_min); 'hi' -> ditarik (dekat d_max)."""
    seg = des[k + 1] - des[k]
    b = float(np.linalg.norm(seg))
    f = lambda d: float(edge_radial_energy(d, b, P.d_min, P.d_max)) - level  # noqa: E731
    d_t = brentq(f, P.d_min + 1e-6, b) if side == "lo" else brentq(f, b, P.d_max - 1e-6)
    pos = des.copy()
    pos[: k + 1] += seg / b * (b - d_t)
    return pos


def main() -> None:
    setup_ieee_style()
    folder = out_dir("03_energy_to_distance")
    rng = np.random.default_rng(2026)
    des = worst_chain(N)
    edg = chain_edges(N)
    b_k = {e: float(np.linalg.norm(des[e[0]] - des[e[1]])) for e in edg}
    c = P.c_level

    # ---- kondisi awal: Monte Carlo + kasus terburuk
    starts = []
    for _ in range(N_RUNS):
        pos, vel = random_start(des, edg, rng.uniform(0.15, 1.0) * c, rng)
        starts.append(("random", pos, vel))
    lw = LVL_WORST * c
    starts.append(("squeezed", split_edge_start(des, 0, "lo", lw), np.zeros_like(des)))
    starts.append(("stretched", split_edge_start(des, 1, "hi", lw), np.zeros_like(des)))
    v_fast = np.zeros_like(des)
    u01 = (des[1] - des[0]) / b_k[(0, 1)]
    v_fast[0] = np.sqrt(2 * lw) * u01
    starts.append(("fast robot", des.copy(), v_fast))

    samples = {SHORT: ([], [])}
    rows, worst_rows = [], []
    worst_d, worst_v = 0.0, 0.0
    runs = {}
    for tag, pos, vel in starts:
        r = run_open_formation(fixed_team_scenario("a1a3", des, edg, pos, DUR, P, init_vel=vel), P)
        v00 = float(r.v0[0])
        ratio_d, closest = 0.0, np.inf
        for (i, j), b in b_k.items():
            lo, hi = interval_for(b, v00, P.d_min, P.d_max)
            d = np.linalg.norm(r.positions[:, i] - r.positions[:, j], axis=1)
            # rasio posisi relatif terhadap batas (<= 1 berarti di dalam batas)
            ratio_d = max(ratio_d, (b - d.min()) / (b - lo), (d.max() - b) / (hi - b))
            closest = min(closest, d.min() - P.d_min, P.d_max - d.max())
            for k in range(0, len(r.t), 15):
                dd = des[i] - des[j]
                w, _ = edge_blf_value_grad(r.positions[k, i] - r.positions[k, j] - dd, dd, P.d_min, P.d_max)
                key = SHORT
                samples[key][0].append(d[k])
                samples[key][1].append(w)
        ratio_v = float(np.max(r.max_speed)) / np.sqrt(2 * v00)
        worst_d, worst_v = max(worst_d, ratio_d), max(worst_v, ratio_v)
        row = (tag, v00, ratio_d, ratio_v, closest)
        (rows if tag == "random" else worst_rows).append(row)
        if tag != "random":
            runs[tag] = r

    a1_gap = np.inf
    for b, (ds, ws) in samples.items():
        ds, ws = np.array(ds), np.array(ws)
        a1_gap = min(a1_gap, float(np.min(ws - edge_radial_energy(ds, b, P.d_min, P.d_max))))

    # ---- Gambar
    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    ax = axs[0]
    for b, mk in ((SHORT, "."),):
        ds, ws = samples[b]
        ax.plot(ds, ws, mk, color=PALETTE["gray"], ms=1.0)
        dd = np.linspace(P.d_min + 1e-3, P.d_max - 1e-3, 600)
        ax.plot(dd, edge_radial_energy(dd, b, P.d_min, P.d_max), color=PALETTE["dark"], lw=0.9)
    ax.axhline(c, color=PALETTE["blue"], ls="--", lw=0.9, label="$c$")
    for x in (P.d_min, P.d_max):
        ax.axvline(x, color=PALETTE["red"], lw=0.8)
    ax.set_ylim(0, 0.065)
    ax.set_xlabel("$d_k$ (m)")
    ax.set_ylabel(r"$\tilde W_k$")
    ax.legend(loc="upper center", fontsize=6)
    ax = axs[1]
    allr = rows + worst_rows
    ax.plot([r_[1] for r_ in rows], [r_[2] for r_ in rows], "o", color=PALETTE["dark"], ms=2.5, mfc="white",
            label="random")
    ax.plot([r_[1] for r_ in worst_rows], [r_[2] for r_ in worst_rows], "s", color=PALETTE["blue"], ms=3.5,
            label="worst case")
    ax.axhline(1.0, color=PALETTE["red"], ls=":", lw=0.9)
    ax.set_ylim(0, 1.1)
    ax.set_xlabel(r"$V_0(t_0)$")
    ax.set_ylabel("distance / bound")
    ax.legend(loc="lower right", fontsize=6)
    ax = axs[2]
    ax.plot([r_[1] for r_ in rows], [r_[3] for r_ in rows], "o", color=PALETTE["dark"], ms=2.5, mfc="white")
    ax.plot([r_[1] for r_ in worst_rows], [r_[3] for r_ in worst_rows], "s", color=PALETTE["blue"], ms=3.5)
    ax.axhline(1.0, color=PALETTE["red"], ls=":", lw=0.9)
    ax.set_ylim(0, 1.1)
    ax.set_xlabel(r"$V_0(t_0)$")
    ax.set_ylabel(r"$\max|v_i|/\sqrt{2V_0(t_0)}$")
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_energy_to_bounds")

    # ---- GIF: kasus terburuk satu sisi ditekan (paling dekat d_min)
    r = runs["squeezed"]
    v00 = float(r.v0[0])
    lo, hi = interval_for(SHORT, v00, P.d_min, P.d_max)
    d01 = np.linalg.norm(r.positions[:, 0] - r.positions[:, 1], axis=1)
    plots = [
        TimePlot([Series(d01, r"$d_{01}$")], "distance (m)", hlines=((lo, r"$d_{lo}$"), (P.d_min, r"$d_{\min}$")),
                 formula=r"A1: $W_{\rm rad}(d_k)\leq V_0(t_0)\Rightarrow d_k\geq d_{\rm lo}>d_{\min}$"),
        TimePlot([Series(r.max_speed, r"$\max|v_i|$")], "speed (m/s)", hlines=((np.sqrt(2 * v00), r"$\sqrt{2V_0(t_0)}$"),),
                 formula=r"A3: $\frac{1}{2}|v_i|^2\leq V_0\Rightarrow|v_i|\leq\sqrt{2V_0(t_0)}$"),
    ]
    render_animation(r, plots, folder, "anim_worst_squeezed")

    ok_a1 = a1_gap >= -1e-12
    ok_d = worst_d <= 1.0 + 1e-9
    ok_v = worst_v <= 1.0 + 1e-9
    write_log(
        folder,
        "03 — A1 & A3: energi -> jarak & kecepatan (dengan kasus terburuk)",
        [
            f"Zig-zag {N} robot (target seragam b = {SHORT} m); c={c}; durasi {DUR} s.",
            f"Monte Carlo {N_RUNS} lintasan V0(t0) acak di [0,15c, c] + 3 kasus terburuk dengan V0(t0) = {LVL_WORST}c.",
            f"min(W_k - W_rad(d_k)) atas semua sampel = {a1_gap:.3e} (harus >= 0).",
            "Rasio = posisi relatif terhadap batas (<= 1 berarti di dalam batas). Kasus terburuk sengaja dibuat "
            "menyentuh batas pada t0 (rasio ~ 1) dan harus tidak pernah melewatinya.",
        ],
        ["pemeriksaan", "rumus", "nilai terburuk", "status"],
        [
            ("Lema 1(c): W_k >= W_rad(d_k)", "selisih >= 0", f"{a1_gap:.3e}", "LULUS" if ok_a1 else "GAGAL"),
            ("A1: d_k in [d_lo, d_hi](V0(t0))", "rasio <= 1", f"{worst_d:.4f}", "LULUS" if ok_d else "GAGAL"),
            ("A3: |v_i| <= sqrt(2 V0(t0))", "rasio <= 1", f"{worst_v:.4f}", "LULUS" if ok_v else "GAGAL"),
        ],
        extra_sections=[("Kasus terburuk", ["kasus", "V0(t0)", "rasio jarak", "rasio kecepatan",
                                            "celah terdekat ke dinding (m)"],
                         [(t, f"{v:.4f}", f"{a:.4f}", f"{b:.4f}", f"{g:.4f}") for t, v, a, b, g in worst_rows])],
    )
    assert ok_a1 and ok_d and ok_v


if __name__ == "__main__":
    main()
