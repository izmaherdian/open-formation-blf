"""01 — Lema 1: pegas berdinding W_k (BLF).

Dua robot di satu garis saling mendekat dengan kecepatan relatif v_close.
  Kasus 1: V0(t0) = 0,04 < c = 0,05 -> jarak tetap di [d_lo, d_hi] (Lema 1(c)).
  Kasus 2: V0(t0) = 1,5 (sangat cepat) -> tetap d > d_min (Lema 1(b), dinding tak tertembus);
           jarak tetap di interval level V0(t0).
Lanjut ke 02: dari satu pasang ke tim zig-zag 6 robot (S1).
Rumus vs numerik: jarak min/maks simulasi harus di dalam interval level V0(t0).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import interval_for, pair_sim, params_v2  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.lyapunov import edge_radial_energy  # noqa: E402

P = params_v2()
B = P.b_chain
C = P.c_level
T = 8.0


def main() -> None:
    setup_ieee_style()
    folder = out_dir("01_blf_wall")
    band_c = interval_for(B, C, P.d_min, P.d_max)
    cases = {
        "1: V0(t0)=0.04": pair_sim("blf", B, B, 2 * np.sqrt(0.04), T, P),
        "2: V0(t0)=1.5": pair_sim("blf", B, B, 2 * np.sqrt(1.5), T, P),
    }
    r1, r2 = cases.values()

    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    dd = np.linspace(P.d_min + 1e-4, P.d_max - 1e-4, 800)
    ax = axs[0]
    ax.plot(dd, edge_radial_energy(dd, B, P.d_min, P.d_max), color=PALETTE["dark"])
    ax.axhline(C, color=PALETTE["blue"], lw=0.9, ls="--", label=f"$c$ = {C}")
    for x in band_c:
        ax.axvline(x, color=PALETTE["gray"], lw=0.6, ls=":")
    for x in (P.d_min, P.d_max):
        ax.axvline(x, color=PALETTE["red"], lw=0.9)
    ax.set_ylim(0, 0.6)
    ax.set_xlabel("$d$ (m)")
    ax.set_ylabel(r"$W_{\rm rad}(d)$")
    ax.legend(loc="upper center")
    ax = axs[1]
    ax.axhspan(*band_c, color=PALETTE["light"], lw=0)
    ax.plot(r1.t, r1.min_active_edge_dist, color=PALETTE["dark"], label="case 1")
    ax.plot(r2.t, r2.min_active_edge_dist, "--", color=PALETTE["blue"], label="case 2")
    ax.axhline(P.d_min, color=PALETTE["red"], lw=0.9)
    ax.set_xlim(0, 3)
    ax.set_xlabel("$t$ (s)")
    ax.set_ylabel("$d(t)$ (m)")
    ax.legend(loc="lower right")
    ax = axs[2]
    cs = np.logspace(-2.3, 0.3, 50)
    lohi = np.array([interval_for(B, c, P.d_min, P.d_max) for c in cs])
    ax.fill_between(cs, lohi[:, 0], lohi[:, 1], color=PALETTE["light"], lw=0)
    ax.plot(cs, lohi[:, 0], color=PALETTE["dark"])
    ax.plot(cs, lohi[:, 1], color=PALETTE["dark"])
    for x in (P.d_min, P.d_max):
        ax.axhline(x, color=PALETTE["red"], lw=0.9)
    ax.axvline(C, color=PALETTE["blue"], ls="--", lw=0.9)
    ax.set_xscale("log")
    ax.set_xlabel("level $c$")
    ax.set_ylabel(r"$[d_{lo}, d_{hi}]$ (m)")
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_blf_wall")

    plots = [
        TimePlot([Series(r1.min_active_edge_dist, "$d$")], "distance (m)",
                 hlines=((P.d_min, r"$d_{\min}$"),), ylim=(0.4, 1.45),
                 formula=r"$\tilde W\leq c\ \Rightarrow\ d_{\rm lo}\leq d\leq d_{\rm hi}$"),
        TimePlot([Series(r1.v0, "$V_0$"), Series(r1.w_total, r"$\tilde W$", PALETTE["blue"], "--")], "energy",
                 hlines=((C, "$c$"),), formula=r"$V_0=\tilde W+\frac{1}{2}|v|^2+\frac{k_d}{2\beta}|\omega|^2$"),
    ]
    render_animation(r1, plots, folder, "anim_case1_inside_band", view="line", d_band=band_c)

    rows = []
    ok_all = True
    for name, r in cases.items():
        lvl = float(r.v0[0])
        lo, hi = interval_for(B, lvl, P.d_min, P.d_max)
        dmin, dmax = float(r.min_active_edge_dist.min()), float(r.max_active_edge_dist.max())
        ok = lo - 1e-9 <= dmin and dmax <= hi + 1e-9 and dmin > P.d_min
        ok_all &= ok
        rows.append((name, f"{lvl:.3f}", f"[{lo:.4f}, {hi:.4f}]", f"{dmin:.4f}", f"{dmax:.4f}", "LULUS" if ok else "GAGAL"))
    write_log(
        folder,
        "01 — Lema 1: pegas berdinding (BLF)",
        [
            f"Parameter desain: b={B}, d_min={P.d_min}, d_max={P.d_max}, c={C}; gain (alpha,beta,k_d)=({P.alpha},{P.beta},{P.k_d}).",
            f"Interval terjamin untuk c={C}: [{band_c[0]:.4f}, {band_c[1]:.4f}] m (dihitung dari parameter desain).",
            "Rumus vs numerik: jarak min/maks simulasi harus di dalam interval level V0(t0) (Lema 1(c)).",
        ],
        ["kasus", "V0(t0)", "interval rumus [d_lo,d_hi]", "d min sim", "d max sim", "status"],
        rows,
    )
    assert ok_all


if __name__ == "__main__":
    main()
