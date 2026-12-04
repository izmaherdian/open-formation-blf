"""02 — Klaim S1: antar-event, dV0/dt = -(k_d*alpha/beta)|omega|^2 <= 0.

Uji (kasus terburuk): zig-zag 6 robot (target seragam b = 1,0 m), tim tetap, mulai MEPET
DINDING (sisi pendek 0,50 m dekat d_min, sisi panjang 1,60 m dekat d_max). S1 berlaku untuk V0(t0) berapa pun.
Rumus vs numerik: turunan beda-hingga V0 dibandingkan dengan suku disipasi filter; V0 monoton turun;
tiga bagian V0 (pegas, gerak, filter) dicatat terpisah.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import chain_edges, fixed_team_scenario, params_v2, wall_start, worst_chain  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.world import run_open_formation  # noqa: E402

P = params_v2()
N = 6
DUR = 12.0


def main() -> None:
    setup_ieee_style()
    folder = out_dir("02_filter_energy")
    des = worst_chain(N)
    edg = chain_edges(N)
    init = wall_start(des)
    r = run_open_formation(fixed_team_scenario("s1", des, edg, init, DUR, P), P)

    ke = 0.5 * np.sum(r.velocities ** 2, axis=(1, 2))
    fe = P.k_d / (2 * P.beta) * np.sum(r.omega ** 2, axis=(1, 2))
    recon = r.w_total + ke + fe
    dv = np.gradient(r.v0, r.t)
    rel = float(np.max(np.abs(dv[2:-2] - r.p_diss[2:-2])) / np.max(np.abs(r.p_diss)))
    recon_err = float(np.max(np.abs(recon - r.v0)))
    mono = bool(np.all(np.diff(r.v0) <= 1e-12))
    t_end = 6.0

    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    ax = axs[0]
    ax.plot(r.t, dv, color=PALETTE["dark"], label=r"$\dot V_0$ (numeric)")
    ax.plot(r.t[::12], r.p_diss[::12], "o", color=PALETTE["blue"], mfc="white", ms=3,
            label=r"$-\frac{k_d\alpha}{\beta}|\omega|^2$")
    ax.set_xlim(0, t_end)
    ax.set_ylabel(r"$\dot V_0$")
    ax.legend(loc="lower right")
    ax = axs[1]
    ax.plot(r.t, r.v0, color=PALETTE["dark"], label="$V_0$")
    ax.plot(r.t, r.w_total, "--", color=PALETTE["blue"], label=r"$\sum\tilde W_k$")
    ax.plot(r.t, ke, ":", color=PALETTE["dark"], label=r"$\frac{1}{2}|v|^2$")
    ax.plot(r.t, fe, "-.", color=PALETTE["gray"], label=r"$\frac{k_d}{2\beta}|\omega|^2$")
    ax.set_xlim(0, t_end)
    ax.set_ylabel("energy")
    ax.legend(loc="upper right")
    ax = axs[2]
    ax.semilogy(r.t, r.formation_error, color=PALETTE["dark"])
    ax.set_ylabel(r"$|e|$ (m)")
    for ax, lab in zip(axs, "abc"):
        ax.set_xlabel("$t$ (s)")
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_s1_energy_drain")

    plots = [
        TimePlot([Series(r.v0, "$V_0$"), Series(r.w_total, r"$\sum\tilde W_k$", PALETTE["blue"], "--")], "energy",
                 formula=r"$V_0=\sum_k\tilde W_k+\frac{1}{2}|v|^2+\frac{k_d}{2\beta}|\omega|^2$"),
        TimePlot([Series(dv, r"$\dot V_0$"), Series(r.p_diss, r"$-\frac{k_d\alpha}{\beta}|\omega|^2$", PALETTE["blue"], "--")],
                 "power", formula=r"$\dot V_0=-\frac{k_d\alpha}{\beta}|\omega|^2\leq 0$"),
    ]
    render_animation(r, plots, folder, "anim_s1_drain")

    rows = [
        ("dV0/dt numerik vs rumus", f"galat relatif maks {rel*100:.3f} %", "LULUS" if rel < 0.01 else "GAGAL"),
        ("V0 = pegas + gerak + filter", f"|selisih| maks {recon_err:.2e}", "LULUS" if recon_err < 1e-9 else "GAGAL"),
        ("V0 monoton turun", "ya" if mono else "tidak", "LULUS" if mono else "GAGAL"),
        ("|e(T)|/|e(0)|", f"{r.formation_error[-1]/r.formation_error[0]:.2e}", "-"),
    ]
    write_log(
        folder,
        "02 — S1: disipasi filter",
        [
            f"Zig-zag {N} robot (b = 1,0 m) mulai mepet dinding (V0(t0)={r.v0[0]:.4f}), gain ({P.alpha},{P.beta},{P.k_d}), "
            "tim tetap tanpa pagar.",
            "Rumus: dV0/dt = -(k_d*alpha/beta)|omega|^2 (suku silang q^T v dan k_d v^T omega saling hapus).",
        ],
        ["pemeriksaan", "nilai", "status"],
        rows,
    )
    assert mono and rel < 0.01 and recon_err < 1e-9


if __name__ == "__main__":
    main()
