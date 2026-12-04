"""05 — Klaim S3: setelah event terakhir, e_k -> 0, v -> 0, omega -> 0 (LaSalle).

Jalur bukti: omega == 0 => v == 0 (filter) => q == 0 (plant).
  Pohon: q = 0 => tiap grad W_k = 0; titik kritis lain (pelana, level c_bar_k) ditolak karena B < c_bar_k.
  Siklus: 0 = x~^T q = sum_k e_k^T grad W_k >= mu |e|^2  => e = 0, dengan mu > 0 pada {W_k <= c}.
Uji: zig-zag 6 robot (pohon; target seragam b = 1,0 m) dan formasi yang sama + tali 0-2 (1,20 m) & 2-4
(1,20 m) (siklus: dua segitiga), masing-masing 6 kondisi awal acak dengan V0(t0) sampai 0,98c (terburuk).
mu dihitung untuk SEMUA panjang edge yang muncul (1,0; 1,2 m).
Lanjut ke 06: gain hanya mengatur kecepatan konvergensi, bukan jaminan keselamatan.
Konstanta: c_bar_k (pelana) dan mu (grid polar + pemburu kontra-contoh SLSQP).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from scipy.optimize import minimize  # noqa: E402

from _v2lib import chain_edges, fixed_team_scenario, params_v2, perturb_to_energy, worst_chain  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.barrier import edge_blf_value_grad  # noqa: E402
from core.lyapunov import edge_budget_constants  # noqa: E402
from core.world import run_open_formation  # noqa: E402

P = params_v2()
DUR = 80.0  # redaman berat (gain anti-overshoot): ekor konvergensi lebih panjang
N_IC = 6
RNG = np.random.default_rng(8)


def w_polar(d: float, th: float, b: float, r_up: float):
    """W, grad, e pada koordinat polar (simetri aksial: bidang 2D mewakili 3D)."""
    dd = np.array([b, 0.0, 0.0])
    e = np.array([d * np.cos(th), d * np.sin(th), 0.0]) - dd
    w, g = edge_blf_value_grad(e, dd, P.d_min, r_up)
    return w, g, e


def grid_mu(b: float, c: float, r_up: float, n: int = 900) -> float:
    """mu(c) = min grad W^T e / |e|^2 pada {W <= c} (grid polar)."""
    best = np.inf
    for d in np.linspace(P.d_min + 1e-4, r_up - 1e-4, n):
        for th in np.linspace(0.0, np.pi, n // 3):
            w, g, e = w_polar(d, th, b, r_up)
            e2 = float(e @ e)
            if w <= c and e2 > 1e-10:
                best = min(best, float(g @ e) / e2)
    return best


def hunt_mu(b: float, c: float, r_up: float, n_start: int = 40) -> float:
    """Pemburu kontra-contoh: minimalkan rasio mu dengan kendala W <= c (SLSQP multistart)."""
    bounds = [(P.d_min + 1e-6, r_up - 1e-6), (0.0, np.pi)]
    cons = [{"type": "ineq", "fun": lambda z: c - w_polar(z[0], z[1], b, r_up)[0]}]

    def ratio(z):
        _, g, e = w_polar(z[0], z[1], b, r_up)
        e2 = float(e @ e)
        return float(g @ e) / e2 if e2 > 1e-10 else 1.0

    best = np.inf
    for _ in range(n_start):
        z0 = np.array([RNG.uniform(0.8 * b, min(1.2 * b, r_up - 0.01)), RNG.uniform(0, np.pi)])
        r = minimize(ratio, z0, method="SLSQP", bounds=bounds, constraints=cons, options={"ftol": 1e-12, "maxiter": 300})
        if w_polar(*r.x, b, r_up)[0] <= c + 1e-9:
            best = min(best, ratio(r.x))
    return best


N = 6
# tali lompat-satu yang sah (< d_max): 0-2 = 1,20 m dan 2-4 = 1,20 m -> dua segitiga (graf bersiklus)
CHORDS = ((0, 2), (2, 4))


def runs_for(des, edges, tag):
    out = []
    for n in range(N_IC):
        lvl = (0.98 if n == 0 else RNG.uniform(0.3, 0.95)) * P.c_level  # #1 = terburuk (V0 ~ c)
        init = perturb_to_energy(des, edges, lvl, P.d_min, P.d_max, seed=100 + n)
        out.append(run_open_formation(fixed_team_scenario(f"{tag}{n}", des, edges, init, DUR, P), P))
    return out


def main() -> None:
    setup_ieee_style()
    folder = out_dir("05_convergence_lasalle")
    tree_des, tree_e = worst_chain(N), chain_edges(N)
    cyc_des, cyc_e = tree_des.copy(), chain_edges(N) + CHORDS
    b_set = sorted({round(float(np.linalg.norm(cyc_des[i] - cyc_des[j])), 4) for i, j in cyc_e})
    kcs = {bb: edge_budget_constants(bb, P.d_min, P.d_max, P.c_level) for bb in b_set}
    kc = kcs[min(kcs, key=lambda bb: kcs[bb].c_bar_k)]  # edge dengan pelana terendah (paling kritis)
    mu_tab = {}
    for bb in b_set:
        mu_tab[bb] = (grid_mu(bb, P.c_level, P.d_max), hunt_mu(bb, P.c_level, P.d_max))
    mu_g = min(v[0] for v in mu_tab.values())
    mu_h = min(v[1] for v in mu_tab.values())
    mu = min(mu_g, mu_h)
    c_bar = kc.c_bar_k
    tree = runs_for(tree_des, tree_e, "tree")
    cyc = runs_for(cyc_des, cyc_e, "cyc")

    def final(r):
        return (float(r.formation_error[-1]), float(np.max(np.linalg.norm(r.velocities[-1], axis=1))),
                float(np.max(np.linalg.norm(r.omega[-1], axis=1))), float(r.v0[0]))

    rows = []
    ok_all = mu > 0 and c_bar > P.c_level
    for tag, rs in (("pohon (zig-zag)", tree), ("siklus (+ tali 0-2, 2-4)", cyc)):
        for n, r in enumerate(rs):
            e, v, w, v00 = final(r)
            ok = e < 1e-3 and v < 1e-3 and w < 1e-3 and v00 < c_bar
            ok_all &= ok
            rows.append((tag, n + 1, f"{v00:.4f}", f"{r.formation_error[0]:.3f}", f"{e:.2e}", f"{v:.2e}", f"{w:.2e}",
                         "LULUS" if ok else "GAGAL"))

    # --- Gambar
    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    for r in tree:
        axs[0].semilogy(r.t, r.formation_error, color=PALETTE["dark"], lw=0.8)
    for r in cyc:
        axs[0].semilogy(r.t, r.formation_error, "--", color=PALETTE["blue"], lw=0.8)
    axs[0].plot([], [], color=PALETTE["dark"], label="tree")
    axs[0].plot([], [], "--", color=PALETTE["blue"], label="cycle")
    axs[0].set_xlabel("$t$ (s)")
    axs[0].set_ylabel(r"$|e|$ (m)")
    axs[0].legend(loc="lower left")
    # (b) W sepanjang sumbu delta: arah benar (+) dan terbalik (-), pelana c_bar
    s_pos = np.linspace(P.d_min + 1e-3, P.d_max - 1e-3, 400)
    dd = np.array([kc.b, 0, 0])  # edge paling kritis (pelana terendah)
    w_pos = [edge_blf_value_grad(np.array([s, 0, 0]) - dd, dd, P.d_min, P.d_max)[0] for s in s_pos]
    w_neg = [edge_blf_value_grad(np.array([-s, 0, 0]) - dd, dd, P.d_min, P.d_max)[0] for s in s_pos]
    axs[1].plot(s_pos, w_pos, color=PALETTE["dark"], label="correct side")
    axs[1].plot(-s_pos, w_neg, "--", color=PALETTE["dark"], label="flipped side")
    axs[1].axhline(kc.c_bar_k, color=PALETTE["gray"], lw=0.8, ls="-.")
    axs[1].axhline(P.c_level, color=PALETTE["blue"], lw=0.8, ls="--")
    axs[1].text(0, kc.c_bar_k * 1.08, r"$\bar c_k$", ha="center", fontsize=7)
    axs[1].text(0, P.c_level + 0.12, "$c$", ha="center", fontsize=7, color=PALETTE["blue"])
    axs[1].set_ylim(0, 1.2)
    axs[1].legend(loc="upper right", fontsize=6)
    axs[1].set_xlabel(r"relative position along $\delta_k$ (m)")
    axs[1].set_ylabel(r"$\tilde W_k$")
    # (c) rasio e^T grad W / |e|^2 pada sampel lintasan siklus
    ratios = []
    for r in cyc:
        for k in range(0, len(r.t), 20):
            for i, j in cyc_e:
                d_ = cyc_des[i] - cyc_des[j]
                e = r.positions[k, i] - r.positions[k, j] - d_
                e2 = float(e @ e)
                if e2 > 1e-10:
                    _, g = edge_blf_value_grad(e, d_, P.d_min, P.d_max)
                    ratios.append(float(g @ e) / e2)
    axs[2].hist(ratios, bins=40, color=PALETTE["light"], edgecolor=PALETTE["dark"], lw=0.4)
    axs[2].axvline(mu, color=PALETTE["blue"], ls="--", lw=0.9, label=rf"$\mu$ = {mu:.4f}")
    axs[2].set_xlabel(r"$e_k^\top\nabla\tilde W_k/|e_k|^2$")
    axs[2].set_ylabel("samples")
    axs[2].legend(loc="upper right")
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_lasalle")

    r = cyc[0]
    plots = [
        TimePlot([Series(r.formation_error, "$|e|$")], "error (m)", log=True,
                 formula=r"$0=\sum_k e_k^\top\nabla\tilde W_k\geq\mu|e|^2\Rightarrow e\to 0$"),
        TimePlot([Series(np.max(np.linalg.norm(r.velocities, axis=2), axis=1), r"$\mathrm{max}\,|v_i|$"),
                  Series(np.max(np.linalg.norm(r.omega, axis=2), axis=1), r"$\mathrm{max}\,|\omega_i|$", PALETTE["blue"], "--")],
                 "m/s", log=True, formula=r"$\omega\equiv 0\Rightarrow v\equiv 0\Rightarrow q\equiv 0$"),
    ]
    render_animation(r, plots, folder, "anim_cycle_converges")

    write_log(
        folder,
        "05 — S3: konvergensi (LaSalle)",
        [
            f"Dihitung dari parameter desain (c={P.c_level}): level pelana per panjang edge "
            + ", ".join(f"b={bb}: {kcs[bb].c_bar_k:.4f}" for bb in b_set)
            + f" -> min {c_bar:.4f} > c, jadi pelana tak terjangkau.",
            "mu per panjang edge (grid, SLSQP): " + "; ".join(f"b={bb}: ({g:.4f}, {h:.4f})" for bb, (g, h) in mu_tab.items())
            + f" -> mu = {mu:.4f} > 0.",
            f"Rasio minimum pada sampel lintasan siklus = {min(ratios):.4f} (harus >= mu).",
            f"Kriteria lulus: |e(T)|, max|v(T)|, max|omega(T)| < 1e-3 dengan T = {DUR} s.",
        ],
        ["topologi", "#", "V0(t0)", "|e(0)|", "|e(T)|", "max |v(T)|", "max |omega(T)|", "status"],
        rows,
    )
    assert ok_all and min(ratios) >= mu - 1e-9


if __name__ == "__main__":
    main()
