"""11 — Dwell time & Remark 1: event rapat dan event tak berhingga (HASIL UTAMA, dengan kasus jelek).

Bagian A (simulasi): misi terburuk 10 dengan jarak antar-leave Delta in {8; 2; 0,5; 0,1; 0} s (0 = serentak).
  Anggaran aditif B = V0(t0) + sum Theta_l TIDAK bergantung pada Delta, dan V0(t) <= B < c untuk semua Delta
  -> tidak perlu dwell time.
Bagian B (pembukuan, kasus jelek): rantai event yang sama dibukukan multiplikatif ala TDADT
  (B_l = Omega*B_{l-1} + Theta_l, Omega = 2, tanpa menunggu) -> melewati c setelah beberapa event.
Bagian C (Remark 1, kasus jelek + perbaikan): event periodik tanpa henti.
  Tanpa menunggu: B naik linear, melewati c setelah N_max event.
  Token bucket: manajer menunda event bila B + Theta > c, menunggu waktu paruh TERBUKTI tau_1/2
  (dari konstanta rigor), lalu B <- B/2. Dibandingkan dengan waktu paruh terbukti KTH.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import LONG, SHORT, chain_edges, energy_plots, mission_scenario, params_v2, worst_chain  # noqa: E402
from _anim import render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.graph import spanning_tree_edge_laplacian  # noqa: E402
from core.lyapunov import drain_time, estimate_edge_local_constants, estimate_graph_local_constants  # noqa: E402
from core.world import run_open_formation  # noqa: E402

P = params_v2()
DELTAS = (8.0, 2.0, 0.5, 0.1, 0.0)  # 0,0 = tiga leave diminta serentak (terburuk)
OMEGA_MULT = 2.0
KTH_K1, KTH_K3 = 0.30, 1.25  # gain KTH (kode asli, constrained_omrs)
T_PERIOD = 2.0  # periode event tanpa henti (Bagian C)
N_INF = 40


def main() -> None:
    setup_ieee_style()
    folder = out_dir("11_dense_events")

    # ---------------- Bagian A: simulasi event rapat
    sims = {}
    rows_a = []
    ok_a = True
    for dl in DELTAS:
        lt = (26.0, 26.0 + dl, 26.0 + 2 * dl)
        r = run_open_formation(mission_scenario(P, duration=26.0 + 2 * dl + 14.0, leave_times=lt), P)
        sims[dl] = r
        ok = bool(np.all(r.v0 <= r.budget + 1e-12) and r.budget[-1] < P.c_level
                  and np.nanmin(r.min_active_edge_dist) > P.d_min and np.nanmax(r.max_active_edge_dist) < P.d_max)
        ok_a &= ok
        rows_a.append((f"{dl:.1f}", f"{np.max(r.v0):.5f}", f"{r.budget[-1]:.5f}", f"{np.nanmin(r.min_active_edge_dist):.3f}",
                       f"{np.nanmax(r.max_active_edge_dist):.3f}", f"{np.max(r.max_speed):.3f}", "LULUS" if ok else "GAGAL"))

    # ---------------- Bagian B: pembukuan aditif vs multiplikatif (event dari simulasi Delta=0, terburuk)
    r = sims[0.0]
    thetas = [ev.theta_bound + (ev.fence_term if np.isfinite(ev.fence_term) else 0.0)
              for ev in r.budget_events if ev.theta_bound > 0 or ev.fence_term > 0]
    add, mult = [float(r.v0[0])], [float(r.v0[0])]
    for th in thetas:
        add.append(add[-1] + th)
        mult.append(OMEGA_MULT * mult[-1] + th)
    n_cross = next((i for i, b in enumerate(mult) if b >= P.c_level), None)

    # ---------------- Bagian C: event tanpa henti + token bucket (Remark 1)
    des = worst_chain(6)
    edges = chain_edges(6)
    local = estimate_graph_local_constants(des, edges, P.d_min, P.d_max, P.c_level)
    tau_half, eps2, dv, om, gam = drain_time(P.alpha, P.beta, P.k_d, local, fraction=0.5)
    tau_dwell_mult = np.log(OMEGA_MULT) / gam  # dwell time yang dibutuhkan pembukuan multiplikatif
    _, lmin_le, _ = spanning_tree_edge_laplacian(6, edges)
    # konstanta edge terburuk di antara sisi pendek & panjang formasi
    kb_edge = max(estimate_edge_local_constants(np.array([bb, 0, 0]), P.d_min, P.d_max, P.c_level)[2]
               for bb in (SHORT, LONG))
    gam_kth = min(KTH_K1 * lmin_le / kb_edge, 2.0 * KTH_K3)
    tau_half_kth = np.log(2.0) / gam_kth
    th_bar = 1 * P.w_eps + 0.5 * P.v_join ** 2
    b0 = 0.008
    n_max = int(np.floor((P.c_level - b0) / th_bar))
    # tanpa menunggu
    t_nw = np.arange(N_INF + 1) * T_PERIOD
    b_nw = b0 + np.arange(N_INF + 1) * th_bar
    # token bucket: event hanya jika B + Theta <= c; kalau tidak, tunggu tau_1/2 lalu B <- B/2
    t_tb, b_tb, t_now, b_now, n_done, waits = [0.0], [b0], 0.0, b0, 0, 0
    while n_done < N_INF:
        if b_now + th_bar <= P.c_level:
            t_now += T_PERIOD
            b_now += th_bar
            n_done += 1
        else:
            t_now += tau_half
            b_now *= 0.5
            waits += 1
        t_tb.append(t_now)
        b_tb.append(b_now)
    t_tb, b_tb = np.array(t_tb), np.array(b_tb)

    # ---------------- Gambar
    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    xi = np.arange(len(DELTAS))
    axs[0].plot(xi, [sims[d].budget[-1] for d in DELTAS], "o-", color=PALETTE["dark"], ms=3, mfc="white",
                label="final $B$")
    axs[0].plot(xi, [np.max(sims[d].v0) for d in DELTAS], "s--", color=PALETTE["blue"], ms=3,
                label=r"$\mathrm{max}_t V_0$")
    axs[0].set_xticks(xi, [f"{d:g}" for d in DELTAS])
    axs[0].axhline(P.c_level, color=PALETTE["red"], ls=":", lw=0.9, label="$c$")
    axs[0].set_ylim(0, 0.06)
    axs[0].set_xlabel(r"event spacing $\Delta$ (s)")
    axs[0].set_ylabel("energy")
    axs[0].legend(loc="center right", fontsize=6)
    idx = np.arange(len(add))
    axs[1].semilogy(idx, add, "o-", color=PALETTE["dark"], ms=3, mfc="white", label="additive (v2)")
    axs[1].semilogy(idx, mult, "s--", color=PALETTE["gray"], ms=3, label=r"$\times 2$ per event, no wait")
    axs[1].axhline(P.c_level, color=PALETTE["red"], ls=":", lw=0.9)
    axs[1].set_xlabel("event index $l$")
    axs[1].set_ylabel("bound $B_l$")
    axs[1].legend(loc="upper left", fontsize=6)
    axs[2].plot(t_nw, b_nw, "--", color=PALETTE["gray"], label="no waiting")
    axs[2].step(t_tb, b_tb, where="post", color=PALETTE["dark"], label="token bucket")
    axs[2].axhline(P.c_level, color=PALETTE["red"], ls=":", lw=0.9)
    axs[2].set_xlim(0, t_tb[-1])
    axs[2].set_ylim(0, 0.12)
    axs[2].set_xlabel("$t$ (s)")
    axs[2].set_ylabel("bound $B(t)$")
    axs[2].legend(loc="upper right", fontsize=6)
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_dense_events")

    render_animation(sims[0.0], energy_plots(sims[0.0], P.c_level), folder, "anim_dense_events", max_frames=150)

    write_log(
        folder,
        "11 — Dwell time & Remark 1: event rapat dan tanpa henti",
        [
            f"A. Misi 10 dengan jarak antar-leave Delta; gain ({P.alpha},{P.beta},{P.k_d}), c={P.c_level}.",
            f"B. Pembukuan multiplikatif (Omega={OMEGA_MULT}, tanpa menunggu) melewati c pada event ke-{n_cross} "
            f"(B={mult[n_cross]:.4f}); aditif v2 berakhir di B={add[-1]:.5f} < c. Untuk Omega=2 dibutuhkan dwell "
            f"tau >= ln(2)/gamma = {tau_dwell_mult:.1f} s per event.",
            f"C. Konstanta rigor zig-zag 6 robot (dihitung dari parameter desain): kappa_under={local.kappa_under:.4f}, "
            f"kappa_bar={local.kappa_bar:.3f}, M_H={local.m_hessian:.2f}; eps2={eps2:.3e}, delta_V={dv:.4f}, "
            f"Omega={om:.4f}, gamma={gam:.3e} 1/s.",
            f"C. Waktu paruh TERBUKTI: kita {tau_half:.1f} s vs KTH {tau_half_kth:.2f} s (k1={KTH_K1}, k3={KTH_K3}). "
            f"Catatan jujur: teori kita jauh lebih konservatif untuk event tanpa henti.",
            f"C. Event periodik Theta={th_bar:.5f} tiap {T_PERIOD} s: tanpa menunggu melewati c setelah {n_max + 1} event; "
            f"token bucket menyelesaikan {N_INF} event dalam {t_tb[-1]:.0f} s dengan {waits} kali menunggu, B <= c selalu.",
        ],
        ["Delta (s)", "max V0", "B akhir", "min d", "max d", "max |v|", "status"],
        rows_a,
        extra_sections=[("Anggaran per event (Delta = 0 s, serentak)", ["l", "Theta_l", "B aditif", "B x2 tanpa tunggu"],
                         [(i + 1, f"{th:.5f}", f"{add[i + 1]:.5f}", f"{mult[i + 1]:.5f}") for i, th in enumerate(thetas)])],
    )
    assert ok_a and n_cross is not None and np.all(b_tb <= P.c_level + 1e-12)


if __name__ == "__main__":
    main()
