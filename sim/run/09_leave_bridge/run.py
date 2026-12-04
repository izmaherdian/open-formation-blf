"""09 — Lema 2(c) untuk leave: admisi jembatan + jembatan dari target formasi (kasus terburuk).

Zig-zag 6 robot (rantai 0-1-2-3-4-5, target seragam b = 1,0 m). Tim masih KUSUT (V0(t0) = 0,9c - 2 W_eps, terbesar yang memuat dua jembatan) dan TIGA leave
diminta beruntun hampir bersamaan (t = 0,2 / 0,3 / 0,4 s):
  Leave robot 3 (tengah): jembatan 2-4 = 1,20 m (target dari x^d).
  Leave robot 1 (tengah): jembatan 0-2 = 1,20 m.
  Leave robot 5 (ujung): tanpa jembatan, rantai tinggal memendek.
Admisi jembatan (gerbang anggaran): jembatan baru dipasang bila W_k(jembatan; d_max + rho0) <= W_eps DAN
B + Theta_bridge < c. Selama menunggu, robot yang mau keluar tetap di formasi dan tim terus meredam energi
("didekatkan dulu, baru jembatan"). Celah sesudah leave = bagian desain formasi (slot tetap).
Rumus vs numerik:
  lonjakan saat jembatan dipasang <= n*W_eps (+ kerja pagar <= M_rho*rho0); lonjakan saat robot keluar <= 0;
  tim tetap terhubung, jarak tetap di dinding, V0(t) <= B(t) < c.
Pembanding (hanya di log): skenario sama TANPA admisi jembatan -> jembatan dipasang saat tim kusut.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import MISSION_EDGES, MISSION_TARGETS, energy_plots, params_v2, perturb_to_energy  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.barrier import edge_blf_value_grad  # noqa: E402
from core.reconfiguration import LeaveRequest  # noqa: E402
from core.world import OpenFormationScenario, run_open_formation  # noqa: E402

P = params_v2()
N = 6
V0_TEAM = 0.9 * P.c_level - 2 * P.w_eps  # terburuk yang masih memuat dua jembatan (dioptimalkan)
LEAVES = ((3, 0.2), (1, 0.3), (5, 0.4))
BRIDGES = {3: (2, 4), 1: (0, 2)}
DUR = 20.0


def scenario() -> OpenFormationScenario:
    des = MISSION_TARGETS[:N].copy()
    init = perturb_to_energy(des, MISSION_EDGES, V0_TEAM, P.d_min, P.d_max, seed=6)
    return OpenFormationScenario(
        name="leave", desired_positions=des, initial_positions=init, initial_velocities=np.zeros_like(init),
        initial_active=np.ones(N, dtype=bool), initial_edges=MISSION_EDGES, join_requests=(),
        leave_requests=tuple(LeaveRequest(r, t) for r, t in LEAVES), duration=DUR, dt=P.dt,
        d_min=P.d_min, d_max=P.d_max)


def bridge_energy(r, edge) -> np.ndarray:
    """Energi calon jembatan W_k(e; d_max + rho0(t)) bila dipasang pada saat t (rho0 dari jarak saat itu)."""
    i, j = edge
    dd = r.desired_positions[i] - r.desired_positions[j] if hasattr(r, "desired_positions") else None
    dd = MISSION_TARGETS[i] - MISSION_TARGETS[j] if dd is None else dd
    out = np.full(len(r.t), np.nan)
    for k in range(len(r.t)):
        delta = r.positions[k, i] - r.positions[k, j]
        d = float(np.linalg.norm(delta))
        if not (P.d_min < d):
            continue
        rho0 = max(0.0, d - P.d_max + P.eps_rho)
        out[k] = edge_blf_value_grad(delta - dd, dd, P.d_min, P.d_max + rho0)[0]
    return out


def main() -> None:
    setup_ieee_style()
    folder = out_dir("09_leave_bridge")
    r = run_open_formation(scenario(), P)
    r_bad = run_open_formation(scenario(), P, budget_gate=False)

    def table(res):
        rows, ok_all = [], True
        for ev in res.budget_events:
            k = int(np.searchsorted(res.t, ev.time))
            edges = res.established_edges_history[min(k + 1, len(res.t) - 1)]
            prosp = res.prospective_edges_history[min(k + 1, len(res.t) - 1)]
            if ev.kind == "bridge_start":
                bound = ev.theta_bound + ev.fence_term
                rule = "<= n*W_eps (+ M_rho*rho0)"
            elif ev.kind == "leave_complete":
                bound, rule = 0.0, "<= 0"
            elif ev.kind == "leave_wait":
                bound, rule = 0.0, "ditunda (belum muat)"
            else:
                continue
            ok = bool(ev.assumption_ok)
            ok_all &= ok
            rows.append((f"{ev.time:.2f}", ev.kind, ev.robot, str(sorted(edges)),
                         str({e: round(v[0], 4) for e, v in prosp.items()}), f"{ev.jump_actual:+.2e}", rule,
                         f"{bound:.4f}", "LULUS" if ok else "GAGAL"))
        return rows, ok_all

    rows, ok_ev = table(r)
    rows_bad, ok_bad = table(r_bad)
    conn = bool(np.all(r.connected_history))
    inside = bool(np.nanmin(r.min_active_edge_dist) > P.d_min and np.nanmax(r.max_active_edge_dist) < P.d_max)
    below = bool(np.all(r.v0 <= r.budget + 1e-12)) and r.budget[-1] < P.c_level
    waited = [ev for ev in r.budget_events if ev.kind == "leave_wait"]
    starts = {ev.robot: ev.time for ev in r.budget_events if ev.kind == "bridge_start"}
    ok_all = ok_ev and conn and inside and below and len(waited) >= 1

    w_br = {rb: bridge_energy(r, e) for rb, e in BRIDGES.items()}

    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    for (rb, w), ls in zip(w_br.items(), ("-", "--")):
        t_req = dict(LEAVES)[rb]
        m = (r.t >= t_req) & (r.t <= starts.get(rb, r.t[-1]))
        e = BRIDGES[rb]
        axs[0].semilogy(r.t[m], w[m], ls, color=PALETTE["dark"], label=f"bridge {e[0]}-{e[1]}")
    axs[0].axhline(P.w_eps, color=PALETTE["blue"], ls="--", lw=0.9, label=r"$\bar W_\epsilon$")
    axs[0].set_ylabel(r"bridge $\tilde W_k$ (waiting)")
    axs[0].legend(loc="upper right", fontsize=6)
    axs[1].semilogy(r.t, r.v0, color=PALETTE["dark"], label="$V_0$")
    axs[1].semilogy(r.t, r.budget, "--", color=PALETTE["blue"], label="$B(t)$")
    axs[1].axhline(P.c_level, color=PALETTE["red"], ls=":", lw=0.9, label="$c$")
    axs[1].set_ylabel("energy")
    axs[1].legend(loc="lower left", fontsize=6)
    axs[2].plot(r.t, r.min_active_edge_dist, color=PALETTE["dark"], label=r"$\min d_k$")
    axs[2].plot(r.t, r.max_active_edge_dist, "--", color=PALETTE["dark"], label=r"$\max d_k$")
    for d in (P.d_min, P.d_max):
        axs[2].axhline(d, color=PALETTE["red"], ls=":", lw=0.9)
    axs[2].set_ylabel("distance (m)")
    axs[2].legend(loc="center right", fontsize=6)
    for ax in axs:
        for ev in r.budget_events:
            if ev.kind in ("bridge_start", "leave_complete"):
                ax.axvline(ev.time, color=PALETTE["light"], lw=0.5, zorder=0)
    for ax, lab in zip(axs, "abc"):
        ax.set_xlabel("$t$ (s)")
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_leave_worst")

    w_wait = np.where(r.t <= starts.get(3, r.t[-1]), w_br[3], np.nan)
    plots = [
        TimePlot([Series(w_wait, r"bridge 2-4 $\tilde W_k$")], "energy", log=True,
                 hlines=((P.w_eps, r"$\bar W_\epsilon$"),),
                 formula=r"bridge if $\tilde W_k\leq\bar W_\epsilon$ and $B+\Theta\leq c$, else wait"),
        energy_plots(r, P.c_level)[0],
    ]
    render_animation(r, plots, folder, "anim_leave_worst")

    write_log(
        folder,
        "09 — Lema 2(c): leave dengan admisi jembatan (kasus terburuk)",
        [
            f"Parameter desain: W_eps={P.w_eps}, eps_rho={P.eps_rho}, c={P.c_level}. Tim kusut V0(t0)={V0_TEAM:.4f} (= 0,9c - 2 W_eps); "
            f"leave beruntun {LEAVES} (robot, t).",
            f"Manajer menunda jembatan robot 3 dari t=0,20 s sampai t={starts.get(3, float('nan')):.2f} s "
            f"(menunggu W_k jembatan 2-4 <= W_eps dan tagihan muat).",
            f"Tim selalu terhubung: {conn}; jarak selalu di (d_min, d_max): {inside}; V0(t) <= B(t) < c: {below}; "
            f"B akhir = {r.budget[-1]:.4f}. STATUS: {'LULUS' if ok_all else 'GAGAL'}.",
            f"Pembanding TANPA admisi jembatan (skenario sama): B akhir = {r_bad.budget[-1]:.4f} "
            f"({'> c, jaminan keselamatan HILANG' if r_bad.budget[-1] >= P.c_level else '< c'}); "
            f"asumsi lonjakan terpenuhi: {ok_bad}. Jarak sim [{np.nanmin(r_bad.min_active_edge_dist):.3f}, "
            f"{np.nanmax(r_bad.max_active_edge_dist):.3f}] m (kebetulan aman, tetapi tidak terjamin).",
        ],
        ["t (s)", "event", "robot", "edge aktif setelahnya", "edge prospektif (rho)", "lonjakan V0", "rumus",
         "batas", "status"],
        rows,
        extra_sections=[("Pembanding tanpa admisi jembatan",
                         ["t (s)", "event", "robot", "edge aktif setelahnya", "edge prospektif (rho)", "lonjakan V0",
                          "rumus", "batas", "status"], rows_bad)],
    )
    assert ok_all


if __name__ == "__main__":
    main()
