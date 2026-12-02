"""Skenario 05: Protokol Leave Make-Before-Break (5 -> 4 robot, 100% teori murni v1).

Rujukan derivation/derivation-report-v1.tex:
- Bab 3.2: robot 2 (articulation vertex) ditahan sementara jembatan (1,3) dibangun via
  Hukum kontrol 3.1 (bebas kecepatan); saat rho_{(1,3)}=0, jembatan diaktifkan & robot 2 dilepas serentak.
- Akibat 6.1: karena seluruh edge bertahan mempertahankan target relatifnya (minimal rigid translation),
  energi mekanik tidak pernah naik saat pelepasan (V_{0,phi}(t_l^+) <= V_{0,hat_phi}(t_l^-), Theta_0 = 0).
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

SIM_ROOT = Path(__file__).resolve().parents[2]
RUN_ROOT = Path(__file__).resolve().parents[1]
for _p in (str(SIM_ROOT), str(RUN_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from core.graph import spanning_tree_edge_laplacian  # noqa: E402
from core.params import load_params  # noqa: E402
from core.reconfiguration import LeaveRequest  # noqa: E402
from core.world import OpenFormationScenario, SimulationResult, run_open_formation  # noqa: E402
from _common import COL2, PALETTE, out_dir, save_figure, setup_ieee_style, write_log  # noqa: E402


def build_scenario(p) -> OpenFormationScenario:
    """Bangun skenario 5 -> 4 robot (robot 2 = articulation vertex keluar pada t=7.0 s)."""
    des5 = np.array(
        [
            [-1.70, -0.55, 1.80],
            [-0.90, 0.30, 2.35],
            [0.00, -0.35, 2.90],
            [0.90, 0.35, 2.25],
            [1.70, -0.50, 2.75],
        ],
        dtype=float,
    )
    init5 = np.array(
        [
            [-1.54156745, -0.25541417, 1.90457660],
            [-1.03694183, 0.23508372, 2.07695423],
            [-0.05068610, -0.10427534, 3.15892346],
            [0.66403073, 0.03840550, 2.38852536],
            [1.96516465, -0.66379969, 2.52102038],
        ],
        dtype=float,
    )
    return OpenFormationScenario(
        name="05_single_leave_bridge",
        desired_positions=des5,
        initial_positions=init5,
        initial_velocities=np.zeros_like(init5),
        initial_active=np.array([True, True, True, True, True]),
        initial_edges=((0, 1), (1, 2), (2, 3), (3, 4)),
        join_requests=(),
        leave_requests=(LeaveRequest(robot=2, time=7.0, target_desired_positions=None),),
        duration=26.0,
        dt=p.dt,
        d_min=p.d_min,
        d_max=p.d_max,
    )


def run_scenario() -> tuple[OpenFormationScenario, SimulationResult]:
    p = load_params()
    scen = build_scenario(p)
    res = run_open_formation(scen, p, non_edge_collision=False, asymmetric_join_staging=False)
    return scen, res


def main() -> None:
    setup_ieee_style()
    p = load_params()
    folder = out_dir("05_single_leave_bridge")
    _, res = run_scenario()

    br_start = next(a for a in res.switch_audits if a.kind == "bridge_start")
    lv_done = next(a for a in res.switch_audits if a.kind == "leave_complete")
    bridge_edge = br_start.edges_added[0]
    ts = res.t

    # Hitung lambda_min(L_{e,t}) sebelum dan sesudah leave (pada 4 simpul aktif {0,1,3,4})
    _, lmin_pre, _ = spanning_tree_edge_laplacian(5, ((0, 1), (1, 2), (2, 3), (3, 4)))
    idx_post = int(np.argmin(np.abs(ts - lv_done.time)))
    active_post = np.flatnonzero(res.active_mask[idx_post]).tolist()
    remap = {old: new for new, old in enumerate(active_post)}
    edges_post_remap = [(remap[i], remap[j]) for i, j in res.established_edges_history[idx_post]]
    _, lmin_post, _ = spanning_tree_edge_laplacian(len(active_post), edges_post_remap)

    # Gambar 1: Jarak jembatan (1,3) + pagar elastis & profil energi V_0 (verifikasi Akibat 6.1)
    fig1, (ax1, ax2) = plt.subplots(2, 1, figsize=(COL2, 4.3), sharex=True)
    for edge in ((0, 1), (3, 4)):
        d_e = np.linalg.norm(res.positions[:, edge[0]] - res.positions[:, edge[1]], axis=1)
        ax1.plot(ts, d_e, color=PALETTE["blue"], lw=1.05, alpha=0.8)
    ax1.plot([], [], color=PALETTE["blue"], lw=1.1, label="Surviving edges (0,1), (3,4)")

    m_pre = ts <= lv_done.time
    for edge in ((1, 2), (2, 3)):
        d_e = np.linalg.norm(res.positions[:, edge[0]] - res.positions[:, edge[1]], axis=1)
        ax1.plot(ts[m_pre], d_e[m_pre], color=PALETTE["red"], ls=":", lw=1.1, alpha=0.8)
    ax1.plot([], [], color=PALETTE["red"], ls=":", lw=1.1, label="Departing robot 2 edges (released)")

    d_br = np.linalg.norm(res.positions[:, bridge_edge[0]] - res.positions[:, bridge_edge[1]], axis=1)
    rho_br = np.array([h[bridge_edge][0] if bridge_edge in h else 0.0 for h in res.prospective_edges_history])
    m_br = ts >= br_start.time
    ax1.plot(ts[m_br], d_br[m_br], color=PALETTE["green"], lw=1.5, label=f"Bridge {bridge_edge}")
    ax1.plot(ts[m_br], p.d_max + rho_br[m_br], color=PALETTE["orange"], ls="--", lw=1.2, label=rf"$d_{{\max}}+\rho_{{{bridge_edge}}}$")
    ax1.axhline(p.d_max, color=PALETTE["gray"], ls="--", lw=0.85, label=r"$d_{\min}, d_{\max}$")
    ax1.axhline(p.d_min, color=PALETTE["gray"], ls="--", lw=0.85)
    ax1.axvline(br_start.time, color=PALETTE["orange"], ls="-.", lw=0.85)
    ax1.axvline(lv_done.time, color=PALETTE["purple"], ls="-.", lw=0.85)
    ax1.set_ylabel("Distance (m)")
    ax1.set_title("(a) Make-Before-Break: Bridge (1,3) Activated Prior to Robot 2 Departure")
    ax1.legend(loc="upper right", ncol=2, fontsize=6.8, frameon=True, framealpha=0.9)

    ax2.plot(ts, res.v0, color=PALETTE["blue"], lw=1.35, label=r"$V_{0,\phi}(t)$ (mechanical + filter energy)")
    ax2.axvline(br_start.time, color=PALETTE["orange"], ls="-.", lw=0.85, label=f"Bridge start ($t={br_start.time:.1f}$ s)")
    ax2.axvline(lv_done.time, color=PALETTE["purple"], ls="-.", lw=0.85, label=f"Robot 2 leaves ($t={lv_done.time:.2f}$ s)")
    ax2.annotate(
        rf"Corollary 1: $\Delta V_0 = {lv_done.v0_after - lv_done.v0_before:.4f} \leq 0$",
        xy=(lv_done.time, lv_done.v0_after),
        xytext=(lv_done.time + 1.2, max(lv_done.v0_before + 0.12, 0.25)),
        arrowprops={"arrowstyle": "->", "lw": 0.75},
        fontsize=7.5,
    )
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"Energy $V_{0,\phi}(t)$")
    ax2.set_title(r"(b) Verification of Corollary 1: $V_{0,\phi}(t_l^+) \leq V_{0,\hat{\phi}}(t_l^-)$")
    ax2.legend(loc="upper right", frameon=True, framealpha=0.9)

    fig1.tight_layout()
    save_figure(fig1, folder, "fig_01_leave_make_before_break")

    # Gambar 2: Error formasi & status konektivitas
    fig2, (ax1, ax2) = plt.subplots(1, 2, figsize=(COL2, 2.35))
    ax1.semilogy(ts, np.maximum(res.formation_error, 1e-7), color=PALETTE["blue"], lw=1.3)
    ax1.axvline(br_start.time, color=PALETTE["orange"], ls="-.", lw=0.85)
    ax1.axvline(lv_done.time, color=PALETTE["purple"], ls="-.", lw=0.85)
    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel(r"$\|e_x(t)\|$ (m)")
    ax1.set_title(r"(a) Formation Error ($5 \to 4$ Robots)")

    n_active_t = np.sum(res.active_mask, axis=1)
    ax2.step(ts, n_active_t, where="post", color=PALETTE["green"], lw=1.5, label="Active robot count")
    ax2.set_ylim(0, 6)
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel("Active robots")
    ax2.set_title(rf"(b) 100% Connectivity Preserved ($\lambda_{{\min}}={lmin_post:.3f}$)")
    ax2.legend(loc="lower left", frameon=True, framealpha=0.9)

    fig2.tight_layout()
    save_figure(fig2, folder, "fig_02_connectivity_and_error")

    dmin_obs = float(np.min(res.min_active_edge_dist))
    dmax_obs = float(np.max(res.max_active_edge_dist))
    dv0_leave = lv_done.v0_after - lv_done.v0_before

    rows = [
        ["Bab 3.2: jembatan otomatis terpasang", "edge (1, 3)", f"{br_start.edges_added} (t={br_start.time:.1f} s)", "LULUS" if (1, 3) in br_start.edges_added else "GAGAL"],
        ["Bab 3.2: aktivasi jembatan + lepas serentak", "rho_(1,3) = 0", f"t={lv_done.time:.2f} s, lepas {lv_done.edges_removed}", "LULUS" if lv_done.connected_after else "GAGAL"],
        ["Konektivitas graf sepanjang simulasi", "100% terhubung", f"{bool(np.all(res.connected_history))} (l_min: {lmin_pre:.3f} -> {lmin_post:.3f})", "LULUS" if bool(np.all(res.connected_history)) and lmin_post > 0 else "GAGAL"],
        ["Akibat 6.1: V_{0,phi}^+ <= V_{0,hat_phi}^-", "<= 0 (Theta_0=0)", f"{lv_done.v0_before:.5f} -> {lv_done.v0_after:.5f} (Delta={dv0_leave:+.5f})", "LULUS" if dv0_leave <= 1e-9 else "GAGAL"],
        ["Kontinuitas v_i & omega_i tim bertahan", "< 1e-12", f"dv={lv_done.max_v_jump_surviving:.2e}, dom={lv_done.max_omega_jump_surviving:.2e}", "LULUS" if (lv_done.max_v_jump_surviving < 1e-12 and lv_done.max_omega_jump_surviving < 1e-12) else "GAGAL"],
        ["Def. 1.1: rentang jarak edge aktif", "(0.45, 1.65)", f"[{dmin_obs:.4f}, {dmax_obs:.4f}] m", "LULUS" if (dmin_obs > p.d_min and dmax_obs < p.d_max) else "GAGAL"],
        ["Konvergensi error akhir |e_x(26s)|", "< 0.05 m", f"{res.formation_error[-1]:.4e} m", "LULUS" if res.formation_error[-1] < 0.05 else "GAGAL"],
    ]

    write_log(
        folder=folder,
        title="Skenario 05 — Protokol Leave Make-Before-Break & Akibat 6.1 (5 -> 4 Robot)",
        summary_lines=[
            f"Parameter: alpha={p.alpha}, beta={p.beta}, k_d={p.k_d}, c_rho={p.c_rho}, lambda_rho={p.lambda_rho}, eps_rho={p.eps_rho}.",
            f"Event: bridge_start {br_start.edges_added} pada t={br_start.time:.2f} s, leave_complete robot 2 pada t={lv_done.time:.2f} s.",
        ],
        headers=["Besaran / Sifat Teori", "Target / Rumus", "Hasil Numerik", "Status"],
        rows=rows,
    )


if __name__ == "__main__":
    main()
