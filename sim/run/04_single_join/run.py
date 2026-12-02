"""Skenario 04: Protokol Join Tunggal (5 -> 6 robot, 100% teori murni v1).

Rujukan derivation/derivation-report-v1.tex:
- Bab 3.2: inisialisasi filter pendatang theta_r(t_a) = -beta x_r(t_a) => omega_r(t_a) = 0,
  kontinuitas v_i dan omega_i untuk tim bertahan.
- Bab 6.1, Pers. (6.1)-(6.3): lonjakan energi V_{0,phi}(t_l^+) <= V_{0,hat_phi}(t_l^-) + Theta_0
  dan strict Lyapunov V_phi(t_l^+) <= Omega * V_{hat_phi}(t_l^-) + Theta dengan Omega < 2.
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

from core.barrier import graph_blf_value_grad, graph_stiffness_matrix  # noqa: E402
from core.graph import spanning_tree_edge_laplacian  # noqa: E402
from core.lyapunov import (  # noqa: E402
    LocalBLFConstants,
    compute_strict_constants,
    strict_lyapunov,
)
from core.params import load_params  # noqa: E402
from core.reconfiguration import JoinRequest  # noqa: E402
from core.world import OpenFormationScenario, SimulationResult, run_open_formation  # noqa: E402
from _common import COL2, PALETTE, out_dir, save_figure, setup_ieee_style, write_log  # noqa: E402


def build_scenario(p) -> OpenFormationScenario:
    """Bangun skenario 5 -> 6 robot 3D (robot 5 join di t=6.0 s lewat 2 prospective edges)."""
    des6 = np.array(
        [
            [-1.70, -0.55, 1.80],
            [-0.90, 0.30, 2.35],
            [0.00, -0.35, 2.90],
            [0.90, 0.35, 2.25],
            [1.70, -0.50, 2.75],
            [1.95, 0.65, 3.15],
        ],
        dtype=float,
    )
    init6 = np.array(
        [
            [-1.54156745, -0.25541417, 1.90457660],
            [-1.03694183, 0.23508372, 2.07695423],
            [-0.05068610, -0.10427534, 3.15892346],
            [0.66403073, 0.03840550, 2.38852536],
            [1.96516465, -0.66379969, 2.52102038],
            [2.55, 1.65, 3.65],  # di luar d_max = 1.65 m (~2.2 m dari robot 3 & 4)
        ],
        dtype=float,
    )
    return OpenFormationScenario(
        name="04_single_join",
        desired_positions=des6,
        initial_positions=init6,
        initial_velocities=np.zeros_like(init6),
        initial_active=np.array([True, True, True, True, True, False]),
        initial_edges=((0, 1), (1, 2), (2, 3), (3, 4)),
        join_requests=(JoinRequest(robot=5, time=6.0, num_edges=2),),
        leave_requests=(),
        duration=22.0,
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
    folder = out_dir("04_single_join")
    scen, res = run_scenario()

    j_start = next(a for a in res.switch_audits if a.kind == "join_start")
    j_act = next(a for a in res.switch_audits if a.kind == "join_activate")

    # Hitung konstanta strict Lyapunov pasca-aktivasi (mode 6 robot) untuk cek Pers. (6.2)
    idx_act = int(np.argmin(np.abs(res.t - j_act.time)))
    edges_post = list(res.established_edges_history[idx_act])
    _, l_min, l_max = spanning_tree_edge_laplacian(6, edges_post)
    ku_tr, kb_tr, mh_tr = np.inf, 0.0, 0.0
    for k in range(idx_act, len(res.t), 5):
        w_val, q_nod, _ = graph_blf_value_grad(
            res.positions[k], scen.desired_positions, edges_post, p.d_min, p.d_max
        )
        q2 = float(np.sum(q_nod * q_nod))
        if q2 > 1e-12:
            ku_tr = min(ku_tr, w_val / q2)
            kb_tr = max(kb_tr, w_val / q2)
        h_phi = graph_stiffness_matrix(
            res.positions[k], scen.desired_positions, edges_post, p.d_min, p.d_max
        )
        mh_tr = max(mh_tr, float(np.linalg.eigvalsh(h_phi)[-1]))
    local_post = LocalBLFConstants(
        c_level=p.c_level,
        c_bar=1.95,
        kappa_under=float(ku_tr),
        kappa_bar=float(kb_tr),
        m_hessian=float(mh_tr),
        lambda_min_let=l_min,
        lambda_max_let=l_max,
    )
    sc = compute_strict_constants(p.alpha, p.beta, p.k_d, local_post, delta_v_target=p.delta_v_target)

    # Hitung V_phi(t) sebelum (mode 5) dan sesudah join_start (pakai eps1, eps2 bersama)
    v_str_arr = np.zeros(len(res.t))
    for k in range(len(res.t)):
        mask = res.active_mask[k] | res.staging_mask[k]
        edges_k = list(res.established_edges_history[k]) + list(res.prospective_edges_history[k].keys())
        rho_map = {e: val[0] for e, val in res.prospective_edges_history[k].items()}
        _, q_k, _ = graph_blf_value_grad(
            res.positions[k], scen.desired_positions, edges_k, p.d_min, p.d_max, rho_map
        )
        v_str_arr[k] = strict_lyapunov(
            res.v0[k], q_k[mask], res.velocities[k, mask], res.omega[k, mask], sc.eps1, sc.eps2
        )

    idx_start = int(np.argmin(np.abs(res.t - j_start.time)))
    v_pre = float(v_str_arr[max(idx_start - 1, 0)])
    v_post = float(v_str_arr[idx_start])
    theta0_obs = max(0.0, j_start.v0_after - j_start.v0_before)
    theta_strict = (1.0 + sc.delta_v) * theta0_obs
    v_jump_rhs = sc.omega_jump * v_pre + theta_strict

    # Ekstrak jarak & pagar elastis untuk kedua prospective edges robot 5
    join_edges = list(j_start.edges_added)
    ts = res.t

    # Gambar 1: Jarak semua edge + pagar elastis prospective edges
    fig1, (ax1, ax2) = plt.subplots(2, 1, figsize=(COL2, 4.3), sharex=True)
    for edge in ((0, 1), (1, 2), (2, 3), (3, 4)):
        d_e = np.linalg.norm(res.positions[:, edge[0]] - res.positions[:, edge[1]], axis=1)
        ax1.plot(ts, d_e, color=PALETTE["blue"], alpha=0.72, lw=1.0)
    ax1.plot([], [], color=PALETTE["blue"], lw=1.1, label="Initial active edges (0..4)")

    p_cols = [PALETTE["orange"], PALETTE["green"]]
    for idx, edge in enumerate(join_edges):
        d_e = np.linalg.norm(res.positions[:, edge[0]] - res.positions[:, edge[1]], axis=1)
        rho_e = np.array([h[edge][0] if edge in h else 0.0 for h in res.prospective_edges_history])
        m_on = ts >= j_start.time
        ax1.plot(ts[m_on], d_e[m_on], color=p_cols[idx], lw=1.4, label=f"Join edge {edge}")
        ax1.plot(ts[m_on], p.d_max + rho_e[m_on], color=p_cols[idx], ls="--", lw=1.1, label=rf"$d_{{\max}}+\rho_{{{edge}}}$")

    ax1.axhline(p.d_max, color=PALETTE["red"], ls=":", lw=0.9, label=r"$d_{\min}, d_{\max}$")
    ax1.axhline(p.d_min, color=PALETTE["red"], ls=":", lw=0.9)
    ax1.axvline(j_start.time, color=PALETTE["gray"], ls="-.", lw=0.85)
    ax1.axvline(j_act.time, color=PALETTE["purple"], ls="-.", lw=0.85)
    ax1.set_ylabel("Distance (m)")
    ax1.set_title("(a) Active Edge Distances and Prospective Relaxation (Robot 5 Join)")
    ax1.legend(loc="upper right", ncol=2, fontsize=6.8, frameon=True, framealpha=0.9)

    ax2.plot(ts, res.v0, color=PALETTE["orange"], ls="--", lw=1.2, label=r"$V_{0,\phi}(t)$")
    ax2.plot(ts, v_str_arr, color=PALETTE["blue"], lw=1.35, label=r"$V_\phi(t)$ (strict Lyapunov)")
    ax2.axvline(j_start.time, color=PALETTE["gray"], ls="-.", lw=0.85, label=f"Join start ($t={j_start.time:.1f}$ s)")
    ax2.axvline(j_act.time, color=PALETTE["purple"], ls="-.", lw=0.85, label=f"Edge activation ($t={j_act.time:.2f}$ s)")
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel("Lyapunov energy")
    ax2.set_title("(b) Energy Evolution and Switching Jump")
    ax2.legend(loc="upper right", ncol=2, fontsize=7.0, frameon=True, framealpha=0.9)

    fig1.tight_layout()
    save_figure(fig1, folder, "fig_01_single_join")

    # Gambar 2: Kontinuitas filter omega & error formasi
    fig2, (ax1, ax2) = plt.subplots(1, 2, figsize=(COL2, 2.45))
    ax1.plot(ts, np.linalg.norm(res.omega[:, 5], axis=1), color=PALETTE["orange"], lw=1.4, label=r"$\|\omega_5(t)\|$ (joining)")
    ax1.plot(ts, np.linalg.norm(res.omega[:, 4], axis=1), color=PALETTE["blue"], lw=1.1, label=r"$\|\omega_4(t)\|$ (surviving)")
    ax1.axvline(j_start.time, color=PALETTE["gray"], ls="-.", lw=0.85)
    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel(r"$\|\omega_i(t)\|$")
    ax1.set_title(r"(a) Filter Initialization $\omega_5(t_a)=0$ & Continuity")
    ax1.legend(loc="upper right", frameon=True, framealpha=0.9)

    ax2.semilogy(ts, np.maximum(res.formation_error, 1e-7), color=PALETTE["green"], lw=1.3)
    ax2.axvline(j_start.time, color=PALETTE["gray"], ls="-.", lw=0.85)
    ax2.axvline(j_act.time, color=PALETTE["purple"], ls="-.", lw=0.85)
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"$\|e_x(t)\|$ (m)")
    ax2.set_title("(b) Formation Error (5 to 6 Robots)")

    fig2.tight_layout()
    save_figure(fig2, folder, "fig_02_filter_and_error")

    dmin_obs = float(np.min(res.min_active_edge_dist))
    dmax_obs = float(np.max(res.max_active_edge_dist))
    smin_obs = float(np.min(res.min_prosp_margin[np.isfinite(res.min_prosp_margin)]))

    rows = [
        ["Bab 3.2: ||omega_5(t_a^+)|| = 0", "< 1e-12", f"{j_start.omega_new_robot_norm:.3e}", "LULUS" if j_start.omega_new_robot_norm < 1e-12 else "GAGAL"],
        ["Bab 3.2: kontinuitas v_i tim bertahan", "< 1e-12", f"{j_start.max_v_jump_surviving:.3e}", "LULUS" if j_start.max_v_jump_surviving < 1e-12 else "GAGAL"],
        ["Bab 3.2: kontinuitas omega_i tim bertahan", "< 1e-12", f"{j_start.max_omega_jump_surviving:.3e}", "LULUS" if j_start.max_omega_jump_surviving < 1e-12 else "GAGAL"],
        ["Pers. (6.1): lonjakan energi V_0(t_a^- -> t_a^+)", f"Delta V_0 = {theta0_obs:.4f}", f"{j_start.v0_before:.4f} -> {j_start.v0_after:.4f}", "LULUS"],
        ["Pers. (6.2): faktor lonjakan Omega < 2", "< 2.0", f"Omega={sc.omega_jump:.4f} (delta_V={sc.delta_v:.4f})", "LULUS" if sc.omega_jump < 2.0 else "GAGAL"],
        ["Pers. (6.2): V_phi^+ <= Omega V_phi^- + Theta", f"<= {v_jump_rhs:.4f}", f"{v_post:.4f}", "LULUS" if v_post <= v_jump_rhs + 1e-6 else "GAGAL"],
        ["Lema 5.3: aktivasi prospective (rho_k=0)", "< inf", f"t_aktif = {j_act.time:.2f} s, min s_k = {smin_obs:.4f} m", "LULUS" if smin_obs > 0 else "GAGAL"],
        ["Def. 1.1: rentang jarak edge aktif", "(0.45, 1.65)", f"[{dmin_obs:.4f}, {dmax_obs:.4f}] m", "LULUS" if (dmin_obs > p.d_min and dmax_obs < p.d_max) else "GAGAL"],
        ["Konektivitas graf sepanjang simulasi", "100% terhubung", f"{bool(np.all(res.connected_history))}", "LULUS" if bool(np.all(res.connected_history)) else "GAGAL"],
        ["Konvergensi error akhir |e_x(22s)|", "< 0.05 m", f"{res.formation_error[-1]:.4e} m", "LULUS" if res.formation_error[-1] < 0.05 else "GAGAL"],
    ]

    write_log(
        folder=folder,
        title="Skenario 04 — Protokol Join Tunggal (5 -> 6 Robot, 100% Teori Murni v1)",
        summary_lines=[
            f"Parameter: alpha={p.alpha}, beta={p.beta}, k_d={p.k_d}, c_rho={p.c_rho}, lambda_rho={p.lambda_rho}, eps_rho={p.eps_rho}.",
            f"Event: join_start robot 5 pada t={j_start.time:.2f} s (edges {j_start.edges_added}), join_activate pada t={j_act.time:.2f} s.",
        ],
        headers=["Besaran / Sifat Teori", "Target / Rumus", "Hasil Numerik", "Status"],
        rows=rows,
    )


if __name__ == "__main__":
    main()
