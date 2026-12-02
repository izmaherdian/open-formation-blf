"""Skenario 02: Strict Lyapunov Function & Peluruhan Eksponensial pada Tim Tetap 5 Robot 3D.

Rujukan derivation/derivation-report-v1.tex:
- Bab 4.1, Pers. (4.1)-(4.3): edge-Laplacian L_{e,t} > 0, q = (E_t kron I_3) grad W_bar_t
- Lema 4.1, Pers. (4.4)-(4.6): batas lokal kappa_under, kappa_bar, M_H pada Omega_{c,phi}
- Bab 5.1, Lema 5.1, Pers. (5.1)-(5.2): (1 - delta_V) V_0 <= V_phi <= (1 + delta_V) V_0
- Bab 5.2, Lema 5.2, Pers. (5.3)-(5.4): dV_phi/dt <= -gamma_phi V_phi, V_phi(t) <= V_phi(0) e^{-gamma_phi t}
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
from core.controller import PassiveVelocityFreeController  # noqa: E402
from core.graph import spanning_tree_decomposition, spanning_tree_edge_laplacian  # noqa: E402
from core.lyapunov import (  # noqa: E402
    LocalBLFConstants,
    compute_strict_constants,
    estimate_graph_local_constants,
    mechanical_energy,
    strict_lyapunov,
)
from core.params import load_params  # noqa: E402
from core.plant import rk4_step  # noqa: E402
from _common import COL2, PALETTE, out_dir, save_figure, setup_ieee_style, write_log  # noqa: E402


# Konfigurasi 5 robot awal rantai 3D (verified dari KTH scenario.py _default_3d_data)
DESIRED_5 = np.array(
    [
        [-1.70, -0.55, 1.80],
        [-0.90, 0.30, 2.35],
        [0.00, -0.35, 2.90],
        [0.90, 0.35, 2.25],
        [1.70, -0.50, 2.75],
    ],
    dtype=float,
)
INITIAL_5 = np.array(
    [
        [-1.54156745, -0.25541417, 1.90457660],
        [-1.03694183, 0.23508372, 2.07695423],
        [-0.05068610, -0.10427534, 3.15892346],
        [0.66403073, 0.03840550, 2.38852536],
        [1.96516465, -0.66379969, 2.52102038],
    ],
    dtype=float,
)
EDGES_5 = [(0, 1), (1, 2), (2, 3), (3, 4)]


def run_chain_sim(
    alpha: float,
    beta: float,
    k_d: float,
    d_min: float,
    d_max: float,
    duration: float,
    dt: float,
) -> dict[str, np.ndarray]:
    """Jalankan simulasi tim tetap 5 robot 3D dengan RK4."""
    n, dim = INITIAL_5.shape
    ctrl = PassiveVelocityFreeController(alpha, beta, k_d, d_min, d_max)
    vel0 = np.zeros((n, dim))
    th0 = ctrl.init_filter_state(INITIAL_5)
    y = np.concatenate([INITIAL_5.reshape(-1), vel0.reshape(-1), th0.reshape(-1)])

    n_steps = int(round(duration / dt))
    ts = np.linspace(0.0, duration, n_steps + 1)
    xs = np.zeros((n_steps + 1, n, dim))
    vs = np.zeros((n_steps + 1, n, dim))
    ths = np.zeros((n_steps + 1, n, dim))
    us = np.zeros((n_steps + 1, n, dim))

    m = n * dim

    def unpack(vec: np.ndarray):
        return vec[:m].reshape(n, dim), vec[m : 2 * m].reshape(n, dim), vec[2 * m :].reshape(n, dim)

    def rhs(_t: float, vec: np.ndarray) -> np.ndarray:
        pos, vel, th = unpack(vec)
        u, th_dot, _, _, _ = ctrl.compute(pos, th, DESIRED_5, EDGES_5)
        return np.concatenate([vel.reshape(-1), u.reshape(-1), th_dot.reshape(-1)])

    xs[0], vs[0], ths[0] = INITIAL_5, vel0, th0
    us[0] = ctrl.compute(INITIAL_5, th0, DESIRED_5, EDGES_5)[0]
    for k in range(n_steps):
        y = rk4_step(rhs, ts[k], y, dt)
        xs[k + 1], vs[k + 1], ths[k + 1] = unpack(y)
        us[k + 1] = ctrl.compute(xs[k + 1], ths[k + 1], DESIRED_5, EDGES_5)[0]

    dists = np.zeros((n_steps + 1, len(EDGES_5)))
    e_total = np.zeros(n_steps + 1)
    for idx, (i, j) in enumerate(EDGES_5):
        delta = xs[:, i] - xs[:, j]
        dists[:, idx] = np.linalg.norm(delta, axis=1)
        e_edge = delta - (DESIRED_5[i] - DESIRED_5[j])
        e_total += np.sum(e_edge * e_edge, axis=1)
    e_total = np.sqrt(e_total)

    u_max_per_t = np.max(np.linalg.norm(us, axis=2), axis=1)
    return {
        "t": ts,
        "x": xs,
        "v": vs,
        "th": ths,
        "u": us,
        "dists": dists,
        "e_norm": e_total,
        "u_max_t": u_max_per_t,
    }


def main() -> None:
    setup_ieee_style()
    p = load_params()
    folder = out_dir("02_fixed_team_lyapunov")

    duration = 22.0
    sim = run_chain_sim(p.alpha, p.beta, p.k_d, p.d_min, p.d_max, duration, p.dt)
    ts = sim["t"]

    # Verifikasi edge-Laplacian Bab 4.1
    e_t, _, _, tree_idx, _ = spanning_tree_decomposition(5, EDGES_5)
    _, l_min, l_max = spanning_tree_edge_laplacian(5, EDGES_5)
    w0, q0, edge_grads0 = graph_blf_value_grad(INITIAL_5, DESIRED_5, EDGES_5, p.d_min, p.d_max)
    err_q_ident = float(np.linalg.norm(q0 - e_t @ edge_grads0[tree_idx]))

    # Konstanta lokal Lema 4.1 & strict Lyapunov Lema 5.1-5.2:
    # (1) Batas global worst-case pada seluruh Omega_{c} (konservatif di dekat dinding logaritmik)
    c_use = max(p.c_level, 1.15 * w0)
    local_global = estimate_graph_local_constants(DESIRED_5, EDGES_5, p.d_min, p.d_max, c_use, sim["x"][::10])
    sc_global = compute_strict_constants(p.alpha, p.beta, p.k_d, local_global, delta_v_target=p.delta_v_target)

    # (2) Batas kompak aktual pada selubung lintasan yang dilalui (sah untuk Lema 4.1-5.2)
    ku_tr, kb_tr, mh_tr = np.inf, 0.0, 0.0
    for k in range(len(ts)):
        w_val, q_nod, _ = graph_blf_value_grad(sim["x"][k], DESIRED_5, EDGES_5, p.d_min, p.d_max)
        q2 = float(np.sum(q_nod * q_nod))
        if q2 > 1e-12:
            ratio = w_val / q2
            ku_tr = min(ku_tr, ratio)
            kb_tr = max(kb_tr, ratio)
        h_phi = graph_stiffness_matrix(sim["x"][k], DESIRED_5, EDGES_5, p.d_min, p.d_max)
        mh_tr = max(mh_tr, float(np.linalg.eigvalsh(h_phi)[-1]))

    local = LocalBLFConstants(
        c_level=float(w0),
        c_bar=local_global.c_bar,
        kappa_under=float(ku_tr),
        kappa_bar=float(kb_tr),
        m_hessian=float(mh_tr),
        lambda_min_let=l_min,
        lambda_max_let=l_max,
    )
    sc = compute_strict_constants(p.alpha, p.beta, p.k_d, local, delta_v_target=p.delta_v_target)

    # Evaluasi V_0(t), V_phi(t), dan turunan numerik sepanjang lintasan
    v0_arr = np.zeros(len(ts))
    v_arr = np.zeros(len(ts))
    w_arr = np.zeros(len(ts))
    for k in range(len(ts)):
        w_val, q_nod, _ = graph_blf_value_grad(sim["x"][k], DESIRED_5, EDGES_5, p.d_min, p.d_max)
        om = sim["th"][k] + p.beta * sim["x"][k]
        v0 = mechanical_energy(w_val, sim["v"][k], om, p.k_d, p.beta)
        v_str = strict_lyapunov(v0, q_nod, sim["v"][k], om, sc.eps1, sc.eps2)
        w_arr[k] = w_val
        v0_arr[k] = v0
        v_arr[k] = v_str

    v_dot_num = np.gradient(v_arr, ts)
    env_exp = v_arr[0] * np.exp(-sc.gamma_phi * ts)

    # Estimasi laju peluruhan empiris (fit log V_phi pada [0, 10] s)
    mask_fit = (ts <= 10.0) & (v_arr > 1e-6)
    gamma_emp = float(-np.polyfit(ts[mask_fit], np.log(v_arr[mask_fit]), 1)[0])

    # Gambar 1: jarak edge, error formasi, dan usaha kontrol
    fig1, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(COL2, 2.35))
    colors = [PALETTE["blue"], PALETTE["green"], PALETTE["orange"], PALETTE["purple"]]
    for idx, (i, j) in enumerate(EDGES_5):
        ax1.plot(ts, sim["dists"][:, idx], color=colors[idx], label=f"({i},{j})")
    ax1.axhline(p.d_max, color=PALETTE["red"], ls="--", lw=0.85, label=r"$d_{\min}, d_{\max}$")
    ax1.axhline(p.d_min, color=PALETTE["red"], ls="--", lw=0.85)
    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel(r"$d_k(t)$ (m)")
    ax1.set_title("(a) Active Edge Distances")
    ax1.legend(loc="best", ncol=2, frameon=True, framealpha=0.85)

    ax2.semilogy(ts, np.maximum(sim["e_norm"], 1e-8), color=PALETTE["blue"])
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"$\|e_x(t)\|$ (m)")
    ax2.set_title("(b) Formation Error (log scale)")

    ax3.plot(ts, sim["u_max_t"], color=PALETTE["dark"])
    ax3.set_xlabel(r"Time $t$ (s)")
    ax3.set_ylabel(r"$\max_i \|u_i(t)\|$ ($\mathrm{m/s^2}$)")
    ax3.set_title("(c) Peak Control Acceleration")

    fig1.tight_layout()
    save_figure(fig1, folder, "fig_01_fixed_team_state")

    # Gambar 2: Lema 5.1 & Lema 5.2
    fig2, (ax1, ax2) = plt.subplots(1, 2, figsize=(COL2, 2.55))
    ax1.fill_between(
        ts,
        (1.0 - sc.delta_v) * v0_arr,
        (1.0 + sc.delta_v) * v0_arr,
        color=PALETTE["blue"],
        alpha=0.16,
        label=rf"Band $(1\pm\delta_V)V_0$ ($\delta_V={sc.delta_v:.4f}$)",
    )
    ax1.plot(ts, v0_arr, color=PALETTE["orange"], ls="--", label=r"$V_{0,\phi}(t)$ (non-strict energy)")
    ax1.plot(ts, v_arr, color=PALETTE["blue"], lw=1.35, label=r"$V_\phi(t)$ (strict Lyapunov)")
    ax1.set_xlim(0.0, 10.0)
    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel("Lyapunov function value")
    ax1.set_title("(a) Quadratic Equivalence (Lemma 2)")
    ax1.legend(loc="upper right", frameon=True, framealpha=0.9)

    ax2.semilogy(ts, np.maximum(v_arr, 1e-10), color=PALETTE["green"], lw=1.4, label=r"Actual $V_\phi(t)$")
    ax2.semilogy(
        ts,
        np.maximum(env_exp, 1e-10),
        color=PALETTE["red"],
        ls="--",
        label=rf"Theoretical bound $V_\phi(0)e^{{-\gamma_\phi t}}$ ($\gamma_\phi={sc.gamma_phi:.4f}$)",
    )
    ax2.semilogy(
        ts,
        np.maximum(v_arr[0] * np.exp(-gamma_emp * ts), 1e-10),
        color=PALETTE["gray"],
        ls=":",
        label=rf"Empirical fit ($\hat{{\gamma}}={gamma_emp:.2f}\ \mathrm{{s}}^{{-1}}$)",
    )
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"$V_\phi(t)$ (log scale)")
    ax2.set_title("(b) Exponential Decay (Lemma 3)")
    ax2.legend(loc="lower left", frameon=True, framealpha=0.9)

    fig2.tight_layout()
    save_figure(fig2, folder, "fig_02_strict_lyapunov")

    # 3) Sapuan parameter (alpha, beta, k_d) membandingkan tuning lama vs nol-overshoot
    candidates = [
        (4.0, 4.0, 1.5),  # tuning cepat awal (overshoot 17.8 cm)
        (4.0, 4.0, 2.0),
        (6.0, 6.0, 2.5),  # hampir nol overshoot (0.58 cm)
        (8.0, 8.0, 2.8),  # nominal nol overshoot (0.00 cm)
        (8.0, 8.0, 3.0),
        (10.0, 10.0, 3.5),
    ]
    sweep_rows: list[list[str]] = []
    fig3, (ax1, ax2) = plt.subplots(1, 2, figsize=(COL2, 2.45))
    cmap = plt.get_cmap("tab10")
    for idx, (al, be, kd) in enumerate(candidates):
        s_res = run_chain_sim(al, be, kd, p.d_min, p.d_max, 12.0, p.dt)
        sc_c = compute_strict_constants(al, be, kd, local, delta_v_target=p.delta_v_target)
        # Waktu settling t_95%: pertama kali ||e_x|| <= 0.05 * ||e_x(0)|| dan bertahan
        thresh = 0.05 * s_res["e_norm"][0]
        above = np.where(s_res["e_norm"] > thresh)[0]
        t_95 = float(s_res["t"][above[-1] + 1]) if len(above) and above[-1] + 1 < len(s_res["t"]) else float(s_res["t"][-1])
        u_peak = float(np.max(s_res["u_max_t"]))
        d_min_obs = float(np.min(s_res["dists"]))
        d_max_obs = float(np.max(s_res["dists"]))

        lbl = rf"$\alpha={al:.0f},\beta={be:.0f},k_d={kd:.1f}$"
        lw = 1.7 if (al, be, kd) == (p.alpha, p.beta, p.k_d) else 1.05
        ax1.semilogy(s_res["t"], np.maximum(s_res["e_norm"], 1e-6), color=cmap(idx), lw=lw, label=lbl)
        ax2.plot(s_res["t"], s_res["u_max_t"], color=cmap(idx), lw=lw, label=lbl)

        sweep_rows.append(
            [
                f"({al:.1f}, {be:.1f}, {kd:.1f})" + (" *" if (al, be, kd) == (p.alpha, p.beta, p.k_d) else ""),
                f"{t_95:.2f} s",
                f"{s_res['e_norm'][-1]:.3e} m",
                f"{u_peak:.2f} m/s^2",
                f"[{d_min_obs:.3f}, {d_max_obs:.3f}]",
                f"{sc_c.gamma_phi:.5f}",
            ]
        )

    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel(r"$\|e_x(t)\|$ (m)")
    ax1.set_title("(a) Formation Error Sensitivity")
    ax1.legend(loc="lower left", fontsize=6.5, frameon=True, framealpha=0.88)
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"$\max_i \|u_i(t)\|$ ($\mathrm{m/s^2}$)")
    ax2.set_title("(b) Control Effort Sensitivity")
    fig3.tight_layout()
    save_figure(fig3, folder, "fig_03_param_sweep")

    # Kriteria lulus nominal
    ok_l51_lo = bool(np.all(v_arr >= (1.0 - sc.delta_v) * v0_arr - 1e-10))
    ok_l51_hi = bool(np.all(v_arr <= (1.0 + sc.delta_v) * v0_arr + 1e-10))
    ok_l52_env = bool(np.all(v_arr <= env_exp + 1e-9))
    max_vdot_excess = float(np.max(v_dot_num[2:-2] + sc.gamma_phi * v_arr[2:-2]))
    ok_l52_dot = max_vdot_excess <= 1e-6
    d_min_obs = float(np.min(sim["dists"]))
    d_max_obs = float(np.max(sim["dists"]))

    rows = [
        ["Bab 4.1: lambda_min(L_{e,t})", "> 0", f"{l_min:.5f} (l_max={l_max:.5f})", "LULUS" if l_min > 0 else "GAGAL"],
        ["Pers. (4.1): |q - (E_t kron I) grad W_t|", "< 1e-12", f"{err_q_ident:.3e}", "LULUS" if err_q_ident < 1e-12 else "GAGAL"],
        ["Bab 4.2: W_t(0) < c < c_bar", f"< {c_use:.2f} < {local.c_bar:.2f}", f"W_t(0)={w0:.4f}", "LULUS" if w0 < c_use < local.c_bar else "GAGAL"],
        ["Lema 5.1: delta_V < 1/3 (agar Omega < 2)", "< 0.3333", f"delta_V={sc.delta_v:.5f}, Omega={sc.omega_jump:.5f}", "LULUS" if sc.delta_v < 1.0 / 3.0 else "GAGAL"],
        ["Pers. (5.2): (1-dV)V_0 <= V_phi <= (1+dV)V_0", "Semua t", f"bawah={ok_l51_lo}, atas={ok_l51_hi}", "LULUS" if (ok_l51_lo and ok_l51_hi) else "GAGAL"],
        ["Pers. (5.4): V_phi(t) <= V_phi(0)e^{-gamma t}", f"gamma_teori={sc.gamma_phi:.5f}", f"terpenuhi={ok_l52_env}, gamma_emp={gamma_emp:.3f}", "LULUS" if ok_l52_env else "GAGAL"],
        ["Pers. (5.4): max(dV_phi/dt + gamma V_phi)", "<= 0", f"{max_vdot_excess:.3e}", "LULUS" if ok_l52_dot else "GAGAL"],
        ["Def. 1.1: rentang jarak semua 4 edge", "(0.45, 1.65)", f"[{d_min_obs:.4f}, {d_max_obs:.4f}]", "LULUS" if (d_min_obs > p.d_min and d_max_obs < p.d_max) else "GAGAL"],
        ["Konvergensi |e_x(22s)|", "< 1e-2 m", f"{sim['e_norm'][-1]:.3e} m", "LULUS" if sim["e_norm"][-1] < 1e-2 else "GAGAL"],
    ]

    write_log(
        folder=folder,
        title="Skenario 02 — Strict Lyapunov & Peluruhan Eksponensial (5 Robot 3D)",
        summary_lines=[
            f"Parameter nominal: alpha={p.alpha}, beta={p.beta}, k_d={p.k_d}, dt={p.dt} s, durasi={duration} s.",
            f"Konstanta Lema 4.1 (kompak lintasan, W_t<=W_t(0)={w0:.3f}): kappa_under={local.kappa_under:.5f}, kappa_bar={local.kappa_bar:.4f}, M_H={local.m_hessian:.3f}.",
            f"Konstanta Lema 5.1-5.2 (kompak lintasan): eps1={sc.eps1:.5e}, eps2={sc.eps2:.5e}, delta_V={sc.delta_v:.5f}, gamma_phi={sc.gamma_phi:.5f} s^-1, Omega={sc.omega_jump:.5f}, tau_TDADT={sc.tau_tdadt_bound:.2f} s.",
            f"Catatan batas worst-case global Omega_(c={c_use:.2f}): M_H_global={local_global.m_hessian:.3e}, gamma_global={sc_global.gamma_phi:.3e} s^-1 (konservatif karena dinding logaritmik sangat curam saat 100% energi menumpuk di 1 edge).",
        ],
        headers=["Besaran / Sifat Teori", "Target / Rumus", "Hasil Numerik", "Status"],
        rows=rows,
        extra_sections=[
            (
                "Sapuan Parameter Filter Pasif (alpha, beta, k_d) [* = nominal]",
                ["(alpha, beta, k_d)", "t_95%", "|e_x(12s)|", "max ||u_i||", "Rentang d_k (m)", "gamma_teori (1/s)"],
                sweep_rows,
            )
        ],
    )


if __name__ == "__main__":
    main()
