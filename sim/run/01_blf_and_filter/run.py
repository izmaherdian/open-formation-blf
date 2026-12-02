"""Skenario 01: Verifikasi BLF, 1 filter pasif orde-1, energi V_0, dan Lema 4.1.

Rujukan derivation/derivation-report-v1.tex:
- Definisi 2.1, Pers. (2.1)-(2.2): W_k, gradien, Hessian, titik pelana c_bar_k
- Hukum kontrol 2.1, Pers. (2.3)-(2.5): filter pasif & u_i = -q_i - k_d omega_i
- Lema 4.1, Pers. (4.4)-(4.6): kappa_under ||q||^2 <= W_t <= kappa_bar ||q||^2, ||H|| <= M_H
- Bab 4.3, Pers. (4.7)-(4.10): kekekalan V_0 (k_d=0) vs disipasi dV_0/dt = -(k_d*alpha/beta)||omega||^2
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

from core.barrier import (  # noqa: E402
    edge_blf_hessian,
    edge_blf_value_grad,
    edge_radial_coeff,
    edge_saddle_level,
    graph_blf_value_grad,
    graph_stiffness_matrix,
)
from core.controller import PassiveVelocityFreeController  # noqa: E402
from core.lyapunov import (  # noqa: E402
    estimate_graph_local_constants,
    mechanical_energy,
    mechanical_energy_rate,
)
from core.params import load_params  # noqa: E402
from core.plant import rk4_step  # noqa: E402
from _common import COL1, COL2, PALETTE, out_dir, save_figure, setup_ieee_style, write_log  # noqa: E402


def simulate_two_robots(
    pos0: np.ndarray,
    des: np.ndarray,
    alpha: float,
    beta: float,
    k_d: float,
    d_min: float,
    d_max: float,
    duration: float,
    dt: float,
) -> dict[str, np.ndarray]:
    """Simulasi 2 robot (1 edge) dengan integrator RK4."""
    edges = [(0, 1)]
    ctrl = PassiveVelocityFreeController(alpha, beta, k_d, d_min, d_max)
    vel0 = np.zeros_like(pos0)
    th0 = ctrl.init_filter_state(pos0)
    y = np.concatenate([pos0.reshape(-1), vel0.reshape(-1), th0.reshape(-1)])

    n_steps = int(round(duration / dt))
    ts = np.linspace(0.0, duration, n_steps + 1)
    xs = np.zeros((n_steps + 1, 2, 3))
    vs = np.zeros((n_steps + 1, 2, 3))
    ths = np.zeros((n_steps + 1, 2, 3))

    def unpack(vec: np.ndarray):
        return vec[:6].reshape(2, 3), vec[6:12].reshape(2, 3), vec[12:18].reshape(2, 3)

    def rhs(_t: float, vec: np.ndarray) -> np.ndarray:
        pos, vel, th = unpack(vec)
        u, th_dot, _, _, _ = ctrl.compute(pos, th, des, edges)
        return np.concatenate([vel.reshape(-1), u.reshape(-1), th_dot.reshape(-1)])

    xs[0], vs[0], ths[0] = pos0, vel0, th0
    for k in range(n_steps):
        y = rk4_step(rhs, ts[k], y, dt)
        xs[k + 1], vs[k + 1], ths[k + 1] = unpack(y)

    dist = np.linalg.norm(xs[:, 0] - xs[:, 1], axis=1)
    e_norm = np.linalg.norm((xs[:, 0] - xs[:, 1]) - (des[0] - des[1]), axis=1)
    w_arr = np.zeros(n_steps + 1)
    q2_arr = np.zeros(n_steps + 1)
    h_norm_arr = np.zeros(n_steps + 1)
    v0_arr = np.zeros(n_steps + 1)
    v0dot_an = np.zeros(n_steps + 1)

    for k in range(n_steps + 1):
        w_val, q_nod, _ = graph_blf_value_grad(xs[k], des, edges, d_min, d_max)
        om = ths[k] + beta * xs[k]
        w_arr[k] = w_val
        q2_arr[k] = float(np.sum(q_nod * q_nod))
        h_phi = graph_stiffness_matrix(xs[k], des, edges, d_min, d_max)
        h_norm_arr[k] = float(np.linalg.eigvalsh(h_phi)[-1])
        v0_arr[k] = mechanical_energy(w_val, vs[k], om, k_d, beta)
        v0dot_an[k] = mechanical_energy_rate(om, alpha, beta, k_d)

    v0dot_num = np.gradient(v0_arr, ts)
    return {
        "t": ts,
        "x": xs,
        "v": vs,
        "dist": dist,
        "e_norm": e_norm,
        "w": w_arr,
        "q2": q2_arr,
        "h_norm": h_norm_arr,
        "v0": v0_arr,
        "v0dot_an": v0dot_an,
        "v0dot_num": v0dot_num,
    }


def main() -> None:
    setup_ieee_style()
    p = load_params()
    folder = out_dir("01_blf_and_filter")

    # 1) Profil statis BLF (b = 1.25 m, selaras panjang edge rantai KTH 3D ~1.24-1.31 m)
    b_len = 1.25
    delta_d = np.array([b_len, 0.0, 0.0])
    c_bar_k, _ = edge_saddle_level(delta_d, p.d_min, p.d_max)

    # Cek beda hingga gradien & Hessian di titik uji
    e_probe = np.array([0.18, -0.11, 0.07])
    w_zero, g_zero = edge_blf_value_grad(np.zeros(3), delta_d, p.d_min, p.d_max)
    c_at_b, _ = edge_radial_coeff(b_len * b_len, b_len * b_len, p.d_min, p.d_max)
    _, g_an = edge_blf_value_grad(e_probe, delta_d, p.d_min, p.d_max)
    h_an = edge_blf_hessian(e_probe, delta_d, p.d_min, p.d_max)
    eps = 1e-6
    g_fd = np.zeros(3)
    h_fd = np.zeros((3, 3))
    for i in range(3):
        step = np.zeros(3)
        step[i] = eps
        wp, gp = edge_blf_value_grad(e_probe + step, delta_d, p.d_min, p.d_max)
        wm, gm = edge_blf_value_grad(e_probe - step, delta_d, p.d_min, p.d_max)
        g_fd[i] = (wp - wm) / (2.0 * eps)
        h_fd[:, i] = (gp - gm) / (2.0 * eps)
    err_grad = float(np.linalg.norm(g_an - g_fd))
    err_hess = float(np.linalg.norm(h_an - h_fd))

    # Kurva W_k(d) dan c_k(d) sepanjang arah radial (lebih rapat dekat dinding agar asimtot tampak jelas)
    ds = np.unique(
        np.concatenate(
            [
                np.linspace(p.d_min + 1e-4, p.d_min + 0.05, 120),
                np.linspace(p.d_min + 0.05, p.d_max - 0.05, 220),
                np.linspace(p.d_max - 0.05, p.d_max - 1e-6, 160),
            ]
        )
    )
    ws_prof = np.zeros_like(ds)
    cs_prof = np.zeros_like(ds)
    for idx, d_val in enumerate(ds):
        e_vec = np.array([d_val - b_len, 0.0, 0.0])
        ws_prof[idx], _ = edge_blf_value_grad(e_vec, delta_d, p.d_min, p.d_max)
        cs_prof[idx], _ = edge_radial_coeff(d_val * d_val, b_len * b_len, p.d_min, p.d_max)

    fig1, (ax1, ax2) = plt.subplots(1, 2, figsize=(COL2, 2.45))
    ax1.plot(ds, ws_prof, color=PALETTE["blue"], label=r"$\tilde{W}_k(d_k)$")
    ax1.axvline(p.d_min, color=PALETTE["red"], ls="--", lw=0.9, label=r"$d_{\min}=0.45$")
    ax1.axvline(p.d_max, color=PALETTE["orange"], ls="--", lw=0.9, label=r"$d_{\max}=1.65$")
    ax1.axvline(b_len, color=PALETTE["green"], ls=":", lw=1.0, label=r"$b=1.25$")
    ax1.axhline(p.c_level, color=PALETTE["purple"], ls="-.", lw=0.85, label=rf"$c={p.c_level:.2f}$")
    ax1.axhline(c_bar_k, color=PALETTE["gray"], ls=":", lw=0.85, label=rf"$\bar{{c}}_k={c_bar_k:.2f}$")
    ax1.set_ylim(-0.1, 4.5)
    ax1.set_xlabel(r"Inter-robot distance $d_k$ (m)")
    ax1.set_ylabel(r"BLF potential $\tilde{W}_k$")
    ax1.set_title("(a) Weighted Recentered BLF Profile")
    ax1.legend(loc="upper center", ncol=2, frameon=True, framealpha=0.9)

    ax2.plot(ds, cs_prof, color=PALETTE["dark"], label=r"$c_k(d_k^2, d_{\max})$")
    ax2.axhline(0.0, color=PALETTE["gray"], lw=0.7)
    ax2.axvline(b_len, color=PALETTE["green"], ls=":", lw=1.0)
    ax2.scatter([b_len], [0.0], color=PALETTE["green"], zorder=5, s=22, label=r"$c_k(b^2,R)=0$")
    ax2.axvline(p.d_min, color=PALETTE["red"], ls="--", lw=0.9)
    ax2.axvline(p.d_max, color=PALETTE["orange"], ls="--", lw=0.9)
    ax2.set_ylim(-15.0, 15.0)
    ax2.set_xlabel(r"Inter-robot distance $d_k$ (m)")
    ax2.set_ylabel(r"Radial coefficient $c_k$")
    ax2.set_title(r"(b) Radial Barrier Coefficient ($<0$ repel, $>0$ attract)")
    ax2.legend(loc="upper left", frameon=True, framealpha=0.9)

    fig1.tight_layout()
    save_figure(fig1, folder, "fig_01_blf_profile")

    # 2) Simulasi 2 robot: tanpa filter (k_d=0) vs dengan filter pasif (k_d=p.k_d)
    des = np.array([[0.0, 0.0, 1.5], [b_len, 0.0, 1.5]])
    # Kasus A: mulai dekat batas atas d_max (jarak awal 1.55 m + offset lateral)
    pos0_hi = np.array([[0.0, 0.0, 1.5], [1.52, 0.25, 1.5]])
    # Kasus B: mulai dekat batas bawah d_min (jarak awal 0.56 m)
    pos0_lo = np.array([[0.0, 0.0, 1.5], [0.54, 0.15, 1.5]])

    dur = 10.0
    dt = 0.005
    res_nodamp = simulate_two_robots(pos0_hi, des, p.alpha, p.beta, 0.0, p.d_min, p.d_max, dur, dt)
    res_hi = simulate_two_robots(pos0_hi, des, p.alpha, p.beta, p.k_d, p.d_min, p.d_max, dur, dt)
    res_lo = simulate_two_robots(pos0_lo, des, p.alpha, p.beta, p.k_d, p.d_min, p.d_max, dur, dt)

    # Konstanta lokal Lema 4.1 pada c = max(p.c_level, 1.1 * max W(0))
    c_use = max(p.c_level, 1.05 * max(res_hi["w"][0], res_lo["w"][0]))
    local = estimate_graph_local_constants(des, [(0, 1)], p.d_min, p.d_max, c_use)

    # Gambar 2: perbandingan tanpa filter vs filter pasif + verifikasi dV0/dt dan Lema 4.1
    fig2, axes = plt.subplots(2, 2, figsize=(COL2, 4.3))

    ax = axes[0, 0]
    ax.plot(res_nodamp["t"], res_nodamp["dist"], color=PALETTE["red"], ls="--", label=r"No filter ($k_d=0$)")
    ax.plot(res_hi["t"], res_hi["dist"], color=PALETTE["blue"], label=r"Passive filter (start near $d_{\max}$)")
    ax.plot(res_lo["t"], res_lo["dist"], color=PALETTE["green"], label=r"Passive filter (start near $d_{\min}$)")
    ax.axhline(p.d_max, color=PALETTE["orange"], ls=":", lw=0.9)
    ax.axhline(p.d_min, color=PALETTE["red"], ls=":", lw=0.9)
    ax.axhline(b_len, color=PALETTE["gray"], ls="-.", lw=0.8)
    ax.set_ylabel(r"$d_k(t)$ (m)")
    ax.set_title("(a) Inter-Robot Distance")
    ax.legend(loc="best", frameon=True, framealpha=0.9)

    ax = axes[0, 1]
    ax.plot(res_nodamp["t"], res_nodamp["v0"], color=PALETTE["red"], ls="--", label=r"$V_0$ without filter (conserved)")
    ax.plot(res_hi["t"], res_hi["v0"], color=PALETTE["blue"], label=r"$V_0$ with filter (near $d_{\max}$)")
    ax.plot(res_lo["t"], res_lo["v0"], color=PALETTE["green"], label=r"$V_0$ with filter (near $d_{\min}$)")
    ax.set_ylabel(r"Energy $V_0(t)$")
    ax.set_title(r"(b) Mechanical + Filter Energy $V_0$")
    ax.legend(loc="best", frameon=True, framealpha=0.9)

    ax = axes[1, 0]
    ax.plot(res_hi["t"][2:-2], res_hi["v0dot_num"][2:-2], color=PALETTE["blue"], lw=1.4, label=r"Numerical $\Delta V_0/\Delta t$")
    ax.plot(
        res_hi["t"][2:-2],
        res_hi["v0dot_an"][2:-2],
        color=PALETTE["orange"],
        ls="--",
        lw=1.1,
        label=r"$-\frac{k_d\alpha}{\beta}\|\omega\|^2$ (analytical)",
    )
    ax.set_xlabel(r"Time $t$ (s)")
    ax.set_ylabel(r"$\dot V_0(t)$")
    ax.set_title(r"(c) Passive Energy Dissipation Rate")
    ax.legend(loc="best", frameon=True, framealpha=0.9)

    ax = axes[1, 1]
    mask = res_hi["q2"] > 1e-8
    ax.semilogy(res_hi["t"][mask], res_hi["w"][mask], color=PALETTE["dark"], label=r"Actual $\tilde{W}_k(t)$")
    ax.semilogy(res_hi["t"][mask], local.kappa_bar * res_hi["q2"][mask], color=PALETTE["blue"], ls="--", label=r"$\bar{\kappa}(c)\|q\|^2$")
    ax.semilogy(res_hi["t"][mask], local.kappa_under * res_hi["q2"][mask], color=PALETTE["orange"], ls="--", label=r"$\underline{\kappa}(c)\|q\|^2$")
    ax.set_xlabel(r"Time $t$ (s)")
    ax.set_ylabel("Energy (log scale)")
    ax.set_title("(d) Local Quadratic Bounds (Lemma 1)")
    ax.legend(loc="best", frameon=True, framealpha=0.9)

    fig2.tight_layout()
    save_figure(fig2, folder, "fig_02_filter_vs_nodamp")

    # Evaluasi kriteria numerik untuk log.md
    dv0_nodamp = float(np.max(np.abs(res_nodamp["v0"] - res_nodamp["v0"][0])))
    err_v0dot_hi = float(np.max(np.abs(res_hi["v0dot_num"][2:-2] - res_hi["v0dot_an"][2:-2])))
    err_v0dot_lo = float(np.max(np.abs(res_lo["v0dot_num"][2:-2] - res_lo["v0dot_an"][2:-2])))
    # Cek pelanggaran Lema 4.1(a) & (b)
    ok_l41a_hi = bool(
        np.all(res_hi["w"] >= local.kappa_under * res_hi["q2"] - 1e-10)
        and np.all(res_hi["w"] <= local.kappa_bar * res_hi["q2"] + 1e-10)
    )
    ok_l41a_lo = bool(
        np.all(res_lo["w"] >= local.kappa_under * res_lo["q2"] - 1e-10)
        and np.all(res_lo["w"] <= local.kappa_bar * res_lo["q2"] + 1e-10)
    )
    max_h_hi = float(np.max(res_hi["h_norm"]))
    max_h_lo = float(np.max(res_lo["h_norm"]))

    rows = [
        ["Def. 2.1: W_k(0) = 0", "0", f"{w_zero:.3e}", "LULUS" if abs(w_zero) < 1e-12 else "GAGAL"],
        ["Pers. (2.1): |grad W_k(0)| = 0", "0", f"{np.linalg.norm(g_zero):.3e}", "LULUS" if np.linalg.norm(g_zero) < 1e-12 else "GAGAL"],
        ["Pers. (2.1): c_k(b^2, R) = 0", "0", f"{c_at_b:.3e}", "LULUS" if abs(c_at_b) < 1e-12 else "GAGAL"],
        ["Pers. (2.1): |grad - grad_FD|", "< 1e-7", f"{err_grad:.3e}", "LULUS" if err_grad < 1e-7 else "GAGAL"],
        ["Pers. (2.2): |H - H_FD|", "< 1e-6", f"{err_hess:.3e}", "LULUS" if err_hess < 1e-6 else "GAGAL"],
        ["Bab 4.2: level pelana c_bar_k", "> c = 1.50", f"{c_bar_k:.4f}", "LULUS" if c_bar_k > p.c_level else "GAGAL"],
        ["Pers. (4.9): drift V_0 (k_d=0)", "< 1e-5", f"{dv0_nodamp:.3e}", "LULUS" if dv0_nodamp < 1e-5 else "GAGAL"],
        ["Pers. (4.10): max|dV0_num - dV0_an| (dekat d_max)", "< 1e-3", f"{err_v0dot_hi:.3e}", "LULUS" if err_v0dot_hi < 1e-3 else "GAGAL"],
        ["Pers. (4.10): max|dV0_num - dV0_an| (dekat d_min)", "< 1e-3", f"{err_v0dot_lo:.3e}", "LULUS" if err_v0dot_lo < 1e-3 else "GAGAL"],
        ["Def. 1.1: rentang d_k (dekat d_max)", "(0.45, 1.65)", f"[{res_hi['dist'].min():.4f}, {res_hi['dist'].max():.4f}]", "LULUS" if (res_hi["dist"].min() > p.d_min and res_hi["dist"].max() < p.d_max) else "GAGAL"],
        ["Def. 1.1: rentang d_k (dekat d_min)", "(0.45, 1.65)", f"[{res_lo['dist'].min():.4f}, {res_lo['dist'].max():.4f}]", "LULUS" if (res_lo["dist"].min() > p.d_min and res_lo["dist"].max() < p.d_max) else "GAGAL"],
        ["Konvergensi |e_x(10s)| (dekat d_max / d_min)", "< 1e-2 m", f"{res_hi['e_norm'][-1]:.3e} / {res_lo['e_norm'][-1]:.3e}", "LULUS" if (res_hi["e_norm"][-1] < 1e-2 and res_lo["e_norm"][-1] < 1e-2) else "GAGAL"],
        ["Lema 4.1(a): pita [kappa_under, kappa_bar]", f"[{local.kappa_under:.4f}, {local.kappa_bar:.4f}]", f"hi={ok_l41a_hi}, lo={ok_l41a_lo}", "LULUS" if (ok_l41a_hi and ok_l41a_lo) else "GAGAL"],
        ["Lema 4.1(b): max||H_phi|| <= M_H(c)", f"<= {local.m_hessian:.3f}", f"hi={max_h_hi:.3f}, lo={max_h_lo:.3f}", "LULUS" if max(max_h_hi, max_h_lo) <= local.m_hessian + 1e-6 else "GAGAL"],
    ]

    write_log(
        folder=folder,
        title="Skenario 01 — BLF, Filter Pasif Orde-1, Energi V_0, dan Lema 4.1",
        summary_lines=[
            f"Parameter: alpha={p.alpha}, beta={p.beta}, k_d={p.k_d}, d_min={p.d_min} m, d_max={p.d_max} m, b={b_len} m, dt={dt} s.",
            f"Level analisis c={c_use:.3f} < c_bar_k={c_bar_k:.3f}; konstanta Lema 4.1: kappa_under={local.kappa_under:.5f}, kappa_bar={local.kappa_bar:.5f}, M_H={local.m_hessian:.3f}.",
        ],
        headers=["Besaran / Sifat Teori", "Target / Rumus", "Hasil Numerik", "Status"],
        rows=rows,
    )


if __name__ == "__main__":
    main()
