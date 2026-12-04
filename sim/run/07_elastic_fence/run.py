"""07 — Klaim A2 & Lema 2(b): pagar elastis rho_k pada edge prospektif.

Dua robot di sumbu x, target b = 1,48 m (dekat d_max, seperti jembatan berpagar). Robot 0 mulai di
d0 > b sehingga rho_k(t_a) = d0 - d_max + eps_rho > 0. Hukum pagar:
  drho/dt = max([-c_rho]^+, v_bar_c - lambda_rho * s_k),  s_k = d_max + rho_k - d_k.
Rumus vs numerik:
  (i)   d_k < d_max + rho_k selalu (A2);
  (ii)  rho_k monoton turun dan habis paling lambat T_rho = rho0 / min(c_rho, lambda_rho*s_bar - v_bar_c);
  (iii) kerja pagar int (dW/dR) drho <= M_rho * rho0 (Lema 2(b)).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import params_v2  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.lyapunov import edge_budget_constants  # noqa: E402
from core.reconfiguration import JoinRequest  # noqa: E402
from core.world import OpenFormationScenario, run_open_formation  # noqa: E402

P = params_v2()
B = P.b_bridge_fence
D0S = (1.60, 1.66, 1.70)
T_JOIN = 0.2
DUR = 5.0


def run_case(d0: float):
    # robot 1 (aktif) di x=0; robot 0 bergabung dari x=d0 menuju x=b
    des = np.array([[B, 0, 1.6], [0, 0, 1.6]])
    init = np.array([[d0, 0, 1.6], [0, 0, 1.6]])
    sc = OpenFormationScenario(
        name=f"fence_{d0}", desired_positions=des, initial_positions=init, initial_velocities=np.zeros_like(init),
        initial_active=np.array([False, True]), initial_edges=(), join_requests=(JoinRequest(0, T_JOIN, 1),),
        leave_requests=(), duration=DUR, dt=P.dt, d_min=P.d_min, d_max=P.d_max)
    r = run_open_formation(sc, P, admission=False)
    rho = np.array([max([v[0] for v in h.values()], default=np.nan) for h in r.prospective_edges_history])
    d = np.linalg.norm(r.positions[:, 0] - r.positions[:, 1], axis=1)
    return r, rho, d


def main() -> None:
    setup_ieee_style()
    folder = out_dir("07_elastic_fence")
    v_bar = 2 * np.sqrt(P.c_level)
    rows, cases = [], {}
    ok_all = True
    for d0 in D0S:
        r, rho, d = run_case(d0)
        rho0 = d0 - P.d_max + P.eps_rho
        k = edge_budget_constants(B, P.d_min, P.d_max, P.c_level, rho_max=rho0)
        rate = min(P.c_rho, P.lambda_rho * k.margin_hi - v_bar)
        t_bound = rho0 / rate
        on = np.isfinite(rho)
        t_close = float(r.t[on][-1] - T_JOIN + (r.t[1] - r.t[0]))
        gap = float(np.max(d[on] - (P.d_max + rho[on])))
        mono = bool(np.all(np.diff(rho[on]) <= 1e-12))
        work = float(np.trapezoid(r.p_fence, r.t))
        bound = k.m_rho * rho0
        ok = gap < 0 and mono and t_close <= t_bound + 0.02 and work <= bound and np.max(r.v0) < P.c_level
        ok_all &= ok
        rows.append((f"{d0:.2f}", f"{rho0:.3f}", f"{gap:.4f}", "ya" if mono else "tidak", f"{t_close:.2f}",
                     f"{t_bound:.2f}", f"{work:.4f}", f"{bound:.4f}", f"{np.max(r.v0):.4f}", "LULUS" if ok else "GAGAL"))
        cases[d0] = (r, rho, d, rho0, rate)

    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    styles = ("-", "--", ":")
    for (d0, (r, rho, d, rho0, rate)), ls in zip(cases.items(), styles):
        lab = rf"$d_0$={d0:.2f}"
        after = r.t >= T_JOIN
        axs[0].plot(r.t[after], d[after], ls, color=PALETTE["dark"], label=lab)
        axs[0].plot(r.t[after], P.d_max + np.nan_to_num(rho[after]), ls, color=PALETTE["blue"], lw=0.8)
        axs[1].plot(r.t, np.nan_to_num(rho), ls, color=PALETTE["dark"], label=lab)
        axs[1].plot(r.t, np.clip(rho0 - rate * (r.t - T_JOIN), 0, None) * (r.t >= T_JOIN), ls, color=PALETTE["gray"], lw=0.7)
        axs[2].plot(r.t, np.cumsum(r.p_fence) * (r.t[1] - r.t[0]), ls, color=PALETTE["dark"], label=lab)
        axs[2].axhline(edge_budget_constants(B, P.d_min, P.d_max, P.c_level, rho_max=rho0).m_rho * rho0, ls=ls,
                       color=PALETTE["red"], lw=0.7)
    axs[0].axhline(P.d_max, color=PALETTE["red"], lw=0.8, ls=":")
    axs[0].set_ylabel("$d_k$, $d_{\\max}+\\rho_k$ (m)")
    axs[0].legend(loc="upper right", fontsize=6)
    axs[0].set_xlim(T_JOIN, 2.5)
    axs[1].set_ylabel(r"$\rho_k$ (m)")
    axs[1].set_xlim(T_JOIN, 2.5)
    axs[2].set_ylabel(r"fence work")
    axs[2].set_yscale("log")
    for ax, lab in zip(axs, "abc"):
        ax.set_xlabel("$t$ (s)")
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_elastic_fence")

    r, rho, d, rho0, rate = cases[1.70]
    plots = [
        TimePlot([Series(d, "$d_k$"), Series(P.d_max + np.nan_to_num(rho), r"$d_{\max}+\rho_k$", PALETTE["blue"], "--")],
                 "distance (m)", ylim=(1.35, 1.95), formula=r"A2: $d_k<d_{\max}+\rho_k$"),
        TimePlot([Series(np.nan_to_num(rho), r"$\rho_k$")], r"$\rho_k$ (m)",
                 formula=r"$\dot\rho_k=\max\{-c_\rho,\ \bar v_c-\lambda_\rho s_k\}\leq -0.25$"),
    ]
    render_animation(r, plots, folder, "anim_fence_closing", view="line")

    k0 = edge_budget_constants(B, P.d_min, P.d_max, P.c_level, rho_max=max(D0S) - P.d_max + P.eps_rho)
    write_log(
        folder,
        "07 — A2 & Lema 2(b): pagar elastis",
        [
            f"Parameter desain: b={B} m, d_max={P.d_max}, eps_rho={P.eps_rho}, c_rho={P.c_rho}, lambda_rho={P.lambda_rho}, c={P.c_level}.",
            f"Dihitung dari parameter desain: s_bar={k0.margin_hi:.4f} m, lambda_min = v_bar_c/s_bar = {k0.lambda_rho_min:.2f} "
            f"(< lambda_rho={P.lambda_rho}), laju tutup min(c_rho, lambda*s_bar - v_bar_c) = "
            f"{min(P.c_rho, P.lambda_rho * k0.margin_hi - v_bar):.3f} m/s.",
            "Catatan: misi v2 memakai jembatan 1,20 m yang dipasang hanya saat tenang, jadi pagar tidak aktif di misi; pagar diuji terpisah di sini (b=1,48, dekat d_max).",
        ],
        ["d0 (m)", "rho0 (m)", "max(d - d_max - rho)", "rho monoton", "t tutup (s)", "batas T_rho (s)",
         "kerja pagar", "batas M_rho*rho0", "max V0", "status"],
        rows,
    )
    assert ok_all


if __name__ == "__main__":
    main()
