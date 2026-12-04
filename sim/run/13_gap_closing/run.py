"""13 — Eksperimen MERAPAT setelah leave (DI LUAR Teorema 1; keputusan user 4 Des 2026: opsi D + B).

Teorema 1 memakai slot tetap: setelah robot 3 keluar, jembatan 2-4 tetap 1,20 m (celah = bagian desain).
Eksperimen ini menggeser target jembatan 2-4 dari 1,20 m ke 1,0 m (= target edge biasa) SETELAH jembatan mapan, dengan laju terbatas
|db/dt| <= r (slot robot 0, 1, 2 digeser kaku ke arah robot 4; edge lain tidak berubah).

Suku baru di turunan energi (tidak ikut saling hapus):  dV0/dt = -(k_d*alpha/beta)|omega|^2 + (dW_k/db) db/dt.
Batas konservatif yang tersedia: kerja <= M_b * Delta_b ~ 0,472 * 0,2 = 0,094 > c = 0,05 (tidak terjamin).
Di sini kenaikan energi NYATA diukur untuk beberapa laju r, termasuk "instan" (target diganti mendadak).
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
from core.reconfiguration import LeaveRequest  # noqa: E402
from core.world import OpenFormationScenario, run_open_formation  # noqa: E402

P = params_v2()
N = 6
B_TARGET = 1.0
RATES = (0.02, 0.1, 0.5, np.inf)  # m/s; inf = target diganti mendadak
M_B_BOUND = 0.472  # batas |dW/db| pada {W <= c}, b in [1,0; 1,2] (grid polar 21 x 240 x 90, beda hingga)
B_START = 1.2  # panjang jembatan 2-4 sebelum merapat (m)
DUR = 50.0  # laju 0,02 m/s butuh ~24 s untuk merapat 0,48 m, ditambah waktu tenang
T_LEAVE = 2.0
SIDE = (0, 1, 2)  # slot yang digeser (sisi robot 2)


def scenario() -> OpenFormationScenario:
    des = MISSION_TARGETS[:N].copy()
    init = perturb_to_energy(des, MISSION_EDGES, 0.005, P.d_min, P.d_max, seed=4)
    return OpenFormationScenario(
        name="gap", desired_positions=des, initial_positions=init, initial_velocities=np.zeros_like(init),
        initial_active=np.ones(N, dtype=bool), initial_edges=MISSION_EDGES, join_requests=(),
        leave_requests=(LeaveRequest(3, T_LEAVE),), duration=DUR, dt=P.dt, d_min=P.d_min, d_max=P.d_max)


def run_rate(rate: float):
    state = {"t_prev": None, "t_start": None, "b_hist": []}

    def hook(t, mgr, pos):
        dt = 0.0 if state["t_prev"] is None else t - state["t_prev"]
        state["t_prev"] = t
        ready = (not mgr.active[3]) and (2, 4) in mgr.established_edges
        des = mgr.desired_positions
        b_now = float(np.linalg.norm(des[2] - des[4]))
        if ready and b_now > B_TARGET + 1e-12:
            if state["t_start"] is None:
                state["t_start"] = t
            step = (b_now - B_TARGET) if not np.isfinite(rate) else min(rate * dt, b_now - B_TARGET)
            u = (des[4] - des[2]) / b_now
            for r in SIDE:
                des[r] = des[r] + step * u
            b_now -= step
        state["b_hist"].append(b_now)

    r = run_open_formation(scenario(), P, on_step=hook)
    b_hist = np.array(state["b_hist"][: len(r.t)])
    t0 = state["t_start"]
    k0 = int(np.searchsorted(r.t, t0)) if t0 is not None else len(r.t) - 1
    # kenaikan energi nyata akibat merapat: max_{t >= t0} V0(t) - V0(t0^-) (termasuk lonjakan mendadak)
    rise = float(np.max(r.v0[k0:]) - r.v0[max(k0 - 1, 0)]) if k0 < len(r.t) else 0.0
    jump0 = float(r.v0[min(k0 + 1, len(r.t) - 1)] - r.v0[max(k0 - 1, 0)])
    return r, b_hist, t0, rise, jump0


def main() -> None:
    setup_ieee_style()
    folder = out_dir("13_gap_closing")
    res = {rt: run_rate(rt) for rt in RATES}
    bound = M_B_BOUND * (B_START - B_TARGET)

    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    styles = ("-", "--", "-.", ":")
    for (rt, (r, bh, t0, rise, j0)), ls in zip(res.items(), styles):
        lab = "instant" if not np.isfinite(rt) else f"{rt:g} m/s"
        axs[0].plot(r.t, bh, ls, color=PALETTE["dark"], label=lab)
        axs[1].semilogy(r.t, np.maximum(r.v0, 1e-9), ls, color=PALETTE["dark"])
        d24 = np.linalg.norm(r.positions[:, 2] - r.positions[:, 4], axis=1)
        axs[2].plot(r.t, d24, ls, color=PALETTE["dark"])
    axs[0].set_ylabel(r"bridge target $b_{24}$ (m)")
    axs[0].legend(loc="upper right", fontsize=6)
    axs[1].axhline(P.c_level, color=PALETTE["red"], ls=":", lw=0.9)
    axs[1].set_ylabel("$V_0$")
    for d in (P.d_min, P.d_max):
        axs[2].axhline(d, color=PALETTE["red"], ls=":", lw=0.9)
    axs[2].set_ylabel(r"$d_{24}$ (m)")
    for ax, lab in zip(axs, "abc"):
        ax.set_xlabel("$t$ (s)")
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_gap_closing")

    r, bh, t0, rise, j0 = res[0.1]
    plots = [
        TimePlot([Series(bh, r"target $b_{24}$"),
                  Series(np.linalg.norm(r.positions[:, 2] - r.positions[:, 4], axis=1), r"$d_{24}$", PALETTE["blue"], "--")],
                 "distance (m)", hlines=((P.d_min, ""), (P.d_max, "")),
                 formula=r"outside Thm 1: $\dot V_0=-\frac{k_d\alpha}{\beta}|\omega|^2+\frac{\partial\tilde W}{\partial b}\dot b$"),
        energy_plots(r, P.c_level)[0],
    ]
    render_animation(r, plots, folder, "anim_gap_closing_0p1")

    rows = []
    for rt, (r, bh, t0, rise, j0) in res.items():
        inside = bool(np.nanmin(r.min_active_edge_dist) > P.d_min and np.nanmax(r.max_active_edge_dist) < P.d_max)
        rows.append(("instan" if not np.isfinite(rt) else f"{rt:g}", f"{t0:.2f}" if t0 else "-",
                     f"{rise:.2e}", f"{np.max(r.v0[int(np.searchsorted(r.t, t0)):]):.4f}" if t0 else "-",
                     f"{bound:.3f}", "ya" if np.max(r.v0) < P.c_level else "TIDAK", "ya" if inside else "TIDAK",
                     f"{r.formation_error[-1]:.2e}"))
    write_log(
        folder,
        "13 — Eksperimen merapat setelah leave (DI LUAR Teorema 1)",
        [
            f"Robot 3 keluar pada t={T_LEAVE} s; setelah jembatan 2-4 mapan, target b_24 digeser {B_START} -> {B_TARGET} m "
            "dengan laju r (slot robot 0-2 digeser kaku).",
            f"Batas teori konservatif kerja merapat: M_b * Delta_b = {M_B_BOUND} x {B_START - B_TARGET:.2f} = {bound:.3f} > c = "
            f"{P.c_level} (TIDAK terjamin oleh Teorema 1).",
            "Kolom 'kenaikan V0' = max V0 sesudah mulai merapat dikurangi V0 tepat sebelumnya (<= 0 = tidak pernah naik).",
            "Catatan jujur: hasil ini hanya bukti numerik untuk skenario ini, bukan jaminan keselamatan.",
        ],
        ["laju r (m/s)", "mulai merapat (s)", "kenaikan V0 nyata", "max V0 sesudah mulai", "batas teori", "V0 < c",
         "jarak di dinding", "|e| akhir"],
        rows,
    )


if __name__ == "__main__":
    main()
