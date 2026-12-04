"""12 — Pembanding: KTH (Sekercioglu dkk. 2026, kode asli read-only) vs kita (v2) pada misi 10 (HASIL UTAMA).

Zig-zag (target seragam b = 1,0 m), posisi awal kusut (V0(t0) = 0,0345), dan jadwal event identik (join r6 @2 s,
r7 @2,5 s, masing-masing 1 edge; leave r3 @5 s, r1 @5,5 s, r6 @12 s).
KTH memakai konfigurasi 3D bawaannya (rho0 margin 0,18; dwell minimum 1 s; backstepping + kecepatan +
kecepatan tetangga + Hessian). Submodule tidak diubah; Scenario dibangun dengan dataclasses.replace.
Perbandingan jujur, termasuk kelemahan kita (waktu paruh terbukti jauh lebih lama, konvergensi akhir).
"""

from __future__ import annotations

import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

import baseline_sekercioglu_adapter  # noqa: E402,F401  (menyiapkan sys.path ke src KTH)
from constrained_omrs import ControllerConfig, SmoothBacksteppingController, default_open_formation_scenario  # noqa: E402
from constrained_omrs import simulate as kth_simulate  # noqa: E402
from constrained_omrs.scenario import JoinRequest as KJoin, LeaveRequest as KLeave  # noqa: E402

from _v2lib import LONG, SHORT, MISSION_JOIN_ROBOTS, MISSION_LEAVE_ROBOTS, chain_edges, mission_scenario, params_v2, worst_chain  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.graph import spanning_tree_edge_laplacian  # noqa: E402
from core.lyapunov import drain_time, estimate_edge_local_constants, estimate_graph_local_constants  # noqa: E402
from core.world import run_open_formation  # noqa: E402

P = params_v2()
DUR = 40.0


def run_kth(sc):
    base = default_open_formation_scenario(3)
    ks = replace(
        base, desired_positions=sc.desired_positions, initial_positions=sc.initial_positions,
        initial_velocities=np.zeros_like(sc.initial_positions), initial_active=sc.initial_active,
        initial_edges=sc.initial_edges,
        join_requests=tuple(KJoin(j.robot, j.time, j.num_edges) for j in sc.join_requests),
        leave_requests=tuple(KLeave(lv.robot, lv.time) for lv in sc.leave_requests),
        duration=DUR, charging_area=None)
    ctrl = SmoothBacksteppingController(ks.num_robots, ks.dimension, ks.collision_distance, ks.sensing_distance,
                                        ControllerConfig())
    orig = ctrl.control
    acc = [0.0, 0]

    def timed(*a, **kw):
        t0 = time.perf_counter()
        out = orig(*a, **kw)
        acc[0] += time.perf_counter() - t0
        acc[1] += 1
        return out

    ctrl.control = timed  # type: ignore[method-assign]
    r = kth_simulate(ks, ctrl)
    n = len(r.time)
    est = [tuple(sorted((int(i), int(j)) for i, j in r.edge_history[k])) for k in range(n)]
    prosp = [{(int(i), int(j)): (float(v), "join") for (i, j), v in r.prospective_history[k].items()} for k in range(n)]
    mind = np.array([min([np.linalg.norm(r.positions[k, i] - r.positions[k, j]) for i, j in est[k]], default=np.nan)
                     for k in range(n)])
    maxd = np.array([max([np.linalg.norm(r.positions[k, i] - r.positions[k, j]) for i, j in est[k]], default=np.nan)
                     for k in range(n)])
    act = r.active
    speed = np.array([np.max(np.linalg.norm(r.velocities[k][act[k]], axis=1)) for k in range(n)])
    return SimpleNamespace(
        t=r.time, positions=r.positions, velocities=r.velocities, controls=r.controls, active_mask=act,
        staging_mask=r.staging if hasattr(r, "staging") else r.controlled & ~act, established_edges_history=est,
        prospective_edges_history=prosp, d_min=P.d_min, d_max=P.d_max, formation_error=r.position_edge_error_norm,
        min_active_edge_dist=mind, max_active_edge_dist=maxd, max_speed=speed,
        events=[(ev.time, ev.kind, ev.robot) for ev in r.switch_events], ctrl_ms=1000 * acc[0] / max(acc[1], 1))


def settle_after(t, err, t0, tol=1e-3):
    """Waktu sejak t0 sampai error < tol dan tetap di bawahnya."""
    m = t >= t0
    above = np.flatnonzero(err[m] >= tol)
    return float("inf") if above.size and above[-1] == m.sum() - 1 else (float(t[m][above[-1] + 1] - t0) if above.size else 0.0)


def main() -> None:
    setup_ieee_style()
    folder = out_dir("12_baseline_sekercioglu")
    sc = mission_scenario(P, duration=DUR)
    t0 = time.perf_counter()
    ours = run_open_formation(sc, P)
    kth = run_kth(sc)

    # waktu event
    ours_ev = {(ev.kind, ev.robot): ev.time for ev in ours.budget_events}
    join_ours = [ours_ev.get(("join_admit", r), np.nan) for r in MISSION_JOIN_ROBOTS]
    leave_ours = [ours_ev.get(("leave_complete", r), np.nan) for r in MISSION_LEAVE_ROBOTS]
    kth_ev = {(k, r): t for t, k, r in kth.events}
    join_kth = [kth_ev.get(("robot_join", r), np.nan) for r in MISSION_JOIN_ROBOTS]
    leave_kth = [kth_ev.get(("robot_leave", r), np.nan) for r in MISSION_LEAVE_ROBOTS]

    def peak_u(res):
        u = np.linalg.norm(res.controls, axis=2)
        return float(np.max(u)), float(np.max(np.where(res.active_mask, u, 0.0)))

    pu_o, pua_o = peak_u(ours)
    pu_k, pua_k = peak_u(kth)

    # waktu paruh terbukti (Remark 1) dengan konstanta per-edge yang sama
    des, edges = worst_chain(6), chain_edges(6)
    local = estimate_graph_local_constants(des, edges, P.d_min, P.d_max, P.c_level)
    tau_o = drain_time(P.alpha, P.beta, P.k_d, local, fraction=0.5)[0]
    _, lmin_le, _ = spanning_tree_edge_laplacian(6, edges)
    # konstanta edge terburuk di antara sisi pendek & panjang formasi
    kb = max(estimate_edge_local_constants(np.array([bb, 0, 0]), P.d_min, P.d_max, P.c_level)[2]
          for bb in (SHORT, LONG))
    tau_k = np.log(2.0) / min(0.30 * lmin_le / kb, 2.0 * 1.25)

    # --- Gambar: (a) error formasi, (b) |u| maks tim aktif, (c) jarak edge
    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    axs[0].semilogy(ours.t, np.maximum(ours.formation_error, 1e-7), color=PALETTE["dark"], label="ours (v2)")
    axs[0].semilogy(kth.t, np.maximum(kth.formation_error, 1e-7), "--", color=PALETTE["gray"], label="KTH")
    axs[0].set_ylabel(r"$|e|$ (m)")
    axs[0].legend(loc="lower left")
    uo = np.max(np.where(ours.active_mask, np.linalg.norm(ours.controls, axis=2), 0), axis=1)
    uk = np.max(np.where(kth.active_mask, np.linalg.norm(kth.controls, axis=2), 0), axis=1)
    axs[1].plot(ours.t, uo, color=PALETTE["dark"], label="ours (v2)")
    axs[1].plot(kth.t, uk, "--", color=PALETTE["gray"], label="KTH")
    axs[1].set_ylabel(r"$\mathrm{max}_i\,|u_i|$ (m/s$^2$)")
    axs[1].legend(loc="upper right")
    for res, ls, col in ((ours, "-", PALETTE["dark"]), (kth, "--", PALETTE["gray"])):
        axs[2].plot(res.t, res.min_active_edge_dist, ls, color=col)
        axs[2].plot(res.t, res.max_active_edge_dist, ls, color=col)
    for d in (P.d_min, P.d_max):
        axs[2].axhline(d, color=PALETTE["red"], ls=":", lw=0.9)
    axs[2].set_ylabel("$d_k$ (m)")
    for ax in axs:
        ax.set_xlabel("$t$ (s)")
        for tt in [j.time for j in sc.join_requests] + [lv.time for lv in sc.leave_requests]:
            ax.axvline(tt, color=PALETTE["light"], lw=0.6, zorder=0)
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_ours_vs_kth")

    plots = [
        TimePlot([Series(np.maximum(ours.formation_error, 1e-7), "ours"),
                  Series(np.maximum(kth.formation_error, 1e-7), "KTH", PALETTE["gray"], "--")], r"$|e|$ (m)", log=True,
                 formula=r"$|e|=(\sum_k|e_k|^2)^{1/2}$"),
        TimePlot([Series(uo, "ours"), Series(uk, "KTH", PALETTE["gray"], "--")], r"max $|u_i|$",
                 formula=r"ours: $u_i=-q_i-k_d\omega_i$"),
    ]
    render_animation(kth, plots, folder, "anim_kth_on_our_mission", max_frames=160)
    render_animation(ours, plots, folder, "anim_ours_on_our_mission", max_frames=160)

    f = lambda xs: ", ".join(f"{x:.2f}" for x in xs)  # noqa: E731
    rows = [
        ("sensor yang dibutuhkan", "posisi relatif saja", "posisi + kecepatan sendiri + kecepatan tetangga + Hessian"),
        ("waktu join selesai r6, r7 (s)", f(join_ours), f(join_kth)),
        ("waktu leave selesai r3, r1, r6 (s)", f(leave_ours), f(leave_kth)),
        ("dwell time minimum (desain)", "tidak ada", "1,0 s"),
        ("jarak edge min / maks (m)", f"{np.nanmin(ours.min_active_edge_dist):.3f} / {np.nanmax(ours.max_active_edge_dist):.3f}",
         f"{np.nanmin(kth.min_active_edge_dist):.3f} / {np.nanmax(kth.max_active_edge_dist):.3f}"),
        ("puncak |u| robot aktif (m/s^2)", f"{pua_o:.3f}", f"{pua_k:.3f}"),
        ("puncak |u| termasuk staging (m/s^2)", f"{pu_o:.3f}", f"{pu_k:.3f}"),
        ("max |v| robot aktif (m/s)", f"{np.max(ours.max_speed):.3f}", f"{np.max(kth.max_speed):.3f}"),
        ("margin minimum ke d_max (m)", f"{P.d_max - np.nanmax(ours.max_active_edge_dist):.3f}",
         f"{P.d_max - np.nanmax(kth.max_active_edge_dist):.3f}"),
        ("|e| akhir (m)", f"{ours.formation_error[-1]:.2e}", f"{kth.formation_error[-1]:.2e}"),
        ("waktu komputasi kontrol per langkah (ms)", f"{ours.avg_ctrl_step_ms:.3f}", f"{kth.ctrl_ms:.3f}"),
        ("waktu paruh energi TERBUKTI (Remark 1) (s)", f"{tau_o:.1f}", f"{tau_k:.2f}"),
    ]
    write_log(
        folder,
        "12 — Pembanding KTH vs kita (v2) pada misi 10",
        [
            f"Misi & posisi awal identik; durasi {DUR} s; gain kita ({P.alpha},{P.beta},{P.k_d}); KTH ControllerConfig bawaan.",
            "Catatan jujur: KTH lebih unggul pada waktu paruh terbukti (event tanpa henti) dan memakai informasi kecepatan;",
            "kita unggul pada kebutuhan sensor (posisi saja), tidak butuh dwell time, dan join beradmisi lebih cepat selesai.",
            "Jembatan ditargetkan b=1,20 m dari x^d; KTH memproyeksikan target jembatan",
            "ke jarak yang lebih pendek.",
            "Definisi |e| TIDAK identik: KTH menghitung pada edge manajernya (termasuk edge prospektif saat join dan",
            "target jembatan terproyeksi), kita hanya pada edge mapan terhadap target formasi. Panel (a) hanya kualitatif.",
            f"Waktu total skrip: {time.perf_counter() - t0:.0f} s.",
        ],
        ["metrik", "kita (v2)", "KTH 2026"],
        rows,
    )


if __name__ == "__main__":
    main()
