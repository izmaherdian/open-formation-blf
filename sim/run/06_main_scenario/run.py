"""Skenario 06: Skenario Utama Tim Terbuka 7 Robot 3D (123 s, Teorema 6.1).

Rujukan derivation/derivation-report-v1.tex:
- Bab 1-3: 5 robot awal -> 2 join (robot 5 di t=8 s, robot 6 di t=25 s, masing-masing 2 edges)
  -> 3 make-before-break leave (robot 2 di t=51 s, robot 1 di t=73 s, robot 3 di t=95 s).
- Definisi 6.1 & Teorema 6.1, Pers. (6.4)-(6.5): jaminan keselamatan penuh d_min < d_k < d_max,
  konektivitas graf 100%, keterbatasan energi, serta audit interval switch vs TDADT.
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

from core.params import load_params  # noqa: E402
from core.reconfiguration import JoinRequest, LeaveRequest  # noqa: E402
from core.world import OpenFormationScenario, SimulationResult, run_open_formation  # noqa: E402
from _common import COL2, PALETTE, out_dir, save_figure, setup_ieee_style, write_log  # noqa: E402


CHARGING_PADS = np.array(
    [
        [-1.20, -3.55, 0.16],
        [-0.40, -3.55, 0.16],
        [0.40, -3.55, 0.16],
        [1.20, -3.55, 0.16],
        [1.20, -2.75, 0.16],
        [0.40, -2.75, 0.16],
        [-0.40, -2.75, 0.16],
    ],
    dtype=float,
)


def build_scenario(p, use_return_pads: bool = True) -> OpenFormationScenario:
    """Bangun skenario 7 robot 3D (selaras 100% dengan tolok ukur KTH _default_3d_scenario)."""
    desired = np.array(
        [
            [-1.70, -0.55, 1.80],
            [-0.90, 0.30, 2.35],
            [0.00, -0.35, 2.90],
            [0.90, 0.35, 2.25],
            [1.70, -0.50, 2.75],
            [1.95, 0.65, 3.15],
            [-1.95, 0.60, 2.75],
        ],
        dtype=float,
    )
    initial = np.array(
        [
            [-1.54156745, -0.25541417, 1.90457660],
            [-1.03694183, 0.23508372, 2.07695423],
            [-0.05068610, -0.10427534, 3.15892346],
            [0.66403073, 0.03840550, 2.38852536],
            [1.96516465, -0.66379969, 2.52102038],
            [0.40, -2.75, 0.16],
            [-0.40, -2.75, 0.16],
        ],
        dtype=float,
    )
    target_after_leave_2 = desired.copy()
    target_after_leave_2[0] = [-1.35, -0.45, 1.90]
    target_after_leave_2[1] = [-0.65, 0.25, 2.35]
    target_after_leave_2[3] = [0.65, 0.30, 2.30]
    target_after_leave_2[4] = [1.35, -0.45, 2.75]
    target_after_leave_2[5] = [1.60, 0.55, 3.10]
    target_after_leave_2[6] = [-1.60, 0.50, 2.70]

    return OpenFormationScenario(
        name="06_main_scenario",
        desired_positions=desired,
        initial_positions=initial,
        initial_velocities=np.zeros_like(initial),
        initial_active=np.array([True, True, True, True, True, False, False]),
        initial_edges=((0, 1), (1, 2), (2, 3), (3, 4)),
        join_requests=(
            JoinRequest(robot=5, time=8.0, num_edges=2),
            JoinRequest(robot=6, time=25.0, num_edges=2),
        ),
        leave_requests=(
            LeaveRequest(robot=2, time=51.0, target_desired_positions=target_after_leave_2),
            LeaveRequest(robot=1, time=73.0),
            LeaveRequest(robot=3, time=95.0),
        ),
        duration=123.0,
        dt=p.dt,
        d_min=p.d_min,
        d_max=p.d_max,
        return_pads=CHARGING_PADS if use_return_pads else None,
    )


def run_scenario(
    non_edge_collision: bool | None = None,
    asymmetric_join_staging: bool | None = None,
) -> tuple[OpenFormationScenario, SimulationResult]:
    p = load_params()
    scen = build_scenario(p, use_return_pads=True)
    res = run_open_formation(
        scen,
        p,
        non_edge_collision=non_edge_collision,
        asymmetric_join_staging=asymmetric_join_staging,
    )
    return scen, res


def main() -> None:
    setup_ieee_style()
    p = load_params()
    folder = out_dir("06_main_scenario")
    _, res = run_scenario(non_edge_collision=False, asymmetric_join_staging=False)
    ts = res.t

    # Gambar 1: Jarak min/maks edge aktif, error formasi, dan energi V_0 / W_bar
    fig1, axes = plt.subplots(3, 1, figsize=(COL2, 5.6), sharex=True)

    ax = axes[0]
    ax.plot(ts, res.max_active_edge_dist, color=PALETTE["blue"], lw=1.25, label=r"$\max_k d_k(t)$ active edges")
    ax.plot(ts, res.min_active_edge_dist, color=PALETTE["green"], lw=1.25, label=r"$\min_k d_k(t)$ active edges")
    ax.plot(
        ts,
        res.min_all_controlled_pair_dist,
        color=PALETTE["purple"],
        ls=":",
        lw=1.0,
        label=r"$\min_{i\neq j} d_{ij}(t)$ all team pairs",
    )
    ax.axhline(p.d_max, color=PALETTE["red"], ls="--", lw=0.9, label=r"$d_{\min}=0.45, d_{\max}=1.65$ m")
    ax.axhline(p.d_min, color=PALETTE["red"], ls="--", lw=0.9)
    for aud in res.switch_audits:
        if aud.kind in ("join_activate", "leave_complete"):
            c_ev = PALETTE["orange"] if aud.kind == "join_activate" else PALETTE["gray"]
            ax.axvline(aud.time, color=c_ev, ls="-.", lw=0.75, alpha=0.7)
    ax.set_ylabel("Distance (m)")
    ax.set_title("(a) Distance Safety Guarantees Throughout 7-Robot 3D Mission (123 s)")
    ax.legend(loc="upper right", ncol=2, fontsize=6.8, frameon=True, framealpha=0.9)

    ax = axes[1]
    ax.semilogy(ts, np.maximum(res.formation_error, 1e-6), color=PALETTE["blue"], lw=1.25)
    for aud in res.switch_audits:
        if aud.kind in ("join_activate", "leave_complete"):
            c_ev = PALETTE["orange"] if aud.kind == "join_activate" else PALETTE["gray"]
            ax.axvline(aud.time, color=c_ev, ls="-.", lw=0.75, alpha=0.7)
    ax.set_ylabel(r"$\|e_x(t)\|$ (m)")
    ax.set_title("(b) Formation Error (Log Scale)")

    ax = axes[2]
    ax.plot(ts, res.v0, color=PALETTE["blue"], lw=1.25, label=r"$V_{0,\sigma(t)}(t)$")
    ax.plot(ts, res.w_total, color=PALETTE["orange"], ls="--", lw=1.1, label=r"$\bar{W}_{\sigma(t)}(t)$")
    for aud in res.switch_audits:
        if aud.kind in ("join_activate", "leave_complete"):
            c_ev = PALETTE["orange"] if aud.kind == "join_activate" else PALETTE["gray"]
            ax.axvline(aud.time, color=c_ev, ls="-.", lw=0.75, alpha=0.7)
    ax.set_xlabel(r"Time $t$ (s)")
    ax.set_ylabel("Energy")
    ax.set_title("(c) Mechanical and BLF Energy Evolution Across Switching Modes")
    ax.legend(loc="upper right", frameon=True, framealpha=0.9)

    fig1.tight_layout()
    save_figure(fig1, folder, "fig_01_main_metrics")

    # Gambar 2: Potret 4 momen kunci formasi (t=6s, t=22s, t=48s, t=120s) dalam 3D
    snap_times = [6.0, 22.0, 48.0, 120.0]
    snap_titles = [
        "(a) t = 6 s (5 initial robots)",
        "(b) t = 22 s (+robot 5 active)",
        "(c) t = 48 s (7 full robots)",
        "(d) t = 120 s (4 robots post-leaves)",
    ]
    fig2 = plt.figure(figsize=(COL2, 4.5))
    for p_idx, (t_snap, stitle) in enumerate(zip(snap_times, snap_titles)):
        ax = fig2.add_subplot(2, 2, p_idx + 1, projection="3d")
        k = int(np.argmin(np.abs(ts - t_snap)))
        pk = res.positions[k]
        act = res.active_mask[k]
        for i, j in res.established_edges_history[k]:
            ax.plot([pk[i, 0], pk[j, 0]], [pk[i, 1], pk[j, 1]], [pk[i, 2], pk[j, 2]], color=PALETTE["blue"], lw=1.5)
        for r in range(7):
            col = PALETTE["blue"] if act[r] else PALETTE["gray"]
            ax.scatter([pk[r, 0]], [pk[r, 1]], [pk[r, 2]], color=col, s=34)
            ax.text(pk[r, 0], pk[r, 1], pk[r, 2] + 0.16, str(r), fontsize=7.0, ha="center")
        ax.set_xlim(-2.6, 2.6)
        ax.set_ylim(-3.6, 1.5)
        ax.set_zlim(0.0, 3.6)
        ax.view_init(elev=22, azim=-56)
        ax.set_title(stitle, fontsize=8.5)
        ax.set_xlabel("x")
        ax.set_ylabel("y")
        ax.set_zlabel("z")
    fig2.tight_layout()
    save_figure(fig2, folder, "fig_02_3d_snapshots")

    # Ringkasan audit switch & TDADT
    dmin_act = float(np.min(res.min_active_edge_dist))
    dmax_act = float(np.max(res.max_active_edge_dist))
    dmin_all = float(np.min(res.min_all_controlled_pair_dist))
    finite_margins = res.min_prosp_margin[np.isfinite(res.min_prosp_margin)]
    smin_prosp = float(np.min(finite_margins)) if len(finite_margins) else np.inf
    max_u = float(np.max(np.linalg.norm(res.controls, axis=2)))
    joined = [a.robot for a in res.switch_audits if a.kind == "join_activate"]
    left = [a.robot for a in res.switch_audits if a.kind == "leave_complete"]

    sw_times = [a.time for a in res.switch_audits if a.kind in ("join_activate", "leave_complete")]
    min_dt_sw = float(np.min(np.diff(sw_times))) if len(sw_times) >= 2 else np.inf

    rows = [
        ["Def. 1.1: rentang jarak edge aktif", "(0.45, 1.65) m", f"[{dmin_act:.4f}, {dmax_act:.4f}] m", "LULUS" if (dmin_act > p.d_min and dmax_act < p.d_max) else "GAGAL"],
        ["Audit jarak minimum semua pasangan tim (non-edge)", "> 0.45 m", f"{dmin_all:.4f} m", "LULUS" if dmin_all > p.d_min else "PERHATIAN"],
        ["Lema 5.3: margin minimum prospective edge", "> 0 m", f"{smin_prosp:.4f} m", "LULUS" if smin_prosp > 0.0 else "GAGAL"],
        ["Konektivitas graf sepanjang 123 s", "100% terhubung", f"{bool(np.all(res.connected_history))}", "LULUS" if bool(np.all(res.connected_history)) else "GAGAL"],
        ["Rekonfigurasi tuntas (2 join + 3 leave)", "join=[5,6], leave=[2,1,3]", f"join={joined}, leave={left}", "LULUS" if (joined == [5, 6] and left == [2, 1, 3]) else "GAGAL"],
        ["Teorema 6.1: error akhir |e_x(123s)|", "< 0.05 m", f"{res.formation_error[-1]:.4e} m", "LULUS" if res.formation_error[-1] < 0.05 else "GAGAL"],
        ["Interval minimum antar-switch aktif", "audit TDADT", f"{min_dt_sw:.2f} s", "INFO"],
        ["Puncak usaha kontrol max||u_i||", "audit aktuator", f"{max_u:.2f} m/s^2", "INFO"],
        ["Waktu komputasi kontroler (tanpa Hessian)", "ms / langkah", f"{res.avg_ctrl_step_ms:.4f} ms", "INFO"],
    ]

    ev_rows = [
        [
            f"{a.time:.2f} s",
            a.kind,
            str(a.robot),
            str(a.edges_added),
            str(a.edges_removed),
            f"{a.v0_before:.3f} -> {a.v0_after:.3f}",
            "Ya" if a.connected_after else "TIDAK",
        ]
        for a in res.switch_audits
    ]

    write_log(
        folder=folder,
        title="Skenario 06 — Skenario Utama Tim Terbuka 7 Robot 3D (100% Teori Murni v1)",
        summary_lines=[
            f"Parameter: alpha={p.alpha}, beta={p.beta}, k_d={p.k_d}, c={p.c_level}, c_rho={p.c_rho}, lambda_rho={p.lambda_rho}, eps_rho={p.eps_rho}.",
            "Saklar: non_edge_collision=False, asymmetric_join_staging=False (100% teori murni v1).",
        ],
        headers=["Besaran / Sifat Teori", "Target / Rumus", "Hasil Numerik", "Status"],
        rows=rows,
        extra_sections=[
            (
                "Daftar Lengkap Event Switch (Join & Make-Before-Break Leave)",
                ["Waktu", "Jenis Event", "Robot", "Edge Ditambah", "Edge Dilepas", "V_0^- -> V_0^+", "Terhubung"],
                ev_rows,
            )
        ],
    )


if __name__ == "__main__":
    main()
