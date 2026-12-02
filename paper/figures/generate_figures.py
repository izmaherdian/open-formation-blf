"""Generator gambar vektor publikasi untuk paper 6 halaman IEEE L-CSS.

Menghasilkan tepat 2 figur simulasi utama (lebar 2 kolom IEEE = 7.16 in):
1. `paper/figures/fig_point_mass_7r.{pdf,png}`:
   - Baris atas (3 panel): jarak edge aktif, error formasi (log), puncak percepatan |u_i| (log)
     membandingkan KTH [1] vs Proposed pada skenario 7 robot 3D (123 s).
   - Baris bawah (4 panel 3D): potret formasi pada t = 6, 22, 48, 120 s.
2. `paper/figures/fig_quadrotor_6dof.{pdf,png}`:
   - 3 panel sejajar: jarak edge aktif 6-DoF, error formasi 6-DoF (bebas chattering),
     dan diagram batang waktu komputasi & metrik fisik (dengan label nilai eksak).
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import matplotlib.gridspec as gridspec
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_ROOT = REPO_ROOT / "sim"
RUN_ROOT = SIM_ROOT / "run"
FIG_DIR = Path(__file__).resolve().parent

for _p in (str(SIM_ROOT), str(RUN_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from _common import COL2, PALETTE, setup_ieee_style  # noqa: E402
from baseline_sekercioglu_adapter import (  # noqa: E402
    convert_ours_point_mass_to_metrics,
    run_kth_baseline,
    run_ours_on_quadrotor,
)
from core.params import load_params  # noqa: E402
from core.world import run_open_formation  # noqa: E402


def _load_build_scenario():
    """Muat build_scenario dari sim/run/06_main_scenario/run.py tanpa tabrakan nama modul."""
    mod_path = RUN_ROOT / "06_main_scenario" / "run.py"
    spec = importlib.util.spec_from_file_location("scen06_mod", mod_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.build_scenario


def _save_pdf_png(fig: plt.Figure, stem: str) -> None:
    """Simpan figur sebagai PDF vektor + PNG 300 DPI untuk inspeksi visual."""
    pdf_path = FIG_DIR / f"{stem}.pdf"
    png_path = FIG_DIR / f"{stem}.png"
    fig.savefig(pdf_path, format="pdf", bbox_inches="tight", pad_inches=0.03)
    fig.savefig(png_path, format="png", dpi=300, bbox_inches="tight", pad_inches=0.03)
    plt.close(fig)
    print(f"Saved: {pdf_path.name}, {png_path.name}")


def main() -> None:
    setup_ieee_style()
    plt.rcParams.update(
        {
            "font.size": 8.0,
            "axes.titlesize": 8.2,
            "axes.labelsize": 8.0,
            "xtick.labelsize": 7.2,
            "ytick.labelsize": 7.2,
            "legend.fontsize": 6.8,
        }
    )

    p = load_params()
    build_scenario = _load_build_scenario()
    scen_ours = build_scenario(p, use_return_pads=True)

    # =========================================================================
    # 1. Jalankan 7-robot 3D point_mass (KTH [1] vs Proposed)
    # =========================================================================
    kth_pm, _ = run_kth_baseline(dynamics="point_mass")
    ours_raw = run_open_formation(
        scen_ours, p, non_edge_collision=False, asymmetric_join_staging=False
    )
    ours_pm = convert_ours_point_mass_to_metrics(ours_raw)

    # Kumpulkan waktu switch Proposed untuk penanda vertikal halus
    join_times = [a.time for a in ours_raw.switch_audits if a.kind == "join_activate"]
    leave_times = [a.time for a in ours_raw.switch_audits if a.kind == "leave_complete"]

    fig1 = plt.figure(figsize=(COL2, 3.52))
    outer = gridspec.GridSpec(2, 1, height_ratios=[1.0, 1.02], hspace=0.50, figure=fig1)
    top_gs = gridspec.GridSpecFromSubplotSpec(1, 3, subplot_spec=outer[0], wspace=0.40)
    bot_gs = gridspec.GridSpecFromSubplotSpec(1, 4, subplot_spec=outer[1], wspace=0.06)

    # --- Panel (a): Jarak edge aktif ---
    ax0 = fig1.add_subplot(top_gs[0])
    ax0.plot(kth_pm.t, kth_pm.max_active_edge_dist, color=PALETTE["orange"], ls="--", lw=1.0, label="Şekercioğlu [1] max/min")
    ax0.plot(kth_pm.t, kth_pm.min_active_edge_dist, color=PALETTE["orange"], ls=":", lw=0.95)
    ax0.plot(ours_pm.t, ours_pm.max_active_edge_dist, color=PALETTE["blue"], lw=1.15, label="Proposed max")
    ax0.plot(ours_pm.t, ours_pm.min_active_edge_dist, color=PALETTE["green"], lw=1.15, label="Proposed min")
    ax0.axhline(p.d_max, color=PALETTE["red"], ls="--", lw=0.8)
    ax0.axhline(p.d_min, color=PALETTE["red"], ls="--", lw=0.8)
    for jt in join_times:
        ax0.axvline(jt, color=PALETTE["orange"], ls="-.", lw=0.55, alpha=0.55)
    for lt in leave_times:
        ax0.axvline(lt, color=PALETTE["gray"], ls="-.", lw=0.55, alpha=0.55)
    ax0.set_xlim(0, 123)
    ax0.set_ylim(0.32, 1.78)
    ax0.set_xlabel(r"Time $t$ (s)")
    ax0.set_ylabel("Distance (m)")
    ax0.set_title("(a) Active-Edge Distances")
    ax0.legend(loc="lower right", bbox_to_anchor=(0.99, 0.11), fontsize=5.6, frameon=True, framealpha=0.92, handlelength=1.25, labelspacing=0.22)

    # --- Panel (b): Error formasi (log) ---
    ax1 = fig1.add_subplot(top_gs[1])
    ax1.semilogy(kth_pm.t, np.maximum(kth_pm.formation_error, 1e-7), color=PALETTE["orange"], ls="--", lw=1.05, label="Şekercioğlu et al. [1]")
    ax1.semilogy(ours_pm.t, np.maximum(ours_pm.formation_error, 1e-7), color=PALETTE["blue"], lw=1.15, label="Proposed")
    for jt in join_times:
        ax1.axvline(jt, color=PALETTE["orange"], ls="-.", lw=0.55, alpha=0.55)
    for lt in leave_times:
        ax1.axvline(lt, color=PALETTE["gray"], ls="-.", lw=0.55, alpha=0.55)
    ax1.set_xlim(0, 123)
    ax1.set_ylim(5e-8, 5.0)
    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel(r"$|e_x(t)|$ (m)")
    ax1.set_title("(b) Formation Error")
    ax1.legend(loc="lower left", fontsize=5.7, frameon=True, framealpha=0.92)

    # --- Panel (c): Puncak kontrol |u_i| (log) ---
    ax2 = fig1.add_subplot(top_gs[2])
    u_kth = np.max(np.linalg.norm(kth_pm.controls, axis=2), axis=1)
    u_ours = np.max(np.linalg.norm(ours_pm.controls, axis=2), axis=1)
    ax2.semilogy(kth_pm.t, np.maximum(u_kth, 1e-4), color=PALETTE["orange"], ls="--", lw=1.0, label=f"Şekercioğlu [1] ({kth_pm.max_control_norm:.1f})")
    ax2.semilogy(ours_pm.t, np.maximum(u_ours, 1e-4), color=PALETTE["blue"], lw=1.15, label=f"Proposed ({ours_pm.max_control_norm:.1f})")
    ax2.set_xlim(0, 123)
    ax2.set_ylim(1e-4, 120.0)
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"$\max_i |u_i|$ ($\mathrm{m/s^2}$)")
    ax2.set_title("(c) Peak Control Effort")
    ax2.legend(loc="upper right", fontsize=5.6, frameon=True, framealpha=0.92)

    # --- Baris bawah: 4 potret 3D formasi Proposed ---
    snap_times = [6.0, 22.0, 48.0, 120.0]
    snap_titles = [
        "(d) t=6 s (5 robots)",
        "(e) t=22 s (+robot 5)",
        "(f) t=48 s (7 robots)",
        "(g) t=120 s (4 robots)",
    ]
    ts = ours_raw.t
    for idx, (t_snap, stitle) in enumerate(zip(snap_times, snap_titles)):
        ax3d = fig1.add_subplot(bot_gs[idx], projection="3d")
        k = int(np.argmin(np.abs(ts - t_snap)))
        pk = ours_raw.positions[k]
        act = ours_raw.active_mask[k]
        for i, j in ours_raw.established_edges_history[k]:
            ax3d.plot(
                [pk[i, 0], pk[j, 0]],
                [pk[i, 1], pk[j, 1]],
                [pk[i, 2], pk[j, 2]],
                color=PALETTE["blue"],
                lw=1.35,
            )
        for r in range(7):
            col = PALETTE["blue"] if act[r] else PALETTE["gray"]
            sz = 24 if act[r] else 14
            ax3d.scatter([pk[r, 0]], [pk[r, 1]], [pk[r, 2]], color=col, s=sz, depthshade=False)
            ax3d.text(pk[r, 0], pk[r, 1], pk[r, 2] + 0.22, str(r), fontsize=6.2, ha="center", color="black" if act[r] else PALETTE["gray"])
        ax3d.set_xlim(-2.4, 2.4)
        ax3d.set_ylim(-3.6, 1.2)
        ax3d.set_zlim(0.0, 3.6)
        ax3d.set_xticks([-2, 0, 2])
        ax3d.set_yticks([-3, -1, 1])
        ax3d.set_zticks([0, 2, 4])
        ax3d.tick_params(axis="both", which="major", labelsize=6.0, pad=0.5)
        ax3d.view_init(elev=22, azim=-56)
        ax3d.set_title(stitle, fontsize=7.6, pad=1.0)
        ax3d.set_xlabel("x", fontsize=6.5, labelpad=-4)
        ax3d.set_ylabel("y", fontsize=6.5, labelpad=-4)
        if idx == 3:
            ax3d.set_zlabel("z", fontsize=6.5, labelpad=-5)
        else:
            ax3d.set_zlabel("")

    _save_pdf_png(fig1, "fig_point_mass_7r")

    # =========================================================================
    # 2. Jalankan 6-DoF quadrotor_rotor (KTH [1] vs Proposed)
    # =========================================================================
    kth_q, _ = run_kth_baseline(dynamics="quadrotor_rotor")
    ours_q = run_ours_on_quadrotor(
        scen_ours,
        p,
        dynamics="quadrotor_rotor",
        non_edge_collision=False,
        asymmetric_join_staging=False,
        kp_scale=0.50,
    )

    fig2, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(COL2, 1.88))

    ax1.plot(kth_q.t, kth_q.max_active_edge_dist, color=PALETTE["orange"], ls="--", lw=1.0, label="Şekercioğlu [1] max/min")
    ax1.plot(kth_q.t, kth_q.min_active_edge_dist, color=PALETTE["orange"], ls=":", lw=0.95)
    ax1.plot(ours_q.t, ours_q.max_active_edge_dist, color=PALETTE["blue"], lw=1.15, label="Proposed max")
    ax1.plot(ours_q.t, ours_q.min_active_edge_dist, color=PALETTE["green"], lw=1.15, label="Proposed min")
    ax1.axhline(p.d_max, color=PALETTE["red"], ls="--", lw=0.8)
    ax1.axhline(p.d_min, color=PALETTE["red"], ls="--", lw=0.8)
    ax1.set_xlim(0, 123)
    ax1.set_ylim(0.32, 1.78)
    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel("Distance (m)")
    ax1.set_title("(a) 6-DoF Active-Edge Distances")
    ax1.legend(loc="lower right", bbox_to_anchor=(0.99, 0.11), fontsize=5.5, frameon=True, framealpha=0.92, handlelength=1.25, labelspacing=0.22)

    ax2.semilogy(kth_q.t, np.maximum(kth_q.formation_error, 1e-7), color=PALETTE["orange"], ls="--", lw=1.05, label="Şekercioğlu et al. [1]")
    ax2.semilogy(ours_q.t, np.maximum(ours_q.formation_error, 1e-7), color=PALETTE["blue"], lw=1.15, label="Proposed")
    ax2.axvspan(55.0, 73.0, color=PALETTE["orange"], alpha=0.10)
    ax2.annotate(
        "Chatter in [1]",
        xy=(64.0, 1.6e-2),
        xytext=(31.0, 1.5e-5),
        arrowprops={"arrowstyle": "->", "lw": 0.65, "color": PALETTE["orange"]},
        fontsize=6.0,
        color=PALETTE["orange"],
    )
    ax2.set_xlim(0, 123)
    ax2.set_ylim(5e-8, 5.0)
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"$|e_x(t)|$ (m)")
    ax2.set_title("(b) 6-DoF Formation Error")
    ax2.legend(loc="lower left", fontsize=5.7, frameon=True, framealpha=0.92)

    # Print exact timing & metrics agar Table I & Fig. 5(c) 100% konsisten
    print(
        f"PM compute: KTH={kth_pm.avg_ctrl_step_ms:.4f} ms, Ours={ours_pm.avg_ctrl_step_ms:.4f} ms "
        f"(speedup={kth_pm.avg_ctrl_step_ms/ours_pm.avg_ctrl_step_ms:.2f}x)"
    )
    print(
        f"6-DoF compute: KTH={kth_q.avg_ctrl_step_ms:.4f} ms, Ours={ours_q.avg_ctrl_step_ms:.4f} ms "
        f"(speedup={kth_q.avg_ctrl_step_ms/ours_q.avg_ctrl_step_ms:.2f}x)"
    )

    cats = ["Compute\n(ms/step)", "Peak |u|\n(x0.1 m/s$^2$)", "Attitude\n(x0.1 deg)"]
    vals_kth = [kth_q.avg_ctrl_step_ms, 0.1 * kth_q.max_control_norm, 0.1 * kth_q.max_attitude_error_deg]
    vals_ours = [ours_q.avg_ctrl_step_ms, 0.1 * ours_q.max_control_norm, 0.1 * ours_q.max_attitude_error_deg]
    lbl_kth = [f"{kth_q.avg_ctrl_step_ms:.2f}", f"{kth_q.max_control_norm:.1f}", f"{kth_q.max_attitude_error_deg:.1f}°"]
    lbl_ours = [f"{ours_q.avg_ctrl_step_ms:.2f}", f"{ours_q.max_control_norm:.1f}", f"{ours_q.max_attitude_error_deg:.1f}°"]

    x_pos = np.arange(len(cats))
    w_bar = 0.34
    b1 = ax3.bar(x_pos - w_bar / 2, vals_kth, width=w_bar, color=PALETTE["orange"], alpha=0.85, label="Şekercioğlu [1]")
    b2 = ax3.bar(x_pos + w_bar / 2, vals_ours, width=w_bar, color=PALETTE["blue"], alpha=0.88, label="Proposed")
    for bar, txt in zip(b1, lbl_kth):
        ax3.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.04, txt, ha="center", va="bottom", fontsize=6.0)
    for bar, txt in zip(b2, lbl_ours):
        ax3.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.04, txt, ha="center", va="bottom", fontsize=6.0)
    ax3.set_xticks(x_pos)
    ax3.set_xticklabels(cats, fontsize=6.6)
    ax3.set_ylim(0, max(max(vals_kth), max(vals_ours)) * 1.25)
    ax3.set_ylabel("Scaled value")
    ax3.set_title("(c) 6-DoF Compute & Physical")
    ax3.legend(loc="upper left", fontsize=6.4, frameon=True, framealpha=0.88)

    fig2.tight_layout()
    _save_pdf_png(fig2, "fig_quadrotor_6dof")


if __name__ == "__main__":
    main()
