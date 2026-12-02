"""Render animasi perbandingan berdampingan 3D: KTH asli (v0) vs Kita bebas kecepatan (v1)."""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

SIM_ROOT = Path(__file__).resolve().parents[2]
RUN_ROOT = Path(__file__).resolve().parents[1]
for _p in (str(SIM_ROOT), str(RUN_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from _common import PALETTE, out_dir, setup_ieee_style  # noqa: E402
from baseline_sekercioglu_adapter import convert_ours_point_mass_to_metrics, run_kth_baseline  # noqa: E402
from core.params import load_params  # noqa: E402
from core.world import run_open_formation  # noqa: E402

# Impor helper skenario 7 robot dari 06_main_scenario
sys.path.insert(0, str(RUN_ROOT / "06_main_scenario"))
from run import CHARGING_PADS, build_scenario  # noqa: E402


def render_side_by_side(kth_m, ours_m, folder: Path, fps: int = 20, max_frames: int = 200) -> tuple[Path, Path | None]:
    """Render dua panel 3D berdampingan (Kiri: KTH v0, Kanan: Kita v1) ke GIF + MP4 HD."""
    setup_ieee_style()
    n_total = min(len(kth_m.t), len(ours_m.t))
    step = max(1, n_total // max_frames)
    idxs = list(range(0, n_total, step))
    if idxs[-1] != n_total - 1:
        idxs.append(n_total - 1)

    tmp_dir = Path(tempfile.mkdtemp(prefix="omrs_cmp_"))
    pngs: list[Path] = []
    try:
        for f_i, k in enumerate(idxs):
            fig = plt.figure(figsize=(9.2, 4.3), dpi=135)
            panels = [
                (fig.add_subplot(1, 2, 1, projection="3d"), kth_m, "Şekercioğlu et al. [1] (v_i, v_j + Hessian)"),
                (fig.add_subplot(1, 2, 2, projection="3d"), ours_m, "Proposed (Position-Only + Passive Filter)"),
            ]
            for ax, m, subtitle in panels:
                pk = m.positions[k]
                act = m.active_mask[k]
                stg = m.staging_mask[k]
                ax.scatter(
                    CHARGING_PADS[:, 0], CHARGING_PADS[:, 1], CHARGING_PADS[:, 2],
                    marker="s", s=26, color=PALETTE["gray"], alpha=0.32,
                )
                for i, j in m.established_edges_history[k]:
                    ax.plot([pk[i, 0], pk[j, 0]], [pk[i, 1], pk[j, 1]], [pk[i, 2], pk[j, 2]], color=PALETTE["blue"], lw=1.6)
                for (i, j), (_, purpose) in m.prospective_edges_history[k].items():
                    col = PALETTE["orange"] if purpose == "join" else PALETTE["green"]
                    ax.plot([pk[i, 0], pk[j, 0]], [pk[i, 1], pk[j, 1]], [pk[i, 2], pk[j, 2]], color=col, ls="--", lw=1.4)
                for r in range(7):
                    if act[r]:
                        col, mk, sz = PALETTE["blue"], "o", 44
                    elif stg[r]:
                        col, mk, sz = PALETTE["orange"], "^", 52
                    else:
                        col, mk, sz = PALETTE["gray"], "o", 28
                    ax.scatter([pk[r, 0]], [pk[r, 1]], [pk[r, 2]], color=col, marker=mk, s=sz)
                    ax.text(pk[r, 0], pk[r, 1], pk[r, 2] + 0.16, str(r), fontsize=7.0, ha="center")

                ax.set_xlim(-2.6, 2.6)
                ax.set_ylim(-3.6, 1.5)
                ax.set_zlim(0.0, 3.6)
                ax.view_init(elev=22, azim=-56)
                ax.set_xlabel("x (m)")
                ax.set_ylabel("y (m)")
                ax.set_zlabel("z (m)")
                d_lo = m.min_active_edge_dist[k]
                d_hi = m.max_active_edge_dist[k]
                ax.set_title(f"{subtitle}\nd_edge: [{d_lo:.2f}, {d_hi:.2f}] m | ||e||={m.formation_error[k]:.3f} m", fontsize=8.0)

            fig.suptitle(f"7-Robot 3D Open-Formation Comparison — t = {ours_m.t[k]:5.2f} s", fontsize=9.5, fontweight="bold")
            fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
            fp = tmp_dir / f"frame_{f_i:04d}.png"
            fig.savefig(fp, dpi=135)
            plt.close(fig)
            pngs.append(fp)

        gif_path = folder / "anim_07_sekercioglu_vs_ours.gif"
        imgs = [Image.open(p).convert("P", palette=Image.ADAPTIVE) for p in pngs]
        imgs[0].save(gif_path, save_all=True, append_images=imgs[1:], duration=int(round(1000.0 / fps)), loop=0)

        mp4_path: Path | None = None
        if shutil.which("ffmpeg") is not None:
            mp4_path = folder / "anim_07_sekercioglu_vs_ours.mp4"
            subprocess.run(
                [
                    "ffmpeg", "-y", "-framerate", str(fps),
                    "-i", str(tmp_dir / "frame_%04d.png"),
                    "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2",
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "19",
                    str(mp4_path),
                ],
                check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
        return gif_path, mp4_path
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> None:
    p = load_params()
    folder = out_dir("07_baselines")
    kth_pm, _ = run_kth_baseline(dynamics="point_mass")
    ours_res = run_open_formation(build_scenario(p, use_return_pads=True), p)
    ours_pm = convert_ours_point_mass_to_metrics(ours_res)
    gif_p, mp4_p = render_side_by_side(kth_pm, ours_pm, folder)
    print(f"Animasi perbandingan tersimpan: {gif_p} | {mp4_p}")


if __name__ == "__main__":
    main()
