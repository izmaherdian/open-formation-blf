"""Utilitas animasi bersama 3D + tampak atas XY (GIF + MP4 HD via ffmpeg)."""

from __future__ import annotations

import shutil
import subprocess
import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from core.world import SimulationResult  # noqa: E402
from _common import PALETTE, setup_ieee_style  # noqa: E402


def render_open_formation_animation(
    result: SimulationResult,
    out_folder: Path,
    stem: str,
    title: str,
    fps: int = 18,
    max_frames: int = 180,
    pads: np.ndarray | None = None,
    elev: float = 24.0,
    azim: float = -58.0,
) -> tuple[Path, Path | None]:
    """Render animasi dua panel (3D perspektif + tampak atas XY) menjadi GIF dan MP4 HD."""
    setup_ieee_style()
    n_total = len(result.t)
    step = max(1, n_total // max_frames)
    frame_indices = list(range(0, n_total, step))
    if frame_indices[-1] != n_total - 1:
        frame_indices.append(n_total - 1)

    pos = result.positions
    x_min, x_max = float(pos[:, :, 0].min()) - 0.55, float(pos[:, :, 0].max()) + 0.55
    y_min, y_max = float(pos[:, :, 1].min()) - 0.55, float(pos[:, :, 1].max()) + 0.55
    z_min, z_max = max(0.0, float(pos[:, :, 2].min()) - 0.35), float(pos[:, :, 2].max()) + 0.45

    n_robots = pos.shape[1]
    trail_len = max(15, int(round(2.5 / max(result.t[1] - result.t[0], 1e-6))))

    tmp_dir = Path(tempfile.mkdtemp(prefix="omrs_anim_"))
    png_frames: list[Path] = []

    try:
        for f_idx, k in enumerate(frame_indices):
            fig = plt.figure(figsize=(8.6, 4.1), dpi=140)
            ax3d = fig.add_subplot(1, 2, 1, projection="3d")
            ax2d = fig.add_subplot(1, 2, 2)

            p_k = pos[k]
            act_k = result.active_mask[k]
            stg_k = result.staging_mask[k]
            est_edges = result.established_edges_history[k]
            prosp_edges = result.prospective_edges_history[k]

            # Gambar pad pengisian (jika ada)
            if pads is not None:
                ax3d.scatter(
                    pads[:, 0], pads[:, 1], pads[:, 2],
                    marker="s", s=34, color=PALETTE["gray"], alpha=0.35, label="Pad",
                )
                ax2d.scatter(
                    pads[:, 0], pads[:, 1],
                    marker="s", s=34, color=PALETTE["gray"], alpha=0.35,
                )

            # Gambar edge aktif (biru solid)
            for i, j in est_edges:
                ax3d.plot(
                    [p_k[i, 0], p_k[j, 0]],
                    [p_k[i, 1], p_k[j, 1]],
                    [p_k[i, 2], p_k[j, 2]],
                    color=PALETTE["blue"], lw=1.8,
                )
                ax2d.plot(
                    [p_k[i, 0], p_k[j, 0]],
                    [p_k[i, 1], p_k[j, 1]],
                    color=PALETTE["blue"], lw=1.8,
                )

            # Gambar prospective / bridging edge (oranye/hijau putus-putus + label rho)
            for (i, j), (rho_val, purpose) in prosp_edges.items():
                col = PALETTE["orange"] if purpose == "join" else PALETTE["green"]
                ax3d.plot(
                    [p_k[i, 0], p_k[j, 0]],
                    [p_k[i, 1], p_k[j, 1]],
                    [p_k[i, 2], p_k[j, 2]],
                    color=col, ls="--", lw=1.7,
                )
                ax2d.plot(
                    [p_k[i, 0], p_k[j, 0]],
                    [p_k[i, 1], p_k[j, 1]],
                    color=col, ls="--", lw=1.7,
                )
                mid = 0.5 * (p_k[i] + p_k[j])
                ax2d.text(
                    mid[0], mid[1] + 0.08,
                    f"{purpose}\nρ={rho_val:.2f}",
                    fontsize=6.5, color=col, ha="center",
                    bbox={"facecolor": "white", "alpha": 0.7, "edgecolor": "none", "pad": 0.8},
                )

            # Gambar jejak lintasan dan posisi robot
            k0 = max(0, k - trail_len)
            for r in range(n_robots):
                if act_k[r]:
                    col, mk, sz = PALETTE["blue"], "o", 52
                elif stg_k[r]:
                    col, mk, sz = PALETTE["orange"], "^", 62
                else:
                    col, mk, sz = PALETTE["gray"], "o", 36

                if act_k[r] or stg_k[r]:
                    ax3d.plot(
                        pos[k0 : k + 1, r, 0],
                        pos[k0 : k + 1, r, 1],
                        pos[k0 : k + 1, r, 2],
                        color=col, alpha=0.28, lw=0.9,
                    )
                    ax2d.plot(
                        pos[k0 : k + 1, r, 0],
                        pos[k0 : k + 1, r, 1],
                        color=col, alpha=0.28, lw=0.9,
                    )

                ax3d.scatter([p_k[r, 0]], [p_k[r, 1]], [p_k[r, 2]], color=col, marker=mk, s=sz, zorder=6)
                ax3d.text(p_k[r, 0], p_k[r, 1], p_k[r, 2] + 0.14, f"{r}", fontsize=7.5, fontweight="bold", ha="center")
                ax2d.scatter([p_k[r, 0]], [p_k[r, 1]], color=col, marker=mk, s=sz, zorder=6)
                ax2d.text(p_k[r, 0] + 0.09, p_k[r, 1] + 0.09, f"{r}", fontsize=7.5, fontweight="bold")

            # Format sumbu
            ax3d.set_xlim(x_min, x_max)
            ax3d.set_ylim(y_min, y_max)
            ax3d.set_zlim(z_min, z_max)
            ax3d.view_init(elev=elev, azim=azim)
            ax3d.set_xlabel("x (m)")
            ax3d.set_ylabel("y (m)")
            ax3d.set_zlabel("z (m)")
            ax3d.set_title("Tampak 3D")

            ax2d.set_xlim(x_min, x_max)
            ax2d.set_ylim(y_min, y_max)
            ax2d.set_aspect("equal", adjustable="box")
            ax2d.set_xlabel("x (m)")
            ax2d.set_ylabel("y (m)")
            ax2d.set_title("Proyeksi XY (Tampak Atas)")

            # Header status real-time
            n_act = int(np.sum(act_k))
            d_lo = result.min_active_edge_dist[k]
            d_hi = result.max_active_edge_dist[k]
            conn_txt = "TERHUBUNG" if result.connected_history[k] else "PUTUS!"
            fig.suptitle(
                f"{title}  |  t = {result.t[k]:5.2f} s  |  Aktif: {n_act}  |  "
                f"d_edge: [{d_lo:.2f}, {d_hi:.2f}] m  |  Graf: {conn_txt}",
                fontsize=9.0,
                fontweight="bold",
            )
            fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
            frame_path = tmp_dir / f"frame_{f_idx:04d}.png"
            fig.savefig(frame_path, dpi=140)
            plt.close(fig)
            png_frames.append(frame_path)

        # Simpan GIF via Pillow
        gif_path = out_folder / f"{stem}.gif"
        imgs = [Image.open(fp).convert("P", palette=Image.ADAPTIVE) for fp in png_frames]
        imgs[0].save(
            gif_path,
            save_all=True,
            append_images=imgs[1:],
            duration=int(round(1000.0 / fps)),
            loop=0,
        )

        # Simpan MP4 HD via ffmpeg (jika tersedia)
        mp4_path: Path | None = None
        if shutil.which("ffmpeg") is not None:
            mp4_path = out_folder / f"{stem}.mp4"
            cmd = [
                "ffmpeg",
                "-y",
                "-framerate",
                str(fps),
                "-i",
                str(tmp_dir / "frame_%04d.png"),
                "-vf",
                "pad=ceil(iw/2)*2:ceil(ih/2)*2",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-crf",
                "19",
                str(mp4_path),
            ]
            subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        return gif_path, mp4_path
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)
