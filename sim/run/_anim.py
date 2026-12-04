"""Animasi minimal gaya IEEE: panel robot (3D / garis 1D) + 1-2 grafik waktu sinkron (GIF + MP4).

Tanpa kotak rumus/label berwarna; teks berbahasa Inggris, font serif, warna muted.
Komentar tetap Bahasa Indonesia.
"""

from __future__ import annotations

import shutil
import subprocess
import tempfile
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from _common import COL2, PALETTE, setup_ieee_style  # noqa: E402

INK = PALETTE["dark"]
ACCENT = PALETTE["blue"]
LIMIT = PALETTE["red"]
SOFT = PALETTE["gray"]


@dataclass
class Series:
    """Satu kurva pada grafik waktu."""

    values: np.ndarray
    label: str
    color: str = INK
    style: str = "-"


@dataclass
class TimePlot:
    """Satu grafik waktu di sisi kanan; `hlines` = garis batas konstan (nilai, label)."""

    series: Sequence[Series]
    ylabel: str
    log: bool = False
    hlines: Sequence[tuple[float, str]] = field(default_factory=tuple)
    ylim: tuple[float, float] | None = None
    formula: str = ""  # rumus yang diverifikasi grafik ini, ditulis di atas grafik


def _frame_indices(n_total: int, max_frames: int) -> list[int]:
    if n_total <= max_frames:
        return list(range(n_total))
    idx = np.unique(np.linspace(0, n_total - 1, max_frames).round().astype(int))
    return [int(i) for i in idx]


def _draw_robots_3d(ax, res, k: int, lims, elev: float, azim: float, trail: int) -> None:
    pos = res.positions
    p_k = pos[k]
    act = res.active_mask[k]
    stg = res.staging_mask[k]
    for i, j in res.established_edges_history[k]:
        ax.plot(*[[p_k[i, a], p_k[j, a]] for a in range(3)], color=INK, lw=1.0)
    for (i, j), _val in res.prospective_edges_history[k].items():
        ax.plot(*[[p_k[i, a], p_k[j, a]] for a in range(3)], color=ACCENT, lw=1.0, ls="--")
    k0 = max(0, k - trail)
    (x0, x1), (y0, y1), (z0, z1) = lims
    inside = lambda p: x0 <= p[0] <= x1 and y0 <= p[1] <= y1 and z0 <= p[2] <= z1  # noqa: E731
    for r in range(pos.shape[1]):
        if not inside(p_k[r]):
            continue
        if act[r] or stg[r]:
            tr = pos[k0 : k + 1, r]
            tr = tr[[inside(q) for q in tr]]
            ax.plot(tr[:, 0], tr[:, 1], tr[:, 2], color=SOFT, lw=0.5)
        if act[r]:
            ax.scatter(*p_k[r], s=22, color=INK, depthshade=False)
        elif stg[r]:
            ax.scatter(*p_k[r], s=22, facecolors="white", edgecolors=ACCENT, linewidths=0.9, depthshade=False)
        else:
            ax.scatter(*p_k[r], s=12, color=PALETTE["light"], depthshade=False)
        ax.text(p_k[r, 0], p_k[r, 1], p_k[r, 2] + 0.1, str(r), fontsize=6.5, ha="center", color=INK)
    (x0, x1), (y0, y1), (z0, z1) = lims
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_zlim(z0, z1)
    ax.view_init(elev=elev, azim=azim)
    ax.set_box_aspect((x1 - x0, y1 - y0, z1 - z0), zoom=1.05)
    ax.set_xlabel("$x$ (m)", labelpad=-8)
    ax.set_ylabel("$y$ (m)", labelpad=-8)
    ax.set_zlabel("$z$ (m)", labelpad=-8)
    ax.tick_params(labelsize=6, pad=-3)
    for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
        pane.set_facecolor("white")
        pane.set_edgecolor(PALETTE["light"])
    ax.grid(False)


def _near_wall(d: float, d_min: float, d_max: float, tol: float = 0.12) -> bool:
    """Edge dianggap dekat dinding bila jaraknya < tol dari d_min atau d_max."""
    return d - d_min < tol or d_max - d < tol


def _draw_robots_top(ax, res, k: int, lims, trail: int) -> None:
    """Tampak atas (bidang x-y): nomor robot, edge merah bila dekat dinding, jejak tipis."""
    pos = res.positions
    p_k = pos[k]
    act = res.active_mask[k]
    stg = res.staging_mask[k]
    (x0, x1), (y0, y1), _ = lims
    # tim besar (mis. join massal bertumpuk vertikal): label jarak & nomor ditumpuk di tampak atas -> dimatikan
    crowded = pos.shape[1] > 10
    for i, j in res.established_edges_history[k]:
        d = float(np.linalg.norm(p_k[i] - p_k[j]))
        col = LIMIT if _near_wall(d, res.d_min, res.d_max) else INK
        ax.plot([p_k[i, 0], p_k[j, 0]], [p_k[i, 1], p_k[j, 1]], color=col, lw=1.1)
        if not crowded:
            ax.text(0.5 * (p_k[i, 0] + p_k[j, 0]), 0.5 * (p_k[i, 1] + p_k[j, 1]), f"{d:.2f}",
                    fontsize=5.5, color=col, ha="center", va="bottom", clip_on=True)
    for (i, j), _val in res.prospective_edges_history[k].items():
        ax.plot([p_k[i, 0], p_k[j, 0]], [p_k[i, 1], p_k[j, 1]], color=ACCENT, lw=1.0, ls="--")
    k0 = max(0, k - trail)
    for r in range(pos.shape[1]):
        if not (act[r] or stg[r]):
            continue
        tr = pos[k0 : k + 1, r]
        ax.plot(tr[:, 0], tr[:, 1], color=SOFT, lw=0.5)
        if act[r]:
            ax.scatter(p_k[r, 0], p_k[r, 1], s=24, color=INK, zorder=5)
        else:
            ax.scatter(p_k[r, 0], p_k[r, 1], s=24, facecolors="white", edgecolors=ACCENT, linewidths=0.9, zorder=5)
        if not crowded:
            ax.text(p_k[r, 0] + 0.07, p_k[r, 1] + 0.07, str(r), fontsize=6.5, color=INK, clip_on=True)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("$x$ (m)")
    ax.set_ylabel("$y$ (m)", labelpad=1)
    ax.tick_params(labelsize=6)
    ax.set_title("top view", loc="left", fontsize=7, color=SOFT)


def _draw_robots_line(ax, res, k: int, lims, d_band: tuple[float, float] | None) -> None:
    """Tampilan 1D: dua robot di sumbu x; batas d_min/d_max relatif robot 1 (garis putus-putus)."""
    p_k = res.positions[k]
    x0, x1 = lims[0]
    ref = p_k[1, 0]
    if d_band is not None:
        ax.axvspan(ref + d_band[0], ref + d_band[1], color=PALETTE["light"], lw=0)
    for x, lab in ((ref + res.d_min, r"$d_{\min}$"), (ref + res.d_max, r"$d_{\max}$")):
        ax.axvline(x, color=LIMIT, ls="--", lw=0.8)
        ax.text(x + 0.02, 0.6, lab, color=LIMIT, ha="left", fontsize=7, clip_on=True)
    ax.plot([p_k[0, 0], p_k[1, 0]], [0, 0], color=INK, lw=1.0)
    ax.scatter(p_k[:, 0], [0.0, 0.0], s=45, color=INK, zorder=5)
    for r in range(2):
        ax.text(p_k[r, 0], -0.18, str(r), ha="center", fontsize=7)
    ax.set_xlim(x0, x1)
    ax.set_ylim(-0.4, 0.7)
    ax.set_yticks([])
    for side in ("left", "right", "top"):
        ax.spines[side].set_visible(False)
    ax.set_xlabel("$x$ (m)")


def render_animation(
    res,
    plots: Sequence[TimePlot],
    out_folder: Path,
    stem: str,
    view: str = "3d",
    fps: int = 14,
    max_frames: int = 110,
    d_band: tuple[float, float] | None = None,
    elev: float = 22.0,
    azim: float = -60.0,
    mp4: bool = True,
) -> tuple[Path, Path | None]:
    """Kiri: robot; kanan: grafik waktu bertumpuk dengan kursor waktu. Simpan GIF (+ MP4)."""
    setup_ieee_style()
    frames = _frame_indices(len(res.t), max_frames)
    pos = res.positions
    pad = 0.35
    if view == "3d":
        # batas sumbu dari robot AKTIF saja agar tim tidak mengecil karena pad yang jauh
        act_pos = pos[res.active_mask]
        lims = tuple((float(act_pos[:, a].min()) - 0.8, float(act_pos[:, a].max()) + 0.8) for a in range(3))
    else:
        lims = tuple((float(pos[:, :, a].min()) - pad, float(pos[:, :, a].max()) + pad) for a in range(3))
    # tampak atas: kotak dari robot aktif/staging, sisi sama supaya bentuk formasi tidak terdistorsi
    vis = pos[res.active_mask | res.staging_mask] if view == "3d" else pos.reshape(-1, 3)
    lims_top = ((float(vis[:, 0].min()) - 0.35, float(vis[:, 0].max()) + 0.35),
                (float(vis[:, 1].min()) - 0.35, float(vis[:, 1].max()) + 0.35), lims[2])
    if view == "line":
        # tampilkan kedua batas d_min dan d_max relatif robot 1
        lims = ((lims[0][0], float(pos[:, 1, 0].max()) + res.d_max + 0.15),) + lims[1:]
    trail = max(10, int(round(2.0 / max(res.t[1] - res.t[0], 1e-6))))
    tmp = Path(tempfile.mkdtemp(prefix="anim_"))
    paths: list[Path] = []
    n_p = len(plots)
    try:
        for f_idx, k in enumerate(frames):
            if view == "3d":
                fig = plt.figure(figsize=(10.0, 3.5), dpi=120)
                gs = fig.add_gridspec(max(n_p, 1), 3, width_ratios=[1.15, 1.0, 1.25], wspace=0.48, hspace=0.75)
                ax_r = fig.add_subplot(gs[:, 0], projection="3d")
                _draw_robots_3d(ax_r, res, k, lims, elev, azim, trail)
                ax_top = fig.add_subplot(gs[:, 1])
                _draw_robots_top(ax_top, res, k, lims_top, trail)
                col_p = 2
            else:
                fig = plt.figure(figsize=(COL2 * 1.25, 3.3), dpi=120)
                gs = fig.add_gridspec(max(n_p, 1), 2, width_ratios=[1.3, 1.0], wspace=0.22, hspace=0.75)
                ax_r = fig.add_subplot(gs[:, 0])
                _draw_robots_line(ax_r, res, k, lims, d_band)
                col_p = 1
            ax_r.set_title(f"$t$ = {res.t[k]:5.2f} s", loc="left", fontsize=8)
            for p_idx, tp in enumerate(plots):
                ax = fig.add_subplot(gs[p_idx, col_p])
                for s in tp.series:
                    ax.plot(res.t[: k + 1], np.asarray(s.values)[: k + 1], s.style, color=s.color, label=s.label)
                for val, lab in tp.hlines:
                    ax.axhline(val, color=LIMIT, ls="--", lw=0.8, label=lab if lab else None)
                ax.set_xlim(res.t[0], res.t[-1])
                if tp.log:
                    ax.set_yscale("log")
                if tp.ylim is not None:
                    ax.set_ylim(*tp.ylim)
                else:
                    vals = np.concatenate([np.asarray(s.values, float) for s in tp.series] +
                                          [np.array([v for v, _ in tp.hlines], float)])
                    vals = vals[np.isfinite(vals)]
                    if tp.log:
                        vals = vals[vals > 0]
                        ax.set_ylim(vals.min() * 0.6, vals.max() * 2.0)
                    else:
                        span = max(vals.max() - vals.min(), 1e-9)
                        ax.set_ylim(vals.min() - 0.08 * span, vals.max() + 0.10 * span)
                ax.axvline(res.t[k], color=SOFT, lw=0.5)
                ax.set_ylabel(tp.ylabel)
                if tp.formula:
                    ax.set_title(tp.formula, loc="left", fontsize=7.5, pad=3)
                ax.legend(loc="best", fontsize=6, handlelength=1.4, framealpha=0.85, borderaxespad=0.3)
                if p_idx == n_p - 1:
                    ax.set_xlabel("$t$ (s)")
                else:
                    ax.tick_params(labelbottom=False)
            fig.subplots_adjust(left=0.03, right=0.98, top=0.88, bottom=0.14)
            fp = tmp / f"frame_{f_idx:04d}.png"
            fig.savefig(fp, dpi=140)
            plt.close(fig)
            paths.append(fp)

        gif_path = out_folder / f"{stem}.gif"
        imgs = [Image.open(p).convert("P", palette=Image.ADAPTIVE, colors=64) for p in paths]
        durations = [int(round(1000.0 / fps))] * (len(imgs) - 1) + [1800]
        imgs[0].save(gif_path, save_all=True, append_images=imgs[1:], duration=durations, loop=0, optimize=True)
        mp4_path: Path | None = None
        if mp4 and shutil.which("ffmpeg") is not None:
            mp4_path = out_folder / f"{stem}.mp4"
            cmd = ["ffmpeg", "-y", "-framerate", str(fps), "-i", str(tmp / "frame_%04d.png"),
                   "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                   "-crf", "21", str(mp4_path)]
            subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return gif_path, mp4_path
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
