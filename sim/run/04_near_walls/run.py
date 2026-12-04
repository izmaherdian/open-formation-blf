"""04 — Tim tetap mulai DEKAT DINDING (kasus terburuk tim tetap): zig-zag 6 robot (target seragam b = 1,0 m).

Pertanyaan: apa yang terjadi bila robot TIDAK mulai dekat formasi, tetapi jarak edge awal sudah
nyaris menyentuh dinding (sisi pendek 0,50 m dekat d_min = 0,45; sisi panjang 1,60 m dekat d_max = 1,65)?
  - S1 (Bab 5): V0 tidak pernah naik -> W_rad(d_k) <= V0(t0) -> dinding tak tertembus (keselamatan).
  - Konvergensi (S3, pohon): butuh V0(t0) < min_k c_bar_k (level pelana; 1,408 untuk b = 1,0 m); posisi awal: 3 sisi mepet dinding ~ 0,95 c_bar.
  - Catatan: V0(t0) >> c = 0,05, jadi kasus ini TIDAK boleh ada join/leave (anggaran misi sudah habis).
Lanjut ke 05: kenapa e -> 0 (LaSalle) dan kapan bisa tersangkut di pelana.
Rumus vs numerik: jarak tetap di (d_min, d_max); V0 monoton turun; |e| kecil di akhir.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import WALL_LENGTHS, chain_edges, edge_distance_history, fixed_team_scenario, params_v2, wall_start, worst_chain  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.barrier import edge_saddle_level  # noqa: E402
from core.world import run_open_formation  # noqa: E402

P = params_v2()
N = 6
DUR = 60.0  # redaman berat (gain anti-overshoot): ekor konvergensi lebih panjang
# jarak awal tiap edge (m): bergantian mepet dinding bawah dan atas
NEAR_WALL = WALL_LENGTHS
EDGE_STYLES = ("-", "--", ":", "-.", (0, (5, 1, 1, 1)))


def main() -> None:
    setup_ieee_style()
    folder = out_dir("04_near_walls")
    des = worst_chain(N)
    edg = chain_edges(N)
    # posisi awal: arah tiap sisi dipertahankan, panjangnya diganti NEAR_WALL
    init = wall_start(des, NEAR_WALL)
    r = run_open_formation(fixed_team_scenario("near_walls", des, edg, init, DUR, P), P)

    c_bar = min(edge_saddle_level(des[j] - des[i], P.d_min, P.d_max)[0] for i, j in edg)
    v00 = float(r.v0[0])
    dist = edge_distance_history(r)
    dmin = float(min(np.nanmin(d) for d in dist.values()))
    dmax = float(max(np.nanmax(d) for d in dist.values()))
    mono = bool(np.all(np.diff(r.v0) <= 1e-12))
    e_end = float(r.formation_error[-1])

    # --- Gambar 1 (2 kolom): (a) jarak tiap edge, (b) V0 log vs c_bar, (c) |e|
    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    ax = axs[0]
    for (e, d), ls in zip(sorted(dist.items()), EDGE_STYLES):
        ax.plot(r.t, d, ls=ls, color=PALETTE["dark"], lw=0.9, label=f"{e[0]}-{e[1]}")
    for x in (P.d_min, P.d_max):
        ax.axhline(x, color=PALETTE["red"], lw=0.9)
    ax.set_xlim(0, 12)
    ax.set_ylabel("$d_k$ (m)")
    ax.legend(loc="center right", ncol=1, fontsize=6)
    ax = axs[1]
    ax.semilogy(r.t, r.v0, color=PALETTE["dark"], label="$V_0$")
    ax.axhline(c_bar, color=PALETTE["gray"], lw=0.8, ls="-.", label=r"$\bar c_k$")
    ax.axhline(P.c_level, color=PALETTE["blue"], lw=0.8, ls="--", label="$c$")
    ax.set_ylabel("$V_0$")
    ax.legend(loc="upper right")
    ax = axs[2]
    ax.semilogy(r.t, r.formation_error, color=PALETTE["dark"])
    ax.set_ylabel(r"$|e|$ (m)")
    for ax, lab in zip(axs, "abc"):
        ax.set_xlabel("$t$ (s)")
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_near_walls")

    plots = [
        TimePlot([Series(r.min_active_edge_dist, r"$\mathrm{min}\,d_k$"),
                  Series(r.max_active_edge_dist, r"$\mathrm{max}\,d_k$", PALETTE["blue"])],
                 "distance (m)", hlines=((P.d_min, ""), (P.d_max, "")),
                 formula=r"$W_{\rm rad}(d_k)\leq V_0(t)\leq V_0(t_0)\ \Rightarrow\ d_{\min}<d_k<d_{\max}$"),
        TimePlot([Series(np.maximum(r.v0, 1e-9), "$V_0$")], "energy", log=True,
                 hlines=((c_bar, r"$\bar c_k$"),),
                 formula=r"$V_0(t_0)<\bar c_k\ \Rightarrow\ e\to 0$ (S3)"),
    ]
    render_animation(r, plots, folder, "anim_near_walls")

    ok_safe = P.d_min < dmin and dmax < P.d_max
    ok_conv = v00 < c_bar and e_end < 1e-2
    rows = [
        ("jarak awal edge (m)", ", ".join(f"{d:.2f}" for d in NEAR_WALL), "-"),
        ("V0(t0) vs c_bar_k", f"{v00:.4f} < {c_bar:.4f}" if v00 < c_bar else f"{v00:.4f} >= {c_bar:.4f}",
         "LULUS" if v00 < c_bar else "GAGAL"),
        ("jarak min/maks sepanjang waktu (m)", f"[{dmin:.4f}, {dmax:.4f}] di ({P.d_min}, {P.d_max})",
         "LULUS" if ok_safe else "GAGAL"),
        ("V0 monoton turun (S1)", "ya" if mono else "tidak", "LULUS" if mono else "GAGAL"),
        ("|e(T)| (m)", f"{e_end:.2e}", "LULUS" if e_end < 1e-2 else "GAGAL"),
        ("V0(t0) vs c (anggaran misi)", f"{v00:.3f} >> {P.c_level}", "catatan: tanpa join/leave"),
    ]
    write_log(
        folder,
        "04 — Tim tetap mulai dekat dinding",
        [
            f"Zig-zag {N} robot (target seragam b = 1,0 m); panjang awal tiap sisi = {NEAR_WALL} m; kecepatan awal nol; {DUR} s.",
            "Keselamatan tim tetap hanya butuh S1 (V0 tidak naik), berapa pun V0(t0) yang terhingga.",
            "Konvergensi (pohon) butuh V0(t0) < c_bar_k; anggaran c hanya diperlukan bila ada join/leave.",
        ],
        ["pemeriksaan", "nilai", "status"],
        rows,
    )
    assert mono and ok_safe and ok_conv


if __name__ == "__main__":
    main()
