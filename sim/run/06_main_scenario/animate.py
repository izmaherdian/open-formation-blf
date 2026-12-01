"""Render animasi GIF + MP4 HD untuk Skenario 06 (7 Robot 3D Penuh, 123 s)."""

from __future__ import annotations

import sys
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[2]
RUN_ROOT = Path(__file__).resolve().parents[1]
THIS_DIR = Path(__file__).resolve().parent
for _p in (str(SIM_ROOT), str(RUN_ROOT), str(THIS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from _anim import render_open_formation_animation  # noqa: E402
from _common import out_dir  # noqa: E402
from run import CHARGING_PADS, run_scenario  # noqa: E402


def main() -> None:
    _, res = run_scenario(non_edge_collision=False, asymmetric_join_staging=False)
    folder = out_dir("06_main_scenario")
    gif_p, mp4_p = render_open_formation_animation(
        result=res,
        out_folder=folder,
        stem="anim_06_main_scenario",
        title="Skenario 06: Tim Terbuka 7 Robot 3D (Bebas Kecepatan v1)",
        fps=20,
        max_frames=220,
        pads=CHARGING_PADS,
    )
    print(f"Animasi tersimpan: {gif_p} | {mp4_p}")


if __name__ == "__main__":
    main()
