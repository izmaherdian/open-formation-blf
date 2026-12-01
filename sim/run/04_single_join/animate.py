"""Render animasi GIF + MP4 HD untuk Skenario 04 (Join Tunggal 5 -> 6 robot)."""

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
from run import run_scenario  # noqa: E402


def main() -> None:
    _, res = run_scenario()
    folder = out_dir("04_single_join")
    gif_p, mp4_p = render_open_formation_animation(
        result=res,
        out_folder=folder,
        stem="anim_04_single_join",
        title="Skenario 04: Join Bebas Kecepatan (5 -> 6 Robot)",
        fps=18,
        max_frames=160,
    )
    print(f"Animasi tersimpan: {gif_p} | {mp4_p}")


if __name__ == "__main__":
    main()
