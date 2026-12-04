"""10 — Klaim S2 / Teorema 1(a): misi penuh TERBURUK (6 + 2 robot, formasi tak seragam), V0(t) <= B < c (HASIL UTAMA).

Misi: tim 6 robot (target seragam b = 1,0 m) mulai KUSUT (V0(t0) = 0,9c - total tagihan = 0,0345). Join robot 6 & 7 di kedua ujung (admisi, 1 edge
b = 1,0 m) pada t = 2 / 2,5 s; leave robot 3 (jembatan 2-4 = 1,20 m) dan robot 1 (jembatan 0-2 =
1,20 m) diminta pada t = 5 / 5,5 s saat join MASIH berjalan; leave robot 6 (ujung) pada t = 12 s.
  v2 (desain): c = 0,05, admisi join + admisi jembatan (gerbang anggaran), jembatan dari target formasi.
  v1 (pembanding jelek): c = 1,5, join tanpa admisi, tanpa gerbang, jembatan proyeksi -> lonjakan >> c.
Rumus vs numerik: V0(t) <= B(t) sepanjang misi, B akhir < c, jarak di dinding, |v_i| <= sqrt(2B).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import energy_plots, mission_figure, mission_scenario, params_v1, params_v2, summarize_mission  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.world import run_open_formation  # noqa: E402

LABEL = {
    "join_request": "join diminta (staging)",
    "join_admit": "join diadmisi",
    "join_start": "join tanpa admisi",
    "join_activate": "edge prospektif aktif",
    "bridge_start": "jembatan dipasang",
    "leave_wait": "leave ditunda (belum muat)",
    "join_held": "join ditahan (anggaran)",
    "leave_complete": "robot keluar",
}


def merged_events(r):
    """Gabungkan event pada langkah waktu yang sama (lonjakan per langkah tidak bisa dipisah)."""
    out = []
    for ev in r.budget_events:
        if out and abs(out[-1]["time"] - ev.time) < 1e-9:
            m = out[-1]
            m["what"] += f" + {LABEL.get(ev.kind, ev.kind)} r{ev.robot}"
            m["jump"] += ev.jump_actual
            m["bound"] += ev.theta_bound
            m["fence"] += ev.fence_term
            m["ok"] &= ev.assumption_ok
        else:
            out.append({"time": ev.time, "what": f"{LABEL.get(ev.kind, ev.kind)} r{ev.robot}", "jump": ev.jump_actual,
                        "bound": ev.theta_bound, "fence": ev.fence_term, "ok": ev.assumption_ok})
    return out


def main() -> None:
    setup_ieee_style()
    folder = out_dir("10_full_mission_budget")
    p2, p1 = params_v2(), params_v1()
    r2 = run_open_formation(mission_scenario(p2), p2)
    r1 = run_open_formation(mission_scenario(p1), p1)
    s2, s1 = summarize_mission(r2, p2.c_level), summarize_mission(r1, p1.c_level)
    sum_jumps_v1 = float(np.sum([max(ev.jump_actual, 0.0) for ev in r1.budget_events]))

    fig = mission_figure(r2, p2.c_level)
    save_figure(fig, folder, "fig_01_mission_v2")

    # Gambar 2: v2 vs v1 (pembanding jelek)
    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    axs[0].semilogy(r2.t, np.maximum(r2.v0, 1e-9), color=PALETTE["dark"], label="v2")
    axs[0].semilogy(r1.t, np.maximum(r1.v0, 1e-9), "--", color=PALETTE["gray"], label="v1")
    axs[0].set_ylim(1e-8, 60)
    axs[0].axhline(p2.c_level, color=PALETTE["red"], ls=":", lw=0.9)
    axs[0].axhline(p1.c_level, color=PALETTE["red"], ls="-.", lw=0.9)
    axs[0].text(r2.t[-1], p2.c_level * 0.35, "$c$ (v2)", ha="right", va="top", fontsize=6.5, color=PALETTE["red"])
    axs[0].text(r2.t[-1], p1.c_level * 1.6, "$c$ (v1)", ha="right", va="bottom", fontsize=6.5, color=PALETTE["red"])
    axs[0].set_ylabel("$V_0$")
    axs[0].legend(loc="lower left")
    # hanya event yang MENAMBAH energi (leave & permintaan join tidak menambah)
    for r, mk, col, mfc, lab in ((r2, "o", PALETTE["dark"], "white", "v2"), (r1, "s", PALETTE["gray"], PALETTE["gray"], "v1")):
        ev = [m for m in merged_events(r) if m["jump"] > 1e-7]
        axs[1].semilogy([m["time"] for m in ev], [m["jump"] for m in ev], mk, color=col, mfc=mfc, ms=3.5, label=lab)
    axs[1].axhline(p2.c_level, color=PALETTE["red"], ls=":", lw=0.9)
    axs[1].axhline(p1.c_level, color=PALETTE["red"], ls="-.", lw=0.9)
    axs[1].set_xlabel("event time $t_l$ (s)")
    axs[1].set_ylabel(r"$\Delta V_0$ at event")
    axs[1].legend(loc="lower left")
    axs[2].plot(r2.t, r2.max_speed, color=PALETTE["dark"], label="v2")
    axs[2].plot(r1.t, r1.max_speed, "--", color=PALETTE["gray"], label="v1")
    axs[2].set_ylabel(r"$\mathrm{max}_i\,|v_i|$ (m/s)")
    axs[2].legend(loc="upper right")
    axs[0].set_xlabel("$t$ (s)")
    axs[2].set_xlabel("$t$ (s)")
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_02_v2_vs_v1")

    render_animation(r2, energy_plots(r2, p2.c_level), folder, "anim_mission_v2", max_frames=160)
    plots_v1 = [
        TimePlot([Series(np.maximum(r1.v0, 1e-9), "$V_0$")], "energy", log=True, hlines=((p1.c_level, "$c$ = 1.5"),),
                 formula=r"v1 (no admission): $\Delta V_0\gg c$ at join"),
        energy_plots(r1, p1.c_level)[1],
    ]
    render_animation(r1, plots_v1, folder, "anim_mission_v1_bad", max_frames=160)

    def ev_rows(r):
        rows = []
        for m in merged_events(r):
            rows.append((f"{m['time']:.2f}", m["what"], f"{m['jump']:+.5f}", f"{m['bound']:.5f}",
                         "inf" if not np.isfinite(m["fence"]) else f"{m['fence']:.5f}", "ya" if m["ok"] else "TIDAK"))
        return rows

    write_log(
        folder,
        "10 — S2 / Teorema 1(a): misi penuh terburuk 6 + 2 robot (hasil utama)",
        [
            f"v2: c={p2.c_level}, admisi join + admisi jembatan, jembatan dari target formasi, gain "
            f"({p2.alpha},{p2.beta},{p2.k_d}), dwell time {p2.min_switch_dwell_time} s.",
            f"v2: max V0 = {s2.max_v0:.5f}, B akhir = {s2.budget_final:.5f} < c = {p2.c_level}; jarak [{s2.min_d:.3f}, "
            f"{s2.max_d:.3f}] m; max |v| = {s2.max_speed:.3f} <= sqrt(2B) = {np.sqrt(2*s2.budget_final):.3f} m/s; "
            f"V0(t) <= B(t) sepanjang misi: {bool(np.all(r2.v0 <= r2.budget + 1e-12))}. STATUS: "
            f"{'LULUS' if s2.all_ok else 'GAGAL'}.",
            f"v1 (pembanding jelek): c={p1.c_level}, tanpa admisi, jembatan proyeksi. max V0 = {s1.max_v0:.3f} > c; "
            f"jumlah lonjakan positif = {sum_jumps_v1:.3f}; konstanta pagar tak terdefinisi untuk rho0 besar (B = inf). "
            f"Jaminan keselamatan HILANG (sesuai harapan). Jarak sim tetap [{s1.min_d:.3f}, {s1.max_d:.3f}] m "
            f"(tidak tabrakan karena dinding BLF tetap ada, tetapi tidak lagi terjamin oleh teori); max |v| = {s1.max_speed:.2f} m/s.",
            "Event pada langkah waktu yang sama digabung (lonjakan per langkah tidak bisa dipisah per event).",
        ],
        ["t (s)", "event (v2)", "lonjakan V0", "batas Theta", "kerja pagar M_rho*rho0", "asumsi terpenuhi"],
        ev_rows(r2),
        extra_sections=[("Pembanding v1 (kondisi jelek)",
                         ["t (s)", "event (v1)", "lonjakan V0", "batas Theta", "kerja pagar", "asumsi terpenuhi"], ev_rows(r1))],
    )
    assert s2.all_ok and not s1.all_ok


if __name__ == "__main__":
    main()
