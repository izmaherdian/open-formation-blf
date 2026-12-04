"""08 — Lema 2(c) untuk join: admisi + gerbang anggaran (kasus terburuk).

Bagian A (pendatang terburuk): tim zig-zag 6 robot (target seragam b = 1,0 m) masih KUSUT (V0(t0) = 0,9c - Theta_join) dan robot 6 meminta
join di ujung (slot 6, 1 edge 1,0 m ke robot 5). Robot 6 mulai JAUH dan MELAJU 1 m/s ke arah acak.
  Fase staging: robot 6 dibawa pengendali lokal ke slotnya relatif tetangga, TIDAK dirasakan tim.
  Admisi (Asumsi A4) hanya jika max W_k(e; d_max) <= W_eps, |omega_6| <= v_join/2, DAN B + Theta_join < c.
  Rumus vs numerik: lonjakan V0 saat admisi <= Theta_join = n*W_eps + 1/2 v_join^2; |v_6| aktual <= v_join.
Bagian B (join serentak massal): 14 robot pendatang meminta join BERSAMAAN (t = 1 s): 2 di kedua ujung dan 12
di atas/bawah tiap robot tim (1,0 m vertikal). Anggaran aditif: isi awal + 13 x Theta_join < c, jadi 13
robot boleh masuk tanpa dwell time; robot ke-14 DITAHAN manajer karena tagihannya tidak muat.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

from _v2lib import MISSION_EDGES, MISSION_TARGETS, SHORT, energy_plots, params_v2, perturb_to_energy  # noqa: E402
from _anim import Series, TimePlot, render_animation  # noqa: E402
from _common import COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.barrier import edge_blf_value_grad  # noqa: E402
from core.reconfiguration import JoinRequest  # noqa: E402
from core.world import OpenFormationScenario, run_open_formation  # noqa: E402

P = params_v2()
ROBOT = 6
N_ACT = 6
N_EDGES = 1
V0_TEAM = 0.9 * P.c_level - (P.w_eps + 0.5 * P.v_join ** 2)  # terburuk yang masih memuat 1 join (dioptimalkan)
V_IN = 1.0  # kecepatan awal pendatang (m/s), jauh di atas v_join
# posisi awal pendatang: jauh dari slot 6 (lantai, samping, atas, seberang tim)
PADS = MISSION_TARGETS[6] + np.array([[2.5, -2.0, -1.45], [3.0, 2.0, -1.2], [0.5, -3.0, 1.5], [-3.0, -3.0, 1.8]])
DUR = 25.0

# ---- Bagian B: join massal
Z_UP = SHORT  # jarak vertikal slot atas/bawah ke robot tim
N_MASS = 14
DUR_MASS = 30.0


def theta_join(n_edges: int = 1) -> float:
    return n_edges * P.w_eps + 0.5 * P.v_join ** 2


def run_case(pad: np.ndarray, seed: int):
    des = MISSION_TARGETS[:N_ACT + 1].copy()
    init = des.copy()
    init[:N_ACT] = perturb_to_energy(des[:N_ACT], MISSION_EDGES, V0_TEAM, P.d_min, P.d_max, seed=seed)
    init[ROBOT] = pad
    vel = np.zeros_like(init)
    rng = np.random.default_rng(seed)
    dvec = rng.normal(size=3)
    vel[ROBOT] = V_IN * dvec / np.linalg.norm(dvec)
    sc = OpenFormationScenario(
        name="join", desired_positions=des, initial_positions=init, initial_velocities=vel,
        initial_active=np.array([True] * N_ACT + [False]), initial_edges=MISSION_EDGES,
        join_requests=(JoinRequest(ROBOT, 0.5, N_EDGES),), leave_requests=(), duration=DUR, dt=P.dt,
        d_min=P.d_min, d_max=P.d_max)
    r = run_open_formation(sc, P)
    adm = next(ev for ev in r.budget_events if ev.kind == "join_admit")
    k_adm = int(np.searchsorted(r.t, adm.time))
    new_edges = [e for e in r.established_edges_history[min(k_adm + 1, len(r.t) - 1)] if ROBOT in e]
    w_cand = np.full(len(r.t), np.nan)
    for i, j in new_edges:
        dd = des[i] - des[j]
        for k in range(len(r.t)):
            d = np.linalg.norm(r.positions[k, i] - r.positions[k, j])
            if not (P.d_min < d < P.d_max):
                continue
            w, _ = edge_blf_value_grad(r.positions[k, i] - r.positions[k, j] - dd, dd, P.d_min, P.d_max)
            w_cand[k] = w if np.isnan(w_cand[k]) else max(w_cand[k], w)
    v_r = np.linalg.norm(r.velocities[:, ROBOT], axis=1)
    return r, adm, k_adm, new_edges, w_cand, v_r


def mass_scenario() -> OpenFormationScenario:
    """Tim 6 robot + 14 pendatang serentak: 2 di ujung (slot 6, 7) + 12 di atas/bawah robot 0..5."""
    base = MISSION_TARGETS[:N_ACT]
    slots = [MISSION_TARGETS[6], MISSION_TARGETS[7]]
    pads = [MISSION_TARGETS[6] + [1.0, -1.0, -1.45], MISSION_TARGETS[7] + [-1.0, 1.0, -1.45]]
    for i in range(N_ACT):
        slots.append(base[i] + [0.0, 0.0, Z_UP])
        pads.append(base[i] + [0.0, 0.0, Z_UP + 1.6])
        slots.append(base[i] + [0.0, 0.0, -Z_UP])
        pads.append(np.array([base[i][0], base[i][1], 0.15]))
    des = np.vstack([base, np.array(slots)])
    init = des.copy()
    init[:N_ACT] = perturb_to_energy(base, MISSION_EDGES, 0.005, P.d_min, P.d_max, seed=3)
    init[N_ACT:] = np.array(pads)
    n = des.shape[0]
    joins = tuple(JoinRequest(r, 1.0, 1) for r in range(N_ACT, n))
    return OpenFormationScenario(
        name="mass_join", desired_positions=des, initial_positions=init, initial_velocities=np.zeros_like(init),
        initial_active=np.array([True] * N_ACT + [False] * (n - N_ACT)), initial_edges=MISSION_EDGES,
        join_requests=joins, leave_requests=(), duration=DUR_MASS, dt=P.dt, d_min=P.d_min, d_max=P.d_max)


def main() -> None:
    setup_ieee_style()
    folder = out_dir("08_join_admission")
    theta = theta_join(N_EDGES)

    # ================= Bagian A
    rows, cases = [], []
    ok_all = True
    for n, pad in enumerate(PADS):
        r, adm, k_adm, edges, w_cand, v_r = run_case(pad, seed=20 + n)
        v_at = float(v_r[k_adm])
        ok = adm.jump_actual <= theta and v_at <= P.v_join and bool(np.all(r.v0 <= r.budget + 1e-12))
        ok_all &= ok
        rows.append((n + 1, f"{np.linalg.norm(pad - MISSION_TARGETS[6]):.2f}", f"{V_IN:.1f}", f"{adm.time:.2f}",
                     str(edges), f"{w_cand[k_adm]:.5f}", f"{v_at:.4f}", f"{adm.jump_actual:.5f}", f"{theta:.5f}",
                     "LULUS" if ok else "GAGAL"))
        cases.append((r, adm, k_adm, w_cand, v_r))

    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    for (rc, ad, ka, wc, vr), ls in zip(cases, ("-", "--", ":", "-.")):
        m = (rc.t >= 0.5) & (rc.t <= ad.time + 0.5)
        axs[0].semilogy(rc.t[m], wc[m], ls, color=PALETTE["dark"])
        axs[1].semilogy(rc.t[m], np.maximum(vr[m], 1e-4), ls, color=PALETTE["dark"])
    axs[0].axhline(P.w_eps, color=PALETTE["blue"], ls="--", lw=0.9, label=r"$\bar W_\epsilon$")
    axs[0].set_ylabel(r"candidate $\tilde W_k$")
    axs[0].legend(loc="upper right")
    axs[1].axhline(P.v_join, color=PALETTE["blue"], ls="--", lw=0.9, label=r"$\bar v_{\rm join}$")
    axs[1].set_ylabel(r"$|v_6|$ (m/s)")
    axs[1].legend(loc="upper right")
    idx = np.arange(len(cases))
    axs[2].bar(idx - 0.18, [c[1].jump_actual for c in cases], 0.36, color=PALETTE["dark"], label="actual jump")
    axs[2].bar(idx + 0.18, [theta] * len(cases), 0.36, color=PALETTE["light"], edgecolor=PALETTE["dark"], lw=0.5,
               label=r"$\Theta_{\rm join}$")
    axs[2].set_xticks(idx, [str(i + 1) for i in idx])
    axs[2].set_xlabel("start position")
    axs[2].set_ylabel(r"$\Delta V_0$ at admission")
    axs[2].legend(loc="upper right", fontsize=6)
    for ax in axs[:2]:
        ax.set_xlabel("$t$ (s)")
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_01_join_worst_newcomer")

    r, adm, k_adm, w_cand, v_r = cases[0]
    plots = [
        TimePlot([Series(np.where(r.t >= 0.5, np.minimum(w_cand, 10), np.nan), r"candidate $\max\tilde W_k$"),
                  Series(np.maximum(v_r, 1e-4), r"$|v_6|$", PALETTE["blue"], "--")],
                 "energy / speed", log=True, hlines=((P.w_eps, r"$\bar W_\epsilon$"), (P.v_join, r"$\bar v_{\rm join}$")),
                 formula=r"admit if $\tilde W_k\leq\bar W_\epsilon,\ |v_r|\leq\bar v_{\rm join},\ B+\Theta\leq c$"),
        energy_plots(r, P.c_level)[0],
    ]
    render_animation(r, plots, folder, "anim_join_worst_newcomer")

    # ================= Bagian B: join serentak massal
    sc = mass_scenario()
    rm = run_open_formation(sc, P)
    admits = [ev for ev in rm.budget_events if ev.kind == "join_admit"]
    held = [ev for ev in rm.budget_events if ev.kind == "join_held"]
    still_held = [ev.robot for ev in held if ev.robot not in {a.robot for a in admits}]
    n_fit = int(np.floor((P.c_level - rm.budget[0]) / theta - 1e-12))
    d_all = rm.min_distance_all if hasattr(rm, "min_distance_all") else None
    ok_mass = (len(admits) == min(n_fit, N_MASS) and bool(np.all(rm.v0 <= rm.budget + 1e-12))
               and rm.budget[-1] < P.c_level and all(ev.assumption_ok for ev in rm.budget_events)
               and np.nanmin(rm.min_active_edge_dist) > P.d_min and np.nanmax(rm.max_active_edge_dist) < P.d_max)

    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.85))
    axs[0].step(rm.t, rm.budget, where="post", color=PALETTE["dark"], label="$B(t)$")
    axs[0].plot(rm.t, rm.v0, "--", color=PALETTE["blue"], label="$V_0$")
    axs[0].axhline(P.c_level, color=PALETTE["red"], ls=":", lw=0.9, label="$c$")
    axs[0].set_ylabel("energy")
    axs[0].legend(loc="center right", fontsize=6)
    n_act = rm.active_mask.sum(axis=1) - N_ACT
    axs[1].step(rm.t, n_act, where="post", color=PALETTE["dark"], label="admitted")
    axs[1].axhline(N_MASS, color=PALETTE["gray"], ls="--", lw=0.8, label="requested")
    axs[1].set_ylabel("newcomers")
    axs[1].legend(loc="lower right", fontsize=6)
    axs[2].plot(rm.t, rm.min_active_edge_dist, color=PALETTE["dark"], label=r"$\min d_k$")
    axs[2].plot(rm.t, rm.max_active_edge_dist, "--", color=PALETTE["dark"], label=r"$\max d_k$")
    for d in (P.d_min, P.d_max):
        axs[2].axhline(d, color=PALETTE["red"], ls=":", lw=0.9)
    axs[2].set_ylabel("distance (m)")
    axs[2].legend(loc="center right", fontsize=6)
    for ax, lab in zip(axs, "abc"):
        ax.set_xlabel("$t$ (s)")
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, folder, "fig_02_mass_join")

    plots_m = [
        TimePlot([Series(rm.budget, "$B$"), Series(np.maximum(rm.v0, 1e-9), "$V_0$", PALETTE["blue"], "--")], "energy",
                 hlines=((P.c_level, "$c$"),), formula=r"$B=V_0(t_0)+\sum_l\Theta_l<c$: 13 fit, 14th held"),
        TimePlot([Series(n_act.astype(float), "admitted")], "newcomers", hlines=((float(N_MASS), "requested"),),
                 formula=r"additive bill $\Rightarrow$ no dwell time between joins"),
    ]
    render_animation(rm, plots_m, folder, "anim_mass_join", max_frames=140)

    write_log(
        folder,
        "08 — Lema 2(c): join beradmisi + gerbang anggaran (kasus terburuk)",
        [
            f"Parameter desain: W_eps={P.w_eps}, v_join={P.v_join} m/s, n=1 edge -> Theta_join = {theta:.5f} (c={P.c_level}).",
            f"A. Tim kusut V0(t0)={V0_TEAM}; pendatang mulai 3-4,5 m dari slot dan melaju {V_IN} m/s ke arah acak. "
            "Kolom |v_6| = kecepatan AKTUAL saat admisi (manajer hanya melihat omega, proksi posisi-saja).",
            f"B. Join serentak {N_MASS} robot pada t=1 s (tanpa dwell time; beberapa admisi jatuh di langkah yang sama), isi awal B(t0)={rm.budget[0]:.4f}: muat floor((c-B0)/Theta) = "
            f"{n_fit} robot. Diadmisi {len(admits)} (waktu {admits[0].time:.2f}-{admits[-1].time:.2f} s), "
            f"ditahan sampai akhir: robot {still_held}; B akhir = {rm.budget[-1]:.5f} < c. "
            f"Jarak edge [{np.nanmin(rm.min_active_edge_dist):.3f}, {np.nanmax(rm.max_active_edge_dist):.3f}] m. "
            f"STATUS: {'LULUS' if ok_mass else 'GAGAL'}.",
            "Robot yang ditahan boleh masuk setelah anggaran pulih (isi ulang terbukti, Remark 1; lihat 11).",
        ],
        ["#", "jarak awal ke slot (m)", "|v| awal (m/s)", "t admisi (s)", "edge baru", "max W_k saat admisi",
         "|v_6| aktual", "lonjakan V0", "Theta_join", "status"],
        rows,
        extra_sections=[("B. Admisi join serentak (admisi pada langkah yang sama digabung: lonjakan total "
                          "dicatat di admisi terakhir langkah itu, dibandingkan dengan jumlah Theta)",
                         ["robot", "t admisi (s)", "lonjakan V0 (gabungan langkah)", "Theta_join", "asumsi"],
                         [(a.robot, f"{a.time:.2f}", f"{a.jump_actual:+.5f}", f"{a.theta_bound:.5f}",
                           "ya" if a.assumption_ok else "TIDAK") for a in admits])],
    )
    assert ok_all and ok_mass


if __name__ == "__main__":
    main()
