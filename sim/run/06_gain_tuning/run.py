"""06 — Loop tuning gain filter (alpha, beta, k_d): cepat DAN tanpa overshoot.

Uji standar: zig-zag 6 robot (target seragam b = 1,0 m), tim tetap. Tiga kondisi awal:
  (i) dekat formasi W_bar(t0) = 0,005; (ii) simpangan besar W_bar(t0) = 0,030 (< c = 0,05);
  (iii) MEPET DINDING: sisi pendek mulai 0,50 m (d_min = 0,45), sisi panjang 1,60 m (d_max = 1,65).
Tujuan: minimalkan max t95 kondisi normal (i, ii); kondisi (iii) dibatasi overshoot-nya. Batasan dicek di SETIAP evaluasi:
  S1 (V0 tidak naik), jarak tiap edge di dalam interval level V0(t0) edge itu (Lema 1(c)),
  rebound <= 2 %, OVERSHOOT jarak tiap edge <= 10 % (keputusan user 4 Des 2026), puncak |u| <= U_CAP.
Grid kasar (paralel) -> Nelder-Mead di ruang log, diulang sampai perbaikan < 2 %.
Riwayat semua evaluasi disimpan ke history.json (bisa dilanjutkan tanpa mengulang).
"""

from __future__ import annotations

import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from scipy.optimize import minimize  # noqa: E402

from _v2lib import (  # noqa: E402
    chain_edges, energy_plots, fixed_team_scenario, interval_for, params_v2, peak_u,
    perturb_to_energy, rebound, t95, worst_chain, SHORT, BRIDGE, WALL_LENGTHS,
)
from _anim import render_animation  # noqa: E402
from _common import COL1, COL2, PALETTE, out_dir, panel_label, save_figure, setup_ieee_style, write_log  # noqa: E402
from core.world import run_open_formation  # noqa: E402

N = 6
W_NEAR, W_FAR = 0.005, 0.030
WALL = WALL_LENGTHS  # panjang awal tiap sisi (3 sisi mepet dinding, ~0,95 c_bar)
DUR = 40.0
U_CAP = 8.0  # kondisi mepet dinding: gaya dinding BLF memang besar di awal (~7,4 m/s^2)
REB_CAP = 0.02
OS_CAP = 0.10  # kondisi normal (dekat & jauh); keputusan user 4 Des 2026: overshoot <= 10 %
OS_CAP_WALL = 0.10  # kondisi mepet dinding
IC_KEYS = ("near", "far", "wall")
BOUNDS = np.array([[1.0, 40.0], [1.0, 40.0], [0.3, 20.0]])  # alpha, beta, k_d

P = params_v2()
DES = worst_chain(N)
EDG = chain_edges(N)
B_K = {e: float(np.linalg.norm(DES[e[0]] - DES[e[1]])) for e in EDG}


def _wall_init() -> np.ndarray:
    """Posisi awal mepet dinding: arah tiap sisi dipertahankan, panjang diganti WALL."""
    init = DES.copy()
    for k, dk in enumerate(WALL):
        init[k + 1] = init[k] + (DES[k + 1] - DES[k]) * dk / B_K[(k, k + 1)]
    return init - (init.mean(axis=0) - DES.mean(axis=0))


INITS = {
    "near": perturb_to_energy(DES, EDG, W_NEAR, P.d_min, P.d_max, seed=11),
    "far": perturb_to_energy(DES, EDG, W_FAR, P.d_min, P.d_max, seed=11),
    "wall": _wall_init(),
}


def edge_overshoot(r) -> float:
    """Overshoot jarak terburuk antar-edge: lewatan ke sisi seberang b_k relatif simpangan awal (0 = tanpa overshoot)."""
    worst = 0.0
    for (i, j), b in B_K.items():
        d = np.linalg.norm(r.positions[:, i] - r.positions[:, j], axis=1)
        s0 = d[0] - b
        if abs(s0) < 0.02:
            continue
        worst = max(worst, float(np.max(-np.sign(s0) * (d - b))) / abs(s0))
    return max(worst, 0.0)


def edges_in_band(r) -> bool:
    """Lema 1(c): tiap edge tetap di interval level V0(t0) miliknya (b_k berbeda per edge)."""
    lvl = float(r.v0[0])
    for (i, j), b in B_K.items():
        lo, hi = interval_for(b, lvl, P.d_min, P.d_max)
        d = np.linalg.norm(r.positions[:, i] - r.positions[:, j], axis=1)
        if np.min(d) < lo - 1e-9 or np.max(d) > hi + 1e-9:
            return False
    return True
FOLDER = out_dir("06_gain_tuning")
HIST_PATH = FOLDER / "history.json"


def simulate(alpha: float, beta: float, k_d: float, key: str, dur: float = DUR):
    sc = fixed_team_scenario(f"tune_{key}", DES, EDG, INITS[key], dur, P)
    return run_open_formation(sc, P, alpha_override=alpha, beta_override=beta, k_d_override=k_d)


def _one(args) -> dict:
    """Satu simulasi + metrik batasan (dipakai proses paralel)."""
    a, b, kd, ic = args
    r = simulate(a, b, kd, ic)
    return {
        "t95": t95(r),
        "rebound": rebound(r),
        "peak_u": peak_u(r),
        "ok_s1": bool(np.all(np.diff(r.v0) <= 1e-10 * max(r.v0[0], 1e-12) + 1e-14)),
        "ok_dist": edges_in_band(r),
        "overshoot": edge_overshoot(r),
    }


def _key(g) -> str:
    return f"{g[0]:.4f},{g[1]:.4f},{g[2]:.4f}"


class Tuner:
    def __init__(self, pool: ProcessPoolExecutor) -> None:
        self.pool = pool
        self.cache: dict[str, dict] = json.loads(HIST_PATH.read_text()) if HIST_PATH.exists() else {}

    def _merge(self, g, parts: list[dict]) -> dict:
        out = {"alpha": g[0], "beta": g[1], "k_d": g[2],
               "t95_near": parts[0]["t95"], "t95_far": parts[1]["t95"], "t95_wall": parts[2]["t95"],
               # tujuan: t95 kasus normal (dekat & jauh); kasus mepet dinding hanya dibatasi overshoot-nya
               # (t95-nya dilaporkan apa adanya)
               "t95": max(parts[0]["t95"], parts[1]["t95"]),
               "rebound": max(p["rebound"] for p in parts), "peak_u": max(p["peak_u"] for p in parts),
               "overshoot": max(p["overshoot"] for p in parts[:2]), "overshoot_wall": parts[2]["overshoot"],
               "ok_s1": all(p["ok_s1"] for p in parts), "ok_dist": all(p["ok_dist"] for p in parts)}
        out["feasible"] = bool(out["ok_s1"] and out["ok_dist"] and out["rebound"] <= REB_CAP
                               and out["overshoot"] <= OS_CAP and out["overshoot_wall"] <= OS_CAP_WALL
                               and out["peak_u"] <= U_CAP and np.isfinite(out["t95"]))
        return out

    def evaluate_many(self, gs) -> list[dict]:
        gs = [tuple(round(float(x), 4) for x in g) for g in gs]
        todo = [g for g in dict.fromkeys(gs) if _key(g) not in self.cache]
        jobs = [(*g, ic) for g in todo for ic in IC_KEYS]
        res = list(self.pool.map(_one, jobs))
        m = len(IC_KEYS)
        for i, g in enumerate(todo):
            self.cache[_key(g)] = self._merge(g, res[m * i : m * i + m])
        if todo:
            HIST_PATH.write_text(json.dumps(self.cache, indent=0))
        return [self.cache[_key(g)] for g in gs]

    def evaluate(self, g) -> dict:
        return self.evaluate_many([g])[0]

    def cost(self, z) -> float:
        g = np.exp(z)
        if np.any(g < BOUNDS[:, 0]) or np.any(g > BOUNDS[:, 1]):
            return 1e3
        r = self.evaluate(g)
        pen = 0.0 if r["feasible"] else (100.0 + 200.0 * max(0.0, r["rebound"] - REB_CAP)
                                         + 200.0 * max(0.0, r["overshoot"] - OS_CAP)
                                         + 200.0 * max(0.0, r["overshoot_wall"] - OS_CAP_WALL)
                                         + 10.0 * max(0.0, r["peak_u"] - U_CAP))
        return float(min(r["t95"], DUR) + pen)


def main() -> None:
    setup_ieee_style()
    t_start = time.time()
    with ProcessPoolExecutor(max_workers=5) as pool:
        tu = Tuner(pool)
        v1 = tu.evaluate((8.0, 8.0, 2.8))
        print(f"[v1 gains] t95={v1['t95']:.2f} s feasible={v1['feasible']}", flush=True)
        grid = [(a, b, kd) for a in (8.0, 17.4, 32.0) for b in (4.0, 9.0, 16.0, 32.0)
                for kd in (6.0, 9.0, 14.0, 20.0, 28.0)]
        tu.evaluate_many(grid)
        feas = [h for h in tu.cache.values() if h["feasible"]]
        best = min(feas, key=lambda h: h["t95"])
        print(f"[grid] {len(grid)} titik, {len(feas)} layak, terbaik t95={best['t95']:.2f} "
              f"g=({best['alpha']},{best['beta']},{best['k_d']})  [{time.time()-t_start:.0f} s]", flush=True)

        rounds = []
        z = np.log([best["alpha"], best["beta"], best["k_d"]])
        prev = best["t95"]
        for it in range(6):
            simplex = np.vstack([z, z + np.diag([0.25, 0.25, 0.25])])
            res = minimize(tu.cost, z, method="Nelder-Mead",
                           options={"xatol": 0.01, "fatol": 0.01, "maxfev": 50, "initial_simplex": simplex})
            z = res.x
            cur = tu.evaluate(np.exp(z))
            rounds.append((it + 1, cur["t95"], cur["feasible"], *np.exp(z)))
            print(f"[NM {it+1}] t95={cur['t95']:.3f} feasible={cur['feasible']} g={np.round(np.exp(z), 3)} "
                  f"[{time.time()-t_start:.0f} s]", flush=True)
            if not cur["feasible"] or (prev - cur["t95"]) / prev < 0.02:
                break
            prev = cur["t95"]
        feas = [h for h in tu.cache.values() if h["feasible"]]
        best = min(feas, key=lambda h: h["t95"])
        tuned = (round(best["alpha"], 1), round(best["beta"], 1), round(best["k_d"], 1))
        final = tu.evaluate(tuned)
        if not final["feasible"] or final["t95"] > 1.02 * best["t95"]:
            tuned = (best["alpha"], best["beta"], best["k_d"])
            final = best
        print(f"[TUNED] {tuned} -> t95={final['t95']:.3f}", flush=True)
        kd_sweep = tu.evaluate_many([(tuned[0], tuned[1], kd) for kd in (2.0, 3.5, 6.0, 9.0, 14.0, 20.0, 28.0)])
        old = tu.evaluate((17.4, 9.0, 3.5))  # gain lama (sebelum anti-overshoot), dievaluasi selagi pool hidup
        hist = list(tu.cache.values())

    c_rows = []
    for c in (0.02, 0.05, 0.10, 0.20, 0.50):
        lo_s, hi_s = interval_for(SHORT, c, P.d_min, P.d_max)
        lo_l, hi_l = interval_for(BRIDGE, c, P.d_min, P.d_max)
        c_rows.append((c, lo_s, hi_s, lo_l, hi_l, np.sqrt(2 * c)))

    # --- Gambar 1 (2 kolom): (a) |e| tuned vs v1, (b) V0, (c) t95 vs k_d
    r_t = simulate(*tuned, "wall")
    r_v1 = simulate(17.4, 9.0, 3.5, "wall")  # gain lama (sebelum anti-overshoot)
    fig, axs = plt.subplots(1, 3, figsize=(COL2, 1.8))
    for r, ls, col, lab in ((r_t, "-", PALETTE["dark"], "tuned"), (r_v1, "--", PALETTE["gray"], "old gains")):
        axs[0].plot(r.t, r.formation_error, ls, color=col, label=lab)
        axs[1].semilogy(r.t, r.v0, ls, color=col)
    axs[0].set_ylabel(r"$|e|$ (m)")
    axs[0].legend(loc="upper right")
    axs[1].set_ylabel("$V_0$")
    kds = [h["k_d"] for h in kd_sweep]
    axs[2].plot(kds, [h["t95"] for h in kd_sweep], "o-", color=PALETTE["dark"], ms=3)
    axs[2].plot([tuned[2]], [final["t95"]], "s", color=PALETTE["blue"], ms=5, mfc="white")
    axs[2].set_xscale("log")
    axs[2].set_xlabel("$k_d$")
    axs[2].set_ylabel(r"$t_{95}$ (s)")
    for ax in axs[:2]:
        ax.set_xlabel("$t$ (s)")
    for ax, lab in zip(axs, "abc"):
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.8)
    save_figure(fig, FOLDER, "fig_01_tuned_response")

    # --- Gambar 2 (1 kolom): pita jarak terjamin vs c untuk sisi pendek & panjang
    fig, ax = plt.subplots(figsize=(COL1, 1.9))
    cs = [r_[0] for r_ in c_rows]
    for i0, ls, lab in ((1, "o-", f"$b$ = {SHORT} m"), (3, "s--", f"bridge $b$ = {BRIDGE} m")):
        ax.fill_between(cs, [r_[i0] for r_ in c_rows], [r_[i0 + 1] for r_ in c_rows], color=PALETTE["light"], lw=0)
        ax.plot(cs, [r_[i0] for r_ in c_rows], ls, color=PALETTE["dark"], ms=3, label=lab)
        ax.plot(cs, [r_[i0 + 1] for r_ in c_rows], ls, color=PALETTE["dark"], ms=3)
    for d in (P.d_min, P.d_max):
        ax.axhline(d, color=PALETTE["red"], ls=":", lw=0.9)
    ax.set_xscale("log")
    ax.set_xlabel("design level $c$")
    ax.set_ylabel("guaranteed distance (m)")
    ax.legend(loc="center left")
    fig.tight_layout()
    save_figure(fig, FOLDER, "fig_02_c_tradeoff")

    r_t.budget = np.full(len(r_t.t), r_t.v0[0])
    render_animation(r_t, energy_plots(r_t, P.c_level), FOLDER, "anim_tuned")

    n_feas = sum(h["feasible"] for h in hist)

    def row(name, h):
        return (name, round(h["alpha"], 2), round(h["beta"], 2), round(h["k_d"], 2), f"{h['t95_near']:.2f}",
                f"{h['t95_far']:.2f}", f"{h['t95_wall']:.2f}", f"{h['overshoot']*100:.2f}",
                f"{h['overshoot_wall']*100:.2f}", f"{h['rebound']*100:.2f}",
                f"{h['peak_u']:.3f}", "ya" if h["feasible"] else "tidak")

    write_log(
        FOLDER,
        "06 — Tuning gain filter (alpha, beta, k_d): secepat mungkin, overshoot <= 10 %",
        [
            f"Uji: zig-zag {N} robot (target seragam b = {SHORT} m, jembatan {BRIDGE} m), c={P.c_level}; W0 dekat={W_NEAR}, jauh={W_FAR}, "
            f"mepet dinding = sisi awal {WALL} m; durasi {DUR} s.",
            "Jarak tiap edge dicek terhadap interval level V0(t0) edge itu sendiri (Lema 1(c), b_k berbeda per edge).",
            f"Batasan tiap evaluasi: S1 monoton, jarak dalam interval, rebound <= {REB_CAP*100:.0f} %, "
            f"overshoot jarak per edge <= {OS_CAP*100:.0f} % (normal) dan <= {OS_CAP_WALL*100:.0f} % (mepet dinding), "
            f"puncak |u| <= {U_CAP}.",
            f"Evaluasi total: {len(hist)}; layak: {n_feas}; waktu {time.time()-t_start:.0f} s.",
            f"Gain lama (17,4; 9,0; 3,5): t95 = {old['t95']:.2f} s, overshoot {old['overshoot']*100:.1f} % / "
            f"{old['overshoot_wall']*100:.1f} %. Gain terpilih {tuned}: t95 = {final['t95']:.2f} s, overshoot "
            f"{final['overshoot']*100:.2f} % / {final['overshoot_wall']*100:.2f} % (normal / mepet dinding).",
            "Kompromi (keputusan user 4 Des 2026): overshoot <= 10 % (normal & mepet dinding) supaya formasi secepat mungkin.",
            "Catatan: gain hanya mempercepat konvergensi; batas kecepatan TERJAMIN |v| <= sqrt(2B) ditentukan c, bukan gain.",
        ],
        ["gain", "alpha", "beta", "k_d", "t95 dekat (s)", "t95 jauh (s)", "t95 dinding (s)", "overshoot normal (%)",
         "overshoot dinding (%)", "rebound (%)", "puncak |u|", "layak"],
        [row("terpilih", final), row("lama", old), row("v1", v1)],
        extra_sections=[
            ("Putaran Nelder-Mead", ["putaran", "t95 (s)", "layak", "alpha", "beta", "k_d"],
             [(r_[0], f"{r_[1]:.3f}", r_[2], f"{r_[3]:.2f}", f"{r_[4]:.2f}", f"{r_[5]:.2f}") for r_ in rounds]),
            ("Sapuan k_d (alpha, beta terpilih)", ["k_d", "t95 (s)", "overshoot normal (%)", "overshoot dinding (%)",
                                                    "puncak |u|", "layak"],
             [(f"{h['k_d']:.2f}", f"{h['t95']:.2f}", f"{h['overshoot']*100:.2f}", f"{h['overshoot_wall']*100:.2f}",
               f"{h['peak_u']:.3f}",
               "ya" if h["feasible"] else "tidak") for h in kd_sweep]),
            ("Sapuan c (Lema 1(c) & A3)", ["c", f"d_lo b={SHORT}", f"d_hi b={SHORT}", f"d_lo b={BRIDGE}", f"d_hi b={BRIDGE}",
                                           "sqrt(2c) (m/s)"],
             [(r_[0], *(f"{x:.3f}" for x in r_[1:])) for r_ in c_rows]),
        ],
    )
    (FOLDER / "tuned_gains.json").write_text(json.dumps({"alpha": tuned[0], "beta": tuned[1], "k_d": tuned[2],
                                                         "t95": final["t95"]}, indent=1))


if __name__ == "__main__":
    main()
