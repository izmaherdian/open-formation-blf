"""Skenario 03: Verifikasi Hukum Relaksasi Prospective Edge Bebas Kecepatan (Hukum 3.1 & Lema 5.3).

Rujukan derivation/derivation-report-v1.tex:
- Pers. (3.1): batas laju jarak desain v_bar_c = 2 * sqrt(c)
- Hukum kontrol 3.1, Pers. (3.2): drho_k/dt = max([-c_rho]^+_{rho_k}, v_bar_c - lambda_rho * s_k)
- Lema 5.3(a): s_k(t) >= s_k(0) * exp(-lambda_rho * t) > 0 tanpa mengukur d_dot
- Lema 5.3(b): rho_k(t) -> 0 dalam waktu berhingga
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

SIM_ROOT = Path(__file__).resolve().parents[2]
RUN_ROOT = Path(__file__).resolve().parents[1]
for _p in (str(SIM_ROOT), str(RUN_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from core.controller import PassiveVelocityFreeController  # noqa: E402
from core.lyapunov import mechanical_energy, prospective_rho_dot  # noqa: E402
from core.params import load_params  # noqa: E402
from core.plant import rk4_step  # noqa: E402
from _common import COL2, PALETTE, out_dir, save_figure, setup_ieee_style, write_log  # noqa: E402


def simulate_prospective_edge(
    d0: float,
    b_len: float,
    alpha: float,
    beta: float,
    k_d: float,
    d_min: float,
    d_max: float,
    c_rho: float,
    v_bar_c: float,
    lambda_rho: float,
    eps_rho: float,
    duration: float,
    dt: float,
) -> dict[str, np.ndarray]:
    """Simulasi terisolasi 1 prospective edge (2 robot 3D) dari jarak awal d0 > d_max."""
    des = np.array([[0.0, 0.0, 1.5], [b_len, 0.0, 1.5]], dtype=float)
    # Tambahkan sedikit komponen lateral agar gerak benar-benar 3D
    pos0 = np.array([[0.0, 0.0, 1.5], [np.sqrt(d0**2 - 0.30**2), 0.30, 1.5]], dtype=float)
    vel0 = np.zeros((2, 3), dtype=float)
    edges = [(0, 1)]
    edge = (0, 1)

    rho0 = max(0.0, d0 - d_max + eps_rho)
    ctrl = PassiveVelocityFreeController(alpha, beta, k_d, d_min, d_max)
    th0 = ctrl.init_filter_state(pos0)
    y = np.concatenate([pos0.reshape(-1), vel0.reshape(-1), th0.reshape(-1), np.array([rho0])])

    n_steps = int(round(duration / dt))
    ts = np.linspace(0.0, duration, n_steps + 1)

    d_arr = np.zeros(n_steps + 1)
    d_dot_arr = np.zeros(n_steps + 1)
    rho_arr = np.zeros(n_steps + 1)
    s_arr = np.zeros(n_steps + 1)
    v0_arr = np.zeros(n_steps + 1)
    u_peak_arr = np.zeros(n_steps + 1)

    def unpack(vec: np.ndarray):
        return (
            vec[:6].reshape(2, 3),
            vec[6:12].reshape(2, 3),
            vec[12:18].reshape(2, 3),
            max(float(vec[18]), 0.0),
        )

    def rhs(_t: float, vec: np.ndarray) -> np.ndarray:
        pos, vel, th, rho = unpack(vec)
        d_k = float(np.linalg.norm(pos[0] - pos[1]))
        u, th_dot, _, _, _ = ctrl.compute(pos, th, des, edges, edge_rho={edge: rho})
        r_dot = prospective_rho_dot(rho, d_k, d_max, c_rho, v_bar_c, lambda_rho)
        return np.concatenate([vel.reshape(-1), u.reshape(-1), th_dot.reshape(-1), np.array([r_dot])])

    for k in range(n_steps + 1):
        pos, vel, th, rho = unpack(y)
        delta = pos[0] - pos[1]
        d_k = float(np.linalg.norm(delta))
        d_dot = float((delta @ (vel[0] - vel[1])) / d_k)
        u, _, om, _, w_val = ctrl.compute(pos, th, des, edges, edge_rho={edge: rho})

        d_arr[k] = d_k
        d_dot_arr[k] = abs(d_dot)
        rho_arr[k] = rho
        s_arr[k] = d_max + rho - d_k
        v0_arr[k] = mechanical_energy(w_val, vel, om, k_d, beta)
        u_peak_arr[k] = float(np.max(np.linalg.norm(u, axis=1)))

        if k < n_steps:
            y = rk4_step(rhs, ts[k], y, dt)
            if y[18] < 0.0:
                y[18] = 0.0

    zero_idx = np.where(rho_arr <= 1e-12)[0]
    t_active = float(ts[zero_idx[0]]) if len(zero_idx) else np.nan
    return {
        "t": ts,
        "d": d_arr,
        "d_dot_abs": d_dot_arr,
        "rho": rho_arr,
        "s": s_arr,
        "v0": v0_arr,
        "u_peak": u_peak_arr,
        "t_active": np.array([t_active]),
    }


def main() -> None:
    setup_ieee_style()
    p = load_params()
    folder = out_dir("03_prospective_relaxation")

    b_len = 1.25
    lam_min = p.min_lambda_rho(b_len)  # v_bar_c / (d_max - b_len)
    duration = 14.0

    # Kasus utama: d0 = 2.20 m > d_max = 1.65 m
    res_nom = simulate_prospective_edge(
        d0=2.20,
        b_len=b_len,
        alpha=p.alpha,
        beta=p.beta,
        k_d=p.k_d,
        d_min=p.d_min,
        d_max=p.d_max,
        c_rho=p.c_rho,
        v_bar_c=p.v_bar_c,
        lambda_rho=p.lambda_rho,
        eps_rho=p.eps_rho,
        duration=duration,
        dt=p.dt,
    )
    # Kasus lebih jauh: d0 = 2.80 m
    res_far = simulate_prospective_edge(
        d0=2.80,
        b_len=b_len,
        alpha=p.alpha,
        beta=p.beta,
        k_d=p.k_d,
        d_min=p.d_min,
        d_max=p.d_max,
        c_rho=p.c_rho,
        v_bar_c=p.v_bar_c,
        lambda_rho=p.lambda_rho,
        eps_rho=p.eps_rho,
        duration=duration,
        dt=p.dt,
    )

    ts = res_nom["t"]
    t_act_nom = float(res_nom["t_active"][0])
    t_act_far = float(res_far["t_active"][0])

    # Gambar 1: Pagar elastis d_max + rho_k(t) vs d_k(t) dan |d_dot| vs v_bar_c
    fig1, (ax1, ax2) = plt.subplots(2, 1, figsize=(COL2, 4.1), sharex=True)
    ax1.plot(ts, p.d_max + res_nom["rho"], color=PALETTE["orange"], lw=1.5, label=r"Relaxed bound $d_{\max}+\rho_k(t)$ ($d_0=2.20$ m)")
    ax1.plot(ts, res_nom["d"], color=PALETTE["blue"], lw=1.35, label=r"Distance $d_k(t)$ ($d_0=2.20$ m)")
    ax1.plot(ts, p.d_max + res_far["rho"], color=PALETTE["purple"], ls="--", lw=1.1, label=r"Relaxed bound ($d_0=2.80$ m)")
    ax1.plot(ts, res_far["d"], color=PALETTE["green"], ls="--", lw=1.1, label=r"Distance $d_k(t)$ ($d_0=2.80$ m)")
    ax1.axhline(p.d_max, color=PALETTE["red"], ls=":", lw=0.9, label=r"$d_{\max}=1.65$ m")
    ax1.axhline(b_len, color=PALETTE["gray"], ls="-.", lw=0.85, label=r"$b=1.25$ m")
    if np.isfinite(t_act_nom):
        ax1.scatter([t_act_nom], [p.d_max], color=PALETTE["orange"], s=24, zorder=5)
        ax1.annotate(
            rf"$\rho_k=0$ ($t={t_act_nom:.2f}$ s)",
            xy=(t_act_nom, p.d_max),
            xytext=(t_act_nom + 0.6, p.d_max + 0.35),
            arrowprops={"arrowstyle": "->", "lw": 0.7},
            fontsize=7.5,
        )
    ax1.set_ylabel("Distance (m)")
    ax1.set_title("(a) Velocity-Free Prospective Edge Contraction")
    ax1.legend(loc="upper right", ncol=2, fontsize=6.8, frameon=True, framealpha=0.9)

    ax2.plot(ts, res_nom["d_dot_abs"], color=PALETTE["blue"], label=r"$|\dot d_k(t)|$ ($d_0=2.20$ m)")
    ax2.plot(ts, res_far["d_dot_abs"], color=PALETTE["green"], ls="--", label=r"$|\dot d_k(t)|$ ($d_0=2.80$ m)")
    ax2.axhline(p.v_bar_c, color=PALETTE["red"], ls="--", lw=1.0, label=rf"Theoretical bound $\bar{{v}}_c = 2\sqrt{{c}} = {p.v_bar_c:.2f}$ m/s")
    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"$|\dot d_k|$ (m/s)")
    ax2.set_title(r"(b) Relative Distance Rate vs. Energy Bound $\bar{v}_c$")
    ax2.legend(loc="upper right", frameon=True, framealpha=0.9)

    fig1.tight_layout()
    save_figure(fig1, folder, "fig_01_elastic_fence")

    # Gambar 2: Margin s_k(t) vs batas bawah Lema 5.3 + variasi lambda_rho
    lam_list = sorted({round(lam_min + 0.5, 2), 15.0, p.lambda_rho})
    fig2, (ax1, ax2) = plt.subplots(1, 2, figsize=(COL2, 2.55))

    s0 = float(res_nom["s"][0])
    s_lb = s0 * np.exp(-p.lambda_rho * ts)
    ax1.plot(ts, res_nom["s"], color=PALETTE["green"], lw=1.4, label=r"Actual margin $s_k(t)$")
    ax1.plot(ts, s_lb, color=PALETTE["red"], ls="--", lw=1.1, label=r"Lower bound $s_k(0)e^{-\lambda_\rho t}$")
    ax1.axhline(0.0, color=PALETTE["gray"], lw=0.7)
    ax1.set_xlabel(r"Time $t$ (s)")
    ax1.set_ylabel(r"Margin $s_k(t)$ (m)")
    ax1.set_title("(a) Margin Positivity Invariance (Lemma 4)")
    ax1.legend(loc="lower right", frameon=True, framealpha=0.9)

    sweep_rows: list[list[str]] = []
    cols = [PALETTE["purple"], PALETTE["blue"], PALETTE["orange"]]
    for idx, lam in enumerate(lam_list):
        r_l = simulate_prospective_edge(
            d0=2.20,
            b_len=b_len,
            alpha=p.alpha,
            beta=p.beta,
            k_d=p.k_d,
            d_min=p.d_min,
            d_max=p.d_max,
            c_rho=p.c_rho,
            v_bar_c=p.v_bar_c,
            lambda_rho=lam,
            eps_rho=p.eps_rho,
            duration=duration,
            dt=p.dt,
        )
        t_a = float(r_l["t_active"][0])
        s_min_val = float(np.min(r_l["s"]))
        lb_ok = bool(np.all(r_l["s"] >= r_l["s"][0] * np.exp(-lam * ts) - 1e-6))
        ax2.plot(ts, r_l["rho"], color=cols[idx], label=rf"$\lambda_\rho={lam:.2f}$ ($t_{{\mathrm{{act}}}}={t_a:.2f}$ s)")
        sweep_rows.append(
            [
                f"{lam:.2f}" + (" *" if abs(lam - p.lambda_rho) < 1e-9 else ""),
                f"> {lam_min:.2f}",
                f"{t_a:.2f} s",
                f"{s_min_val:.4f} m",
                "LULUS" if (lb_ok and np.isfinite(t_a)) else "GAGAL",
            ]
        )

    ax2.set_xlabel(r"Time $t$ (s)")
    ax2.set_ylabel(r"Relaxation $\rho_k(t)$ (m)")
    ax2.set_title(r"(b) Effect of $\lambda_\rho$ on Activation Time")
    ax2.legend(loc="upper right", fontsize=7.0, frameon=True, framealpha=0.9)

    fig2.tight_layout()
    save_figure(fig2, folder, "fig_02_margin_and_lambda")

    # Kriteria lulus nominal
    ok_lam = p.lambda_rho > lam_min
    ok_vbar_nom = float(np.max(res_nom["d_dot_abs"])) <= p.v_bar_c
    ok_vbar_far = float(np.max(res_far["d_dot_abs"])) <= p.v_bar_c
    ok_margin_nom = bool(np.all(res_nom["s"] >= s_lb - 1e-6) and np.all(res_nom["s"] > 0.0))
    ok_margin_far = bool(
        np.all(res_far["s"] >= res_far["s"][0] * np.exp(-p.lambda_rho * ts) - 1e-6)
        and np.all(res_far["s"] > 0.0)
    )
    ok_safe_nom = bool(np.all(res_nom["d"] > p.d_min) and np.all(res_nom["d"] < p.d_max + res_nom["rho"]))
    ok_safe_far = bool(np.all(res_far["d"] > p.d_min) and np.all(res_far["d"] < p.d_max + res_far["rho"]))

    rows = [
        ["Hukum 3.1: syarat lambda_rho > v_bar_c/(d_max-b)", f"> {lam_min:.3f} s^-1", f"{p.lambda_rho:.2f} s^-1", "LULUS" if ok_lam else "GAGAL"],
        ["Pers. (3.1): max|d_dot| <= v_bar_c (d0=2.20 m)", f"<= {p.v_bar_c:.3f} m/s", f"{np.max(res_nom['d_dot_abs']):.4f} m/s", "LULUS" if ok_vbar_nom else "GAGAL"],
        ["Pers. (3.1): max|d_dot| <= v_bar_c (d0=2.80 m)", f"<= {p.v_bar_c:.3f} m/s", f"{np.max(res_far['d_dot_abs']):.4f} m/s", "LULUS" if ok_vbar_far else "GAGAL"],
        ["Lema 5.3(a): s_k(t) >= s_k(0)e^{-lambda t} > 0 (d0=2.20)", "Semua t", f"min s_k={np.min(res_nom['s']):.4f} m, ok={ok_margin_nom}", "LULUS" if ok_margin_nom else "GAGAL"],
        ["Lema 5.3(a): s_k(t) >= s_k(0)e^{-lambda t} > 0 (d0=2.80)", "Semua t", f"min s_k={np.min(res_far['s']):.4f} m, ok={ok_margin_far}", "LULUS" if ok_margin_far else "GAGAL"],
        ["Lema 5.3(b): waktu aktif rho_k = 0 (d0=2.20 / 2.80)", "< inf", f"{t_act_nom:.2f} s / {t_act_far:.2f} s", "LULUS" if (np.isfinite(t_act_nom) and np.isfinite(t_act_far)) else "GAGAL"],
        ["Keselamatan d_min < d_k < d_max + rho_k", "0 pelanggaran", f"2.20: {ok_safe_nom}, 2.80: {ok_safe_far}", "LULUS" if (ok_safe_nom and ok_safe_far) else "GAGAL"],
        ["Konvergensi akhir |d_k(T) - b| (2.20 / 2.80)", "< 1e-2 m", f"{abs(res_nom['d'][-1]-b_len):.3e} / {abs(res_far['d'][-1]-b_len):.3e}", "LULUS" if (abs(res_nom["d"][-1] - b_len) < 1e-2 and abs(res_far["d"][-1] - b_len) < 1e-2) else "GAGAL"],
    ]

    write_log(
        folder=folder,
        title="Skenario 03 — Hukum Relaksasi Prospective Edge Bebas Kecepatan",
        summary_lines=[
            f"Parameter: c={p.c_level}, v_bar_c={p.v_bar_c:.4f} m/s, c_rho={p.c_rho} m/s, lambda_rho={p.lambda_rho} s^-1, eps_rho={p.eps_rho} m.",
            f"Target jarak b={b_len} m, d_min={p.d_min} m, d_max={p.d_max} m, syarat minimum lambda_rho > {lam_min:.3f} s^-1.",
        ],
        headers=["Besaran / Sifat Teori", "Target / Rumus", "Hasil Numerik", "Status"],
        rows=rows,
        extra_sections=[
            (
                "Sensitivitas lambda_rho pada d0 = 2.20 m [* = nominal]",
                ["lambda_rho (1/s)", "Syarat min", "t_aktif (rho=0)", "min s_k (m)", "Status"],
                sweep_rows,
            )
        ],
    )


if __name__ == "__main__":
    main()
