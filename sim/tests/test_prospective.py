"""Tes otomatis hukum relaksasi prospective edge bebas kecepatan (Hukum 3.1 & Lema 5.3)."""

from __future__ import annotations

import numpy as np

from core.controller import PassiveVelocityFreeController
from core.lyapunov import mechanical_energy, prospective_rho_dot
from core.params import load_params


def _legacy_params():
    """Parameter desain v1 (c=1,5, tanpa admisi, jembatan proyeksi) untuk tes perilaku lama."""
    from dataclasses import replace

    return replace(load_params(), c_level=1.5, admission=False, bridge_target_mode="projected",
                   budget_gate=False, parallel_joins=False, min_switch_dwell_time=1.0,
                   alpha=17.4, beta=9.0, k_d=3.5)  # gain sebelum retune anti-overshoot

from core.plant import rk4_step


def test_prospective_relaxation_margin_and_finite_time_convergence() -> None:
    """Verifikasi Lema 5.3: |d_dot| <= v_bar_c, s_k(t) >= s_k(0)e^{-lambda_rho t} > 0, rho_k -> 0."""
    p = _legacy_params()
    des = np.array([[0.0, 0.0, 1.5], [1.20, 0.0, 1.5]])
    # Mulai di luar d_max = 1.65 m (jarak awal 2.20 m)
    pos0 = np.array([[0.0, 0.0, 1.5], [2.20, 0.0, 1.5]])
    vel0 = np.zeros((2, 3))
    edges = [(0, 1)]
    edge = (0, 1)

    d0 = float(np.linalg.norm(pos0[0] - pos0[1]))
    rho0 = max(0.0, d0 - p.d_max + p.eps_rho)
    s0 = p.d_max + rho0 - d0
    assert abs(s0 - p.eps_rho) < 1e-12

    # Pastikan lambda_rho memenuhi syarat Hukum kontrol 3.1
    b_norm = float(np.linalg.norm(des[0] - des[1]))
    assert p.lambda_rho > p.min_lambda_rho(b_norm)

    ctrl = PassiveVelocityFreeController(p.alpha, p.beta, p.k_d, p.d_min, p.d_max)
    theta0 = ctrl.init_filter_state(pos0)
    y = np.concatenate([pos0.reshape(-1), vel0.reshape(-1), theta0.reshape(-1), np.array([rho0])])

    dt = p.dt
    duration = 12.0
    n_steps = int(round(duration / dt))
    ts = np.linspace(0.0, duration, n_steps + 1)

    d_hist = np.zeros(n_steps + 1)
    d_dot_hist = np.zeros(n_steps + 1)
    rho_hist = np.zeros(n_steps + 1)
    s_hist = np.zeros(n_steps + 1)
    v0_hist = np.zeros(n_steps + 1)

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
        r_dot = prospective_rho_dot(rho, d_k, p.d_max, p.c_rho, p.v_bar_c, p.lambda_rho)
        return np.concatenate([vel.reshape(-1), u.reshape(-1), th_dot.reshape(-1), np.array([r_dot])])

    for k in range(n_steps + 1):
        pos, vel, th, rho = unpack(y)
        delta = pos[0] - pos[1]
        d_k = float(np.linalg.norm(delta))
        d_dot = float((delta @ (vel[0] - vel[1])) / d_k)
        _, _, om, _, w_val = ctrl.compute(pos, th, des, edges, edge_rho={edge: rho})

        d_hist[k] = d_k
        d_dot_hist[k] = abs(d_dot)
        rho_hist[k] = rho
        s_hist[k] = p.d_max + rho - d_k
        v0_hist[k] = mechanical_energy(w_val, vel, om, p.k_d, p.beta)

        if k < n_steps:
            y = rk4_step(rhs, ts[k], y, dt)
            if y[18] < 0.0:
                y[18] = 0.0

    # 1) Kecepatan relatif aktual selalu <= v_bar_c = 2*sqrt(c) (Pers. 3.1)
    assert np.max(d_dot_hist) <= p.v_bar_c
    # 2) Invariansi margin Lema 5.3(a): s_k(t) >= s_k(0) exp(-lambda_rho t) > 0
    s_lower_bound = s0 * np.exp(-p.lambda_rho * ts)
    assert np.all(s_hist > 0.0)
    assert np.all(s_hist >= s_lower_bound - 1e-6)
    # 3) Jarak selalu aman di (d_min, d_max + rho_k)
    assert np.all(d_hist > p.d_min)
    assert np.all(d_hist < p.d_max + rho_hist)
    # 4) Konvergensi waktu berhingga Lema 5.3(b): rho_k mencapai 0 sebelum akhir simulasi
    assert rho_hist[-1] == 0.0
    assert np.any(rho_hist <= 1e-12)
    # 5) Akhirnya jarak konvergen ke target b_norm
    assert abs(d_hist[-1] - b_norm) < 1e-2
