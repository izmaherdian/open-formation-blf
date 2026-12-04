"""Tes numerik derivation-report-v2: Lema 1 (sifat per-edge), Lema 2 (pembukuan energi), Teorema 1."""

from __future__ import annotations

import numpy as np

from core.barrier import edge_blf_value_grad
from core.lyapunov import (
    EnergyEvent,
    edge_budget_constants,
    edge_dW_dR,
    edge_radial_energy,
    edge_sublevel_interval,
    energy_budget,
    prospective_rho_dot,
)

D_MIN, D_MAX = 0.45, 1.65
RNG = np.random.default_rng(20261203)


def _random_unit(n: int) -> np.ndarray:
    u = RNG.normal(size=(n, 3))
    return u / np.linalg.norm(u, axis=1, keepdims=True)


def test_sublevel_interval_endpoints_and_3d_samples():
    """Lema 1(c): W_rad(d_lo)=W_rad(d_hi)=c dan sampel 3D dengan W<=c selalu di [d_lo, d_hi]."""
    for b in (1.0, 1.25, 1.48):
        for c in (0.02, 0.05, 0.1):
            lo, hi = edge_sublevel_interval(b, D_MIN, D_MAX, c)
            assert abs(edge_radial_energy(lo, b, D_MIN, D_MAX) - c) < 1e-10
            assert abs(edge_radial_energy(hi, b, D_MIN, D_MAX) - c) < 1e-10
            delta_d = np.array([b, 0.0, 0.0])
            dists = RNG.uniform(D_MIN + 1e-4, D_MAX - 1e-4, size=20000)
            dirs = _random_unit(20000)
            for d, u in zip(dists, dirs):
                w, _ = edge_blf_value_grad(d * u - delta_d, delta_d, D_MIN, D_MAX)
                if w <= c:
                    assert lo - 1e-9 <= d <= hi + 1e-9


def test_dW_dR_matches_finite_difference():
    """Lema 1(d): dW/dR analitik = beda hingga dari W terhadap batas atas R."""
    for b in (1.0, 1.48):
        delta_d = np.array([b, 0.0, 0.0])
        for d in np.linspace(0.6, 1.6, 7):
            u = _random_unit(1)[0]
            e = d * u - delta_d
            h = 1e-6
            wp, _ = edge_blf_value_grad(e, delta_d, D_MIN, D_MAX + 0.02 + h)
            wm, _ = edge_blf_value_grad(e, delta_d, D_MIN, D_MAX + 0.02 - h)
            fd = (wp - wm) / (2 * h)
            assert abs(fd - float(edge_dW_dR(d, b, D_MIN, D_MAX + 0.02))) < 1e-6


def test_radial_monotonicity_on_sublevel():
    """Lema 1(e): grad W^T e >= mu |e|^2 dengan mu > 0 pada {W <= c} (dipakai LaSalle Teorema 1(b))."""
    for b in (1.0, 1.48):
        delta_d = np.array([b, 0.0, 0.0])
        worst = np.inf
        dists = RNG.uniform(D_MIN + 1e-4, D_MAX - 1e-4, size=40000)
        for d, u in zip(dists, _random_unit(40000)):
            e = d * u - delta_d
            w, g = edge_blf_value_grad(e, delta_d, D_MIN, D_MAX)
            if w <= 0.05 and e @ e > 1e-12:
                worst = min(worst, float(g @ e) / float(e @ e))
        assert worst > 0.9


def test_fence_is_monotone_inside_budget():
    """Lema 2(b): bila s_k >= s_bar dan lambda_rho > v_bar_c/s_bar maka rho_dot <= -min(c_rho, lambda s_bar - v_bar_c) < 0."""
    c = 0.05
    k = edge_budget_constants(1.48, D_MIN, D_MAX, c, rho_max=0.01)
    v_bar_c = 2.0 * np.sqrt(c)
    lam, c_rho = 50.0, 0.25
    assert lam > k.lambda_rho_min
    bound = -min(c_rho, lam * k.margin_hi - v_bar_c)
    for rho in np.linspace(1e-4, 0.01, 11):
        r_up = D_MAX + rho
        lo, hi = edge_sublevel_interval(1.48, D_MIN, r_up, c)
        for d in np.linspace(lo, hi, 21):
            rd = prospective_rho_dot(rho, d, D_MAX, c_rho, v_bar_c, lam)
            assert rd <= bound + 1e-12 < 0.0


def test_energy_rate_numeric_with_moving_fence():
    """Lema 2(a): dV0/dt numerik (beda hingga sepanjang loop tertutup) = -(k_d a/b)|w|^2 + dW/drho * rho_dot."""
    alpha, beta, kd = 8.0, 8.0, 2.8
    b = 1.48
    delta_d = np.array([b, 0.0, 0.0])
    x = np.array([[0.0, 0.0, 0.0], [-1.49, 0.03, 0.0]])
    v = np.array([[0.02, -0.01, 0.0], [-0.01, 0.0, 0.01]])
    w = np.array([[0.01, 0.0, -0.02], [0.0, 0.01, 0.0]])
    rho, rho_dot = 0.01, -0.2

    def energy(xx, vv, ww, rr):
        val, _ = edge_blf_value_grad((xx[0] - xx[1]) - delta_d, delta_d, D_MIN, D_MAX + rr)
        return val + 0.5 * np.sum(vv * vv) + 0.5 * kd / beta * np.sum(ww * ww)

    def rhs(xx, vv, ww, rr):
        _, g = edge_blf_value_grad((xx[0] - xx[1]) - delta_d, delta_d, D_MIN, D_MAX + rr)
        q = np.array([g, -g])
        return vv, -q - kd * ww, -alpha * ww + beta * vv

    h = 1e-6
    dx, dv, dw = rhs(x, v, w, rho)
    numeric = (energy(x + h * dx, v + h * dv, w + h * dw, rho + h * rho_dot) - energy(x, v, w, rho)) / h
    d = float(np.linalg.norm(x[0] - x[1]))
    claimed = -(kd * alpha / beta) * np.sum(w * w) + float(edge_dW_dR(d, b, D_MIN, D_MAX + rho)) * rho_dot
    assert abs(numeric - claimed) < 1e-4


def test_energy_budget_cumulative():
    """Teorema 1(a): B = V0(t0) + sum Theta; Theta negatif ditolak (leave dicatat 0)."""
    total, cum = energy_budget(0.01, [EnergyEvent("join", 0.005), EnergyEvent("bridge", 0.014)])
    assert abs(total - 0.029) < 1e-12 and len(cum) == 3
    try:
        energy_budget(0.0, [EnergyEvent("bad", -0.1)])
    except ValueError:
        pass
    else:
        raise AssertionError("Theta negatif seharusnya ditolak.")
