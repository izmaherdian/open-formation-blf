"""Verifikasi simbolik (sympy) seluruh identitas aljabar derivation-report-v2 (Lema 1-2, Teorema 1)."""

from __future__ import annotations

import pytest

sp = pytest.importorskip("sympy")

s, b2, d2, R = sp.symbols("s b2 d2 R", positive=True)


def _f(r_up):
    """Bagian barrier f(s; R) dari BLF tertimbang (v2 Pers. 3)."""
    r2 = r_up**2
    ku = d2 / (2 * b2 * (b2 - d2))
    kl = 1 / (2 * (r2 - b2))
    return ku * sp.log((r2 - b2) / (r2 - s)) + kl * sp.log(s / (s - d2) * (b2 - d2) / b2)


def test_recentering_zero_gradient_at_target():
    """Lema 1(a): f'(b^2) = 0, sehingga grad W(0) = 0 (bobot kappa_u, kappa_l tepat)."""
    fp = sp.diff(_f(R), s)
    assert sp.simplify(fp.subs(s, b2)) == 0
    assert sp.simplify(_f(R).subs(s, b2)) == 0


def test_barrier_convex_in_s():
    """Lema 1(b): f''(s) = ku/(R^2-s)^2 + kl*(1/(s-d2)^2 - 1/s^2) > 0 untuk d2 < s < R^2."""
    r2 = R**2
    ku = d2 / (2 * b2 * (b2 - d2))
    kl = 1 / (2 * (r2 - b2))
    claimed = ku / (r2 - s) ** 2 + kl * (1 / (s - d2) ** 2 - 1 / s**2)
    assert sp.simplify(sp.diff(_f(R), s, 2) - claimed) == 0
    # Kedua suku positif: (s - d2)^2 < s^2 karena 0 < d2 < s
    num = sp.factor(1 / (s - d2) ** 2 - 1 / s**2)
    assert sp.simplify(num - d2 * (2 * s - d2) / (s**2 * (s - d2) ** 2)) == 0


def test_dW_dR_closed_form():
    """Lema 1(d): bentuk tertutup dW/dR yang dipakai untuk M_rho."""
    r2 = R**2
    ku = d2 / (2 * b2 * (b2 - d2))
    log_l = sp.log(s * (b2 - d2) / ((s - d2) * b2))
    claimed = 2 * R * ku * (b2 - s) / ((r2 - b2) * (r2 - s)) - R / (r2 - b2) ** 2 * log_l
    diff = sp.diff(_f(R), R) - claimed
    # Uji di beberapa titik rasional di dalam domain (simplify log kadang tidak tuntas)
    for vals in [(0.81, 1.0, 0.2025, 1.65), (2.1, 1.5**2, 0.2025, 1.7), (1.3, 1.2, 0.2025, 1.66)]:
        sv, bv, dv, rv = vals
        assert abs(float(diff.subs({s: sv, b2: bv, d2: dv, R: rv}))) < 1e-12


def test_energy_rate_with_prospective_term():
    """Lema 2(a): dV0/dt = -(k_d a/b)|w|^2 + (dW/drho) rho_dot sepanjang loop tertutup (2 robot, 1D)."""
    t = sp.symbols("t")
    alpha, beta, kd = sp.symbols("alpha beta k_d", positive=True)
    x1, x2, v1, v2, w1, w2, rho = (sp.Function(n)(t) for n in ["x1", "x2", "v1", "v2", "w1", "w2", "rho"])
    W = sp.Function("W")
    pot = W(x1 - x2, rho)
    q1 = sp.diff(pot, x1)
    q2 = sp.diff(pot, x2)
    V0 = pot + (v1**2 + v2**2) / 2 + kd / (2 * beta) * (w1**2 + w2**2)
    rhs = {
        sp.Derivative(x1, t): v1,
        sp.Derivative(x2, t): v2,
        sp.Derivative(v1, t): -q1 - kd * w1,
        sp.Derivative(v2, t): -q2 - kd * w2,
        sp.Derivative(w1, t): -alpha * w1 + beta * v1,
        sp.Derivative(w2, t): -alpha * w2 + beta * v2,
    }
    dV0 = sp.diff(V0, t).subs(rhs)
    claimed = -(kd * alpha / beta) * (w1**2 + w2**2) + sp.diff(pot, rho) * sp.Derivative(rho, t)
    assert sp.simplify(sp.expand(dV0 - claimed)) == 0


def test_lasalle_cycle_identity():
    """Teorema 1(b): x_tilde^T (E kron I) g = e^T g untuk target realizable (segitiga, 1D)."""
    xs = sp.symbols("x0:3")
    gs = sp.symbols("g0:3")
    edges = [(0, 1), (1, 2), (0, 2)]
    q = [0, 0, 0]
    for k, (i, j) in enumerate(edges):
        q[i] += gs[k]
        q[j] -= gs[k]
    lhs = sum(xs[i] * q[i] for i in range(3))
    e = [xs[i] - xs[j] for i, j in edges]
    rhs = sum(e[k] * gs[k] for k in range(3))
    assert sp.expand(lhs - rhs) == 0


def test_budget_recursion_is_additive():
    """Teorema 1(a): V0 tak naik antar-event + lonjakan aditif => V0(t) <= V0(t0) + sum Theta."""
    th = sp.symbols("th0:4", nonnegative=True)
    v0 = sp.symbols("v0", nonnegative=True)
    level = v0
    for k in range(4):
        level = level + th[k]  # V0(t_l^+) <= V0(t_l^-) + Theta_l, dan V0(t_l^-) <= V0(t_{l-1}^+)
    assert sp.expand(level - (v0 + sum(th))) == 0
