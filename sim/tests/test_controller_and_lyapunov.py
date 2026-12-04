"""Tes otomatis kontroler bebas kecepatan (Bab 2.3), V_0 (Bab 4.3), dan strict Lyapunov (Bab 5)."""

from __future__ import annotations

import inspect

import numpy as np

from core.barrier import graph_blf_value_grad
from core.controller import PassiveVelocityFreeController
from core.lyapunov import (
    compute_strict_constants,
    estimate_graph_local_constants,
    mechanical_energy,
    mechanical_energy_rate,
    strict_lyapunov,
)
from core.params import load_params
from core.plant import rk4_step


def _simulate_fixed_team(
    pos0: np.ndarray,
    vel0: np.ndarray,
    des: np.ndarray,
    edges: list[tuple[int, int]],
    ctrl: PassiveVelocityFreeController,
    duration: float,
    dt: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Simulasi tim tetap dengan RK4 gabungan (x, v, theta)."""
    n, dim = pos0.shape
    theta0 = ctrl.init_filter_state(pos0)
    y = np.concatenate([pos0.reshape(-1), vel0.reshape(-1), theta0.reshape(-1)])

    n_steps = int(round(duration / dt))
    ts = np.linspace(0.0, n_steps * dt, n_steps + 1)
    xs = np.zeros((n_steps + 1, n, dim))
    vs = np.zeros((n_steps + 1, n, dim))
    ths = np.zeros((n_steps + 1, n, dim))

    def unpack(vec: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        m = n * dim
        return (
            vec[:m].reshape(n, dim),
            vec[m : 2 * m].reshape(n, dim),
            vec[2 * m :].reshape(n, dim),
        )

    def rhs(_t: float, vec: np.ndarray) -> np.ndarray:
        pos, vel, th = unpack(vec)
        u, th_dot, _, _, _ = ctrl.compute(pos, th, des, edges)
        return np.concatenate([vel.reshape(-1), u.reshape(-1), th_dot.reshape(-1)])

    xs[0], vs[0], ths[0] = pos0, vel0, theta0
    for k in range(n_steps):
        y = rk4_step(rhs, ts[k], y, dt)
        xs[k + 1], vs[k + 1], ths[k + 1] = unpack(y)
    return ts, xs, vs, ths


def test_controller_signature_is_velocity_free() -> None:
    """Kontroler tidak boleh memiliki parameter `velocities` / `v` pada `compute()`."""
    sig = inspect.signature(PassiveVelocityFreeController.compute)
    param_names = set(sig.parameters.keys())
    assert "velocities" not in param_names
    assert "vel" not in param_names
    assert "v" not in param_names

    ctrl = PassiveVelocityFreeController(alpha=4.0, beta=4.0, k_d=2.0, d_min=0.45, d_max=1.65)
    pos = np.array([[0.0, 0.0, 0.0], [1.1, 0.2, 0.0]])
    th0 = ctrl.init_filter_state(pos)
    _, _, omega0, _, _ = ctrl.compute(pos, th0, np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]), [(0, 1)])
    assert np.linalg.norm(omega0) < 1e-14


def test_energy_conservation_without_damping_and_dissipation_with_filter() -> None:
    """Tanpa filter (k_d=0): V_0 kekal; dengan filter (k_d>0): dV_0/dt = -(k_d*alpha/beta)||omega||^2."""
    p = load_params()
    des = np.array([[0.0, 0.0, 0.0], [1.15, 0.0, 0.0]])
    pos0 = np.array([[0.0, 0.0, 0.0], [1.45, 0.15, 0.0]])
    vel0 = np.zeros((2, 3))
    edges = [(0, 1)]

    # 1) Tanpa filter pasif: energi mekanik konstan
    ctrl_nodamp = PassiveVelocityFreeController(p.alpha, p.beta, 0.0, p.d_min, p.d_max)
    _, xs0, vs0, ths0 = _simulate_fixed_team(pos0, vel0, des, edges, ctrl_nodamp, duration=4.0, dt=0.005)
    v0_nodamp = []
    for x, v, th in zip(xs0, vs0, ths0):
        w_val, _, _ = graph_blf_value_grad(x, des, edges, p.d_min, p.d_max)
        v0_nodamp.append(mechanical_energy(w_val, v, th + p.beta * x, 0.0, p.beta))
    v0_nodamp_arr = np.array(v0_nodamp)
    assert np.max(np.abs(v0_nodamp_arr - v0_nodamp_arr[0])) < 1e-6

    # 2) Dengan filter pasif: V_0 meluruh sesuai Pers. (4.10) dan konvergen
    ctrl = PassiveVelocityFreeController(p.alpha, p.beta, p.k_d, p.d_min, p.d_max)
    ts, xs, vs, ths = _simulate_fixed_team(pos0, vel0, des, edges, ctrl, duration=20.0, dt=0.005)  # redaman berat: konvergensi lebih lambat
    v0_list = []
    v0dot_an = []
    for x, v, th in zip(xs, vs, ths):
        w_val, _, _ = graph_blf_value_grad(x, des, edges, p.d_min, p.d_max)
        om = th + p.beta * x
        v0_list.append(mechanical_energy(w_val, v, om, p.k_d, p.beta))
        v0dot_an.append(mechanical_energy_rate(om, p.alpha, p.beta, p.k_d))
    v0_arr = np.array(v0_list)
    v0dot_an_arr = np.array(v0dot_an)
    v0dot_num = np.gradient(v0_arr, ts)

    assert np.all(np.diff(v0_arr) <= 1e-10)
    # Cek kecocokan turunan pada titik interior
    assert np.max(np.abs(v0dot_num[2:-2] - v0dot_an_arr[2:-2])) < 1e-3
    # Error formasi akhir sangat kecil
    e_end = (xs[-1, 0] - xs[-1, 1]) - (des[0] - des[1])
    assert np.linalg.norm(e_end) < 1e-2


def test_strict_lyapunov_lemmas_5_1_and_5_2() -> None:
    """Verifikasi numerik Lema 4.1, Lema 5.1 (Pers. 5.2), dan Lema 5.2 (Pers. 5.4) pada 5 robot 3D."""
    p = load_params()
    des = np.array(
        [
            [-1.70, -0.55, 1.80],
            [-0.90, 0.30, 2.35],
            [0.00, -0.35, 2.90],
            [0.90, 0.35, 2.25],
            [1.70, -0.50, 2.75],
        ]
    )
    pos0 = np.array(
        [
            [-1.54156745, -0.25541417, 1.90457660],
            [-1.03694183, 0.23508372, 2.07695423],
            [-0.05068610, -0.10427534, 3.15892346],
            [0.66403073, 0.03840550, 2.38852536],
            [1.96516465, -0.66379969, 2.52102038],
        ]
    )
    vel0 = np.zeros_like(pos0)
    edges = [(0, 1), (1, 2), (2, 3), (3, 4)]

    ctrl = PassiveVelocityFreeController(p.alpha, p.beta, p.k_d, p.d_min, p.d_max)
    ts, xs, vs, ths = _simulate_fixed_team(pos0, vel0, des, edges, ctrl, duration=10.0, dt=p.dt)

    # Estimasi konstanta lokal pada level c yang melingkupi lintasan
    w0, _, _ = graph_blf_value_grad(pos0, des, edges, p.d_min, p.d_max)
    c_use = max(p.c_level, 1.2 * w0)
    local = estimate_graph_local_constants(des, edges, p.d_min, p.d_max, c_use, xs[::10])
    sc = compute_strict_constants(p.alpha, p.beta, p.k_d, local, delta_v_target=p.delta_v_target)

    assert 0.0 < sc.delta_v < 1.0
    assert sc.gamma_phi > 0.0
    assert sc.omega_jump < 2.0

    v0_arr = np.zeros(len(ts))
    v_arr = np.zeros(len(ts))
    for idx in range(len(ts)):
        w_val, q_nod, _ = graph_blf_value_grad(xs[idx], des, edges, p.d_min, p.d_max)
        om = ths[idx] + p.beta * xs[idx]
        v0 = mechanical_energy(w_val, vs[idx], om, p.k_d, p.beta)
        v_str = strict_lyapunov(v0, q_nod, vs[idx], om, sc.eps1, sc.eps2)
        v0_arr[idx] = v0
        v_arr[idx] = v_str
        # Cek Lema 4.1(a): kappa_under ||q||^2 <= W_t <= kappa_bar ||q||^2
        q2 = float(np.sum(q_nod * q_nod))
        assert local.kappa_under * q2 - 1e-10 <= w_val <= local.kappa_bar * q2 + 1e-10

    # Cek Lema 5.1 Pers. (5.2): (1 - delta_V) V_0 <= V_phi <= (1 + delta_V) V_0
    assert np.all(v_arr >= (1.0 - sc.delta_v) * v0_arr - 1e-10)
    assert np.all(v_arr <= (1.0 + sc.delta_v) * v0_arr + 1e-10)

    # Cek Lema 5.2 Pers. (5.4): V_phi(t) <= V_phi(0) exp(-gamma_phi * t)
    envelope = v_arr[0] * np.exp(-sc.gamma_phi * ts)
    assert np.all(v_arr <= envelope + 1e-9)
