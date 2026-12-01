"""Tes otomatis untuk Weighted Recentered BLF (Bab 2.2) dan edge-Laplacian (Bab 4.1)."""

from __future__ import annotations

import numpy as np
import pytest

from core.barrier import (
    edge_blf_hessian,
    edge_blf_value_grad,
    edge_radial_coeff,
    edge_saddle_level,
    graph_blf_value_grad,
    graph_stiffness_matrix,
)
from core.graph import (
    connected_components,
    incidence_matrix,
    is_connected,
    spanning_tree_decomposition,
    spanning_tree_edge_laplacian,
)


def test_blf_zero_and_recentering() -> None:
    """Di titik target e_x = 0: W_k = 0, grad W_k = 0, dan c_k(b^2, R) = 0 (v1 Pers. 2.1)."""
    delta_d = np.array([0.8, 0.85, 0.55])
    d_min, r_upper = 0.45, 1.65
    e_zero = np.zeros(3)

    w_val, grad = edge_blf_value_grad(e_zero, delta_d, d_min, r_upper)
    c_k, _ = edge_radial_coeff(float(delta_d @ delta_d), float(delta_d @ delta_d), d_min, r_upper)

    assert abs(w_val) < 1e-14
    assert np.linalg.norm(grad) < 1e-14
    assert abs(c_k) < 1e-14


def test_blf_gradient_and_hessian_finite_difference() -> None:
    """Gradien (2.1) dan Hessian (2.2) harus cocok dengan beda hingga pusat."""
    delta_d = np.array([0.8, -0.6, 0.5])
    d_min, r_upper = 0.45, 1.65
    e_test = np.array([0.14, -0.09, 0.07])
    eps = 1e-6

    _, grad_an = edge_blf_value_grad(e_test, delta_d, d_min, r_upper)
    hess_an = edge_blf_hessian(e_test, delta_d, d_min, r_upper)

    grad_fd = np.zeros(3)
    hess_fd = np.zeros((3, 3))
    for k in range(3):
        step = np.zeros(3)
        step[k] = eps
        wp, gp = edge_blf_value_grad(e_test + step, delta_d, d_min, r_upper)
        wm, gm = edge_blf_value_grad(e_test - step, delta_d, d_min, r_upper)
        grad_fd[k] = (wp - wm) / (2.0 * eps)
        hess_fd[:, k] = (gp - gm) / (2.0 * eps)

    assert np.linalg.norm(grad_an - grad_fd) < 1e-8
    assert np.linalg.norm(hess_an - hess_fd) < 1e-7
    assert np.linalg.norm(hess_an - hess_an.T) < 1e-14


def test_blf_domain_violation_raises() -> None:
    """Di luar (d_min, R), BLF wajib menolak dengan FloatingPointError."""
    delta_d = np.array([1.0, 0.0, 0.0])
    with pytest.raises(FloatingPointError):
        edge_blf_value_grad(np.array([-0.6, 0.0, 0.0]), delta_d, 0.45, 1.65)
    with pytest.raises(FloatingPointError):
        edge_blf_value_grad(np.array([0.7, 0.0, 0.0]), delta_d, 0.45, 1.65)


def test_saddle_point_is_critical_and_positive() -> None:
    """Titik pelana e*_k memiliki gradien nol, level c_bar_k > 0, dan nilai eigen negatif (pelana)."""
    delta_d = np.array([0.8, 0.85, 0.55])
    c_bar_k, e_star = edge_saddle_level(delta_d, 0.45, 1.65)
    w_star, grad_star = edge_blf_value_grad(e_star, delta_d, 0.45, 1.65)
    h_star = edge_blf_hessian(e_star, delta_d, 0.45, 1.65)
    eigs = np.linalg.eigvalsh(h_star)

    assert c_bar_k > 1.0
    assert abs(w_star - c_bar_k) < 1e-12
    assert np.linalg.norm(grad_star) < 1e-10
    # Titik pelana punya nilai eigen negatif (arah tangensial) dan positif (arah radial)
    assert eigs[0] < 0.0 and eigs[-1] > 0.0


def test_spanning_tree_edge_laplacian_and_q_identity() -> None:
    """Verifikasi dekomposisi E = [E_t E_c], E_c = E_t T, L_{e,t} > 0, dan Pers. (4.1)-(4.3)."""
    # Graf 4 robot dengan siklus: 3 edge tree + 2 edge cycle
    n_robots = 4
    edges = [(0, 1), (1, 2), (2, 3), (0, 3), (1, 3)]
    assert is_connected(range(n_robots), edges)
    assert connected_components(range(n_robots), [(0, 1), (2, 3)]) == [[0, 1], [2, 3]]

    e_t, e_c, t_phi, tree_idx, cycle_idx = spanning_tree_decomposition(n_robots, edges)
    assert len(tree_idx) == n_robots - 1
    assert len(cycle_idx) == len(edges) - (n_robots - 1)
    assert np.linalg.norm(e_c - e_t @ t_phi) < 1e-12

    l_et, l_min, l_max = spanning_tree_edge_laplacian(n_robots, edges)
    assert l_min > 0.0
    assert l_max >= l_min
    assert np.linalg.norm(l_et - e_t.T @ e_t) < 1e-14

    # Cek identitas q_phi = (E_t kron I_3) nabla W_bar_{t,phi} (v1 Pers. 4.1)
    des = np.array(
        [
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ]
    )
    pos = des + np.array(
        [
            [0.08, -0.05, 0.04],
            [-0.06, 0.07, -0.02],
            [0.05, 0.04, 0.06],
            [-0.04, -0.06, -0.03],
        ]
    )
    _, q_nodal, edge_grads = graph_blf_value_grad(pos, des, edges, 0.45, 1.65)

    # nabla W_bar_t = nabla_{e_xt} W + (T kron I_3) nabla_{e_xc} W
    grad_t = edge_grads[tree_idx] + t_phi @ edge_grads[cycle_idx]
    q_from_tree = e_t @ grad_t
    assert np.linalg.norm(q_nodal - q_from_tree) < 1e-12

    # Cek Pers. (4.2): l_min ||nabla W_bar_t||^2 <= ||q||^2 <= l_max ||nabla W_bar_t||^2
    q2 = float(np.sum(q_nodal**2))
    gt2 = float(np.sum(grad_t**2))
    assert l_min * gt2 - 1e-12 <= q2 <= l_max * gt2 + 1e-12

    # Cek Pers. (4.6): q_dot = H_phi v secara beda hingga
    vel = np.array(
        [
            [0.12, -0.05, 0.04],
            [-0.07, 0.09, -0.06],
            [0.03, 0.08, 0.05],
            [-0.08, -0.12, -0.03],
        ]
    )
    h_phi = graph_stiffness_matrix(pos, des, edges, 0.45, 1.65)
    eps = 1e-6
    _, qp, _ = graph_blf_value_grad(pos + eps * vel, des, edges, 0.45, 1.65)
    _, qm, _ = graph_blf_value_grad(pos - eps * vel, des, edges, 0.45, 1.65)
    q_dot_fd = (qp - qm).reshape(-1) / (2.0 * eps)
    q_dot_an = h_phi @ vel.reshape(-1)
    assert np.linalg.norm(q_dot_an - q_dot_fd) < 1e-7

    # Cek Pers. (4.3): dW/dt = q^T v
    wp, _, _ = graph_blf_value_grad(pos + eps * vel, des, edges, 0.45, 1.65)
    wm, _, _ = graph_blf_value_grad(pos - eps * vel, des, edges, 0.45, 1.65)
    w_dot_fd = (wp - wm) / (2.0 * eps)
    w_dot_an = float(np.sum(q_nodal * vel))
    assert abs(w_dot_an - w_dot_fd) < 1e-7
