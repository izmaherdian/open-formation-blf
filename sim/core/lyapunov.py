"""Evaluator fungsi energi V_0, strict Lyapunov V_phi, batas Lema 4.1 & 5.1-5.3."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from .barrier import (
    edge_blf_hessian,
    edge_blf_value_grad,
    edge_saddle_level,
    graph_blf_value_grad,
    graph_stiffness_matrix,
)
from .graph import spanning_tree_edge_laplacian


@dataclass(frozen=True)
class LocalBLFConstants:
    """Konstanta lokal BLF pada himpunan level kompak Omega_{c,phi} (v1 Lema 4.1)."""

    c_level: float
    c_bar: float
    kappa_under: float
    kappa_bar: float
    m_hessian: float
    lambda_min_let: float
    lambda_max_let: float


@dataclass(frozen=True)
class StrictLyapunovConstants:
    """Konstanta strict Lyapunov function & TDADT (v1 Lema 5.1-5.2 & Bab 6.1)."""

    eps1: float
    eps2: float
    sigma1: float
    delta_v: float
    c_v: float
    gamma_phi: float
    omega_jump: float
    tau_tdadt_bound: float


def mechanical_energy(
    w_total: float,
    velocities: np.ndarray,
    omega: np.ndarray,
    k_d: float,
    beta: float,
) -> float:
    """Energi mekanik + energi simpan filter V_{0,phi} (v1 Pers. 4.9)."""
    v = np.asarray(velocities, dtype=float)
    w = np.asarray(omega, dtype=float)
    kin = 0.5 * float(np.sum(v * v))
    filt = 0.5 * (k_d / beta) * float(np.sum(w * w)) if k_d > 0.0 else 0.0
    return float(w_total + kin + filt)


def mechanical_energy_rate(
    omega: np.ndarray,
    alpha: float,
    beta: float,
    k_d: float,
) -> float:
    """Laju analitik dV_{0,phi}/dt = -(k_d * alpha / beta) * ||omega||^2 (v1 Pers. 4.10)."""
    w = np.asarray(omega, dtype=float)
    return float(-(k_d * alpha / beta) * np.sum(w * w))


def strict_lyapunov(
    v0: float,
    q_nodal: np.ndarray,
    velocities: np.ndarray,
    omega: np.ndarray,
    eps1: float,
    eps2: float,
) -> float:
    """Strict Lyapunov function V_phi = V_0 + eps1*q^T v - eps2*v^T omega (v1 Pers. 5.1)."""
    q = np.asarray(q_nodal, dtype=float)
    v = np.asarray(velocities, dtype=float)
    w = np.asarray(omega, dtype=float)
    return float(v0 + eps1 * np.sum(q * v) - eps2 * np.sum(v * w))


def prospective_rho_dot(
    rho_k: float,
    d_k: float,
    d_max: float,
    c_rho: float,
    v_bar_c: float,
    lambda_rho: float,
) -> float:
    """Hukum relaksasi prospective edge bebas kecepatan (v1 Hukum kontrol 3.1, Pers. 3.2).

    drho_k/dt = max( [-c_rho]^+_{rho_k},  v_bar_c - lambda_rho * s_k )
    dengan s_k = d_max + rho_k - d_k.
    """
    s_k = d_max + rho_k - d_k
    nominal_shrink = -c_rho if rho_k > 0.0 else 0.0
    safety_brake = v_bar_c - lambda_rho * s_k
    return float(max(nominal_shrink, safety_brake))


def estimate_edge_local_constants(
    delta_d: np.ndarray,
    d_min: float,
    r_upper: float,
    c_level: float,
    n_r: int = 120,
    n_theta: int = 120,
) -> tuple[float, float, float, float]:
    """Estimasi numerik (c_bar_k, kappa_under_edge, kappa_bar_edge, M_H_edge) pada Omega_{c,k}.

    Karena W_k(e_x) simetris aksial terhadap arah delta^d_k, sapuan 2D dalam koordinat
    polar (jarak r = |delta|, sudut theta terhadap delta^d_k) mencakup seluruh Omega_{c,k} 3D!
    """
    b = np.asarray(delta_d, dtype=float).reshape(-1)
    dim = b.size
    b_norm = float(np.linalg.norm(b))
    c_bar_k, _ = edge_saddle_level(b, d_min, r_upper)
    if not (0.0 < c_level < c_bar_k):
        raise ValueError(
            f"c_level={c_level:.4g} harus berada ketat di (0, c_bar_k={c_bar_k:.4g})."
        )

    # Bangun dua vektor ortonormal (e1 sepanjang b, e2 tegak lurus b)
    e1 = b / b_norm
    trial = np.zeros(dim, dtype=float)
    trial[0 if abs(e1[0]) < 0.9 else 1] = 1.0
    e2 = trial - float(trial @ e1) * e1
    e2 /= float(np.linalg.norm(e2))

    # Di dekat e_x = 0, limit rasio W_k / ||grad W_k||^2 = 1 / (2 * lambda_eig(H_k(0)))
    h0 = edge_blf_hessian(np.zeros(dim), b, d_min, r_upper)
    eig0 = np.linalg.eigvalsh(h0)
    kappa_under_edge = float(0.5 / eig0[-1])
    kappa_bar_edge = float(0.5 / eig0[0])
    m_h_edge = float(eig0[-1])

    margin = 1e-4 * (r_upper - d_min)
    radii = np.linspace(d_min + margin, r_upper - margin, n_r)
    thetas = np.linspace(0.0, np.pi, n_theta)

    for r in radii:
        for th in thetas:
            delta = r * (np.cos(th) * e1 + np.sin(th) * e2)
            e_x = delta - b
            w_val, g_val = edge_blf_value_grad(e_x, b, d_min, r_upper)
            if w_val > c_level:
                continue
            g2 = float(g_val @ g_val)
            if g2 > 1e-14:
                ratio = w_val / g2
                if ratio < kappa_under_edge:
                    kappa_under_edge = ratio
                if ratio > kappa_bar_edge:
                    kappa_bar_edge = ratio
            h_mat = edge_blf_hessian(e_x, b, d_min, r_upper)
            l_max = float(np.linalg.eigvalsh(h_mat)[-1])
            if l_max > m_h_edge:
                m_h_edge = l_max

    return float(c_bar_k), float(kappa_under_edge), float(kappa_bar_edge), float(m_h_edge)


def estimate_graph_local_constants(
    desired_positions: np.ndarray,
    edges: Sequence[tuple[int, int]],
    d_min: float,
    d_max: float,
    c_level: float,
    trajectory_positions: np.ndarray | None = None,
) -> LocalBLFConstants:
    """Hitung konstanta Lema 4.1 pada graf spanning-tree / umum di Omega_{c,phi}.

    - Menghitung batas analitik berbasis edge-Laplacian (v1 Pers. 4.2, 4.4-4.6) dari
      sapuan seluruh Omega_{c,k} per edge.
    - Jika `trajectory_positions` diberikan (shape T x N x d), juga memastikan batas
      mencakup seluruh titik lintasan aktual.
    """
    des = np.asarray(desired_positions, dtype=float)
    n_robots = des.shape[0]
    _, l_min, l_max = spanning_tree_edge_laplacian(n_robots, edges)

    c_bars: list[float] = []
    ku_edges: list[float] = []
    kb_edges: list[float] = []
    mh_edges: list[float] = []

    for i, j in edges:
        delta_d = des[i] - des[j]
        cb_k, ku_k, kb_k, mh_k = estimate_edge_local_constants(
            delta_d, d_min, d_max, c_level, n_r=90, n_theta=90
        )
        c_bars.append(cb_k)
        ku_edges.append(ku_k)
        kb_edges.append(kb_k)
        mh_edges.append(mh_k)

    c_bar = float(min(c_bars))
    # Untuk graf pohon (E = E_t): W_t = sum W_k, dan
    #   l_min * sum ||grad W_k||^2 <= ||q||^2 <= l_max * sum ||grad W_k||^2
    # sehingga:
    #   (min ku_k / l_max) ||q||^2 <= W_t <= (max kb_k / l_min) ||q||^2
    #   ||H_phi|| <= ||E||^2 * max M_H_k = l_max * max M_H_k  (untuk pohon; umum: lambda_max(E E^T))
    from .graph import incidence_matrix

    e_inc = incidence_matrix(n_robots, edges)
    l_graph_max = float(np.linalg.eigvalsh(e_inc @ e_inc.T)[-1])

    kappa_under = float(min(ku_edges) / l_graph_max)
    kappa_bar = float(max(kb_edges) / l_min)
    m_hessian = float(l_graph_max * max(mh_edges))

    if trajectory_positions is not None:
        # Periksa juga apakah ada titik lintasan yang melebihi estimasi (seharusnya tidak untuk pohon)
        for pos in trajectory_positions:
            w_val, q_nodal, _ = graph_blf_value_grad(pos, des, edges, d_min, d_max)
            q2 = float(np.sum(q_nodal * q_nodal))
            if w_val <= c_level + 1e-9 and q2 > 1e-14:
                ratio = w_val / q2
                kappa_under = min(kappa_under, ratio)
                kappa_bar = max(kappa_bar, ratio)
                h_phi = graph_stiffness_matrix(pos, des, edges, d_min, d_max)
                m_hessian = max(m_hessian, float(np.linalg.eigvalsh(h_phi)[-1]))

    return LocalBLFConstants(
        c_level=float(c_level),
        c_bar=c_bar,
        kappa_under=kappa_under,
        kappa_bar=kappa_bar,
        m_hessian=m_hessian,
        lambda_min_let=l_min,
        lambda_max_let=l_max,
    )


def compute_strict_constants(
    alpha: float,
    beta: float,
    k_d: float,
    local: LocalBLFConstants,
    delta_v_target: float = 0.25,
) -> StrictLyapunovConstants:
    """Hitung (eps1, eps2, delta_V, c_V, gamma_phi, Omega, tau_TDADT) dari Lema 5.1-5.2 & Bab 6.1."""
    if not (0.0 < delta_v_target < 1.0):
        raise ValueError("delta_v_target harus di (0, 1).")

    m_h = local.m_hessian
    sigma1 = 1.0 + (beta * k_d) / (2.0 * m_h)

    # Syarat Lema 5.2 Pers. (5.3)
    eps2_eksp = (k_d * alpha) / (2.0 * (k_d * beta + m_h * (sigma1**2) + alpha * alpha))

    # Faktor C_V sehingga delta_V = C_V * eps2 (Lema 5.1 & Pers. 6.3)
    c_v_coeff = (beta / (2.0 * m_h * np.sqrt(local.kappa_under))) + np.sqrt(beta / k_d)
    eps2_delta = delta_v_target / c_v_coeff

    eps2 = float(min(eps2_eksp, eps2_delta))
    eps1 = float((beta / (2.0 * m_h)) * eps2)
    delta_v = float(c_v_coeff * eps2)
    c_v = float((1.0 - delta_v) * local.c_level)

    # Laju peluruhan eksponensial Lema 5.2 Pers. (5.4)
    gamma_tilde = min(
        eps1 / (2.0 * local.kappa_bar),
        0.5 * eps2 * beta,
        alpha,
    )
    gamma_phi = float(gamma_tilde / (1.0 + delta_v))

    # Faktor lonjakan switch & batas TDADT (Bab 6.1 Pers. 6.2 & Teorema 6.1 Pers. 6.4)
    omega_jump = float((1.0 + delta_v) / (1.0 - delta_v))
    tau_tdadt = float(np.log(omega_jump) / gamma_phi)

    return StrictLyapunovConstants(
        eps1=eps1,
        eps2=eps2,
        sigma1=float(sigma1),
        delta_v=delta_v,
        c_v=c_v,
        gamma_phi=gamma_phi,
        omega_jump=omega_jump,
        tau_tdadt_bound=tau_tdadt,
    )
