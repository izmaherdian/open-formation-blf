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


# ==============================================================================
# v2: Pembuktian keselamatan via ANGGARAN ENERGI (derivation-report-v2, Lema 1-2 & Teorema 1)
# ==============================================================================
# Semua fungsi di bawah ini murni analisis offline (tidak dipanggil kontroler).
# Kunci rigor: untuk |delta| = d tetap, suku pegas 1/2|e|^2 minimum saat delta sejajar delta^d,
# sehingga W_k(e) >= W_rad(d) := 1/2 (d - b)^2 + f(d^2). Maka himpunan {W_k <= c} memproyeksikan
# jarak tepat ke interval {d : W_rad(d) <= c} (masalah 1D eksak, tanpa sapuan lintasan).


def edge_radial_energy(d: float | np.ndarray, b: float, d_min: float, r_upper: float):
    """W_rad(d) = min_{|delta|=d} W_k = 1/2 (d-b)^2 + f(d^2) (v2 Lema 1)."""
    d = np.asarray(d, dtype=float)
    s = d * d
    b2 = b * b
    d2 = d_min * d_min
    r2 = r_upper * r_upper
    ku = 0.5 * d2 / (b2 * (b2 - d2))
    kl = 0.5 / (r2 - b2)
    f = ku * np.log((r2 - b2) / (r2 - s)) + kl * np.log((s / (s - d2)) * ((b2 - d2) / b2))
    return 0.5 * (d - b) ** 2 + f


def edge_dW_dR(d: float | np.ndarray, b: float, d_min: float, r_upper: float):
    """Turunan parsial dW_k/dR (= dW^rho_k/drho_k) — hanya bergantung pada d (v2 Lema 1(d)).

    dW/dR = 2 R kappa_u (b^2 - s) / ((R^2 - b^2)(R^2 - s)) - R / (R^2 - b^2)^2 * L(s),
    L(s) = ln( s (b^2 - d_min^2) / ((s - d_min^2) b^2) ).
    """
    d = np.asarray(d, dtype=float)
    s = d * d
    b2 = b * b
    d2 = d_min * d_min
    r = r_upper
    r2 = r * r
    ku = 0.5 * d2 / (b2 * (b2 - d2))
    log_l = np.log((s * (b2 - d2)) / ((s - d2) * b2))
    return 2.0 * r * ku * (b2 - s) / ((r2 - b2) * (r2 - s)) - r / (r2 - b2) ** 2 * log_l


def edge_sublevel_interval(b: float, d_min: float, r_upper: float, c: float) -> tuple[float, float]:
    """Interval jarak eksak {d : W_rad(d) <= c} = [d_lo, d_hi] (v2 Lema 1(c)).

    W_rad turun ketat di (d_min, b) dan naik ketat di (b, R) (turunan kedua suku sejalan tanda),
    jadi sublevel adalah satu interval dan ujungnya dicari dengan brentq.
    """
    from scipy.optimize import brentq

    if c <= 0.0:
        raise ValueError("c harus positif.")
    if not (d_min < b < r_upper):
        raise ValueError("Wajib d_min < b < R.")
    eps_lo = 1e-12 * (b - d_min)
    eps_hi = 1e-12 * (r_upper - b)

    def _g(d: float) -> float:
        return float(edge_radial_energy(d, b, d_min, r_upper)) - c

    d_lo = float(brentq(_g, d_min + eps_lo, b, xtol=1e-14, rtol=1e-14))
    d_hi = float(brentq(_g, b, r_upper - eps_hi, xtol=1e-14, rtol=1e-14))
    return d_lo, d_hi


@dataclass(frozen=True)
class EdgeBudgetConstants:
    """Konstanta per-edge untuk anggaran energi (v2 Lema 1)."""

    b: float
    c_level: float
    d_lo: float
    d_hi: float
    margin_lo: float  # d_lo - d_min (pada R = d_max)
    margin_hi: float  # s_bar(c) = min_R (R - d_hi(R)) atas R di [d_max, d_max + rho_max]
    m_rho: float  # sup |dW/dR| pada sublevel atas R di [d_max, d_max + rho_max]
    c_bar_k: float  # level pelana anti-tabrakan
    lambda_rho_min: float  # v_bar_c / s_bar(c)


def edge_budget_constants(
    b: float,
    d_min: float,
    d_max: float,
    c: float,
    rho_max: float = 0.0,
    n_r: int = 201,
    n_d: int = 4001,
) -> EdgeBudgetConstants:
    """Hitung (d_lo, d_hi, s_bar, M_rho, c_bar_k, lambda_rho_min) untuk satu edge (v2 Lema 1-2).

    s_bar dan M_rho diambil terburuk atas R di [d_max, d_max + rho_max] (grid n_r titik);
    M_rho memakai grid d padat pada interval sublevel tiap R.
    """
    r_grid = np.linspace(d_max, d_max + max(rho_max, 0.0), n_r if rho_max > 0.0 else 1)
    s_bar = np.inf
    m_rho = 0.0
    for r_up in r_grid:
        lo, hi = edge_sublevel_interval(b, d_min, float(r_up), c)
        s_bar = min(s_bar, float(r_up) - hi)
        ds = np.linspace(lo, hi, n_d)
        m_rho = max(m_rho, float(np.max(np.abs(edge_dW_dR(ds, b, d_min, float(r_up))))))
    d_lo, d_hi = edge_sublevel_interval(b, d_min, d_max, c)
    delta_d = np.array([b, 0.0, 0.0])
    c_bar_k, _ = edge_saddle_level(delta_d, d_min, d_max)
    v_bar_c = 2.0 * np.sqrt(c)
    return EdgeBudgetConstants(
        b=float(b),
        c_level=float(c),
        d_lo=d_lo,
        d_hi=d_hi,
        margin_lo=float(d_lo - d_min),
        margin_hi=float(s_bar),
        m_rho=float(m_rho),
        c_bar_k=float(c_bar_k),
        lambda_rho_min=float(v_bar_c / s_bar),
    )


@dataclass(frozen=True)
class EnergyEvent:
    """Satu event rekonfigurasi dengan tambahan energi Theta (v2 Lema 2(c))."""

    label: str
    theta: float


def join_admission_energy(w_eps: float, n_edges: int, v_join: float) -> float:
    """Tambahan energi join beradmisi: n * W_eps + 1/2 v_join^2 (omega_r = 0) (v2 Lema 2(c))."""
    return float(n_edges * w_eps + 0.5 * v_join * v_join)


def bridge_start_energy(
    w_start: float,
    rho0: float,
    m_rho: float,
) -> tuple[float, float]:
    """Tambahan energi mulai jembatan (W^rho_k(t_a)) dan suntikan pagar Theta_rho = M_rho * rho0."""
    return float(w_start), float(m_rho * rho0)


def energy_budget(v0_initial: float, events: Sequence[EnergyEvent]) -> tuple[float, list[float]]:
    """Anggaran kumulatif B = V_0(t_0) + sum Theta_l (v2 Teorema 1(a)); kembalikan (B, daftar kumulatif)."""
    total = float(v0_initial)
    cum = [total]
    for ev in events:
        if ev.theta < 0.0:
            raise ValueError("Theta event harus >= 0 (leave dicatat 0 karena hanya mengurangi energi).")
        total += float(ev.theta)
        cum.append(total)
    return total, cum


def drain_time(
    alpha: float,
    beta: float,
    k_d: float,
    local: LocalBLFConstants,
    fraction: float = 0.5,
    n_eps: int = 4000,
) -> tuple[float, float, float, float, float]:
    """Waktu pengurasan terbukti (v2 Remark 1): V_0(t+tau) <= Omega e^{-gamma tau} V_0(t) <= fraction V_0(t).

    eps2 dipilih meminimalkan tau = ln(Omega/fraction)/gamma pada (0, eps2_max] (syarat Lema 3 v1).
    Kembalikan (tau, eps2, delta_V, Omega, gamma).
    """
    m_h = local.m_hessian
    sigma1 = 1.0 + (beta * k_d) / (2.0 * m_h)
    eps2_max = (k_d * alpha) / (2.0 * (k_d * beta + m_h * sigma1**2 + alpha * alpha))
    best = (np.inf, 0.0, 0.0, 0.0, 0.0)
    for eps2 in np.linspace(eps2_max / n_eps, eps2_max, n_eps):
        eps1 = beta * eps2 / (2.0 * m_h)
        delta_v = eps1 / np.sqrt(local.kappa_under) + eps2 * np.sqrt(beta / k_d)
        if delta_v >= 1.0:
            continue
        gamma = min(eps1 / (2.0 * local.kappa_bar), 0.5 * eps2 * beta, alpha) / (1.0 + delta_v)
        omega = (1.0 + delta_v) / (1.0 - delta_v)
        tau = np.log(omega / fraction) / gamma
        if tau < best[0]:
            best = (float(tau), float(eps2), float(delta_v), float(omega), float(gamma))
    return best
