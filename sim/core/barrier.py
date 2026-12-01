"""Weighted Recentered BLF per edge dan graf (v1 Bab 2.2 & Lema 4.1).

Catatan penting:
- Kontroler bebas kecepatan (Hukum kontrol 2.1) HANYA memanggil `edge_blf_value_grad`
  (nilai & gradien BLF).
- `edge_blf_hessian` dan `graph_stiffness_matrix` HANYA digunakan untuk analisis offline
  konstanta Lema 4.1 dan Lema 5.2, BUKAN di dalam hukum kontrol.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
from scipy.optimize import brentq


def _validate_edge_params(
    delta_d: np.ndarray, d_min: float, r_upper: float
) -> tuple[np.ndarray, float, float, float]:
    """Validasi geometri edge dan kembalikan (delta_d, b2, d2, r2)."""
    b = np.asarray(delta_d, dtype=float).reshape(-1)
    if d_min <= 0.0:
        raise ValueError("d_min harus positif.")
    if r_upper <= d_min:
        raise ValueError("Batas atas R harus lebih besar dari d_min.")
    b2 = float(b @ b)
    d2 = d_min * d_min
    r2 = r_upper * r_upper
    if not (d2 < b2 < r2):
        raise ValueError(
            f"Panjang target |delta^d|={np.sqrt(b2):.6g} harus berada ketat di ({d_min}, {r_upper})."
        )
    return b, b2, d2, r2


def _kappas(b2: float, d2: float, r2: float) -> tuple[float, float]:
    """Bobot penyeimbang kappa_u dan kappa_l (v1 Definisi 2.1)."""
    kappa_u = 0.5 * d2 / (b2 * (b2 - d2))
    kappa_l = 0.5 / (r2 - b2)
    return kappa_u, kappa_l


def edge_radial_coeff(
    s: float, b2: float, d_min: float, r_upper: float
) -> tuple[float, float]:
    """Hitung koefisien radial c_k(s, R) dan turunannya dc_k/ds (v1 Pers. 2.1-2.2)."""
    d2 = d_min * d_min
    r2 = r_upper * r_upper
    if not (d2 < s < r2):
        raise FloatingPointError(
            f"Pelanggaran domain BLF: |delta|={np.sqrt(max(s, 0.0)):.6g} di luar ({d_min:.4g}, {r_upper:.4g})."
        )
    ku, kl = _kappas(b2, d2, r2)
    c_k = 2.0 * ku / (r2 - s) - 2.0 * kl * d2 / (s * (s - d2))
    dc_ds = (
        2.0 * ku / ((r2 - s) ** 2)
        + 2.0 * kl * d2 * (2.0 * s - d2) / ((s**2) * ((s - d2) ** 2))
    )
    return float(c_k), float(dc_ds)


def edge_blf_value_grad(
    e_x: np.ndarray,
    delta_d: np.ndarray,
    d_min: float,
    r_upper: float,
) -> tuple[float, np.ndarray]:
    """Hitung nilai W_k dan gradien nabla W_k (v1 Definisi 2.1 & Pers. 2.1).

    Dipakai langsung di hukum kontrol bebas kecepatan (tanpa Hessian).
    """
    e = np.asarray(e_x, dtype=float).reshape(-1)
    b, b2, d2, r2 = _validate_edge_params(delta_d, d_min, r_upper)
    delta = e + b
    s = float(delta @ delta)
    if not (d2 < s < r2):
        raise FloatingPointError(
            f"Pelanggaran domain BLF: |delta|={np.sqrt(max(s, 0.0)):.6g} di luar ({d_min:.4g}, {r_upper:.4g})."
        )

    ku, kl = _kappas(b2, d2, r2)
    # Bentuk logaritma terstabilkan: identik dengan Definisi 2.1 v1
    term_upper = np.log((r2 - b2) / (r2 - s))
    term_lower = np.log((s / (s - d2)) * ((b2 - d2) / b2))
    value = 0.5 * float(e @ e) + ku * term_upper + kl * term_lower

    c_k = 2.0 * ku / (r2 - s) - 2.0 * kl * d2 / (s * (s - d2))
    grad = e + c_k * delta
    return float(value), grad


def edge_blf_hessian(
    e_x: np.ndarray,
    delta_d: np.ndarray,
    d_min: float,
    r_upper: float,
) -> np.ndarray:
    """Hitung Hessian H_k = nabla^2 W_k (v1 Pers. 2.2) — HANYA untuk analisis offline."""
    e = np.asarray(e_x, dtype=float).reshape(-1)
    b, b2, d2, r2 = _validate_edge_params(delta_d, d_min, r_upper)
    delta = e + b
    s = float(delta @ delta)
    c_k, dc_ds = edge_radial_coeff(s, b2, d_min, r_upper)
    return (1.0 + c_k) * np.eye(e.size) + 2.0 * dc_ds * np.outer(delta, delta)


def edge_saddle_level(
    delta_d: np.ndarray,
    d_min: float,
    r_upper: float,
) -> tuple[float, np.ndarray]:
    """Cari titik pelana anti-tabrakan e*_k dan level energinya c_bar_k (v1 Bab 4.2).

    Pada garis berlawanan arah delta = -eta * (b / |b|), syarat nabla W_k = 0
    menjadi g(eta) = eta * (1 + c_k(eta^2, R)) + |b| = 0 untuk eta di (d_min, |b|).
    """
    b, b2, _, _ = _validate_edge_params(delta_d, d_min, r_upper)
    b_norm = float(np.sqrt(b2))
    b_hat = b / b_norm

    def _radial_zero(eta: float) -> float:
        c_k, _ = edge_radial_coeff(eta * eta, b2, d_min, r_upper)
        return eta * (1.0 + c_k) + b_norm

    # Batas ketat di dalam (d_min, b_norm): g(d_min^+) -> -inf, g(b_norm) = 2*b_norm > 0
    eps = 1e-9 * (b_norm - d_min)
    eta_star = float(brentq(_radial_zero, d_min + eps, b_norm, xtol=1e-13, rtol=1e-13))
    delta_star = -eta_star * b_hat
    e_star = delta_star - b
    c_bar_k, _ = edge_blf_value_grad(e_star, b, d_min, r_upper)
    return float(c_bar_k), e_star


def graph_blf_value_grad(
    positions: np.ndarray,
    desired_positions: np.ndarray,
    edges: Sequence[tuple[int, int]],
    d_min: float,
    d_max: float,
    edge_rho: dict[tuple[int, int], float] | None = None,
) -> tuple[float, np.ndarray, np.ndarray]:
    """Hitung total BLF W_bar, gaya nodal q_phi, dan vektor gradien per-edge nabla W.

    Konvensi tanda (selaras v1 Bab 1.2 & 4.1):
    Untuk edge k = (i, j), delta_k = x_i - x_j, delta^d_k = x^d_i - x^d_j,
    e_{xk} = delta_k - delta^d_k, sehingga:
      q_i += +nabla W_k,   q_j += -nabla W_k.
    """
    pos = np.asarray(positions, dtype=float)
    des = np.asarray(desired_positions, dtype=float)
    n_robots, dim = pos.shape
    rho_map = {} if edge_rho is None else edge_rho

    total_w = 0.0
    q_nodal = np.zeros((n_robots, dim), dtype=float)
    edge_grads = np.zeros((len(edges), dim), dtype=float)

    for idx, edge in enumerate(edges):
        i, j = edge
        rho_k = float(rho_map.get(edge, rho_map.get((j, i), 0.0)))
        r_upper = d_max + max(rho_k, 0.0)
        delta_d = des[i] - des[j]
        e_x = (pos[i] - pos[j]) - delta_d
        w_k, grad_k = edge_blf_value_grad(e_x, delta_d, d_min, r_upper)
        total_w += w_k
        edge_grads[idx] = grad_k
        q_nodal[i] += grad_k
        q_nodal[j] -= grad_k

    return float(total_w), q_nodal, edge_grads


def graph_stiffness_matrix(
    positions: np.ndarray,
    desired_positions: np.ndarray,
    edges: Sequence[tuple[int, int]],
    d_min: float,
    d_max: float,
    edge_rho: dict[tuple[int, int], float] | None = None,
) -> np.ndarray:
    """Bangun matriks kekakuan lokal H_phi = (E kron I_d) blkdiag(H_k) (E^T kron I_d) (v1 Pers. 4.6).

    HANYA dipakai di analisis Lema 4.1 & 5.2 (bukan di kontroler).
    """
    pos = np.asarray(positions, dtype=float)
    des = np.asarray(desired_positions, dtype=float)
    n_robots, dim = pos.shape
    rho_map = {} if edge_rho is None else edge_rho

    h_mat = np.zeros((n_robots * dim, n_robots * dim), dtype=float)
    for edge in edges:
        i, j = edge
        rho_k = float(rho_map.get(edge, rho_map.get((j, i), 0.0)))
        r_upper = d_max + max(rho_k, 0.0)
        delta_d = des[i] - des[j]
        e_x = (pos[i] - pos[j]) - delta_d
        h_k = edge_blf_hessian(e_x, delta_d, d_min, r_upper)

        si = slice(i * dim, (i + 1) * dim)
        sj = slice(j * dim, (j + 1) * dim)
        h_mat[si, si] += h_k
        h_mat[sj, sj] += h_k
        h_mat[si, sj] -= h_k
        h_mat[sj, si] -= h_k

    return h_mat
