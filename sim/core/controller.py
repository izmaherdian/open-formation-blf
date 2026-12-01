"""Kontroler formasi BLF bebas kecepatan dengan 1 filter pasif orde-1 (v1 Bab 2.3).

Hukum kontrol 2.1 (Pers. 2.3-2.5):
    dtheta_i/dt = -alpha * (theta_i + beta * x_i),   theta_i(t_0) = -beta * x_i(t_0)
    omega_i     = theta_i + beta * x_i
    u_i         = -q_i - k_d * omega_i

Perhatikan: tidak ada satu pun metode kontrol di berkas ini yang menerima kecepatan `v`
atau menghitung Hessian `H_k`!
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from .barrier import graph_blf_value_grad


def passive_filter_rhs(
    positions: np.ndarray,
    theta: np.ndarray,
    alpha: float,
    beta: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Hitung keluaran filter omega_i dan turunan dtheta_i/dt (v1 Pers. 2.3-2.4)."""
    pos = np.asarray(positions, dtype=float)
    th = np.asarray(theta, dtype=float)
    omega = th + beta * pos
    theta_dot = -alpha * omega
    return omega, theta_dot


@dataclass(frozen=True)
class PassiveVelocityFreeController:
    """Kontroler posisi-saja berbasis BLF + 1 filter pasif orde-1 (v1 Hukum kontrol 2.1)."""

    alpha: float
    beta: float
    k_d: float
    d_min: float
    d_max: float

    def __post_init__(self) -> None:
        if self.alpha <= 0.0 or self.beta <= 0.0 or self.k_d < 0.0:
            raise ValueError("alpha > 0, beta > 0, dan k_d >= 0 wajib dipenuhi.")
        if self.d_min <= 0.0 or self.d_max <= self.d_min:
            raise ValueError("0 < d_min < d_max wajib dipenuhi.")

    def init_filter_state(self, positions: np.ndarray) -> np.ndarray:
        """Inisialisasi theta_i(t_0) = -beta * x_i(t_0) agar omega_i(t_0) = 0 (v1 Pers. 2.3 & Bab 3.2)."""
        return -self.beta * np.asarray(positions, dtype=float)

    def init_robot_filter(self, robot_position: np.ndarray) -> np.ndarray:
        """Inisialisasi filter satu robot pendatang r saat join agar omega_r(t_a) = 0."""
        return -self.beta * np.asarray(robot_position, dtype=float)

    def compute(
        self,
        positions: np.ndarray,
        theta: np.ndarray,
        desired_positions: np.ndarray,
        edges: Sequence[tuple[int, int]],
        edge_rho: dict[tuple[int, int], float] | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
        """Hitung perintah percepatan u_i hanya dari posisi dan state filter theta_i.

        Mengembalikan:
          (u, theta_dot, omega, q_nodal, total_W)
        """
        omega, theta_dot = passive_filter_rhs(positions, theta, self.alpha, self.beta)
        total_w, q_nodal, _ = graph_blf_value_grad(
            positions=positions,
            desired_positions=desired_positions,
            edges=edges,
            d_min=self.d_min,
            d_max=self.d_max,
            edge_rho=edge_rho,
        )
        # Pers. (2.5): u_i = -q_i - k_d * omega_i
        u = -q_nodal - self.k_d * omega
        return u, theta_dot, omega, q_nodal, total_w
