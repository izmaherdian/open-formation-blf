"""Plant double integrator 3D dan integrator numerik RK4/Euler (v1 Pers. 1.1)."""

from __future__ import annotations

from collections.abc import Callable

import numpy as np


def rk4_step(
    rhs: Callable[[float, np.ndarray], np.ndarray],
    t: float,
    y: np.ndarray,
    dt: float,
) -> np.ndarray:
    """Satu langkah Runge-Kutta orde-4 umum untuk vektor state `y`."""
    k1 = rhs(t, y)
    k2 = rhs(t + 0.5 * dt, y + 0.5 * dt * k1)
    k3 = rhs(t + 0.5 * dt, y + 0.5 * dt * k2)
    k4 = rhs(t + dt, y + dt * k3)
    return y + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def step_double_integrator(
    positions: np.ndarray,
    velocities: np.ndarray,
    accelerations: np.ndarray,
    dt: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Satu langkah eksak dengan masukan percepatan konstan per langkah (ZOH)."""
    pos = np.asarray(positions, dtype=float)
    vel = np.asarray(velocities, dtype=float)
    acc = np.asarray(accelerations, dtype=float)
    new_pos = pos + dt * vel + 0.5 * (dt * dt) * acc
    new_vel = vel + dt * acc
    return new_pos, new_vel
