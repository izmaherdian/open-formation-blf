"""Pemuat parameter YAML dan konstanta turunan (v1 Bab 1-3)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml


@dataclass(frozen=True)
class OMRSParams:
    """Kumpulan parameter nominal simulasi dari `config/omrs.yaml`."""

    # Geometri & batasan keselamatan (Def. 1.1)
    d_min: float
    d_max: float
    dimension: int

    # Kontroler filter pasif bebas kecepatan (Hukum kontrol 2.1, Pers. 2.3-2.5)
    alpha: float
    beta: float
    k_d: float

    # Rekonfigurasi & pagar elastis bebas kecepatan (Hukum kontrol 3.1, Pers. 3.1-3.2)
    c_level: float
    c_rho: float
    lambda_rho: float
    eps_rho: float
    min_switch_dwell_time: float
    non_edge_collision: bool
    asymmetric_join_staging: bool

    # Target analisis Lyapunov ketat (Bab 5-6)
    delta_v_target: float

    # Parameter desain v2 (Asumsi A4-A5)
    b_chain: float
    b_bridge_fence: float
    admission: bool
    w_eps: float
    v_join: float
    bridge_target_mode: str
    staging_speed: float
    budget_gate: bool
    parallel_joins: bool

    # Parameter pembanding KTH asli (verifikasi & Fase 3)
    kth_k1: float
    kth_k2: float
    kth_k3: float
    kth_c_rho: float
    kth_lambda_rho: float
    kth_eps_rho: float

    # Pengaturan integrator
    dt: float
    integrator: str

    @property
    def v_bar_c(self) -> float:
        """Batas laju jarak desain v_bar_c = 2*sqrt(c) (v1 Pers. 3.1)."""
        return float(2.0 * np.sqrt(self.c_level))

    def min_lambda_rho(self, max_desired_edge_length: float) -> float:
        """Syarat minimum lambda_rho > v_bar_c / (d_max - max|delta^d|) (Hukum 3.1)."""
        gap = self.d_max - max_desired_edge_length
        if gap <= 0.0:
            raise ValueError(
                f"Panjang target edge ({max_desired_edge_length:.4f}) harus < d_max ({self.d_max:.4f})."
            )
        return self.v_bar_c / gap


def _nom(section: dict[str, Any], key: str) -> Any:
    """Ambil nilai `nominal` sambil memastikan skema nominal/source/status lengkap."""
    entry = section[key]
    for req in ("nominal", "source", "status"):
        if req not in entry:
            raise KeyError(f"Parameter '{key}' wajib memiliki field '{req}'.")
    return entry["nominal"]


def default_config_path() -> Path:
    """Kembalikan lokasi standar `sim/config/omrs.yaml`."""
    return Path(__file__).resolve().parents[1] / "config" / "omrs.yaml"


def load_params(path: str | Path | None = None) -> OMRSParams:
    """Muat `OMRSParams` dari berkas YAML konfigurasi."""
    cfg_path = default_config_path() if path is None else Path(path)
    with cfg_path.open("r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)

    g = raw["geometry"]
    c = raw["controller"]
    r = raw["reconfiguration"]
    ly = raw["lyapunov"]
    v2 = raw["v2_design"]
    kth = raw["kth_baseline"]
    s = raw["sim"]

    return OMRSParams(
        d_min=float(_nom(g, "d_min")),
        d_max=float(_nom(g, "d_max")),
        dimension=int(_nom(g, "dimension")),
        alpha=float(_nom(c, "alpha")),
        beta=float(_nom(c, "beta")),
        k_d=float(_nom(c, "k_d")),
        c_level=float(_nom(r, "c_level")),
        c_rho=float(_nom(r, "c_rho")),
        lambda_rho=float(_nom(r, "lambda_rho")),
        eps_rho=float(_nom(r, "eps_rho")),
        min_switch_dwell_time=float(_nom(r, "min_switch_dwell_time")),
        non_edge_collision=bool(_nom(r, "non_edge_collision")),
        asymmetric_join_staging=bool(_nom(r, "asymmetric_join_staging")),
        delta_v_target=float(_nom(ly, "delta_v_target")),
        b_chain=float(_nom(v2, "b_chain")),
        b_bridge_fence=float(_nom(v2, "b_bridge_fence")),
        admission=bool(_nom(v2, "admission")),
        w_eps=float(_nom(v2, "w_eps")),
        v_join=float(_nom(v2, "v_join")),
        bridge_target_mode=str(_nom(v2, "bridge_target_mode")),
        staging_speed=float(_nom(v2, "staging_speed")),
        budget_gate=bool(_nom(v2, "budget_gate")),
        parallel_joins=bool(_nom(v2, "parallel_joins")),
        kth_k1=float(_nom(kth, "k1")),
        kth_k2=float(_nom(kth, "k2")),
        kth_k3=float(_nom(kth, "k3")),
        kth_c_rho=float(_nom(kth, "c_rho")),
        kth_lambda_rho=float(_nom(kth, "lambda_rho")),
        kth_eps_rho=float(_nom(kth, "eps_rho")),
        dt=float(_nom(s, "dt")),
        integrator=str(_nom(s, "integrator")),
    )
