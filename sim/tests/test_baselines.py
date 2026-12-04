"""Tes kesetiaan adapter KTH (< 1e-9 m) & regresi perbandingan point_mass serta 6-DoF quadrotor."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SIM_ROOT = Path(__file__).resolve().parents[1]
RUN_ROOT = SIM_ROOT / "run"
KTH_SRC = SIM_ROOT / "baselines" / "sekercioglu" / "src"
for _p in (str(SIM_ROOT), str(RUN_ROOT), str(KTH_SRC)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from constrained_omrs import (  # noqa: E402
    ControllerConfig,
    SmoothBacksteppingController,
    default_open_formation_scenario,
    simulate as kth_simulate,
)
from baseline_sekercioglu_adapter import (  # noqa: E402
    run_kth_baseline,
    run_ours_on_quadrotor,
)
from core.params import load_params


def _legacy_params():
    """Parameter desain v1 (c=1,5, tanpa admisi, jembatan proyeksi) untuk tes perilaku lama."""
    from dataclasses import replace

    return replace(load_params(), c_level=1.5, admission=False, bridge_target_mode="projected",
                   budget_gate=False, parallel_joins=False, min_switch_dwell_time=1.0,
                   alpha=17.4, beta=9.0, k_d=3.5)  # gain sebelum retune anti-overshoot
  # noqa: E402
from core.world import run_open_formation  # noqa: E402


def _build_7r(p, duration: float = 123.0):
    from core.reconfiguration import JoinRequest, LeaveRequest
    from core.world import OpenFormationScenario

    scen_kth = default_open_formation_scenario(3)
    target_after_leave_2 = scen_kth.leave_requests[0].target_desired_positions
    pads = scen_kth.charging_area.pad_positions if scen_kth.charging_area else None
    return OpenFormationScenario(
        name="test_7r_baseline",
        desired_positions=scen_kth.desired_positions.copy(),
        initial_positions=scen_kth.initial_positions.copy(),
        initial_velocities=scen_kth.initial_velocities.copy(),
        initial_active=scen_kth.initial_active.copy(),
        initial_edges=tuple(scen_kth.initial_edges),
        join_requests=(
            JoinRequest(robot=5, time=8.0, num_edges=2),
            JoinRequest(robot=6, time=25.0, num_edges=2),
        ),
        leave_requests=(
            LeaveRequest(robot=2, time=51.0, target_desired_positions=target_after_leave_2),
            LeaveRequest(robot=1, time=73.0),
            LeaveRequest(robot=3, time=95.0),
        ),
        duration=duration,
        dt=p.dt,
        d_min=p.d_min,
        d_max=p.d_max,
        return_pads=pads,
    )


def test_kth_adapter_exact_fidelity() -> None:
    """Lintasan lewat adapter KTH harus identik < 1e-9 m dengan simulate() asli submodule KTH."""
    # Uji 30 s pertama agar cepat namun mencakup fase awal + join robot 5
    scen_direct = default_open_formation_scenario(3)
    from dataclasses import replace

    scen_short = replace(scen_direct, duration=30.0)
    ctrl_direct = SmoothBacksteppingController(
        scen_short.num_robots,
        scen_short.dimension,
        scen_short.collision_distance,
        scen_short.sensing_distance,
        ControllerConfig(),
    )
    direct_res = kth_simulate(scen_short, ctrl_direct, dynamics="point_mass")
    adapter_metrics, _ = run_kth_baseline(dynamics="point_mass", duration_override=30.0)

    max_pos_diff = float(np.max(np.abs(direct_res.positions - adapter_metrics.positions)))
    max_vel_diff = float(np.max(np.abs(direct_res.velocities - adapter_metrics.velocities)))
    assert max_pos_diff < 1e-9
    assert max_vel_diff < 1e-9


def test_ours_6dof_quadrotor_rotor_safety_and_completion() -> None:
    """Kontroler posisi-saja v1 pada dinamika 6-DoF quadrotor + aktuator rotor milik KTH tetap 100% aman.

    Skala potensial BLF kp_scale=0.35 (setara kelunakan pegas KTH k1*k3~0.375) agar percepatan
    sesuai batas tilt 35 deg & motor lag 45 ms — tetap 100% teori murni v1 (tanpa v_i, v_j,
    tanpa Hessian, tanpa CollisionBarrier, dan tanpa service controller khusus).
    """
    p = _legacy_params()
    scen = _build_7r(p, duration=123.0)
    res_q = run_ours_on_quadrotor(
        scen,
        p,
        dynamics="quadrotor_rotor",
        non_edge_collision=False,
        asymmetric_join_staging=False,
        kp_scale=0.50,
    )

    assert res_q.connected_all_time
    assert float(np.min(res_q.min_active_edge_dist)) > p.d_min
    assert float(np.max(res_q.max_active_edge_dist)) < p.d_max
    assert res_q.join_completed == [5, 6]
    assert res_q.leave_completed == [2, 1, 3]
    assert res_q.formation_error[-1] < 0.08
    # Pastikan kontroler tetap bebas kecepatan & bebas Hessian
    assert not res_q.uses_velocity_sensor
    assert not res_q.uses_online_hessian
