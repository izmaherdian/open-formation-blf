"""Tes otomatis tim terbuka: join (Bab 3.2 & Pers. 6.1-6.2), leave make-before-break (Akibat 6.1), dan 7 robot 3D."""

from __future__ import annotations

import inspect

import numpy as np

from core.params import load_params


def _legacy_params():
    """Parameter desain v1 (c=1,5, tanpa admisi, jembatan proyeksi) untuk tes perilaku lama."""
    from dataclasses import replace

    return replace(load_params(), c_level=1.5, admission=False, bridge_target_mode="projected",
                   budget_gate=False, parallel_joins=False, min_switch_dwell_time=1.0,
                   alpha=17.4, beta=9.0, k_d=3.5)  # gain sebelum retune anti-overshoot

from core.reconfiguration import JoinRequest, LeaveRequest, VelocityFreeFormationManager
from core.world import OpenFormationScenario, run_open_formation


def _kth_3d_arrays():
    """Geometri 7 robot 3D KTH (verified dari sim/baselines/sekercioglu/src/constrained_omrs/scenario.py)."""
    desired = np.array(
        [
            [-1.70, -0.55, 1.80],
            [-0.90, 0.30, 2.35],
            [0.00, -0.35, 2.90],
            [0.90, 0.35, 2.25],
            [1.70, -0.50, 2.75],
            [1.95, 0.65, 3.15],
            [-1.95, 0.60, 2.75],
        ],
        dtype=float,
    )
    initial = np.array(
        [
            [-1.54156745, -0.25541417, 1.90457660],
            [-1.03694183, 0.23508372, 2.07695423],
            [-0.05068610, -0.10427534, 3.15892346],
            [0.66403073, 0.03840550, 2.38852536],
            [1.96516465, -0.66379969, 2.52102038],
            [0.40, -2.75, 0.16],
            [-0.40, -2.75, 0.16],
        ],
        dtype=float,
    )
    target_after_leave_2 = desired.copy()
    target_after_leave_2[0] = [-1.35, -0.45, 1.90]
    target_after_leave_2[1] = [-0.65, 0.25, 2.35]
    target_after_leave_2[3] = [0.65, 0.30, 2.30]
    target_after_leave_2[4] = [1.35, -0.45, 2.75]
    target_after_leave_2[5] = [1.60, 0.55, 3.10]
    target_after_leave_2[6] = [-1.60, 0.50, 2.70]
    return desired, initial, target_after_leave_2


def test_formation_manager_is_velocity_free() -> None:
    """Seluruh metode publik VelocityFreeFormationManager tidak boleh menerima kecepatan v."""
    for name, fn in inspect.getmembers(VelocityFreeFormationManager, predicate=inspect.isfunction):
        if name.startswith("_"):
            continue
        params = set(inspect.signature(fn).parameters.keys())
        assert "velocities" not in params
        assert "vel" not in params
        assert "d_dot" not in params


def test_single_join_filter_init_continuity_and_safety() -> None:
    """Uji join 5 -> 6 robot (teori murni v1): omega_r(t_a)=0, kontinuitas v & omega, 0 pelanggaran."""
    p = _legacy_params()
    desired, initial, _ = _kth_3d_arrays()
    # Ambil 6 robot pertama; letakkan robot 5 pada jarak > d_max dari tetangga (3, 4)
    des6 = desired[:6].copy()
    init6 = initial[:6].copy()
    init6[5] = np.array([2.55, 1.65, 3.65])  # ~2.2 m dari robot 3 & 4

    scen = OpenFormationScenario(
        name="test_single_join",
        desired_positions=des6,
        initial_positions=init6,
        initial_velocities=np.zeros_like(init6),
        initial_active=np.array([True, True, True, True, True, False]),
        initial_edges=((0, 1), (1, 2), (2, 3), (3, 4)),
        join_requests=(JoinRequest(robot=5, time=6.0, num_edges=2),),
        leave_requests=(),
        duration=22.0,
        dt=p.dt,
        d_min=p.d_min,
        d_max=p.d_max,
    )
    res = run_open_formation(scen, p, non_edge_collision=False, asymmetric_join_staging=False)

    kinds = [a.kind for a in res.switch_audits]
    assert "join_start" in kinds
    assert "join_activate" in kinds

    j_start = next(a for a in res.switch_audits if a.kind == "join_start")
    assert j_start.omega_new_robot_norm < 1e-13
    assert j_start.max_v_jump_surviving < 1e-13
    assert j_start.max_omega_jump_surviving < 1e-13

    assert bool(np.all(res.connected_history))
    assert float(np.min(res.min_active_edge_dist)) > p.d_min
    assert float(np.max(res.max_active_edge_dist)) < p.d_max
    assert bool(np.all(res.active_mask[-1]))
    assert res.formation_error[-1] < 0.05


def test_single_leave_make_before_break_and_corollary_6_1() -> None:
    """Uji leave robot 2 (articulation vertex): jembatan (1,3), graf selalu terhubung, Akibat 6.1."""
    p = _legacy_params()
    desired, initial, _ = _kth_3d_arrays()
    des5 = desired[:5].copy()
    init5 = initial[:5].copy()

    # Tanpa target_desired_positions -> minimal rigid translation -> semua edge bertahan tidak berubah!
    scen = OpenFormationScenario(
        name="test_single_leave",
        desired_positions=des5,
        initial_positions=init5,
        initial_velocities=np.zeros_like(init5),
        initial_active=np.array([True, True, True, True, True]),
        initial_edges=((0, 1), (1, 2), (2, 3), (3, 4)),
        join_requests=(),
        leave_requests=(LeaveRequest(robot=2, time=7.0, target_desired_positions=None),),
        duration=26.0,
        dt=p.dt,
        d_min=p.d_min,
        d_max=p.d_max,
    )
    res = run_open_formation(scen, p, non_edge_collision=False, asymmetric_join_staging=False)

    kinds = [a.kind for a in res.switch_audits]
    assert kinds == ["bridge_start", "leave_complete"]

    lv = res.switch_audits[-1]
    assert (1, 3) in lv.edges_added
    assert (1, 2) in lv.edges_removed and (2, 3) in lv.edges_removed
    assert lv.connected_after
    # Akibat 6.1: saat leave tanpa perubahan target edge bertahan, V_0 tidak naik (V_0^+ <= V_0^-)
    assert lv.v0_after <= lv.v0_before + 1e-9

    assert bool(np.all(res.connected_history))
    assert float(np.min(res.min_active_edge_dist)) > p.d_min
    assert float(np.max(res.max_active_edge_dist)) < p.d_max
    assert not res.active_mask[-1, 2]
    assert res.formation_error[-1] < 0.05


def test_full_7_robot_3d_open_team_safety() -> None:
    """Skenario penuh 7 robot 3D (2 join + 3 make-before-break leave): 0 pelanggaran & selalu terhubung."""
    p = _legacy_params()
    desired, initial, target_after_leave_2 = _kth_3d_arrays()

    scen = OpenFormationScenario(
        name="test_7_robot_3d",
        desired_positions=desired,
        initial_positions=initial,
        initial_velocities=np.zeros_like(initial),
        initial_active=np.array([True, True, True, True, True, False, False]),
        initial_edges=((0, 1), (1, 2), (2, 3), (3, 4)),
        join_requests=(
            JoinRequest(robot=5, time=8.0, num_edges=2),
            JoinRequest(robot=6, time=25.0, num_edges=2),
        ),
        leave_requests=(
            LeaveRequest(robot=2, time=51.0, target_desired_positions=target_after_leave_2),
            LeaveRequest(robot=1, time=73.0),
            LeaveRequest(robot=3, time=95.0),
        ),
        duration=123.0,
        dt=p.dt,
        d_min=p.d_min,
        d_max=p.d_max,
    )
    res = run_open_formation(scen, p, non_edge_collision=False, asymmetric_join_staging=False)

    assert bool(np.all(res.connected_history))
    assert float(np.min(res.min_active_edge_dist)) > p.d_min
    assert float(np.max(res.max_active_edge_dist)) < p.d_max
    # Pastikan 2 join dan 3 leave semuanya tuntas
    joined = [a.robot for a in res.switch_audits if a.kind == "join_activate"]
    left = [a.robot for a in res.switch_audits if a.kind == "leave_complete"]
    assert joined == [5, 6]
    assert left == [2, 1, 3]
    assert res.formation_error[-1] < 0.05
