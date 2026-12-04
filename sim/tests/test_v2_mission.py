"""Tes simulasi v2: admisi join (Lema 2(c)) dan anggaran misi V0(t) <= B < c (Teorema 1(a))."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "run"))

from _v2lib import mission_scenario, params_v2  # noqa: E402
from core.world import run_open_formation  # noqa: E402


def _short_mission():
    p = params_v2()
    sc = mission_scenario(p, duration=40.0, leave_times=(24.0, 28.0, 32.0))
    return p, run_open_formation(sc, p)


def test_admission_jump_below_theta_join():
    """Lonjakan V0 saat admisi (n = 1 edge) <= n*W_eps + 1/2 v_join^2 dan kecepatan aktual robot <= v_join."""
    p, r = _short_mission()
    admits = [ev for ev in r.budget_events if ev.kind == "join_admit"]
    assert len(admits) == 2
    theta = 1 * p.w_eps + 0.5 * p.v_join ** 2  # join di ujung zig-zag: 1 edge
    for ev in admits:
        assert ev.jump_actual <= theta
        k = int(np.searchsorted(r.t, ev.time))
        assert np.linalg.norm(r.velocities[k, ev.robot]) <= p.v_join


def test_mission_energy_stays_below_budget_and_level():
    """V0(t) <= B(t) sepanjang misi, B akhir < c, jarak edge tetap di dalam dinding, |v| <= sqrt(2B)."""
    p, r = _short_mission()
    assert np.all(r.v0 <= r.budget + 1e-12)
    assert r.budget[-1] < p.c_level
    assert np.nanmin(r.min_active_edge_dist) > p.d_min
    assert np.nanmax(r.max_active_edge_dist) < p.d_max
    assert np.all(r.max_speed <= np.sqrt(2 * r.budget) + 1e-12)
    assert all(ev.assumption_ok for ev in r.budget_events)


def _leave_worst(gate: bool):
    from core.reconfiguration import LeaveRequest
    from core.world import OpenFormationScenario
    from _v2lib import MISSION_EDGES, MISSION_TARGETS, perturb_to_energy

    p = params_v2()
    des = MISSION_TARGETS[:6].copy()
    # tim kusut terburuk yang masih memuat dua jembatan: V0(t0) = 0,9c - 2 W_eps (sama dengan run/09)
    init = perturb_to_energy(des, MISSION_EDGES, 0.9 * p.c_level - 2 * p.w_eps, p.d_min, p.d_max, seed=6)
    sc = OpenFormationScenario(
        name="lv", desired_positions=des, initial_positions=init, initial_velocities=np.zeros_like(init),
        initial_active=np.ones(6, dtype=bool), initial_edges=MISSION_EDGES, join_requests=(),
        leave_requests=(LeaveRequest(3, 0.2), LeaveRequest(1, 0.3), LeaveRequest(5, 0.4)), duration=12.0,
        dt=p.dt, d_min=p.d_min, d_max=p.d_max)
    return p, run_open_formation(sc, p, budget_gate=gate)


def test_bridge_admission_waits_when_team_is_tangled():
    """Admisi jembatan: leave saat tim kusut ditunda, lalu B < c; tanpa gerbang lonjakan jembatan > W_eps dan B > c."""
    p, r = _leave_worst(True)
    kinds = [ev.kind for ev in r.budget_events]
    assert kinds[0] == "leave_wait"
    assert kinds.count("leave_complete") == 3
    assert r.budget[-1] < p.c_level and np.all(r.v0 <= r.budget + 1e-12)
    assert all(ev.assumption_ok for ev in r.budget_events)
    _, r_bad = _leave_worst(False)
    assert r_bad.budget[-1] > p.c_level


def test_budget_gate_holds_join_that_does_not_fit():
    """Gerbang anggaran: join hanya diadmisi bila B + Theta_join < c; yang tidak muat ditahan."""
    from core.reconfiguration import JoinRequest
    from core.world import OpenFormationScenario
    from _v2lib import MISSION_EDGES, MISSION_TARGETS, perturb_to_energy

    p = params_v2()
    des = MISSION_TARGETS.copy()
    init = des.copy()
    # isi awal tinggi: hanya SATU join (Theta = 0,00325) yang muat
    init[:6] = perturb_to_energy(des[:6], MISSION_EDGES, 0.045, p.d_min, p.d_max, seed=3)
    init[6] = des[6] + [0.0, 0.0, 0.4]
    init[7] = des[7] + [0.0, 0.0, 0.4]
    sc = OpenFormationScenario(
        name="gate", desired_positions=des, initial_positions=init, initial_velocities=np.zeros_like(init),
        initial_active=np.array([True] * 6 + [False] * 2), initial_edges=MISSION_EDGES,
        join_requests=(JoinRequest(6, 0.5, 1), JoinRequest(7, 0.5, 1)), leave_requests=(), duration=15.0,
        dt=p.dt, d_min=p.d_min, d_max=p.d_max)
    r = run_open_formation(sc, p)
    admits = [ev for ev in r.budget_events if ev.kind == "join_admit"]
    held = [ev for ev in r.budget_events if ev.kind == "join_held"]
    assert len(admits) == 1 and len(held) == 1
    assert r.budget[-1] < p.c_level and np.all(r.v0 <= r.budget + 1e-12)
