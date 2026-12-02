"""Adapter read-only ke submodule KTH (sim/baselines/sekercioglu) & runner 6-DoF quadrotor bersama.

PENTING:
- Submodule `sim/baselines/sekercioglu` TIDAK PERNAH dimodifikasi.
- Adapter ini memanggil `simulate()` asli KTH secara langsung (diuji kesetiaannya < 1e-9 m
  di `tests/test_baselines.py`) dan menggunakan ulang model 6-DoF `quadrotor.py` milik KTH
  untuk memvalidasi kontroler bebas kecepatan v1 secara adil (apple-to-apple).
"""

from __future__ import annotations

import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Literal

import numpy as np

SIM_ROOT = Path(__file__).resolve().parents[1]
KTH_SRC = SIM_ROOT / "baselines" / "sekercioglu" / "src"
for _p in (str(SIM_ROOT), str(KTH_SRC)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

# Impor read-only dari kode asli KTH (commit cb87f91)
from constrained_omrs import (  # noqa: E402
    ControllerConfig,
    GeometricQuadrotorController,
    QuadrotorConfig,
    QuadrotorRotorActuator,
    Scenario,
    SmoothBacksteppingController,
    default_open_formation_scenario,
    simulate as kth_simulate,
)
from constrained_omrs.graph import Edge as KthEdge, is_connected as kth_is_connected  # noqa: E402
from constrained_omrs.quadrotor import exp_so3, project_so3  # noqa: E402
from constrained_omrs.reconfiguration import FormationManager as KthFormationManager  # noqa: E402

from core.controller import PassiveVelocityFreeController, passive_filter_rhs  # noqa: E402
from core.graph import Edge  # noqa: E402
from core.lyapunov import mechanical_energy  # noqa: E402
from core.params import OMRSParams  # noqa: E402
from core.reconfiguration import VelocityFreeFormationManager  # noqa: E402
from core.world import (  # noqa: E402
    OpenFormationScenario,
    SwitchAudit,
    _departed_return_accel,
    evaluate_interactions,
)


@dataclass
class UnifiedComparisonMetrics:
    """Metrik terstandar untuk membandingkan metode kita (v1) vs KTH asli (v0)."""

    label: str
    dynamics: str
    t: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray
    controls: np.ndarray
    active_mask: np.ndarray
    staging_mask: np.ndarray
    established_edges_history: list[tuple[Edge, ...]]
    prospective_edges_history: list[dict[Edge, tuple[float, str]]]
    formation_error: np.ndarray
    min_active_edge_dist: np.ndarray
    max_active_edge_dist: np.ndarray
    min_all_controlled_dist: np.ndarray
    connected_all_time: bool
    join_completed: list[int]
    leave_completed: list[int]
    max_control_norm: float
    avg_ctrl_step_ms: float
    uses_velocity_sensor: bool
    uses_neighbor_velocity_comm: bool
    uses_online_hessian: bool
    uses_d_dot_in_manager: bool
    max_attitude_error_deg: float = 0.0
    rotor_saturation_fraction: float = 0.0


def build_kth_3d_scenario(
    initial_positions_override: np.ndarray | None = None,
    duration_override: float | None = None,
) -> Scenario:
    """Ambil skenario 7 robot 3D asli KTH (dengan opsi override posisi awal / durasi)."""
    scen = default_open_formation_scenario(3)
    kwargs = {}
    if initial_positions_override is not None:
        kwargs["initial_positions"] = np.asarray(initial_positions_override, dtype=float).copy()
    if duration_override is not None:
        kwargs["duration"] = float(duration_override)
    return replace(scen, **kwargs) if kwargs else scen


def run_kth_baseline(
    dynamics: Literal["point_mass", "quadrotor", "quadrotor_rotor"] = "point_mass",
    initial_positions_override: np.ndarray | None = None,
    duration_override: float | None = None,
) -> tuple[UnifiedComparisonMetrics, object]:
    """Jalankan kode asli KTH melalui submodule read-only tanpa modifikasi apa pun."""
    scen = build_kth_3d_scenario(initial_positions_override, duration_override)
    ctrl = SmoothBacksteppingController(
        scen.num_robots,
        scen.dimension,
        scen.collision_distance,
        scen.sensing_distance,
        ControllerConfig(),
    )
    # Ukur waktu eksekusi murni SmoothBacksteppingController.control secara non-invasif
    orig_control = ctrl.control
    ctrl_time = [0.0]
    ctrl_calls = [0]

    def _timed_control(*args, **kwargs):
        t0 = time.perf_counter()
        out = orig_control(*args, **kwargs)
        ctrl_time[0] += time.perf_counter() - t0
        ctrl_calls[0] += 1
        return out

    ctrl.control = _timed_control  # type: ignore[method-assign]
    kth_res = kth_simulate(scen, ctrl, dynamics=dynamics)

    n_steps = len(kth_res.time)
    min_act = np.full(n_steps, np.inf)
    max_act = np.zeros(n_steps)
    min_all = np.full(n_steps, np.inf)
    conn_all = True

    est_hist: list[tuple[Edge, ...]] = []
    prosp_hist: list[dict[Edge, tuple[float, str]]] = []
    for k in range(n_steps):
        edges = tuple(sorted((int(i), int(j)) for i, j in kth_res.edge_history[k]))
        est_hist.append(edges)
        prosp_hist.append({(int(i), int(j)): (float(r), "join") for (i, j), r in kth_res.prospective_history[k].items()})

        pos = kth_res.positions[k]
        for i, j in edges:
            d = float(np.linalg.norm(pos[i] - pos[j]))
            min_act[k] = min(min_act[k], d)
            max_act[k] = max(max_act[k], d)

        ctrl_ids = np.flatnonzero(kth_res.controlled[k]).tolist()
        for ia, i in enumerate(ctrl_ids):
            for j in ctrl_ids[ia + 1 :]:
                min_all[k] = min(min_all[k], float(np.linalg.norm(pos[i] - pos[j])))

        act_ids = set(np.flatnonzero(kth_res.active[k]).tolist())
        if not kth_is_connected(act_ids, list(edges)):
            conn_all = False

    joins = [ev.robot for ev in kth_res.switch_events if ev.kind == "robot_join" and ev.robot is not None]
    leaves = [ev.robot for ev in kth_res.switch_events if ev.kind == "robot_leave" and ev.robot is not None]
    avg_ms = 1000.0 * ctrl_time[0] / max(ctrl_calls[0], 1)

    max_att_deg = 0.0
    sat_frac = 0.0
    if kth_res.attitude_errors is not None:
        max_att_deg = float(np.rad2deg(np.max(kth_res.attitude_errors)))
    if kth_res.rotor_allocation_saturated is not None:
        mask = kth_res.flight_controlled
        if np.any(mask):
            sat_frac = float(np.mean(kth_res.rotor_allocation_saturated[mask]))

    metrics = UnifiedComparisonMetrics(
        label="KTH 2026 (v0, backstepping + v_i,v_j + Hessian)",
        dynamics=dynamics,
        t=kth_res.time,
        positions=kth_res.positions,
        velocities=kth_res.velocities,
        controls=kth_res.controls,
        active_mask=kth_res.active,
        staging_mask=kth_res.staging,
        established_edges_history=est_hist,
        prospective_edges_history=prosp_hist,
        formation_error=kth_res.position_edge_error_norm,
        min_active_edge_dist=min_act,
        max_active_edge_dist=max_act,
        min_all_controlled_dist=min_all,
        connected_all_time=conn_all,
        join_completed=joins,
        leave_completed=leaves,
        max_control_norm=float(np.max(np.linalg.norm(kth_res.controls, axis=2))),
        avg_ctrl_step_ms=avg_ms,
        uses_velocity_sensor=True,
        uses_neighbor_velocity_comm=True,
        uses_online_hessian=True,
        uses_d_dot_in_manager=True,
        max_attitude_error_deg=max_att_deg,
        rotor_saturation_fraction=sat_frac,
    )
    return metrics, kth_res


def run_ours_on_quadrotor(
    scenario: OpenFormationScenario,
    params: OMRSParams,
    dynamics: Literal["quadrotor", "quadrotor_rotor"] = "quadrotor_rotor",
    quadrotor_config: QuadrotorConfig | None = None,
    non_edge_collision: bool = False,
    asymmetric_join_staging: bool = False,
    kp_scale: float = 1.0,
) -> UnifiedComparisonMetrics:
    """Jalankan kontroler bebas kecepatan v1 pada model 6-DoF quadrotor + rotor milik KTH.

    Lapis kendali geometris (GeometricQuadrotorController), alokasi 4 rotor (QuadrotorRotorActuator),
    integrasi SO(3) (exp_so3, project_so3), drag linear, dan konstanta waktu motor 0.045 s
    100% identik dengan `simulation.py` KTH!
    """
    qcfg = QuadrotorConfig() if quadrotor_config is None else quadrotor_config
    quad_ctrl = GeometricQuadrotorController(qcfg)
    rotor_act = QuadrotorRotorActuator(qcfg) if dynamics == "quadrotor_rotor" else None

    dt = float(scenario.dt)
    n_steps = int(round(scenario.duration / dt))
    ts = np.linspace(0.0, n_steps * dt, n_steps + 1)
    n, dim = scenario.initial_positions.shape

    pos = np.asarray(scenario.initial_positions, dtype=float).copy()
    vel = np.asarray(scenario.initial_velocities, dtype=float).copy()
    att = np.repeat(np.eye(3)[None, :, :], n, axis=0)
    ang_vel = np.zeros((n, 3), dtype=float)
    r_thrusts = np.zeros((n, 4), dtype=float)
    r_thrusts[scenario.initial_active, :] = qcfg.hover_rotor_thrust

    ctrl = PassiveVelocityFreeController(
        alpha=params.alpha,
        beta=params.beta,
        k_d=params.k_d,
        d_min=scenario.d_min,
        d_max=scenario.d_max,
    )
    theta = ctrl.init_filter_state(pos)

    mgr = VelocityFreeFormationManager(
        desired_positions=scenario.desired_positions,
        initial_active=scenario.initial_active,
        initial_edges=scenario.initial_edges,
        join_requests=scenario.join_requests,
        leave_requests=scenario.leave_requests,
        d_min=scenario.d_min,
        d_max=scenario.d_max,
        c_rho=params.c_rho,
        v_bar_c=params.v_bar_c,
        lambda_rho=params.lambda_rho,
        eps_rho=params.eps_rho,
        min_switch_dwell_time=params.min_switch_dwell_time,
        asymmetric_join_staging=asymmetric_join_staging,
    )

    departed: set[int] = set()
    # Fase lepas landas fisik berbasis posisi-saja (sejajar 1-ke-1 dengan `physical_service`
    # pada simulation.py KTH baris 237-264 untuk mode 6-DoF quadrotor dari charging pad).
    # Tanpa sensor kecepatan: memakai filter pasif yang sama (theta, omega) dengan batas akselerasi lembut.
    join_req_map = {req.robot: req for req in scenario.join_requests}
    service_phase = np.full(n, "parked", dtype=object)
    service_phase[scenario.initial_active] = "omrs"
    # Tunda pelepasan join_request ke manager sampai robot tiba di zona rendezvous (d <= d_max + 0.55 m)
    mgr_join_queue = list(scenario.join_requests)
    mgr.join_requests = ()
    service_max_acc = 0.90

    pos_h = np.zeros((n_steps + 1, n, dim))
    vel_h = np.zeros((n_steps + 1, n, dim))
    u_h = np.zeros((n_steps + 1, n, dim))
    act_h = np.zeros((n_steps + 1, n), dtype=bool)
    stg_h = np.zeros((n_steps + 1, n), dtype=bool)
    err_h = np.zeros(n_steps + 1)
    dmin_act = np.full(n_steps + 1, np.inf)
    dmax_act = np.zeros(n_steps + 1)
    dmin_all = np.full(n_steps + 1, np.inf)
    est_hist: list[tuple[Edge, ...]] = []
    prosp_hist: list[dict[Edge, tuple[float, str]]] = []
    conn_all = True
    joins: list[int] = []
    leaves: list[int] = []
    max_att_err_rad = 0.0
    sat_count = 0
    sat_total = 0
    ctrl_time = 0.0

    for k in range(n_steps + 1):
        t_now = float(ts[k])

        # 1) Kelola lepas landas & pendekatan bebas-kecepatan dari charging pad (sejajar KTH 6-DoF)
        for req in list(mgr_join_queue):
            r = req.robot
            if service_phase[r] == "parked" and t_now >= req.time - 0.5 * dt:
                service_phase[r] = "takeoff"
                theta[r] = ctrl.init_robot_filter(pos[r])
                r_thrusts[r, :] = qcfg.hover_rotor_thrust
            elif service_phase[r] == "takeoff":
                # Naik ke ketinggian jelajah dekat target z agar tidak melintas di bawah robot lain
                if pos[r, 2] >= 2.20:
                    service_phase[r] = "approach"
            elif service_phase[r] == "approach":
                # Cek apakah sudah masuk zona rendezvous (d <= d_max + 0.55 m & aman dari d_min)
                act_ids = np.flatnonzero(mgr.active)
                des_shift = (
                    np.mean(pos[act_ids], axis=0) - np.mean(mgr.desired_positions[act_ids], axis=0)
                    if act_ids.size
                    else np.zeros(3)
                )
                target_r = mgr.desired_positions[r] + des_shift
                d_to_target = float(np.linalg.norm(pos[r] - target_r))
                min_d_act = min(float(np.linalg.norm(pos[r] - pos[j])) for j in act_ids)
                if d_to_target <= 0.85 and min_d_act >= scenario.d_min + 0.35:
                    service_phase[r] = "omrs"
                    mgr.join_requests = tuple(list(mgr.join_requests) + [replace(req, time=t_now)])
                    mgr_join_queue.remove(req)

        events = mgr.process_events(t_now, pos, dt)
        for ev in events:
            if ev.kind == "join_start":
                theta[ev.robot] = ctrl.init_robot_filter(pos[ev.robot])
                r_thrusts[ev.robot, :] = qcfg.hover_rotor_thrust
            elif ev.kind == "join_activate":
                joins.append(ev.robot)
            elif ev.kind == "leave_complete":
                leaves.append(ev.robot)
                departed.add(ev.robot)
                service_phase[ev.robot] = "returning"

        ctrl_mask = mgr.controlled_mask.copy()
        t0 = time.perf_counter()
        om, th_dot = passive_filter_rhs(pos, theta, params.alpha, params.beta)
        specs = mgr.active_interactions()
        _, q_nod = evaluate_interactions(pos, specs, scenario.d_min, ctrl_mask, non_edge_collision)
        u_cmd = np.zeros((n, dim), dtype=float)
        u_cmd[ctrl_mask] = -kp_scale * q_nod[ctrl_mask] - params.k_d * om[ctrl_mask]
        ctrl_time += time.perf_counter() - t0

        flight_mask = ctrl_mask.copy()
        filter_mask = ctrl_mask.copy()
        # Kendali lepas landas & pendekatan (100% bebas kecepatan: hanya posisi + filter pasif omega)
        for r, req in join_req_map.items():
            if service_phase[r] in ("takeoff", "approach"):
                act_ids = np.flatnonzero(mgr.active)
                des_shift = (
                    np.mean(pos[act_ids], axis=0) - np.mean(mgr.desired_positions[act_ids], axis=0)
                    if act_ids.size
                    else np.zeros(3)
                )
                target_r = mgr.desired_positions[r] + des_shift
                if service_phase[r] == "takeoff":
                    wp = np.array([pos[r, 0], pos[r, 1], target_r[2]], dtype=float)
                else:
                    # Titik rendezvous sedikit di luar formasi (arah menjauh dari pusat agar tetap > d_max awal)
                    wp = target_r
                acc_s = -0.55 * (pos[r] - wp) - 1.6 * om[r]
                an = float(np.linalg.norm(acc_s))
                if an > service_max_acc:
                    acc_s *= service_max_acc / an
                u_cmd[r] = acc_s
                flight_mask[r] = True
                filter_mask[r] = True

        # Perintah pulang ke pad bagi robot yang sudah selesai leave (di luar tim)
        if scenario.return_pads is not None:
            for r in departed:
                if float(np.linalg.norm(pos[r] - scenario.return_pads[r])) > 0.06:
                    u_cmd[r] = _departed_return_accel(pos[r], vel[r], scenario.return_pads[r])
                    flight_mask[r] = True
                else:
                    vel[r] = 0.0
                    ang_vel[r] = 0.0
                    att[r] = np.eye(3)
                    r_thrusts[r] = 0.0
                    service_phase[r] = "parked"

        # Rekam metrik pada t_now
        pos_h[k] = pos
        vel_h[k] = vel
        u_h[k] = u_cmd
        act_h[k] = mgr.active
        stg_h[k] = mgr.staging
        est_edges = tuple(sorted(mgr.established_edges))
        est_hist.append(est_edges)
        prosp_hist.append({e: (st.rho, st.purpose) for e, st in mgr.prospective.items()})
        if not mgr.is_active_graph_connected():
            conn_all = False

        err_sq = 0.0
        for i, j in est_edges:
            delta = pos[i] - pos[j]
            d = float(np.linalg.norm(delta))
            dmin_act[k] = min(dmin_act[k], d)
            dmax_act[k] = max(dmax_act[k], d)
            ev_vec = delta - (mgr.desired_positions[i] - mgr.desired_positions[j])
            err_sq += float(ev_vec @ ev_vec)
        err_h[k] = float(np.sqrt(err_sq))

        c_ids = np.flatnonzero(ctrl_mask).tolist()
        for ia, i in enumerate(c_ids):
            for j in c_ids[ia + 1 :]:
                dmin_all[k] = min(dmin_all[k], float(np.linalg.norm(pos[i] - pos[j])))

        if k == n_steps:
            break

        # Lapis kendali geometris 6-DoF + aktuator rotor (identik KTH simulation.py baris 670-766)
        realized_acc = np.zeros((n, 3), dtype=float)
        applied_torque = np.zeros((n, 3), dtype=float)
        r_cmds = np.zeros((n, 4), dtype=float)
        for i in np.flatnonzero(flight_mask):
            ll = quad_ctrl.evaluate(att[i], ang_vel[i], vel[i], u_cmd[i])
            max_att_err_rad = max(max_att_err_rad, ll.attitude_error)
            if dynamics == "quadrotor":
                applied_torque[i] = ll.torque
                realized_acc[i] = ll.realized_acceleration
            else:
                assert rotor_act is not None
                alloc = rotor_act.allocate(ll.thrust, ll.torque)
                r_cmds[i] = alloc.commands
                sat_total += 1
                if alloc.saturated:
                    sat_count += 1
                wrench = rotor_act.wrench(r_thrusts[i])
                applied_torque[i] = wrench[1:]
                realized_acc[i] = quad_ctrl.translational_acceleration(att[i], vel[i], wrench[0])

        # Integrasi 6-DoF rigid body + rotor + filter pasif + rho_k
        for i in np.flatnonzero(flight_mask):
            pos[i] = pos[i] + dt * vel[i] + 0.5 * (dt * dt) * realized_acc[i]
            vel[i] = vel[i] + dt * realized_acc[i]
            w_b = ang_vel[i]
            w_dot = quad_ctrl.angular_acceleration(w_b, applied_torque[i])
            w_next = w_b + dt * w_dot
            w_mid = 0.5 * (w_b + w_next)
            att[i] = project_so3(att[i] @ exp_so3(dt * w_mid))
            ang_vel[i] = w_next
            if rotor_act is not None:
                r_thrusts[i] = rotor_act.integrate(r_thrusts[i], r_cmds[i], dt)

        # Update filter pasif untuk seluruh robot controlled + service takeoff/approach
        exp_a = np.exp(-params.alpha * dt)
        theta[filter_mask] = exp_a * theta[filter_mask] - (1.0 - exp_a) * params.beta * pos[filter_mask]

        # Update rho_k dengan 4 sub-langkah per dt (bebas artefak clamp midpoint di dekat rho=0)
        if mgr.prospective:
            n_sub = 4
            dt_sub = dt / n_sub
            r_map = {e: st.rho for e, st in mgr.prospective.items()}
            for _ in range(n_sub):
                rd = mgr.compute_rho_dots(pos, r_map)
                for e in r_map:
                    r_map[e] = max(r_map[e] + dt_sub * rd[e], 0.0)
            for e in r_map:
                mgr.prospective[e].rho = r_map[e]

    return UnifiedComparisonMetrics(
        label="Kita (v1, posisi saja + 1 filter pasif)",
        dynamics=dynamics,
        t=ts,
        positions=pos_h,
        velocities=vel_h,
        controls=u_h,
        active_mask=act_h,
        staging_mask=stg_h,
        established_edges_history=est_hist,
        prospective_edges_history=prosp_hist,
        formation_error=err_h,
        min_active_edge_dist=dmin_act,
        max_active_edge_dist=dmax_act,
        min_all_controlled_dist=dmin_all,
        connected_all_time=conn_all,
        join_completed=joins,
        leave_completed=leaves,
        max_control_norm=float(np.max(np.linalg.norm(u_h, axis=2))),
        avg_ctrl_step_ms=1000.0 * ctrl_time / max(n_steps + 1, 1),
        uses_velocity_sensor=False,
        uses_neighbor_velocity_comm=False,
        uses_online_hessian=False,
        uses_d_dot_in_manager=False,
        max_attitude_error_deg=float(np.rad2deg(max_att_err_rad)),
        rotor_saturation_fraction=float(sat_count / max(sat_total, 1)),
    )


def convert_ours_point_mass_to_metrics(res) -> UnifiedComparisonMetrics:
    """Konversi SimulationResult `point_mass` v1 menjadi UnifiedComparisonMetrics."""
    joins = [a.robot for a in res.switch_audits if a.kind == "join_activate"]
    leaves = [a.robot for a in res.switch_audits if a.kind == "leave_complete"]
    return UnifiedComparisonMetrics(
        label="Kita (v1, posisi saja + 1 filter pasif)",
        dynamics="point_mass",
        t=res.t,
        positions=res.positions,
        velocities=res.velocities,
        controls=res.controls,
        active_mask=res.active_mask,
        staging_mask=res.staging_mask,
        established_edges_history=res.established_edges_history,
        prospective_edges_history=res.prospective_edges_history,
        formation_error=res.formation_error,
        min_active_edge_dist=res.min_active_edge_dist,
        max_active_edge_dist=res.max_active_edge_dist,
        min_all_controlled_dist=res.min_all_controlled_pair_dist,
        connected_all_time=bool(np.all(res.connected_history)),
        join_completed=joins,
        leave_completed=leaves,
        max_control_norm=float(np.max(np.linalg.norm(res.controls, axis=2))),
        avg_ctrl_step_ms=res.avg_ctrl_step_ms,
        uses_velocity_sensor=False,
        uses_neighbor_velocity_comm=False,
        uses_online_hessian=False,
        uses_d_dot_in_manager=False,
    )
