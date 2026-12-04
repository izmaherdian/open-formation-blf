"""Loop simulasi tim terbuka terintegrasi (plant + filter pasif + Formation Manager bebas v)."""

from __future__ import annotations

import time
from collections.abc import Sequence
from dataclasses import dataclass, replace as dc_replace

import numpy as np

from .barrier import edge_blf_value_grad
from .controller import PassiveVelocityFreeController, passive_filter_rhs
from .graph import Edge, canonical_edge
from .lyapunov import edge_budget_constants, edge_dW_dR, mechanical_energy
from .params import OMRSParams
from .reconfiguration import (
    InteractionSpec,
    JoinRequest,
    LeaveRequest,
    ManagerEvent,
    VelocityFreeFormationManager,
)


@dataclass(frozen=True)
class OpenFormationScenario:
    """Definisi skenario simulasi tim terbuka 2D/3D."""

    name: str
    desired_positions: np.ndarray
    initial_positions: np.ndarray
    initial_velocities: np.ndarray
    initial_active: np.ndarray
    initial_edges: tuple[Edge, ...]
    join_requests: tuple[JoinRequest, ...]
    leave_requests: tuple[LeaveRequest, ...]
    duration: float
    dt: float
    d_min: float
    d_max: float
    return_pads: np.ndarray | None = None


@dataclass(frozen=True)
class SwitchAudit:
    """Catatan kuantitatif tepat sebelum (t_l^-) dan sesudah (t_l^+) setiap switch."""

    time: float
    kind: str
    robot: int
    edges_added: tuple[Edge, ...]
    edges_removed: tuple[Edge, ...]
    w_before: float
    w_after: float
    v0_before: float
    v0_after: float
    omega_new_robot_norm: float
    max_v_jump_surviving: float
    max_omega_jump_surviving: float
    connected_after: bool


@dataclass(frozen=True)
class BudgetEvent:
    """Pembukuan satu event untuk anggaran B (derivation-report-v2, Lema 2(c), Teorema 1(a))."""

    time: float
    kind: str
    robot: int
    jump_actual: float
    theta_bound: float
    fence_term: float
    assumption_ok: bool


@dataclass
class SimulationResult:
    """Rekaman lengkap simulasi tim terbuka untuk analisis, tabel log.md, dan animasi."""

    t: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray
    theta: np.ndarray
    omega: np.ndarray
    controls: np.ndarray
    active_mask: np.ndarray
    staging_mask: np.ndarray
    w_total: np.ndarray
    v0: np.ndarray
    formation_error: np.ndarray
    min_active_edge_dist: np.ndarray
    max_active_edge_dist: np.ndarray
    min_prosp_margin: np.ndarray
    max_prosp_d_dot: np.ndarray
    min_all_controlled_pair_dist: np.ndarray
    connected_history: np.ndarray
    established_edges_history: list[tuple[Edge, ...]]
    prospective_edges_history: list[dict[Edge, tuple[float, str]]]
    switch_audits: list[SwitchAudit]
    avg_ctrl_step_ms: float
    d_min: float
    d_max: float
    # Tambahan v2: anggaran energi & suku dV0/dt
    budget: np.ndarray | None = None
    p_diss: np.ndarray | None = None
    p_fence: np.ndarray | None = None
    waiting_mask: np.ndarray | None = None
    max_speed: np.ndarray | None = None
    budget_events: list[BudgetEvent] | None = None
    c_level: float = 0.0


def _non_edge_repulsion(
    positions: np.ndarray,
    controlled_mask: np.ndarray,
    existing_edges: set[Edge],
    d_min: float,
    activation_dist: float = 0.72,
    weight: float = 0.12,
) -> np.ndarray:
    """Gaya tolak anti-tabrakan non-edge opsional (NONAKTIF pada teori murni v1)."""
    n, dim = positions.shape
    grad = np.zeros((n, dim), dtype=float)
    ctrl_ids = np.flatnonzero(controlled_mask).tolist()
    d2 = d_min * d_min
    a2 = activation_dist * activation_dist

    for idx_a, i in enumerate(ctrl_ids):
        for j in ctrl_ids[idx_a + 1 :]:
            edge = canonical_edge(i, j)
            if edge in existing_edges:
                continue
            delta = positions[i] - positions[j]
            s = float(delta @ delta)
            if s >= a2:
                continue
            if s <= d2:
                raise FloatingPointError(
                    f"Pelanggaran non-edge collision antara robot {i} dan {j}: d={np.sqrt(max(s, 0.0)):.4f} <= d_min={d_min}."
                )
            # Potensial penghalang mulus C^2: w * ((a^2 - s)^3 / (s - d^2))
            num = a2 - s
            den = s - d2
            # d/ds [num^3 / den] = (-3 num^2 den - num^3) / den^2
            dphi_ds = weight * (-3.0 * (num**2) * den - (num**3)) / (den**2)
            g_ij = 2.0 * dphi_ds * delta
            grad[i] += g_ij
            grad[j] -= g_ij
    return grad


def evaluate_interactions(
    positions: np.ndarray,
    interactions: Sequence[InteractionSpec],
    d_min: float,
    controlled_mask: np.ndarray | None = None,
    non_edge_collision: bool = False,
) -> tuple[float, np.ndarray]:
    """Hitung total BLF W_bar dan gaya nodal q_nodal untuk semua interaksi aktif + prospective."""
    n, dim = positions.shape
    total_w = 0.0
    q_nodal = np.zeros((n, dim), dtype=float)
    edge_set: set[Edge] = set()

    for spec in interactions:
        i, j = spec.edge
        edge_set.add(spec.edge)
        e_x = (positions[i] - positions[j]) - spec.desired_relative
        w_k, grad_k = edge_blf_value_grad(e_x, spec.desired_relative, d_min, spec.r_upper)
        total_w += w_k
        if spec.one_sided_robot is None:
            q_nodal[i] += grad_k
            q_nodal[j] -= grad_k
        elif spec.one_sided_robot == i:
            q_nodal[i] += grad_k
        elif spec.one_sided_robot == j:
            q_nodal[j] -= grad_k

    if non_edge_collision and controlled_mask is not None:
        q_nodal += _non_edge_repulsion(positions, controlled_mask, edge_set, d_min)

    return float(total_w), q_nodal


def _departed_return_accel(
    pos: np.ndarray,
    vel: np.ndarray,
    pad: np.ndarray,
    max_speed: float = 1.1,
    max_accel: float = 3.0,
    deadband: float = 0.03,
) -> np.ndarray:
    """Kontroler penarik lembut (parkir ke pad / staging ke slot), di luar tim dan di luar jaminan teorema.

    deadband: radius berhenti. Parkir cukup 3 cm; staging perlu jauh lebih kecil karena admisi menuntut
    W_k <= W_eps (pada sisi pendek 0,6 m, selisih 3 cm sudah memberi W_k ~ 0,006 > W_eps = 0,002).
    """
    err = pad - pos
    dist = float(np.linalg.norm(err))
    if dist < deadband and float(np.linalg.norm(vel)) < 0.05:
        return -4.0 * vel
    v_des = err * min(1.2, max_speed / max(dist, 1e-6))
    acc = 2.5 * (v_des - vel)
    a_norm = float(np.linalg.norm(acc))
    if a_norm > max_accel:
        acc *= max_accel / a_norm
    return acc


def run_open_formation(
    scenario: OpenFormationScenario,
    params: OMRSParams,
    non_edge_collision: bool | None = None,
    asymmetric_join_staging: bool | None = None,
    min_switch_dwell_time: float | None = None,
    c_rho_override: float | None = None,
    lambda_rho_override: float | None = None,
    eps_rho_override: float | None = None,
    admission: bool | None = None,
    bridge_target_mode: str | None = None,
    k_d_override: float | None = None,
    alpha_override: float | None = None,
    beta_override: float | None = None,
    c_level_override: float | None = None,
    budget_tracking: bool = True,
    budget_gate: bool | None = None,
    parallel_joins: bool | None = None,
    on_step=None,
) -> SimulationResult:
    """Jalankan simulasi tim terbuka dengan RK4 serentak pada (x, v, theta, rho)."""
    use_non_edge = params.non_edge_collision if non_edge_collision is None else non_edge_collision
    use_asym = (
        params.asymmetric_join_staging
        if asymmetric_join_staging is None
        else asymmetric_join_staging
    )
    dwell = (
        params.min_switch_dwell_time
        if min_switch_dwell_time is None
        else min_switch_dwell_time
    )
    c_rho = params.c_rho if c_rho_override is None else c_rho_override
    lambda_rho = params.lambda_rho if lambda_rho_override is None else lambda_rho_override
    eps_rho = params.eps_rho if eps_rho_override is None else eps_rho_override
    use_adm = params.admission if admission is None else admission
    use_bridge = params.bridge_target_mode if bridge_target_mode is None else bridge_target_mode
    alpha = params.alpha if alpha_override is None else alpha_override
    beta = params.beta if beta_override is None else beta_override
    k_d = params.k_d if k_d_override is None else k_d_override
    c_level = params.c_level if c_level_override is None else c_level_override
    use_gate = params.budget_gate if budget_gate is None else budget_gate
    use_par = params.parallel_joins if parallel_joins is None else parallel_joins
    v_bar_c = float(2.0 * np.sqrt(c_level))

    dt = float(scenario.dt)
    n_steps = int(round(scenario.duration / dt))
    ts = np.linspace(0.0, n_steps * dt, n_steps + 1)

    n_robots, dim = scenario.initial_positions.shape
    pos = np.asarray(scenario.initial_positions, dtype=float).copy()
    vel = np.asarray(scenario.initial_velocities, dtype=float).copy()

    ctrl = PassiveVelocityFreeController(
        alpha=alpha,
        beta=beta,
        k_d=k_d,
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
        c_rho=c_rho,
        v_bar_c=v_bar_c,
        lambda_rho=lambda_rho,
        eps_rho=eps_rho,
        min_switch_dwell_time=dwell,
        asymmetric_join_staging=use_asym,
        admission=use_adm,
        w_eps=params.w_eps,
        v_join=params.v_join,
        bridge_target_mode=use_bridge,
        budget_gate=use_gate,
        c_level=c_level,
        parallel_joins=use_par,
        omega_ratio=(params.beta / params.alpha) if use_adm else None,
    )

    # Robot yang sudah selesai leave (untuk opsional kembali ke charging pad)
    departed_robots: set[int] = set()

    # Alokasi array histori
    pos_h = np.zeros((n_steps + 1, n_robots, dim))
    vel_h = np.zeros((n_steps + 1, n_robots, dim))
    th_h = np.zeros((n_steps + 1, n_robots, dim))
    om_h = np.zeros((n_steps + 1, n_robots, dim))
    u_h = np.zeros((n_steps + 1, n_robots, dim))
    act_h = np.zeros((n_steps + 1, n_robots), dtype=bool)
    stg_h = np.zeros((n_steps + 1, n_robots), dtype=bool)
    w_h = np.zeros(n_steps + 1)
    v0_h = np.zeros(n_steps + 1)
    err_h = np.zeros(n_steps + 1)
    dmin_act_h = np.full(n_steps + 1, np.inf)
    dmax_act_h = np.zeros(n_steps + 1)
    smin_prosp_h = np.full(n_steps + 1, np.inf)
    ddot_prosp_h = np.zeros(n_steps + 1)
    dmin_all_h = np.full(n_steps + 1, np.inf)
    conn_h = np.ones(n_steps + 1, dtype=bool)
    est_hist: list[tuple[Edge, ...]] = []
    prosp_hist: list[dict[Edge, tuple[float, str]]] = []
    switch_audits: list[SwitchAudit] = []
    budget_h = np.zeros(n_steps + 1)
    pdiss_h = np.zeros(n_steps + 1)
    pfence_h = np.zeros(n_steps + 1)
    wait_h = np.zeros((n_steps + 1, n_robots), dtype=bool)
    vmax_h = np.zeros(n_steps + 1)
    budget_events: list[BudgetEvent] = []
    budget_val = 0.0

    def _eval_energy_and_u(
        cur_pos: np.ndarray,
        cur_vel: np.ndarray,
        cur_th: np.ndarray,
        rhos_ovr: dict[Edge, float] | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, float]:
        ctrl_mask = mgr.controlled_mask
        om, th_dot = passive_filter_rhs(cur_pos, cur_th, alpha, beta)
        specs = mgr.active_interactions(rhos_ovr)
        w_val, q_nod = evaluate_interactions(
            cur_pos, specs, scenario.d_min, ctrl_mask, use_non_edge
        )
        u_cmd = np.zeros((n_robots, dim), dtype=float)
        th_dot_eff = np.zeros((n_robots, dim), dtype=float)
        # Hanya robot controlled yang memakai hukum kontrol formasi
        u_cmd[ctrl_mask] = -q_nod[ctrl_mask] - k_d * om[ctrl_mask]
        th_dot_eff[ctrl_mask] = th_dot[ctrl_mask]
        # Filter robot staging tetap berjalan (dipakai syarat admisi bebas kecepatan)
        wmask = mgr.waiting_mask
        th_dot_eff[wmask] = th_dot[wmask]
        # Robot yang sudah keluar opsional kembali lembut ke pad (tidak mempengaruhi tim)
        if scenario.return_pads is not None:
            for r in departed_robots:
                u_cmd[r] = _departed_return_accel(cur_pos[r], cur_vel[r], scenario.return_pads[r])
        # Robot pendatang yang menunggu admisi: pengendali lokal staging ke slotnya (di luar tim)
        for r in mgr.waiting:
            u_cmd[r] = _departed_return_accel(
                cur_pos[r], cur_vel[r], mgr.staging_target(r, cur_pos), max_speed=params.staging_speed,
                deadband=0.002,
            )
        v0_val = mechanical_energy(
            w_val, cur_vel[ctrl_mask], om[ctrl_mask], k_d, beta
        )
        return u_cmd, th_dot_eff, om, w_val, v0_val

    ctrl_time_accum = 0.0
    ctrl_eval_count = 0

    for k in range(n_steps + 1):
        t_now = float(ts[k])

        # Catat kondisi sebelum potensi event switch (untuk audit lonjakan Pers. 6.1-6.2 & Akibat 6.1)
        prev_ctrl_mask = mgr.controlled_mask.copy()
        _, _, om_pre, w_pre, v0_pre = _eval_energy_and_u(pos, vel, theta)
        vel_pre = vel.copy()

        if k == 0:
            budget_val = v0_pre
            # Penghitung anggaran manajer mulai dari isi awal V0(t0)
            mgr.budget_used = v0_pre
        if on_step is not None:
            # Hook opsional (mis. eksperimen target bergerak di luar Teorema 1); dipanggil sebelum event
            on_step(t_now, mgr, pos)
        events: list[ManagerEvent] = mgr.process_events(t_now, pos, dt, om_pre)
        # Acuan awal langkah: bila >1 event jatuh di langkah yang sama, manajer sudah menerapkan SEMUA
        # perubahan sebelum energi dievaluasi, jadi lonjakan dibandingkan dengan jumlah batas langkah ini.
        step_v0_start = v0_pre
        step_budget_start = budget_val
        step_ev_start = len(budget_events)
        for ev in events:
            if ev.kind in ("join_start", "join_admit"):
                # Inisialisasi filter robot pendatang (Bab 3.2): theta_r(t_a) = -beta * x_r(t_a)
                theta[ev.robot] = ctrl.init_robot_filter(pos[ev.robot])
            elif ev.kind == "leave_complete":
                departed_robots.add(ev.robot)
                if scenario.return_pads is None:
                    # Tanpa return_pad: hentikan robot keluar di luar tim agar bersih di 05
                    vel[ev.robot] = 0.0

            _, _, om_post, w_post, v0_post = _eval_energy_and_u(pos, vel, theta)
            surv_mask = prev_ctrl_mask & mgr.controlled_mask
            max_v_jump = (
                float(np.max(np.linalg.norm(vel[surv_mask] - vel_pre[surv_mask], axis=1)))
                if np.any(surv_mask)
                else 0.0
            )
            max_om_jump = (
                float(np.max(np.linalg.norm(om_post[surv_mask] - om_pre[surv_mask], axis=1)))
                if np.any(surv_mask)
                else 0.0
            )
            om_new_norm = (
                float(np.linalg.norm(om_post[ev.robot]))
                if ev.kind == "join_start"
                else 0.0
            )
            switch_audits.append(
                SwitchAudit(
                    time=ev.time,
                    kind=ev.kind,
                    robot=ev.robot,
                    edges_added=ev.edges_added,
                    edges_removed=ev.edges_removed,
                    w_before=w_pre,
                    w_after=w_post,
                    v0_before=v0_pre,
                    v0_after=v0_post,
                    omega_new_robot_norm=om_new_norm,
                    max_v_jump_surviving=max_v_jump,
                    max_omega_jump_surviving=max_om_jump,
                    connected_after=mgr.is_active_graph_connected(),
                )
            )
            # Pembukuan anggaran B (v2): batas desain Theta_l vs lonjakan aktual
            if budget_tracking:
                jump = v0_post - v0_pre
                fence = 0.0
                for e in ev.edges_added:
                    if e in mgr.prospective:
                        st = mgr.prospective[e]
                        rho0 = float(st.rho)
                        if rho0 > 0.0:
                            b_len = float(np.linalg.norm(st.desired_relative))
                            try:
                                fence += edge_budget_constants(
                                    b_len, scenario.d_min, scenario.d_max, c_level, rho_max=rho0, n_r=41, n_d=1201
                                ).m_rho * rho0
                            except ValueError:
                                # Sublevel {W<=c} menyentuh dinding: M_rho tak terbatas (tidak ada jaminan)
                                fence = float("inf")
                if ev.kind == "join_admit":
                    bound = len(ev.edges_added) * params.w_eps + 0.5 * params.v_join**2
                elif ev.kind == "bridge_start":
                    bound = len(ev.edges_added) * params.w_eps
                else:
                    bound = 0.0
                ok = (jump <= bound + 1e-9) and np.isfinite(fence)
                budget_val += max(jump, bound) + fence
                budget_events.append(
                    BudgetEvent(
                        time=ev.time,
                        kind=ev.kind,
                        robot=ev.robot,
                        jump_actual=float(jump),
                        theta_bound=float(bound),
                        fence_term=float(fence),
                        assumption_ok=bool(ok),
                    )
                )
            # Perbarui acuan pra-event jika terjadi >1 event pada langkah yang sama
            w_pre, v0_pre = w_post, v0_post
            om_pre = om_post.copy()
            vel_pre = vel.copy()
            prev_ctrl_mask = mgr.controlled_mask.copy()

        step_evs = budget_events[step_ev_start:]
        if budget_tracking and len(step_evs) > 1:
            # Gabungkan pembukuan langkah ini: lonjakan total vs jumlah batas Theta (+ kerja pagar)
            total = v0_pre - step_v0_start
            sum_bound = sum(b.theta_bound for b in step_evs)
            sum_fence = sum(b.fence_term for b in step_evs)
            ok_step = (total <= sum_bound + 1e-9) and np.isfinite(sum_fence)
            budget_val = step_budget_start + max(total, sum_bound) + sum_fence
            for idx in range(step_ev_start, len(budget_events)):
                last = idx == len(budget_events) - 1
                budget_events[idx] = dc_replace(
                    budget_events[idx], jump_actual=float(total if last else 0.0), assumption_ok=bool(ok_step)
                )

        # Rekam metrik pada t_now
        t_c0 = time.perf_counter()
        u_now, _, om_now, w_now, v0_now = _eval_energy_and_u(pos, vel, theta)
        ctrl_time_accum += time.perf_counter() - t_c0
        ctrl_eval_count += 1

        pos_h[k] = pos
        vel_h[k] = vel
        th_h[k] = theta
        om_h[k] = om_now
        u_h[k] = u_now
        act_h[k] = mgr.active
        stg_h[k] = mgr.staging | mgr.waiting_mask
        wait_h[k] = mgr.waiting_mask
        budget_h[k] = budget_val
        cm = mgr.controlled_mask
        pdiss_h[k] = -(k_d * alpha / beta) * float(np.sum(om_now[cm] ** 2))
        vmax_h[k] = float(np.max(np.linalg.norm(vel[cm], axis=1))) if np.any(cm) else 0.0
        if mgr.prospective:
            rd_now = mgr.compute_rho_dots(pos, {e: st.rho for e, st in mgr.prospective.items()})
            pf = 0.0
            for e, st in mgr.prospective.items():
                i, j = e
                d_k = float(np.linalg.norm(pos[i] - pos[j]))
                b_len = float(np.linalg.norm(st.desired_relative))
                pf += float(edge_dW_dR(d_k, b_len, scenario.d_min, scenario.d_max + st.rho)) * rd_now[e]
            pfence_h[k] = pf
        w_h[k] = w_now
        v0_h[k] = v0_now
        conn_h[k] = mgr.is_active_graph_connected()
        est_hist.append(tuple(sorted(mgr.established_edges)))
        prosp_hist.append({e: (st.rho, st.purpose) for e, st in mgr.prospective.items()})

        # Error formasi dan jarak edge aktif
        err_sq = 0.0
        for edge in mgr.established_edges:
            i, j = edge
            delta = pos[i] - pos[j]
            d_k = float(np.linalg.norm(delta))
            dmin_act_h[k] = min(dmin_act_h[k], d_k)
            dmax_act_h[k] = max(dmax_act_h[k], d_k)
            e_vec = delta - (mgr.desired_positions[i] - mgr.desired_positions[j])
            err_sq += float(e_vec @ e_vec)
        err_h[k] = float(np.sqrt(err_sq))

        # Margin & kecepatan relatif prospective edge
        for edge, st in mgr.prospective.items():
            i, j = edge
            delta = pos[i] - pos[j]
            d_k = float(np.linalg.norm(delta))
            d_dot = abs(float((delta @ (vel[i] - vel[j])) / max(d_k, 1e-12)))
            s_k = scenario.d_max + st.rho - d_k
            smin_prosp_h[k] = min(smin_prosp_h[k], s_k)
            ddot_prosp_h[k] = max(ddot_prosp_h[k], d_dot)

        # Jarak minimum seluruh pasangan robot controlled (termasuk non-edge, untuk audit)
        ctrl_ids = np.flatnonzero(mgr.controlled_mask).tolist()
        for idx_a, i in enumerate(ctrl_ids):
            for j in ctrl_ids[idx_a + 1 :]:
                d_ij = float(np.linalg.norm(pos[i] - pos[j]))
                dmin_all_h[k] = min(dmin_all_h[k], d_ij)

        if k == n_steps:
            break

        # Integrasi RK4 serentak untuk (pos, vel, theta, rho)
        prosp_edges = sorted(mgr.prospective.keys())
        rho_vec = np.array([mgr.prospective[e].rho for e in prosp_edges], dtype=float)
        ctrl_mask = mgr.controlled_mask.copy()
        move_mask = ctrl_mask.copy() | mgr.waiting_mask
        if scenario.return_pads is not None:
            for r in departed_robots:
                move_mask[r] = True

        def _rhs(
            p_s: np.ndarray, v_s: np.ndarray, th_s: np.ndarray, r_s: np.ndarray
        ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
            r_map = {e: max(float(r_s[idx]), 0.0) for idx, e in enumerate(prosp_edges)}
            u_s, th_dot_s, _, _, _ = _eval_energy_and_u(p_s, v_s, th_s, r_map)
            p_dot = np.zeros_like(p_s)
            v_dot = np.zeros_like(v_s)
            p_dot[move_mask] = v_s[move_mask]
            v_dot[move_mask] = u_s[move_mask]
            if prosp_edges:
                rd_map = mgr.compute_rho_dots(p_s, r_map)
                r_dot = np.array([rd_map[e] for e in prosp_edges], dtype=float)
            else:
                r_dot = np.zeros(0, dtype=float)
            return p_dot, v_dot, th_dot_s, r_dot

        k1_p, k1_v, k1_th, k1_r = _rhs(pos, vel, theta, rho_vec)
        k2_p, k2_v, k2_th, k2_r = _rhs(
            pos + 0.5 * dt * k1_p,
            vel + 0.5 * dt * k1_v,
            theta + 0.5 * dt * k1_th,
            np.maximum(rho_vec + 0.5 * dt * k1_r, 0.0),
        )
        k3_p, k3_v, k3_th, k3_r = _rhs(
            pos + 0.5 * dt * k2_p,
            vel + 0.5 * dt * k2_v,
            theta + 0.5 * dt * k2_th,
            np.maximum(rho_vec + 0.5 * dt * k2_r, 0.0),
        )
        k4_p, k4_v, k4_th, k4_r = _rhs(
            pos + dt * k3_p,
            vel + dt * k3_v,
            theta + dt * k3_th,
            np.maximum(rho_vec + dt * k3_r, 0.0),
        )

        pos = pos + (dt / 6.0) * (k1_p + 2.0 * k2_p + 2.0 * k3_p + k4_p)
        vel = vel + (dt / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v)
        theta = theta + (dt / 6.0) * (k1_th + 2.0 * k2_th + 2.0 * k3_th + k4_th)
        if prosp_edges:
            rho_new = np.maximum(
                rho_vec + (dt / 6.0) * (k1_r + 2.0 * k2_r + 2.0 * k3_r + k4_r), 0.0
            )
            for idx, e in enumerate(prosp_edges):
                mgr.prospective[e].rho = float(rho_new[idx])

    return SimulationResult(
        t=ts,
        positions=pos_h,
        velocities=vel_h,
        theta=th_h,
        omega=om_h,
        controls=u_h,
        active_mask=act_h,
        staging_mask=stg_h,
        w_total=w_h,
        v0=v0_h,
        formation_error=err_h,
        min_active_edge_dist=dmin_act_h,
        max_active_edge_dist=dmax_act_h,
        min_prosp_margin=smin_prosp_h,
        max_prosp_d_dot=ddot_prosp_h,
        min_all_controlled_pair_dist=dmin_all_h,
        connected_history=conn_h,
        established_edges_history=est_hist,
        prospective_edges_history=prosp_hist,
        switch_audits=switch_audits,
        avg_ctrl_step_ms=1000.0 * ctrl_time_accum / max(ctrl_eval_count, 1),
        d_min=scenario.d_min,
        d_max=scenario.d_max,
        budget=budget_h,
        p_diss=pdiss_h,
        p_fence=pfence_h,
        waiting_mask=wait_h,
        max_speed=vmax_h,
        budget_events=budget_events,
        c_level=c_level,
    )
